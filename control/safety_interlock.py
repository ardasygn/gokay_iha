"""
GÖKAY İHA TAKIMI - WGM46-A Kepçe ve Uçuş Güvenlik Kilidi (SafetyInterlock)
8 kg ağırlığındaki İKA'yı taşıyan 2x WGM46-A sonsuz dişli (self-lock) kepçe motorlarının
havada yanlışlıkla açılmasını engelleyen donanım/yazılım güvenlik bariyeridir.
Varsayılan davranış her zaman GÜVENLİ TARAFtır (kepçe kilitli: ika_claw_open_approved = False).
"""

import dataclasses
import math
import threading
from typing import List, Optional

from config.settings import (
    IKA_RELEASE_MAX_RADAR_ALT_M,
    IKA_RELEASE_MAX_VERTICAL_SPEED_MPS,
    IKA_RELEASE_MAX_TILT_DEG,
    STALE_DATA_TIMEOUT_MS,
    Topics,
)
from core.clock import now_ms
from core.messages import (
    FinalFlightCommandMsg,
    MissionPhase,
    SafetyEventMsg,
    SyncedSensorBundle,
)
from core.pubsub import PubSubBus


class SafetyInterlock:
    """
    WGM46-A kepçe açma taleplerini 24GHz mmWave Radar irtifası, dikey hız,
    gövde eğimi (Roll/Pitch) ve görev aşamasına (MissionPhase) göre denetler.
    """

    def __init__(
        self,
        bus: PubSubBus,
        max_radar_alt_m: float = IKA_RELEASE_MAX_RADAR_ALT_M,
        max_vertical_speed_mps: float = IKA_RELEASE_MAX_VERTICAL_SPEED_MPS,
        max_tilt_deg: float = IKA_RELEASE_MAX_TILT_DEG,
        stale_bundle_timeout_ms: float = STALE_DATA_TIMEOUT_MS,
    ) -> None:
        self.bus = bus
        self.max_radar_alt_m = float(max_radar_alt_m)
        self.max_vertical_speed_mps = float(max_vertical_speed_mps)
        self.max_tilt_deg = float(max_tilt_deg)
        self.stale_bundle_timeout_ms = float(stale_bundle_timeout_ms)

        self._latest_bundle: Optional[SyncedSensorBundle] = None
        self._denied_count: int = 0
        self._approved_count: int = 0
        self._last_was_approved: bool = False
        self._last_denied_reason: str = ""
        self._lock = threading.RLock()

        # En güncel doğrulanmış sensör paketini takip et
        self.bus.subscribe(Topics.SYNCED_BUNDLE, self._on_synced_bundle)

    def _on_synced_bundle(self, bundle: SyncedSensorBundle) -> None:
        with self._lock:
            self._latest_bundle = bundle

    def validate_command(self, cmd: FinalFlightCommandMsg) -> FinalFlightCommandMsg:
        """
        Hakemden çıkan komutu denetler. Kepçe açma talebi varsa tüm fiziksel şartları
        kontrol eder; tek bir şart bile sağlanmıyorsa kepçeyi kilitli tutar ve
        SafetyEventMsg yayınlar.
        """
        if not cmd.ika_claw_open_approved:
            with self._lock:
                self._last_was_approved = False
                self._last_denied_reason = ""
            return cmd

        current_ts = max(now_ms(), float(cmd.timestamp_ms))
        event_to_publish: Optional[SafetyEventMsg] = None

        with self._lock:
            bundle = self._latest_bundle
            violations: List[str] = []

            # Şart 1: Geçerli ve taze bir SyncedSensorBundle mevcut mu?
            if bundle is None:
                violations.append("SENKRON_SENSOR_PAKETI_YOK")
            else:
                bundle_age_ms = current_ts - bundle.sync_timestamp_ms
                if bundle_age_ms > self.stale_bundle_timeout_ms:
                    violations.append(f"BAYAT_SENSOR_VERISI({bundle_age_ms:.0f}ms)")

                # Şart 2: Görev aşaması RELEASE_IKA mı?
                if cmd.mission_phase != MissionPhase.RELEASE_IKA.value:
                    violations.append(f"UYGUNSUZ_GOREV_FAZI({cmd.mission_phase})")

                # Şart 3: 24GHz Radar (Centroid düzeltmeli) irtifası <= 0.35m mi?
                if (
                    bundle.centroid_altitude_agl_m < 0.0
                    or bundle.centroid_altitude_agl_m > self.max_radar_alt_m
                ):
                    violations.append(
                        f"YUKSEK_IRTIFA({bundle.centroid_altitude_agl_m:.2f}m>{self.max_radar_alt_m:.2f}m)"
                    )

                # Şart 4: Dikey hız <= 0.20 m/s mi?
                vert_speed = abs(bundle.radar.vertical_velocity_mps)
                if vert_speed > self.max_vertical_speed_mps:
                    violations.append(
                        f"YUKSEK_DIKEY_HIZ({vert_speed:.2f}m/s>{self.max_vertical_speed_mps:.2f}m/s)"
                    )

                # Şart 5: Gövde toplam eğimi (Roll, Pitch) <= 8.0 derece mi?
                total_tilt_deg = math.hypot(bundle.motors.roll_deg, bundle.motors.pitch_deg)
                if total_tilt_deg > self.max_tilt_deg:
                    violations.append(
                        f"ASIRI_GOVDE_EGIMI({total_tilt_deg:.1f}deg>{self.max_tilt_deg:.1f}deg)"
                    )

            if violations:
                self._denied_count += 1
                self._last_was_approved = False
                reason_str = ", ".join(violations)
                if reason_str != self._last_denied_reason:
                    self._last_denied_reason = reason_str
                    event_to_publish = SafetyEventMsg(
                        timestamp_ms=current_ts,
                        severity="WARNING",
                        event_code="INTERLOCK_CLAW_DENIED",
                        description=f"WGM46-A kepce acma talebi reddedildi: {reason_str}",
                    )
                safe_cmd = dataclasses.replace(cmd, ika_claw_open_approved=False)
            else:
                self._approved_count += 1
                self._last_denied_reason = ""
                if not self._last_was_approved:
                    self._last_was_approved = True
                    event_to_publish = SafetyEventMsg(
                        timestamp_ms=current_ts,
                        severity="INFO",
                        event_code="INTERLOCK_CLAW_APPROVED",
                        description=(
                            f"WGM46-A kepce acma onaylandi "
                            f"(alt={bundle.centroid_altitude_agl_m:.2f}m, "
                            f"vz={bundle.radar.vertical_velocity_mps:.2f}m/s)"
                        ),
                    )
                safe_cmd = cmd

        # Kilit dışında güvenlik olayını yayınla
        if event_to_publish is not None:
            self.bus.publish(Topics.SAFETY_EVENTS, event_to_publish)

        return safe_cmd

    @property
    def stats(self) -> dict:
        with self._lock:
            return {
                "approved_count": self._approved_count,
                "denied_count": self._denied_count,
            }
