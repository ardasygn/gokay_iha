"""
GÖKAY İHA TAKIMI - Gerçek Zamanlı Kontrol Bekçi Köpeği (ControlWatchdog)
Senkronize sensör veya algoritma hattından WATCHDOG_TIMEOUT_MS (200 ms) boyunca
veri gelmezse sistemi otomatik olarak güvenli duruma (hızlar 0.0, kepçe kapalı,
MissionPhase.EMERGENCY_HOLD) geçirir ve CRITICAL seviyesinde SafetyEventMsg yayınlar.
"""

import dataclasses
import threading
from typing import Optional

from config.settings import WATCHDOG_TIMEOUT_MS, Topics
from core.clock import now_ms
from core.messages import (
    AlgorithmOutputMsg,
    FinalFlightCommandMsg,
    MissionPhase,
    SafetyEventMsg,
    SyncedSensorBundle,
)
from core.pubsub import PubSubBus


class ControlWatchdog:
    """
    Kontrol döngüsü zaman aşımı denetleyicisi.
    Yalnızca core.clock.now_ms() monotonik saatini kullanır.
    """

    def __init__(
        self,
        bus: PubSubBus,
        timeout_ms: float = WATCHDOG_TIMEOUT_MS,
    ) -> None:
        self.bus = bus
        self.timeout_ms = max(20.0, float(timeout_ms))

        self._last_heartbeat_ms: float = now_ms()
        self._is_tripped: bool = False
        self._trip_count: int = 0
        self._lock = threading.RLock()

        # Hem eşzamanlı sensör paketini hem de filtrelenmiş algoritma çıktısını dinle
        self.bus.subscribe(Topics.SYNCED_BUNDLE, self._on_bundle_heartbeat)
        self.bus.subscribe(Topics.DENSITY_FILTERED_OUTPUT, self._on_algo_heartbeat)

    def _on_bundle_heartbeat(self, msg: SyncedSensorBundle) -> None:
        self.feed(msg.sync_timestamp_ms)

    def _on_algo_heartbeat(self, msg: AlgorithmOutputMsg) -> None:
        self.feed(msg.timestamp_ms)

    def feed(self, timestamp_ms: Optional[float] = None) -> None:
        """Watchdog zamanlayıcısını sıfırlar (besler)."""
        ts = now_ms() if timestamp_ms is None else timestamp_ms
        recovery_event: Optional[SafetyEventMsg] = None

        with self._lock:
            if ts >= self._last_heartbeat_ms:
                self._last_heartbeat_ms = ts
            if self._is_tripped and (now_ms() - self._last_heartbeat_ms) <= self.timeout_ms:
                self._is_tripped = False
                recovery_event = SafetyEventMsg(
                    timestamp_ms=now_ms(),
                    severity="INFO",
                    event_code="WATCHDOG_RECOVERED",
                    description="Kontrol akisi normale dondu, Watchdog sifirlandi.",
                )

        if recovery_event is not None:
            self.bus.publish(Topics.SAFETY_EVENTS, recovery_event)

    def enforce_command(
        self, cmd: FinalFlightCommandMsg, current_ts_ms: Optional[float] = None
    ) -> FinalFlightCommandMsg:
        """
        Hakemden çıkan komutu kontrol eder; son beslemeden itibaren WATCHDOG_TIMEOUT_MS
        süresi aşıldıysa tüm hızları sıfırlar, kepçeyi kilitler ve EMERGENCY_HOLD'a alır.
        """
        check_ts = now_ms() if current_ts_ms is None else current_ts_ms
        trip_event: Optional[SafetyEventMsg] = None

        with self._lock:
            elapsed_ms = check_ts - self._last_heartbeat_ms
            if elapsed_ms > self.timeout_ms:
                if not self._is_tripped:
                    self._is_tripped = True
                    self._trip_count += 1
                    trip_event = SafetyEventMsg(
                        timestamp_ms=check_ts,
                        severity="CRITICAL",
                        event_code="WATCHDOG_TIMEOUT",
                        description=(
                            f"Kontrol verisi {elapsed_ms:.1f}ms boyunca kesildi "
                            f"(limit={self.timeout_ms:.1f}ms)! EMERGENCY_HOLD aktif."
                        ),
                    )
                safe_cmd = dataclasses.replace(
                    cmd,
                    timestamp_ms=check_ts,
                    dominant_source="WATCHDOG_FAILSAFE",
                    applied_braking_factor=0.0,
                    vx_mps=0.0,
                    vy_mps=0.0,
                    vz_mps=0.0,
                    yaw_rate_dps=0.0,
                    ika_claw_open_approved=False,
                    watchdog_tripped=True,
                    mission_phase=MissionPhase.EMERGENCY_HOLD.value,
                )
            else:
                safe_cmd = dataclasses.replace(cmd, watchdog_tripped=False)

        if trip_event is not None:
            self.bus.publish(Topics.SAFETY_EVENTS, trip_event)

        return safe_cmd

    def check_timeout(self, current_ts_ms: Optional[float] = None) -> Optional[FinalFlightCommandMsg]:
        """
        Hiç mesaj akmadığı durumda ana döngü tarafından periyodik çağrılır.
        Zaman aşımı varsa güvenli duruş (hold) komutunu Topics.FINAL_PIXHAWK_CMD'e basar.
        """
        check_ts = now_ms() if current_ts_ms is None else current_ts_ms
        with self._lock:
            elapsed_ms = check_ts - self._last_heartbeat_ms
            if elapsed_ms <= self.timeout_ms:
                return None

        dummy_cmd = FinalFlightCommandMsg(timestamp_ms=check_ts)
        failsafe_cmd = self.enforce_command(dummy_cmd, current_ts_ms=check_ts)
        self.bus.publish(Topics.FINAL_PIXHAWK_CMD, failsafe_cmd)
        return failsafe_cmd

    @property
    def is_tripped(self) -> bool:
        with self._lock:
            return self._is_tripped

    @property
    def trip_count(self) -> int:
        with self._lock:
            return self._trip_count
