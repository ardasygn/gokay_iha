"""
GÖKAY İHA TAKIMI - Merkezi Sensör & Güç Hata Denetleyicisi (SystemFaultMonitor)
Topics.SYNCED_BUNDLE ve Topics.TELEMETRY_BATTERY hatlarını sürekli izleyerek:
  - GPS Fix kaybı / HDOP bozulması (GPS_FIX_LOST)
  - GPS Spoofing / Fiziksel imkansız konum sıçraması (GPS_SPOOF_DETECTED)
  - LiDAR körleşmesi / NaN / uçuş içi nokta bulutu kaybı (LIDAR_BLINDED)
  - Batarya & PDB uyarı (BATTERY_LOW_WARNING -> RTL) ve kritik acil iniş (BATTERY_CRITICAL_EMERGENCY)
durumlarını tespit eder ve hakem çıkışında güvenli komutları zorlar.
"""

import dataclasses
import math
import threading
from typing import Any, Callable, Dict, List, Optional, Tuple

from config.settings import (
    BATTERY_CRITICAL_REMAINING_PCT,
    BATTERY_CRITICAL_VOLTAGE_V,
    BATTERY_MAX_CONTINUOUS_CURRENT_A,
    BATTERY_MAX_PDB_TEMP_C,
    BATTERY_WARN_REMAINING_PCT,
    BATTERY_WARN_VOLTAGE_V,
    GPS_MAX_PHYSICAL_SPEED_MPS,
    GPS_SPOOF_IMPLIED_SPEED_MPS,
    GPS_SPOOF_JUMP_DIST_M,
    MAX_GPS_HDOP,
    MIN_GPS_FIX_TYPE,
    MIN_LIDAR_POINTS,
    PRECISION_LANDING_MAX_ALT_M,
    Topics,
)
from core.messages import (
    BatteryStatusMsg,
    FinalFlightCommandMsg,
    MissionPhase,
    SafetyEventMsg,
    SyncedSensorBundle,
)
from core.pubsub import PubSubBus


class SystemFaultMonitor:
    """
    GPS spoofing/kayıp, LiDAR körleşmesi ve batarya/PDB arızalarını algılayıp
    güvenlik olayları yayınlayan ve komut katmanını kilitleyen denetleyici.
    """

    def __init__(
        self,
        bus: PubSubBus,
        min_gps_fix_type: int = MIN_GPS_FIX_TYPE,
        max_gps_hdop: float = MAX_GPS_HDOP,
        gps_spoof_jump_m: float = GPS_SPOOF_JUMP_DIST_M,
        gps_spoof_speed_mps: float = GPS_SPOOF_IMPLIED_SPEED_MPS,
        gps_max_physical_speed_mps: float = GPS_MAX_PHYSICAL_SPEED_MPS,
        min_lidar_points: int = MIN_LIDAR_POINTS,
        battery_warn_voltage_v: float = BATTERY_WARN_VOLTAGE_V,
        battery_critical_voltage_v: float = BATTERY_CRITICAL_VOLTAGE_V,
        battery_warn_pct: float = BATTERY_WARN_REMAINING_PCT,
        battery_critical_pct: float = BATTERY_CRITICAL_REMAINING_PCT,
        battery_max_current_a: float = BATTERY_MAX_CONTINUOUS_CURRENT_A,
        battery_max_temp_c: float = BATTERY_MAX_PDB_TEMP_C,
        target_verifier: Optional[Any] = None,
        allow_vision_gps_fallback: bool = False,
    ) -> None:
        self.bus = bus
        self.min_gps_fix_type = int(min_gps_fix_type)
        self.max_gps_hdop = float(max_gps_hdop)
        self.gps_spoof_jump_m = float(gps_spoof_jump_m)
        self.gps_spoof_speed_mps = float(gps_spoof_speed_mps)
        self.gps_max_physical_speed_mps = float(gps_max_physical_speed_mps)
        self.min_lidar_points = int(min_lidar_points)
        self.battery_warn_voltage_v = float(battery_warn_voltage_v)
        self.battery_critical_voltage_v = float(battery_critical_voltage_v)
        self.battery_warn_pct = float(battery_warn_pct)
        self.battery_critical_pct = float(battery_critical_pct)
        self.battery_max_current_a = float(battery_max_current_a)
        self.battery_max_temp_c = float(battery_max_temp_c)
        self._target_verifier = target_verifier
        self._allow_vision_gps_fallback = bool(allow_vision_gps_fallback)
        self._vision_fallback_active: bool = False
        self._vision_fallback_alerted: bool = False

        self._lock = threading.RLock()
        self._last_valid_gps_ne: Optional[Tuple[float, float]] = None
        self._last_valid_gps_ts_ms: float = 0.0
        self._gps_fault_active: bool = False
        self._gps_fix_lost_active: bool = False
        self._gps_spoof_active: bool = False

        self._lidar_ever_healthy: bool = False
        self._lidar_fault_active: bool = False
        self._latest_alt_agl_m: float = 0.0

        self._battery_state: str = "NOMINAL"
        self._fault_counts: Dict[str, int] = {
            "gps_fix_loss": 0,
            "gps_spoof": 0,
            "lidar_blinded": 0,
            "battery_warn": 0,
            "battery_critical": 0,
        }

        self._on_rtl_request: Optional[Callable[[float], None]] = None
        self._on_evaluate_now: Optional[Callable[[float], None]] = None

        self.bus.subscribe(Topics.SYNCED_BUNDLE, self._on_synced_bundle)
        self.bus.subscribe(Topics.TELEMETRY_BATTERY, self._on_battery_status)

    def set_target_verifier(
        self, target_verifier: Any, allow_vision_gps_fallback: bool = True
    ) -> None:
        """Kamera hedef doğrulayıcısını bağlar; düşük irtifa GPS kaybında vizyon yedeklemesini açar."""
        with self._lock:
            self._target_verifier = target_verifier
            self._allow_vision_gps_fallback = bool(allow_vision_gps_fallback)

    def set_callbacks(
        self,
        on_rtl_request: Optional[Callable[[float], None]] = None,
        on_evaluate_now: Optional[Callable[[float], None]] = None,
    ) -> None:
        """Düşük/kritik batarya anında RTL tetikleme ve anlık hakem değerlendirme geri çağrılarını bağlar."""
        with self._lock:
            self._on_rtl_request = on_rtl_request
            self._on_evaluate_now = on_evaluate_now

    def _on_synced_bundle(self, bundle: SyncedSensorBundle) -> None:
        events_to_publish: List[SafetyEventMsg] = []
        ts = bundle.sync_timestamp_ms

        with self._lock:
            self._latest_alt_agl_m = bundle.centroid_altitude_agl_m

            # 1. GPS Fix / HDOP ve Spoofing Denetimi
            gps = bundle.gps
            fix_ok = (
                gps.rtk_fix_type >= self.min_gps_fix_type
                and gps.hdop <= self.max_gps_hdop
                and math.isfinite(gps.north_m)
                and math.isfinite(gps.east_m)
                and math.isfinite(gps.down_m)
            )

            if not fix_ok:
                if not self._gps_fix_lost_active:
                    self._gps_fix_lost_active = True
                    self._fault_counts["gps_fix_loss"] += 1
                    events_to_publish.append(
                        SafetyEventMsg(
                            timestamp_ms=ts,
                            severity="CRITICAL",
                            event_code="GPS_FIX_LOST",
                            description=(
                                f"RTK GPS cozum kaybi (fix={gps.rtk_fix_type} < {self.min_gps_fix_type}, "
                                f"hdop={gps.hdop:.2f} > {self.max_gps_hdop:.2f})! EMERGENCY_HOLD aktif."
                            ),
                        )
                    )
                self._gps_fault_active = True
            else:
                self._gps_fix_lost_active = False
                if self._last_valid_gps_ne is None:
                    self._last_valid_gps_ne = (gps.north_m, gps.east_m)
                    self._last_valid_gps_ts_ms = ts
                else:
                    last_n, last_e = self._last_valid_gps_ne
                    dt_sec = max(1e-3, (ts - self._last_valid_gps_ts_ms) / 1000.0)
                    jump_m = math.hypot(gps.north_m - last_n, gps.east_m - last_e)
                    max_allowed_m = self.gps_spoof_jump_m + (
                        self.gps_max_physical_speed_mps * dt_sec
                    )
                    implied_speed = jump_m / dt_sec

                    is_spoof = (
                        jump_m > self.gps_spoof_jump_m
                        and implied_speed > self.gps_spoof_speed_mps
                    ) or (self._gps_spoof_active and jump_m > max_allowed_m)

                    if is_spoof:
                        if not self._gps_spoof_active:
                            self._gps_spoof_active = True
                            self._fault_counts["gps_spoof"] += 1
                            events_to_publish.append(
                                SafetyEventMsg(
                                    timestamp_ms=ts,
                                    severity="CRITICAL",
                                    event_code="GPS_SPOOF_DETECTED",
                                    description=(
                                        f"Anormal GPS konum sicramasi algilandi "
                                        f"(fark={jump_m:.1f}m, v_ima={implied_speed:.1f}m/s)! "
                                        f"Sahte konum reddedildi, EMERGENCY_HOLD aktif."
                                    ),
                                )
                            )
                        self._gps_fault_active = True
                    else:
                        self._last_valid_gps_ne = (gps.north_m, gps.east_m)
                        self._last_valid_gps_ts_ms = ts
                        if self._gps_fault_active:
                            self._gps_fault_active = False
                            self._gps_spoof_active = False
                            events_to_publish.append(
                                SafetyEventMsg(
                                    timestamp_ms=ts,
                                    severity="INFO",
                                    event_code="GPS_RECOVERED",
                                    description=(
                                        f"GPS sinyali ve konum butunlugu normale dondu "
                                        f"(fix={gps.rtk_fix_type}, hdop={gps.hdop:.2f})."
                                    ),
                                )
                            )

            # 2. LiDAR Körleşme / Uçuş İçi Veri Kaybı Denetimi
            lidar = bundle.lidar
            if lidar is not None:
                vx, vy, vz = lidar.obstacle_Vector_frd_m
                lidar_valid = (
                    lidar.points_count >= self.min_lidar_points
                    and math.isfinite(lidar.min_distance_m)
                    and lidar.min_distance_m >= 0.0
                    and math.isfinite(vx)
                    and math.isfinite(vy)
                    and math.isfinite(vz)
                )
                if lidar_valid:
                    self._lidar_ever_healthy = True
                    if self._lidar_fault_active:
                        self._lidar_fault_active = False
                        events_to_publish.append(
                            SafetyEventMsg(
                                timestamp_ms=ts,
                                severity="INFO",
                                event_code="LIDAR_RECOVERED",
                                description=f"LiDAR nokta bulutu normale dondu (points={lidar.points_count}).",
                            )
                        )
                else:
                    if not self._lidar_fault_active:
                        self._lidar_fault_active = True
                        self._fault_counts["lidar_blinded"] += 1
                        events_to_publish.append(
                            SafetyEventMsg(
                                timestamp_ms=ts,
                                severity="CRITICAL",
                                event_code="LIDAR_BLINDED",
                                description=(
                                    f"LiDAR korlesmesi / gecersiz veri algilandi "
                                    f"(points={lidar.points_count}, dist={lidar.min_distance_m})! "
                                    f"EMERGENCY_HOLD aktif."
                                ),
                            )
                        )
            elif self._lidar_ever_healthy and bundle.centroid_altitude_agl_m >= 0.50:
                if not self._lidar_fault_active:
                    self._lidar_fault_active = True
                    self._fault_counts["lidar_blinded"] += 1
                    events_to_publish.append(
                        SafetyEventMsg(
                            timestamp_ms=ts,
                            severity="CRITICAL",
                            event_code="LIDAR_BLINDED",
                            description="Ucus sirasinda LiDAR veri akisi kesildi (bundle.lidar=None)! EMERGENCY_HOLD aktif.",
                        )
                    )

        for ev in events_to_publish:
            self.bus.publish(Topics.SAFETY_EVENTS, ev)

    def _on_battery_status(self, msg: BatteryStatusMsg) -> None:
        events_to_publish: List[SafetyEventMsg] = []
        trigger_rtl = False
        trigger_eval = False

        with self._lock:
            is_critical = (
                msg.voltage_v <= self.battery_critical_voltage_v
                or msg.remaining_pct <= self.battery_critical_pct
                or msg.pdb_temp_c >= self.battery_max_temp_c
            )
            is_warning = (not is_critical) and (
                msg.voltage_v <= self.battery_warn_voltage_v
                or msg.remaining_pct <= self.battery_warn_pct
                or msg.total_current_a >= self.battery_max_current_a
            )
            is_recovered = (
                msg.voltage_v > (self.battery_warn_voltage_v + 0.6)
                and msg.remaining_pct > (self.battery_warn_pct + 2.0)
                and msg.pdb_temp_c < (self.battery_max_temp_c - 5.0)
                and msg.total_current_a < (self.battery_max_current_a - 10.0)
            )

            if is_critical:
                if self._battery_state != "CRITICAL":
                    self._battery_state = "CRITICAL"
                    self._fault_counts["battery_critical"] += 1
                    events_to_publish.append(
                        SafetyEventMsg(
                            timestamp_ms=msg.timestamp_ms,
                            severity="CRITICAL",
                            event_code="BATTERY_CRITICAL_EMERGENCY",
                            description=(
                                f"Kritik batarya/PDB durumu (V={msg.voltage_v:.2f}V, "
                                f"%{msg.remaining_pct:.1f}, T={msg.pdb_temp_c:.1f}C)! "
                                f"Kontrollu acil inis zorlandi."
                            ),
                        )
                    )
                    trigger_eval = True
            elif is_warning:
                if self._battery_state == "NOMINAL":
                    self._battery_state = "WARNING"
                    self._fault_counts["battery_warn"] += 1
                    events_to_publish.append(
                        SafetyEventMsg(
                            timestamp_ms=msg.timestamp_ms,
                            severity="WARNING",
                            event_code="BATTERY_LOW_WARNING",
                            description=(
                                f"Dusuk batarya / yuksek akim uyarisi (V={msg.voltage_v:.2f}V, "
                                f"%{msg.remaining_pct:.1f}, I={msg.total_current_a:.1f}A)! RTL tetikleniyor."
                            ),
                        )
                    )
                    trigger_rtl = True
                    trigger_eval = True
            elif is_recovered and self._battery_state != "NOMINAL":
                self._battery_state = "NOMINAL"
                events_to_publish.append(
                    SafetyEventMsg(
                        timestamp_ms=msg.timestamp_ms,
                        severity="INFO",
                        event_code="BATTERY_RECOVERED",
                        description=(
                            f"Batarya/PDB parametreleri normale dondu "
                            f"(V={msg.voltage_v:.2f}V, %{msg.remaining_pct:.1f})."
                        ),
                    )
                )

            rtl_cb = self._on_rtl_request
            eval_cb = self._on_evaluate_now

        for ev in events_to_publish:
            self.bus.publish(Topics.SAFETY_EVENTS, ev)
        if trigger_rtl and rtl_cb is not None:
            rtl_cb(msg.timestamp_ms)
        if trigger_eval and eval_cb is not None:
            eval_cb(msg.timestamp_ms)

    def enforce_command(self, cmd: FinalFlightCommandMsg) -> FinalFlightCommandMsg:
        """
        Aktif GPS, LiDAR veya Batarya arızası varsa hakem komutunu güvenli tarafa zorlar.
        """
        fallback_event: Optional[SafetyEventMsg] = None
        safe_cmd: FinalFlightCommandMsg = cmd

        with self._lock:
            if self._battery_state == "CRITICAL":
                self._vision_fallback_active = False
                vz_safe = 0.35 if self._latest_alt_agl_m > 0.35 else 0.0
                phase = (
                    MissionPhase.PRECISION_LANDING.value
                    if self._latest_alt_agl_m > 0.35
                    else MissionPhase.EMERGENCY_HOLD.value
                )
                return dataclasses.replace(
                    cmd,
                    dominant_source="FAULT_GUARD_BATTERY",
                    applied_braking_factor=0.0,
                    vx_mps=0.0,
                    vy_mps=0.0,
                    vz_mps=vz_safe,
                    yaw_rate_dps=0.0,
                    ika_claw_open_approved=False,
                    mission_phase=phase,
                )

            if self._lidar_fault_active and self._latest_alt_agl_m >= 0.50:
                self._vision_fallback_active = False
                return dataclasses.replace(
                    cmd,
                    dominant_source="FAULT_GUARD_LIDAR",
                    applied_braking_factor=0.0,
                    vx_mps=0.0,
                    vy_mps=0.0,
                    vz_mps=0.0,
                    yaw_rate_dps=0.0,
                    ika_claw_open_approved=False,
                    mission_phase=MissionPhase.EMERGENCY_HOLD.value,
                )

            if self._gps_fault_active:
                vision_ok = (
                    self._allow_vision_gps_fallback
                    and self._target_verifier is not None
                    and bool(self._target_verifier.is_verified)
                    and self._latest_alt_agl_m <= PRECISION_LANDING_MAX_ALT_M
                )
                if vision_ok:
                    self._vision_fallback_active = True
                    if not self._vision_fallback_alerted:
                        self._vision_fallback_alerted = True
                        fallback_event = SafetyEventMsg(
                            timestamp_ms=cmd.timestamp_ms,
                            severity="WARNING",
                            event_code="GPS_DEGRADED_VISION_FALLBACK",
                            description=(
                                f"GPS kaybi sirasinda dogrulanmis kamera hedefi ile kontrollu "
                                f"gorsel hizalama devam ediyor (alt={self._latest_alt_agl_m:.2f}m <= {PRECISION_LANDING_MAX_ALT_M:.1f}m)."
                            ),
                        )
                    vx, vy = float(cmd.vx_mps), float(cmd.vy_mps)
                    horiz = math.hypot(vx, vy)
                    if horiz > 0.8 and horiz > 1e-6:
                        scale = 0.8 / horiz
                        vx *= scale
                        vy *= scale
                    safe_cmd = dataclasses.replace(
                        cmd,
                        vx_mps=round(vx, 4),
                        vy_mps=round(vy, 4),
                        vz_mps=max(0.0, float(cmd.vz_mps)),
                    )
                else:
                    self._vision_fallback_active = False
                    self._vision_fallback_alerted = False
                    return dataclasses.replace(
                        cmd,
                        dominant_source="FAULT_GUARD_GPS",
                        applied_braking_factor=0.0,
                        vx_mps=0.0,
                        vy_mps=0.0,
                        vz_mps=0.0,
                        yaw_rate_dps=0.0,
                        ika_claw_open_approved=False,
                        mission_phase=MissionPhase.EMERGENCY_HOLD.value,
                    )
            else:
                self._vision_fallback_active = False
                self._vision_fallback_alerted = False

            if self._battery_state == "WARNING":
                safe_cmd = dataclasses.replace(
                    safe_cmd,
                    ika_claw_open_approved=False,
                    mission_phase=MissionPhase.RETURN_TO_HOME.value,
                )

        if fallback_event is not None:
            self.bus.publish(Topics.SAFETY_EVENTS, fallback_event)
        return safe_cmd

    @property
    def gps_fault_active(self) -> bool:
        with self._lock:
            return self._gps_fault_active

    @property
    def gps_spoof_active(self) -> bool:
        with self._lock:
            return self._gps_spoof_active

    @property
    def vision_fallback_active(self) -> bool:
        with self._lock:
            return self._vision_fallback_active

    @property
    def lidar_fault_active(self) -> bool:
        with self._lock:
            return self._lidar_fault_active

    @property
    def battery_state(self) -> str:
        with self._lock:
            return self._battery_state

    @property
    def fault_counts(self) -> Dict[str, int]:
        with self._lock:
            return dict(self._fault_counts)
