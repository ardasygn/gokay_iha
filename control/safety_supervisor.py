"""
GÖKAY İHA TAKIMI - Bağımsız En Yüksek Öncelikli Güvenlik Amiri (SafetySupervisor)

Hiçbir otonom görev algoritması veya pilot komutu geofence yarıçapı, irtifa tavanı,
maksimum hız/eğim, batarya, MAVLink bağlantısı veya ikinci yük bırakma kilidi
kurallarını aşamaz. Tüm kararları nedensel denetim kaydı (`DecisionAuditMsg`) ile yayınlar.
"""

from dataclasses import dataclass
import dataclasses
import math
import threading
from typing import Any, List, Optional, Tuple

from config.settings import (
    GEOFENCE_MAX_ALT_AGL_M,
    GEOFENCE_MAX_RADIUS_M,
    MAVLINK_LOSS_RTL_TIMEOUT_MS,
    SUPERVISOR_DEGRADED_SPEED_MPS,
    SUPERVISOR_MAX_CLIMB_SPEED_MPS,
    SUPERVISOR_MAX_DESCENT_SPEED_MPS,
    SUPERVISOR_MAX_HORIZ_SPEED_MPS,
    SUPERVISOR_MAX_TILT_DEG,
    SUPERVISOR_MAX_YAW_RATE_DPS,
    Topics,
)
from core.clock import now_ms
from core.messages import (
    DecisionAuditMsg,
    FinalFlightCommandMsg,
    MissionPhase,
    SafetyEventMsg,
    SyncedSensorBundle,
)
from core.pubsub import PubSubBus


@dataclass(frozen=True)
class SafetyEnvelopeConfig:
    """Görev algoritmalarından bağımsız fiziksel uçuş zarfı sınırları."""

    max_radius_m: float = GEOFENCE_MAX_RADIUS_M
    max_alt_agl_m: float = GEOFENCE_MAX_ALT_AGL_M
    max_horiz_speed_mps: float = SUPERVISOR_MAX_HORIZ_SPEED_MPS
    degraded_horiz_speed_mps: float = SUPERVISOR_DEGRADED_SPEED_MPS
    max_climb_speed_mps: float = SUPERVISOR_MAX_CLIMB_SPEED_MPS
    max_descent_speed_mps: float = SUPERVISOR_MAX_DESCENT_SPEED_MPS
    max_yaw_rate_dps: float = SUPERVISOR_MAX_YAW_RATE_DPS
    max_tilt_deg: float = SUPERVISOR_MAX_TILT_DEG
    mavlink_loss_rtl_timeout_ms: float = MAVLINK_LOSS_RTL_TIMEOUT_MS


class SafetySupervisor:
    """
    SafetyInterlock, SystemFaultMonitor, ControlWatchdog, SensorHealthEvaluator ve
    sert uçuş zarfı sınırlarını en üst güvenlik bariyeri olarak birleştirir.
    """

    def __init__(
        self,
        bus: PubSubBus,
        *,
        interlock: Any,
        fault_monitor: Any,
        watchdog: Any,
        sensor_health: Optional[Any] = None,
        mission_fsm: Optional[Any] = None,
        pixhawk: Optional[Any] = None,
        nav_algo: Optional[Any] = None,
        envelope_config: Optional[SafetyEnvelopeConfig] = None,
    ) -> None:
        self.bus = bus
        self.interlock = interlock
        self.fault_monitor = fault_monitor
        self.watchdog = watchdog
        self.sensor_health = sensor_health
        self.mission_fsm = mission_fsm
        self.pixhawk = pixhawk
        self.nav_algo = nav_algo
        self.config = envelope_config or SafetyEnvelopeConfig()

        self._lock = threading.RLock()
        self._latest_bundle: Optional[SyncedSensorBundle] = None
        self._latest_health: Optional[Any] = None
        self._latest_battery_v: float = 48.0
        self._mavlink_rtl_latched: bool = False
        self._prev_audit_key: Optional[Tuple[Any, ...]] = None
        self._last_audit_ts_ms: float = -1000.0
        self._last_alert_code: str = ""
        self._intervention_count: int = 0
        self._audit_count: int = 0

        self.bus.subscribe(Topics.SYNCED_BUNDLE, self._on_synced_bundle)
        self.bus.subscribe(Topics.TELEMETRY_BATTERY, self._on_battery)

    def _on_battery(self, msg: Any) -> None:
        with self._lock:
            self._latest_battery_v = float(getattr(msg, "voltage_v", 48.0))

    def _on_synced_bundle(self, bundle: SyncedSensorBundle) -> None:
        health_snap = None
        if self.sensor_health is not None:
            if self.sensor_health.target_verifier is not None:
                self.sensor_health.target_verifier.evaluate(bundle)
            spoof = bool(getattr(self.fault_monitor, "gps_spoof_active", False))
            health_snap = self.sensor_health.evaluate(bundle, gps_spoof_active=spoof)
        with self._lock:
            self._latest_bundle = bundle
            if health_snap is not None:
                self._latest_health = health_snap

        if self.mission_fsm is not None:
            self.mission_fsm.evaluate_bundle(bundle)

    def _emit_throttle_warning(
        self, ts_ms: float, code: str, description: str, severity: str = "WARNING"
    ) -> Optional[SafetyEventMsg]:
        if code != self._last_alert_code:
            self._last_alert_code = code
            return SafetyEventMsg(
                timestamp_ms=ts_ms,
                severity=severity,
                event_code=code,
                description=description,
            )
        return None

    def enforce(self, cmd: FinalFlightCommandMsg) -> FinalFlightCommandMsg:
        """
        CommandArbiter çıkışına bağlanan bağımsız en yüksek öncelikli güvenlik kapısı.
        """
        events_to_emit: List[SafetyEventMsg] = []
        audit_to_emit: Optional[DecisionAuditMsg] = None

        raw_vx, raw_vy, raw_vz = float(cmd.vx_mps), float(cmd.vy_mps), float(cmd.vz_mps)
        raw_release_req = bool(cmd.ika_claw_open_approved)
        reasons: List[str] = []

        with self._lock:
            ts = float(cmd.timestamp_ms)
            bundle = self._latest_bundle
            health = self._latest_health
            guarded_cmd = cmd

            # 0) Tek-denemelik bırakma kilidi veya düşük batarya / güvensiz radar durumunda kepçeyi kilitle
            if guarded_cmd.ika_claw_open_approved and self.mission_fsm is not None:
                if self.mission_fsm.release_lockout or self.mission_fsm.release_confirmed:
                    guarded_cmd = dataclasses.replace(guarded_cmd, ika_claw_open_approved=False)
                    reasons.append("RELEASE_LOCKOUT_DENIED")
                    ev = self._emit_throttle_warning(
                        ts,
                        "SUPERVISOR_RELEASE_LOCKED_OUT",
                        "Guvenlik Amiri: Yük birakma kilidi aktif oldugu icin ikinci kepce acma istegi reddedildi.",
                    )
                    if ev is not None:
                        events_to_emit.append(ev)

            if guarded_cmd.ika_claw_open_approved and health is not None and health.radar_score < 0.60:
                guarded_cmd = dataclasses.replace(guarded_cmd, ika_claw_open_approved=False)
                reasons.append("RADAR_HEALTH_LOW_NO_RELEASE")

            if guarded_cmd.ika_claw_open_approved and self.pixhawk is not None and not self.pixhawk.is_connected:
                guarded_cmd = dataclasses.replace(guarded_cmd, ika_claw_open_approved=False)
                reasons.append("MAVLINK_DOWN_NO_RELEASE")

            # 1) Alt sistem güvenlik zinciri (Interlock -> FaultMonitor -> Watchdog)
            safe_cmd = self.interlock.validate_command(guarded_cmd)
            if guarded_cmd.ika_claw_open_approved and not safe_cmd.ika_claw_open_approved:
                reasons.append("INTERLOCK_CLAW_DENIED")

            before_fault = safe_cmd
            safe_cmd = self.fault_monitor.enforce_command(safe_cmd)
            if safe_cmd.dominant_source != before_fault.dominant_source:
                reasons.append(safe_cmd.dominant_source)
            elif getattr(self.fault_monitor, "vision_fallback_active", False):
                reasons.append("GPS_DEGRADED_VISION_FALLBACK")

            safe_cmd = self.watchdog.enforce_command(safe_cmd)
            if safe_cmd.watchdog_tripped:
                reasons.append("WATCHDOG_TIMEOUT")

            # 2) MAVLink bağlantı kopması -> Hızları sıfırla, >=1500ms kesintide RTL kilitle
            if self.pixhawk is not None:
                link_ok = self.pixhawk.check_link_health(ts)
                if not link_ok:
                    reasons.append("MAVLINK_LINK_LOST_HOLD")
                    lost_since = getattr(self.pixhawk, "link_lost_since_ms", None)
                    target_phase = safe_cmd.mission_phase
                    if lost_since is not None and (ts - float(lost_since)) >= self.config.mavlink_loss_rtl_timeout_ms:
                        target_phase = MissionPhase.RTL.value
                        reasons.append("MAVLINK_LOSS_RTL")
                        if not self._mavlink_rtl_latched:
                            self._mavlink_rtl_latched = True
                            if self.nav_algo is not None:
                                self.nav_algo.trigger_rtl_to_home(timestamp_ms=ts)
                            if self.mission_fsm is not None:
                                self.mission_fsm.transition_to(MissionPhase.RTL, "MAVLINK_LOSS_TIMEOUT", ts)
                            events_to_emit.append(
                                SafetyEventMsg(
                                    timestamp_ms=ts,
                                    severity="CRITICAL",
                                    event_code="MAVLINK_LOSS_RTL_TRIGGERED",
                                    description=(
                                        f"MAVLink baglantisi {ts - float(lost_since):.0f} ms boyunca kesildi! "
                                        f"Sistem güvenli durusta ve RTL fazi kilitlendi."
                                    ),
                                )
                            )
                    safe_cmd = dataclasses.replace(
                        safe_cmd,
                        dominant_source="SUPERVISOR_MAVLINK_GUARD",
                        applied_braking_factor=0.0,
                        vx_mps=0.0,
                        vy_mps=0.0,
                        vz_mps=0.0,
                        yaw_rate_dps=0.0,
                        ika_claw_open_approved=False,
                        mission_phase=target_phase,
                    )
                else:
                    self._mavlink_rtl_latched = False

            # 3) Hard fiziksel uçuş zarfı (Pilot 100p dahil hiçbir kaynak aşamaz)
            if (
                bundle is not None
                and not safe_cmd.watchdog_tripped
                and safe_cmd.mission_phase != MissionPhase.EMERGENCY_HOLD.value
            ):
                vx, vy, vz, yaw_rate = (
                    float(safe_cmd.vx_mps),
                    float(safe_cmd.vy_mps),
                    float(safe_cmd.vz_mps),
                    float(safe_cmd.yaw_rate_dps),
                )
                claw_ok = bool(safe_cmd.ika_claw_open_approved)
                clamped = False

                # A) Aşırı gövde eğimi koruması (> 35°)
                tilt_deg = math.hypot(bundle.motors.roll_deg, bundle.motors.pitch_deg)
                if tilt_deg > self.config.max_tilt_deg:
                    vx, vy = 0.0, 0.0
                    vz = max(0.0, vz)
                    yaw_rate = 0.0
                    claw_ok = False
                    clamped = True
                    reasons.append(f"TILT_LIMIT({tilt_deg:.1f}deg)")
                    ev = self._emit_throttle_warning(
                        ts,
                        "SUPERVISOR_TILT_LIMIT",
                        f"Asiri govde egimi ({tilt_deg:.1f}deg > {self.config.max_tilt_deg:.1f}deg): yatay hiz sifirlandi.",
                    )
                    if ev is not None:
                        events_to_emit.append(ev)

                # B) Geofence yarıçap koruması (> 120 m)
                home_n, home_e = (0.0, 0.0)
                if self.nav_algo is not None and self.nav_algo.home_ned_m is not None:
                    home_n, home_e = self.nav_algo.home_ned_m
                dn = bundle.centroid_ned_m[0] - home_n
                de = bundle.centroid_ned_m[1] - home_e
                home_dist = math.hypot(dn, de)
                if home_dist >= self.config.max_radius_m and home_dist > 1e-6:
                    ux, uy = dn / home_dist, de / home_dist
                    yaw_rad = math.radians(bundle.motors.yaw_deg)
                    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
                    vn = cy * vx - sy * vy
                    ve = sy * vx + cy * vy
                    v_out = vn * ux + ve * uy
                    if v_out > 0.0:
                        vn -= v_out * ux
                        ve -= v_out * uy
                        vx = cy * vn + sy * ve
                        vy = -sy * vn + cy * ve
                        clamped = True
                        reasons.append(f"GEOFENCE_LIMIT({home_dist:.1f}m)")
                        ev = self._emit_throttle_warning(
                            ts,
                            "SUPERVISOR_GEOFENCE_LIMIT",
                            f"Geofence siniri asildi ({home_dist:.1f}m >= {self.config.max_radius_m:.1f}m): disari yonlu hiz kesildi.",
                        )
                        if ev is not None:
                            events_to_emit.append(ev)

                # C) İrtifa tavanı (> 45 m AGL)
                if bundle.centroid_altitude_agl_m >= self.config.max_alt_agl_m and vz < 0.0:
                    vz = 0.0
                    clamped = True
                    reasons.append(f"ALTITUDE_CEILING({bundle.centroid_altitude_agl_m:.1f}m)")
                    ev = self._emit_throttle_warning(
                        ts,
                        "SUPERVISOR_ALTITUDE_CEILING",
                        f"Irtifa tavani ({bundle.centroid_altitude_agl_m:.1f}m >= {self.config.max_alt_agl_m:.1f}m): tirmanma engellendi.",
                    )
                    if ev is not None:
                        events_to_emit.append(ev)

                # D) Hız ve degradasyon sınırları
                is_degraded = health is not None and health.degradation_mode in (
                    "DEGRADED_VISION_ONLY",
                    "DEGRADED_CAUTIOUS",
                    "RTL_REQUIRED",
                )
                max_h = self.config.degraded_horiz_speed_mps if is_degraded else self.config.max_horiz_speed_mps
                horiz_spd = math.hypot(vx, vy)
                if horiz_spd > max_h and horiz_spd > 1e-6:
                    scale = max_h / horiz_spd
                    vx *= scale
                    vy *= scale
                    clamped = True
                    reasons.append(f"SPEED_CLAMP({max_h:.1f}m/s)")

                if vz < -self.config.max_climb_speed_mps:
                    vz = -self.config.max_climb_speed_mps
                    clamped = True
                    reasons.append("CLIMB_CLAMP")
                elif vz > self.config.max_descent_speed_mps:
                    vz = self.config.max_descent_speed_mps
                    clamped = True
                    reasons.append("DESCENT_CLAMP")

                if abs(yaw_rate) > self.config.max_yaw_rate_dps:
                    yaw_rate = math.copysign(self.config.max_yaw_rate_dps, yaw_rate)
                    clamped = True
                    reasons.append("YAW_CLAMP")

                if clamped:
                    safe_cmd = dataclasses.replace(
                        safe_cmd,
                        vx_mps=round(vx, 4),
                        vy_mps=round(vy, 4),
                        vz_mps=round(vz, 4),
                        yaw_rate_dps=round(yaw_rate, 4),
                        ika_claw_open_approved=claw_ok,
                    )

            # 4) Karar Denetim Kaydı (DecisionAuditMsg) oluşturma kararı
            if reasons:
                self._intervention_count += 1
            safety_action = "PASS" if not reasons else "|".join(reasons[:3])
            claw_pwm = 1900 if safe_cmd.ika_claw_open_approved else 1100
            audit_key = (
                safe_cmd.mission_phase,
                safe_cmd.dominant_source,
                safe_cmd.ika_claw_open_approved,
                safety_action,
            )
            periodic_due = (ts - self._last_audit_ts_ms) >= 200.0
            if audit_key != self._prev_audit_key or bool(reasons) or periodic_due:
                self._prev_audit_key = audit_key
                self._last_audit_ts_ms = ts
                self._audit_count += 1
                health_str = health.summary_text if health is not None else "NOMINAL"
                alt_val = bundle.centroid_altitude_agl_m if bundle is not None else 0.0
                n_val = bundle.centroid_ned_m[0] if bundle is not None else 0.0
                e_val = bundle.centroid_ned_m[1] if bundle is not None else 0.0
                obs_val = bundle.obstacle_distance_from_centroid_m if bundle is not None else 99.0
                audit_to_emit = DecisionAuditMsg(
                    timestamp_ms=ts,
                    mission_phase=safe_cmd.mission_phase,
                    dominant_source=safe_cmd.dominant_source,
                    raw_vx_mps=round(raw_vx, 4),
                    raw_vy_mps=round(raw_vy, 4),
                    raw_vz_mps=round(raw_vz, 4),
                    raw_release_req=raw_release_req,
                    final_vx_mps=round(safe_cmd.vx_mps, 4),
                    final_vy_mps=round(safe_cmd.vy_mps, 4),
                    final_vz_mps=round(safe_cmd.vz_mps, 4),
                    claw_open_approved=safe_cmd.ika_claw_open_approved,
                    claw_pwm=claw_pwm,
                    sensor_health_summary=health_str,
                    safety_action=safety_action,
                    reason_codes=tuple(reasons),
                    altitude_agl_m=round(alt_val, 3),
                    north_m=round(n_val, 3),
                    east_m=round(e_val, 3),
                    obstacle_dist_m=round(obs_val, 3),
                    battery_v=round(self._latest_battery_v, 2),
                )

        for ev in events_to_emit:
            self.bus.publish(Topics.SAFETY_EVENTS, ev)
        if audit_to_emit is not None:
            self.bus.publish(Topics.DECISION_AUDIT, audit_to_emit)

        return safe_cmd

    @property
    def intervention_count(self) -> int:
        with self._lock:
            return self._intervention_count

    @property
    def audit_count(self) -> int:
        with self._lock:
            return self._audit_count


__all__ = [
    "SafetyEnvelopeConfig",
    "SafetySupervisor",
]
