"""
GÖKAY İHA TAKIMI - Açık Görev Durum Makinesi (MissionStateMachine / FSM)

Kalkış, seyir, hedef doğrulama, hassas iniş, ölçülebilir yük bırakma, dönüş, RTL,
acil duruş ve tamamlanma aşamalarını tek bir deterministik geçiş tablosunda tanımlar.
Her geçişin giriş koşulu, çıkış koşulu, zaman aşımı ve başarısızlık davranışı açıktır.
"""

from dataclasses import dataclass
import math
import threading
from typing import Any, Dict, List, Optional, Tuple

from config.settings import (
    CAMERA_MIN_TARGET_CONFIDENCE,
    IKA_RELEASE_MAX_RADAR_ALT_M,
    IKA_RELEASE_MAX_TILT_DEG,
    IKA_RELEASE_MAX_VERTICAL_SPEED_MPS,
    PAYLOAD_SEPARATION_CONFIRM_TIMEOUT_MS,
    PRECISION_LANDING_MAX_ALT_M,
    Topics,
)
from core.clock import now_ms
from core.messages import FinalFlightCommandMsg, MissionPhase, SafetyEventMsg, SyncedSensorBundle
from core.pubsub import PubSubBus


@dataclass(frozen=True)
class PhaseTransitionRule:
    """Görev durum makinesi faz tanımı (giriş, çıkış, zaman aşımı, başarısızlık)."""

    phase: MissionPhase
    entry_condition: str
    exit_condition: str
    timeout_ms: Optional[float]
    on_timeout: Optional[MissionPhase]
    on_failure: MissionPhase


MISSION_FSM_TABLE: Dict[MissionPhase, PhaseTransitionRule] = {
    MissionPhase.IDLE: PhaseTransitionRule(
        phase=MissionPhase.IDLE,
        entry_condition="Sistem baslatildi ve ARM bekleniyor",
        exit_condition="ARM veya otonom kalkis komutu -> TAKEOFF",
        timeout_ms=None,
        on_timeout=None,
        on_failure=MissionPhase.EMERGENCY_HOLD,
    ),
    MissionPhase.TAKEOFF: PhaseTransitionRule(
        phase=MissionPhase.TAKEOFF,
        entry_condition="ARM=True ve gorev baslatildi",
        exit_condition="centroid_altitude_agl_m >= 2.0m -> CRUISE_TO_TARGET",
        timeout_ms=25000.0,
        on_timeout=MissionPhase.EMERGENCY_HOLD,
        on_failure=MissionPhase.EMERGENCY_HOLD,
    ),
    MissionPhase.CRUISE_TO_TARGET: PhaseTransitionRule(
        phase=MissionPhase.CRUISE_TO_TARGET,
        entry_condition="Kalkis tamamlandi (alt >= 2.0m)",
        exit_condition="Kamera hedef adayi (alt<=8m, conf>=0.65) -> TARGET_VERIFY; rota bitti -> RETURN_TO_HOME",
        timeout_ms=120000.0,
        on_timeout=MissionPhase.RTL,
        on_failure=MissionPhase.RTL,
    ),
    MissionPhase.TARGET_VERIFY: PhaseTransitionRule(
        phase=MissionPhase.TARGET_VERIFY,
        entry_condition="Kamerada ilk hedef adayi goruldu",
        exit_condition="Ardisik 3 tutarli kare teyidi -> DESCEND_AND_ALIGN",
        timeout_ms=2500.0,
        on_timeout=MissionPhase.CRUISE_TO_TARGET,
        on_failure=MissionPhase.CRUISE_TO_TARGET,
    ),
    MissionPhase.DESCEND_AND_ALIGN: PhaseTransitionRule(
        phase=MissionPhase.DESCEND_AND_ALIGN,
        entry_condition="TargetVerifier hedefi dogruladi",
        exit_condition="alt<=0.50m ve yatay hata<=0.27m -> RELEASE_IKA; hedef kaybi -> CRUISE_TO_TARGET",
        timeout_ms=20000.0,
        on_timeout=MissionPhase.RTL,
        on_failure=MissionPhase.CRUISE_TO_TARGET,
    ),
    MissionPhase.RELEASE_IKA: PhaseTransitionRule(
        phase=MissionPhase.RELEASE_IKA,
        entry_condition="alt<=0.50m, yatay hizali ve release_lockout=False",
        exit_condition="5 olculebilir kriter tamam -> RETURN_TO_HOME; ayrilma yok/sikisma -> RTL + Kilit",
        timeout_ms=4000.0,
        on_timeout=MissionPhase.RTL,
        on_failure=MissionPhase.RTL,
    ),
    MissionPhase.RETURN_TO_HOME: PhaseTransitionRule(
        phase=MissionPhase.RETURN_TO_HOME,
        entry_condition="Yuk birakildi veya devriye bitti",
        exit_condition="HOME uzeri + alt<=1.2m -> PRECISION_LANDING veya alt<=0.25m -> COMPLETED",
        timeout_ms=90000.0,
        on_timeout=MissionPhase.RTL,
        on_failure=MissionPhase.EMERGENCY_HOLD,
    ),
    MissionPhase.RTL: PhaseTransitionRule(
        phase=MissionPhase.RTL,
        entry_condition="Kritik hata (dusuk batarya / MAVLink kopmasi / yuk kilitlendi)",
        exit_condition="HOME uzerinde teker koyma (alt<=0.25m) -> COMPLETED",
        timeout_ms=90000.0,
        on_timeout=MissionPhase.EMERGENCY_HOLD,
        on_failure=MissionPhase.EMERGENCY_HOLD,
    ),
    MissionPhase.PRECISION_LANDING: PhaseTransitionRule(
        phase=MissionPhase.PRECISION_LANDING,
        entry_condition="HOME uzeri son alcalma veya zorunlu inis",
        exit_condition="alt<=0.25m ve |vz|<=0.20 m/s -> COMPLETED",
        timeout_ms=30000.0,
        on_timeout=MissionPhase.EMERGENCY_HOLD,
        on_failure=MissionPhase.EMERGENCY_HOLD,
    ),
    MissionPhase.EMERGENCY_HOLD: PhaseTransitionRule(
        phase=MissionPhase.EMERGENCY_HOLD,
        entry_condition="Watchdog / GPS-LiDAR kritik ariza / guvenlik ihlali",
        exit_condition="Ariza tamamen giderilirse kontrollu kurtarma (manuel/RTL)",
        timeout_ms=None,
        on_timeout=None,
        on_failure=MissionPhase.EMERGENCY_HOLD,
    ),
    MissionPhase.COMPLETED: PhaseTransitionRule(
        phase=MissionPhase.COMPLETED,
        entry_condition="Gorev ve guvenli inis dogrulandi",
        exit_condition="Terminal durum",
        timeout_ms=None,
        on_timeout=None,
        on_failure=MissionPhase.EMERGENCY_HOLD,
    ),
}


@dataclass(frozen=True)
class PayloadReleaseCriteriaReport:
    """'Yuk birakildi' yerine 5 olculebilir fiziksel dogrulama kriteri sonucu."""

    altitude_m: float
    tilt_deg: float
    vertical_speed_mps: float
    servo_readback_pwm: Optional[int]
    payload_separated: bool
    altitude_ok: bool
    tilt_ok: bool
    vertical_speed_ok: bool
    servo_readback_ok: bool
    payload_separated_ok: bool
    all_passed: bool
    details: str


def evaluate_payload_release_criteria(
    *,
    centroid_altitude_agl_m: float,
    roll_deg: float,
    pitch_deg: float,
    vertical_speed_mps: float,
    servo_readback_pwm: Optional[int],
    payload_separated: bool,
) -> PayloadReleaseCriteriaReport:
    """WGM46-A kepçe bırakma başarısı için 5 ölçülebilir kriteri denetler."""
    tilt = math.hypot(float(roll_deg), float(pitch_deg))
    vz_abs = abs(float(vertical_speed_mps))
    alt_ok = 0.0 <= float(centroid_altitude_agl_m) <= IKA_RELEASE_MAX_RADAR_ALT_M
    tilt_ok = tilt <= IKA_RELEASE_MAX_TILT_DEG
    vz_ok = vz_abs <= IKA_RELEASE_MAX_VERTICAL_SPEED_MPS
    servo_ok = servo_readback_pwm is not None and int(servo_readback_pwm) >= 1800
    sep_ok = bool(payload_separated)
    all_ok = alt_ok and tilt_ok and vz_ok and servo_ok and sep_ok

    failed: List[str] = []
    if not alt_ok:
        failed.append(f"alt={centroid_altitude_agl_m:.2f}m>{IKA_RELEASE_MAX_RADAR_ALT_M:.2f}m")
    if not tilt_ok:
        failed.append(f"egim={tilt:.1f}deg>{IKA_RELEASE_MAX_TILT_DEG:.1f}deg")
    if not vz_ok:
        failed.append(f"|vz|={vz_abs:.2f}m/s>{IKA_RELEASE_MAX_VERTICAL_SPEED_MPS:.2f}m/s")
    if not servo_ok:
        failed.append(f"servo_pwm={servo_readback_pwm}!=1900")
    if not sep_ok:
        failed.append("ayrilma_sensoru=False")

    details = "TUM_5_KRITER_OK" if all_ok else ", ".join(failed)
    return PayloadReleaseCriteriaReport(
        altitude_m=round(float(centroid_altitude_agl_m), 4),
        tilt_deg=round(tilt, 3),
        vertical_speed_mps=round(vz_abs, 4),
        servo_readback_pwm=servo_readback_pwm,
        payload_separated=sep_ok,
        altitude_ok=alt_ok,
        tilt_ok=tilt_ok,
        vertical_speed_ok=vz_ok,
        servo_readback_ok=servo_ok,
        payload_separated_ok=sep_ok,
        all_passed=all_ok,
        details=details,
    )


class MissionStateMachine:
    """
    Tek ve açık görev durum makinesi. Faz geçişlerini, faz zaman aşımlarını,
    5 kriterli yük bırakma onayını ve tek-denemelik başarısız ayrılma kilidini yönetir.
    """

    def __init__(
        self,
        bus: PubSubBus,
        arbiter: Any,
        *,
        target_verifier: Optional[Any] = None,
        pixhawk: Optional[Any] = None,
        nav_algo: Optional[Any] = None,
        landing_algo: Optional[Any] = None,
        initial_phase: MissionPhase = MissionPhase.IDLE,
        takeoff_min_alt_m: float = 2.0,
        release_entry_alt_m: float = 0.50,
        release_entry_radius_m: float = 0.27,
        release_confirm_timeout_ms: float = PAYLOAD_SEPARATION_CONFIRM_TIMEOUT_MS,
        max_release_attempts: int = 1,
        home_arrival_radius_m: float = 2.0,
        touchdown_alt_m: float = 0.25,
    ) -> None:
        self.bus = bus
        self.arbiter = arbiter
        self.target_verifier = target_verifier
        self.pixhawk = pixhawk
        self.nav_algo = nav_algo
        self.landing_algo = landing_algo

        self.takeoff_min_alt_m = float(takeoff_min_alt_m)
        self.release_entry_alt_m = float(release_entry_alt_m)
        self.release_entry_radius_m = float(release_entry_radius_m)
        self.release_confirm_timeout_ms = max(100.0, float(release_confirm_timeout_ms))
        self.max_release_attempts = max(1, int(max_release_attempts))
        self.home_arrival_radius_m = float(home_arrival_radius_m)
        self.touchdown_alt_m = float(touchdown_alt_m)

        self._lock = threading.RLock()
        self._current_phase: MissionPhase = initial_phase
        self._phase_entered_ms: float = now_ms()
        self._claw_open_commanded_ms: Optional[float] = None
        self._release_attempts: int = 0
        self._release_confirmed: bool = False
        self._release_lockout: bool = False
        self._last_release_report: Optional[PayloadReleaseCriteriaReport] = None
        self._phase_history: List[Tuple[float, str, str, str]] = []
        self._last_bundle: Optional[SyncedSensorBundle] = None

        self.arbiter.set_mission_phase(initial_phase)

    def on_final_command(self, cmd: FinalFlightCommandMsg) -> None:
        """Pixhawk komutu işlendikten sonra kepçe/ayrılma veya acil duruş geçişini anında günceller."""
        if cmd.watchdog_tripped or cmd.mission_phase == MissionPhase.EMERGENCY_HOLD.value:
            if self.current_phase != MissionPhase.EMERGENCY_HOLD:
                self.transition_to(
                    MissionPhase.EMERGENCY_HOLD,
                    f"SAFETY_HOLD({cmd.dominant_source})",
                    cmd.timestamp_ms,
                )
            return
        with self._lock:
            bundle = self._last_bundle
        if bundle is not None and self.current_phase == MissionPhase.RELEASE_IKA:
            self.evaluate_bundle(bundle, cmd=cmd)

    def transition_to(
        self,
        new_phase: MissionPhase,
        reason: str,
        timestamp_ms: Optional[float] = None,
    ) -> bool:
        """Açık faz geçişi yapar, ikinci bırakma kilidi varsa RELEASE_IKA'ya girişi engeller."""
        ts = now_ms() if timestamp_ms is None else float(timestamp_ms)
        events: List[SafetyEventMsg] = []

        with self._lock:
            if (self._release_lockout or self._release_confirmed) and new_phase == MissionPhase.RELEASE_IKA:
                events.append(
                    SafetyEventMsg(
                        timestamp_ms=ts,
                        severity="CRITICAL",
                        event_code="RELEASE_SECOND_ATTEMPT_DENIED",
                        description=(
                            f"Kepce kilitli (lockout={self._release_lockout}, confirmed={self._release_confirmed}): "
                            f"RELEASE_IKA ikinci deneme talebi reddedildi, RTL zorlaniyor."
                        ),
                    )
                )
                target_phase = MissionPhase.RTL
            else:
                target_phase = new_phase

            if target_phase == self._current_phase:
                for ev in events:
                    self.bus.publish(Topics.SAFETY_EVENTS, ev)
                return False

            old_phase = self._current_phase
            self._current_phase = target_phase
            self._phase_entered_ms = ts
            if target_phase == MissionPhase.RELEASE_IKA:
                self._release_attempts += 1
                self._claw_open_commanded_ms = None
            else:
                self._claw_open_commanded_ms = None

            self._phase_history.append((ts, old_phase.value, target_phase.value, reason))
            events.append(
                SafetyEventMsg(
                    timestamp_ms=ts,
                    severity="INFO" if target_phase not in (MissionPhase.RTL, MissionPhase.EMERGENCY_HOLD) else "WARNING",
                    event_code="FSM_PHASE_TRANSITION",
                    description=f"Gorev fazi gecisi: {old_phase.value} -> {target_phase.value} ({reason})",
                )
            )
            self.arbiter.set_mission_phase(target_phase)

        for ev in events:
            self.bus.publish(Topics.SAFETY_EVENTS, ev)
        return True

    def notify_claw_open_commanded(self, timestamp_ms: float) -> None:
        """Kepçe açma PWM (1900) gönderildiğinde ayrılma onay sayacını başlatır."""
        with self._lock:
            if self._current_phase == MissionPhase.RELEASE_IKA and self._claw_open_commanded_ms is None:
                self._claw_open_commanded_ms = float(timestamp_ms)

    def evaluate_bundle(
        self,
        bundle: SyncedSensorBundle,
        *,
        cmd: Optional[FinalFlightCommandMsg] = None,
    ) -> MissionPhase:
        """
        Her senkronize sensör paketinde aktif FSM kuralını, zaman aşımını ve
        yük bırakma kriterlerini değerlendirir.
        """
        ts = bundle.sync_timestamp_ms
        alt = bundle.centroid_altitude_agl_m
        active_cmd = cmd or self.arbiter.last_command

        with self._lock:
            self._last_bundle = bundle
            phase = self._current_phase
            # Harici modül/test arbiter fazını EMERGENCY_HOLD/RTL olarak değiştirdiyse senkronize et
            if active_cmd is not None and active_cmd.mission_phase == MissionPhase.EMERGENCY_HOLD.value:
                if phase != MissionPhase.EMERGENCY_HOLD:
                    self.transition_to(MissionPhase.EMERGENCY_HOLD, f"SAFETY_OVERRIDE({active_cmd.dominant_source})", ts)
                    return MissionPhase.EMERGENCY_HOLD
            if self.arbiter.mission_phase != phase and self.arbiter.mission_phase in (
                MissionPhase.RTL,
                MissionPhase.RETURN_TO_HOME,
                MissionPhase.EMERGENCY_HOLD,
            ):
                self.transition_to(self.arbiter.mission_phase, "EXTERNAL_SAFETY_SYNC", ts)
                phase = self._current_phase

            verified = bool(self.target_verifier.is_verified) if self.target_verifier is not None else False
            rule = MISSION_FSM_TABLE[phase]
            elapsed_in_phase = ts - self._phase_entered_ms

            if phase == MissionPhase.IDLE:
                if bundle.motors.throttle_pct > 25.0 or alt >= 0.40:
                    self.transition_to(MissionPhase.TAKEOFF, "MOTORS_ARMED_OR_AIRBORNE", ts)
                return self._current_phase

            if phase == MissionPhase.TAKEOFF:
                if alt >= self.takeoff_min_alt_m:
                    self.transition_to(MissionPhase.CRUISE_TO_TARGET, f"ALT_REACHED({alt:.2f}m)", ts)
                elif rule.timeout_ms and elapsed_in_phase >= rule.timeout_ms and rule.on_timeout:
                    self.transition_to(rule.on_timeout, "TAKEOFF_TIMEOUT", ts)
                return self._current_phase

            if phase == MissionPhase.CRUISE_TO_TARGET:
                if (
                    not self._release_lockout
                    and not self._release_confirmed
                    and bundle.camera.target_detected
                    and bundle.camera.target_confidence >= CAMERA_MIN_TARGET_CONFIDENCE
                    and alt <= PRECISION_LANDING_MAX_ALT_M
                ):
                    if verified:
                        self.transition_to(MissionPhase.DESCEND_AND_ALIGN, "TARGET_ALREADY_VERIFIED", ts)
                    else:
                        self.transition_to(MissionPhase.TARGET_VERIFY, "CAMERA_TARGET_CANDIDATE", ts)
                elif self.nav_algo is not None and getattr(self.nav_algo, "all_waypoints_completed", False):
                    self.transition_to(MissionPhase.RETURN_TO_HOME, "WAYPOINTS_COMPLETED", ts)
                elif rule.timeout_ms and elapsed_in_phase >= rule.timeout_ms and rule.on_timeout:
                    self.transition_to(rule.on_timeout, "CRUISE_TIMEOUT", ts)
                return self._current_phase

            if phase == MissionPhase.TARGET_VERIFY:
                if verified:
                    self.transition_to(MissionPhase.DESCEND_AND_ALIGN, "CONSECUTIVE_TARGET_VERIFIED", ts)
                elif rule.timeout_ms and elapsed_in_phase >= rule.timeout_ms and rule.on_timeout:
                    if self.target_verifier is not None:
                        self.target_verifier.reset()
                    self.transition_to(rule.on_timeout, "TARGET_VERIFY_TIMEOUT", ts)
                return self._current_phase

            if phase == MissionPhase.DESCEND_AND_ALIGN:
                if self._release_lockout or self._release_confirmed:
                    self.transition_to(MissionPhase.RTL, "RELEASE_ALREADY_HANDLED_OR_LOCKED", ts)
                    return self._current_phase

                if not verified and self.target_verifier is not None and self.target_verifier.last_result.target_lost_timed_out:
                    self.transition_to(MissionPhase.CRUISE_TO_TARGET, "TARGET_LOST_SAFE_RECOVERY", ts)
                    return self._current_phase

                if verified and bundle.target_offset_from_centroid_m is not None:
                    horiz_err = math.hypot(
                        bundle.target_offset_from_centroid_m[0],
                        bundle.target_offset_from_centroid_m[1],
                    )
                    if alt <= self.release_entry_alt_m and horiz_err <= self.release_entry_radius_m:
                        self.transition_to(
                            MissionPhase.RELEASE_IKA,
                            f"ALIGNED_LOW_ALT(alt={alt:.2f}m,err={horiz_err:.2f}m)",
                            ts,
                        )
                        return self._current_phase

                if rule.timeout_ms and elapsed_in_phase >= rule.timeout_ms and rule.on_timeout:
                    self.transition_to(rule.on_timeout, "DESCEND_TIMEOUT", ts)
                return self._current_phase

            if phase == MissionPhase.RELEASE_IKA:
                if self._release_lockout:
                    self.transition_to(MissionPhase.RTL, "RELEASE_LOCKOUT_ACTIVE", ts)
                    return self._current_phase

                servo_pwm: Optional[int] = None
                separated = False
                if self.pixhawk is not None:
                    servo_pwm = self.pixhawk.last_claw_servo_readback_pwm
                    separated = bool(self.pixhawk.payload_separated)
                    if (
                        active_cmd is not None and active_cmd.ika_claw_open_approved
                    ) or (
                        self.pixhawk.last_mavlink_payload is not None
                        and self.pixhawk.last_mavlink_payload.get("claw_pwm") == self.pixhawk.CLAW_PWM_OPEN
                    ):
                        self.notify_claw_open_commanded(ts)
                elif active_cmd is not None and active_cmd.ika_claw_open_approved:
                    self.notify_claw_open_commanded(ts)

                report = evaluate_payload_release_criteria(
                    centroid_altitude_agl_m=alt,
                    roll_deg=bundle.motors.roll_deg,
                    pitch_deg=bundle.motors.pitch_deg,
                    vertical_speed_mps=bundle.radar.vertical_velocity_mps,
                    servo_readback_pwm=servo_pwm,
                    payload_separated=separated,
                )
                self._last_release_report = report

                if report.all_passed:
                    self._release_confirmed = True
                    if self.landing_algo is not None:
                        self.landing_algo.release_ika_enabled = False
                    if self.nav_algo is not None:
                        self.nav_algo.trigger_rtl_to_home(timestamp_ms=ts)
                    self.bus.publish(
                        Topics.SAFETY_EVENTS,
                        SafetyEventMsg(
                            timestamp_ms=ts,
                            severity="INFO",
                            event_code="PAYLOAD_RELEASE_CONFIRMED",
                            description=(
                                f"5 olculebilir yuk birakma kriteri dogrulandi: alt={report.altitude_m:.2f}m, "
                                f"egim={report.tilt_deg:.1f}deg, |vz|={report.vertical_speed_mps:.2f}m/s, "
                                f"servo={report.servo_readback_pwm} PWM, ayrilma=True"
                            ),
                        ),
                    )
                    self.transition_to(MissionPhase.RETURN_TO_HOME, "PAYLOAD_RELEASE_CONFIRMED", ts)
                    return self._current_phase

                if (
                    self._claw_open_commanded_ms is not None
                    and (ts - self._claw_open_commanded_ms) >= self.release_confirm_timeout_ms
                ):
                    self._release_lockout = True
                    if self.landing_algo is not None:
                        self.landing_algo.release_ika_enabled = False
                    if self.nav_algo is not None:
                        self.nav_algo.trigger_rtl_to_home(timestamp_ms=ts)
                    self.bus.publish(
                        Topics.SAFETY_EVENTS,
                        SafetyEventMsg(
                            timestamp_ms=ts,
                            severity="CRITICAL",
                            event_code="PAYLOAD_RELEASE_ABORTED_LOCKOUT",
                            description=(
                                f"Yuk ayrilma dogrulanamadi ({report.details})! "
                                f"Kepce kilitlendi (ikinci deneme yasak), RTL zorlaniyor."
                            ),
                        ),
                    )
                    self.transition_to(MissionPhase.RTL, f"SEPARATION_FAILED_LOCKOUT({report.details})", ts)
                    new_phase = self._current_phase
                    reeval = True
                elif rule.timeout_ms and elapsed_in_phase >= rule.timeout_ms and rule.on_timeout:
                    self._release_lockout = True
                    if self.landing_algo is not None:
                        self.landing_algo.release_ika_enabled = False
                    self.transition_to(rule.on_timeout, "RELEASE_PHASE_TIMEOUT_LOCKOUT", ts)
                    new_phase = self._current_phase
                    reeval = True
                else:
                    return self._current_phase

            elif phase in (MissionPhase.RETURN_TO_HOME, MissionPhase.RTL):
                home_n, home_e = (0.0, 0.0)
                if self.nav_algo is not None and self.nav_algo.home_ned_m is not None:
                    home_n, home_e = self.nav_algo.home_ned_m
                dist_home = math.hypot(bundle.centroid_ned_m[0] - home_n, bundle.centroid_ned_m[1] - home_e)
                if alt <= self.touchdown_alt_m and abs(bundle.radar.vertical_velocity_mps) <= 0.25 and dist_home <= self.home_arrival_radius_m:
                    self.transition_to(MissionPhase.COMPLETED, f"LANDED_AT_HOME(dist={dist_home:.2f}m)", ts)
                elif dist_home <= self.home_arrival_radius_m and alt <= 1.2:
                    self.transition_to(MissionPhase.PRECISION_LANDING, f"HOME_FINAL_DESCENT(alt={alt:.2f}m)", ts)
                elif rule.timeout_ms and elapsed_in_phase >= rule.timeout_ms and rule.on_timeout:
                    self.transition_to(rule.on_timeout, f"{phase.value}_TIMEOUT", ts)
                return self._current_phase

            elif phase == MissionPhase.PRECISION_LANDING:
                if alt <= self.touchdown_alt_m and abs(bundle.radar.vertical_velocity_mps) <= 0.20:
                    self.transition_to(MissionPhase.COMPLETED, f"TOUCHDOWN_COMPLETE(alt={alt:.2f}m)", ts)
                elif rule.timeout_ms and elapsed_in_phase >= rule.timeout_ms and rule.on_timeout:
                    self.transition_to(rule.on_timeout, "PRECISION_LANDING_TIMEOUT", ts)
                return self._current_phase

            else:
                return self._current_phase

        if reeval:
            self.arbiter.evaluate_now(ts)
        return new_phase

    @property
    def current_phase(self) -> MissionPhase:
        with self._lock:
            return self._current_phase

    @property
    def release_confirmed(self) -> bool:
        with self._lock:
            return self._release_confirmed

    @property
    def release_lockout(self) -> bool:
        with self._lock:
            return self._release_lockout

    @property
    def release_attempts(self) -> int:
        with self._lock:
            return self._release_attempts

    @property
    def last_release_report(self) -> Optional[PayloadReleaseCriteriaReport]:
        with self._lock:
            return self._last_release_report

    @property
    def phase_history(self) -> List[Tuple[float, str, str, str]]:
        with self._lock:
            return list(self._phase_history)


__all__ = [
    "PhaseTransitionRule",
    "MISSION_FSM_TABLE",
    "PayloadReleaseCriteriaReport",
    "evaluate_payload_release_criteria",
    "MissionStateMachine",
]
