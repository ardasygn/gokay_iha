"""
GÖKAY İHA TAKIMI - Çok Süreçli (ZeroMQ) ve Tek Süreçli (inproc) Sistem Orkestratörü

Kullanım:
  python runtime/run_multiprocess.py --mode inproc --duration-sec 3.0
  python runtime/run_multiprocess.py --mode multiprocess --sim --duration-sec 4.0

Çok süreçli modda 5 bağımsız işletim sistemi süreci başlatılır:
  1. vision_proc      : Kamera + YOLOv8 (`vision/yolo_engine.py`) + TargetVerifier (+ RTSP)
  2. mavlink_proc     : PixhawkBridge (Pixhawk'a yazma yetkisi YALNIZCA bu süreçte!)
  3. flight_core_proc : TimeSynchronizer + Centroid TF + Algoritmalar + Arbiter +
                        DensityFilter + MissionFSM + SafetySupervisor + SafetyInterlock
  4. watchdog_proc    : FlightCore heartbeat <= 200 ms izleyici -> EMERGENCY_HOLD override
  5. gcs_logger_proc  : SQLite Kara Kutu + GCS UDP 14550 + RF UDP 14555
"""

import argparse
import multiprocessing as mp
import os
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Optional, Tuple

PROJECT_ROOT = Path(__file__).resolve().parent.parent
if str(PROJECT_ROOT) not in sys.path:
    sys.path.insert(0, str(PROJECT_ROOT))

from config.settings import (  # noqa: E402
    ACTIVE_CONTROL_HZ,
    ACTIVE_MOTOR_TELEMETRY_HZ,
    PASSIVE_STANDBY_HZ,
    SENSOR_MAX_AGE_MS,
    STORAGE_LOGS_DIR,
    WATCHDOG_TIMEOUT_MS,
    Topics,
)
from core.clock import now_ms  # noqa: E402
from core.latest_store import LatestStore  # noqa: E402
from core.messages import (  # noqa: E402
    BatteryStatusMsg,
    CameraFrameMsg,
    DecisionAuditMsg,
    EmergencyOverrideMsg,
    FinalFlightCommandMsg,
    FlightCoreHeartbeatMsg,
    GpsRtkMsg,
    LidarScanMsg,
    MissionPhase,
    MotorPowerStateMsg,
    RadarAltimeterMsg,
    SafetyEventMsg,
    SyncedSensorBundle,
    SystemHealthMsg,
)
from core.terminal import ensure_utf8_stdio  # noqa: E402
from core.zmq_bus import ZmqBus  # noqa: E402


class _SharedStopFlag:
    """
    Süreçler arası kilit (SemLock/Condition) içermeyen bayrak.

    Windows'ta ``multiprocessing.Event`` beklerken bir çocuk süreç ``terminate()`` ile
    sonlandırılırsa paylaşılan ``Condition._lock`` kilitli kalabilir ve ``stop()`` kilitlenir.
    ``RawValue('b', 0)`` yalnızca atomik byte okuma/yazma kullandığından süreç ölse bile
    kilitlenme yaşanmaz.
    """

    def __init__(self, raw_val: Any) -> None:
        self._val = raw_val

    def set(self) -> None:
        self._val.value = 1

    def clear(self) -> None:
        self._val.value = 0

    def is_set(self) -> bool:
        return bool(self._val.value)

    def wait(self, timeout: Optional[float] = None) -> bool:
        if self._val.value:
            return True
        if timeout is None:
            while not self._val.value:
                time.sleep(0.01)
            return True
        end_t = time.monotonic() + max(0.0, float(timeout))
        while not self._val.value:
            rem = end_t - time.monotonic()
            if rem <= 0.0:
                return False
            time.sleep(min(0.01, rem))
        return True


# ==============================================================================
# SÜREÇ 1: vision_proc (Kamera, YOLO, TargetVerifier, RTSP)
# ==============================================================================
def _vision_process_main(cfg: Dict[str, Any], stop_event: Any, ready_event: Any, report_q: Any) -> None:
    from sensors.camera_sensor import CameraPublisher
    from vision.target_verifier import TargetVerifier
    from vision.yolo_engine import AiKameraVisionEngine

    zbus = ZmqBus(
        base_port=cfg.get("base_port"),
        transport=cfg.get("transport"),
        namespace=cfg.get("namespace", ""),
        deliver_local=False,
        connect_pub_topics=(Topics.SAFETY_EVENTS,),
    )
    zbus.ensure_publisher(Topics.SENSOR_CAMERA)
    zbus.ensure_publisher(Topics.VISION_TARGET)
    zbus.ensure_publisher(Topics.SAFETY_EVENTS)

    gazebo_sitl_mode = bool(cfg.get("gazebo_sitl_mode", False))
    cam_src = str(cfg.get("camera_source", "auto")).lower()
    vision_sim = (
        (cam_src != "webcam")
        if gazebo_sitl_mode
        else bool(cfg.get("vision_simulation_mode", cfg.get("simulation_mode", True)))
    )
    cam = CameraPublisher(
        zbus,
        rate_hz=float(cfg.get("vision_hz", ACTIVE_CONTROL_HZ)),
        simulation_mode=vision_sim,
        synthetic_cv_workload=bool(cfg.get("realistic_vision", False)),
    )
    if cfg.get("sim_target_detected", False):
        cam.set_simulated_target(
            detected=True,
            pixel_u=float(cfg.get("sim_target_u", 330.0)),
            pixel_v=float(cfg.get("sim_target_v", 230.0)),
            confidence=float(cfg.get("sim_target_conf", 0.96)),
            thermal_max_temp_c=float(cfg.get("sim_target_temp_c", 38.5)),
        )
    cam.start()

    yolo = AiKameraVisionEngine(
        enable_yolo_onnx=(True if gazebo_sitl_mode else (not vision_sim)),
        enable_distance_meter=gazebo_sitl_mode,
    )
    verifier = TargetVerifier(bus=None)

    rtsp_pub = None
    if cfg.get("enable_rtsp", False):
        try:
            from video.rtsp_publisher import DEFAULT_MEDIAMTX_RTSP_URL, MediaMtxRtspPublisher

            rtsp_pub = MediaMtxRtspPublisher(
                system=None,
                vision_engine=yolo,
                rtsp_url=str(cfg.get("rtsp_url") or DEFAULT_MEDIAMTX_RTSP_URL),
                camera_source=cam_src if gazebo_sitl_mode else ("gazebo" if cfg.get("simulation_mode", True) else "auto"),
            )
            rtsp_pub.start()
        except Exception:
            rtsp_pub = None

    if gazebo_sitl_mode:
        from simulation.gokay_random_item import GokayRandomItem

        v_state: Dict[str, Any] = {
            "trees": [],
            "home_ned_m": (0.0, 0.0),
            "dominant_source": "AUTONOMOUS_NAV",
            "mission_phase": "IDLE",
            "wp_label": "BEKLEME",
            "nearest_tree_label": "TEMİZ",
            "alt_m": 0.0,
        }

        def _on_mission_ctrl_v(msg: Any) -> None:
            if not isinstance(msg, dict):
                return
            if "items" in msg and isinstance(msg["items"], list):
                v_state["trees"] = [GokayRandomItem.from_dict(d) for d in msg["items"]]
                if rtsp_pub is not None:
                    rtsp_pub.trees = v_state["trees"]
            if "home_ned_m" in msg and isinstance(msg["home_ned_m"], (list, tuple)) and len(msg["home_ned_m"]) >= 2:
                v_state["home_ned_m"] = (float(msg["home_ned_m"][0]), float(msg["home_ned_m"][1]))
                if rtsp_pub is not None:
                    rtsp_pub.home_ned_m = v_state["home_ned_m"]

        def _on_sitl_telem_v(msg: Any) -> None:
            if not isinstance(msg, dict):
                return
            v_state["alt_m"] = float(msg.get("current_alt", v_state["alt_m"]))
            if "nearest_tree_label" in msg:
                v_state["nearest_tree_label"] = str(msg["nearest_tree_label"])
            if rtsp_pub is not None:
                rtsp_pub.curr_north_m = float(msg.get("curr_north", rtsp_pub.curr_north_m))
                rtsp_pub.curr_east_m = float(msg.get("curr_east", rtsp_pub.curr_east_m))
                rtsp_pub.curr_alt_m = v_state["alt_m"]
                rtsp_pub.roll_deg = float(msg.get("curr_roll_deg", rtsp_pub.roll_deg))
                rtsp_pub.pitch_deg = float(msg.get("curr_pitch_deg", rtsp_pub.pitch_deg))
                rtsp_pub.yaw_deg = float(msg.get("curr_yaw_deg", rtsp_pub.yaw_deg))
                rtsp_pub.nearest_tree_label = v_state["nearest_tree_label"]

        def _on_fc_status_v(msg: Any) -> None:
            if not isinstance(msg, dict):
                return
            v_state["dominant_source"] = str(msg.get("dominant_source", v_state["dominant_source"]))
            v_state["mission_phase"] = str(msg.get("mission_phase", v_state["mission_phase"]))
            if "wp_label" in msg:
                v_state["wp_label"] = str(msg["wp_label"])
            if rtsp_pub is not None:
                rtsp_pub.dominant_source = v_state["dominant_source"]
                rtsp_pub.mission_phase = v_state["mission_phase"]
                rtsp_pub.wp_label = v_state["wp_label"]

        zbus.subscribe(Topics.MISSION_CONTROL, _on_mission_ctrl_v)
        zbus.subscribe(Topics.SITL_TELEMETRY, _on_sitl_telem_v)
        zbus.subscribe(Topics.FLIGHT_CORE_STATUS, _on_fc_status_v)

    ready_event.set()
    start_t = time.monotonic()
    freeze_after = cfg.get("vision_freeze_after_sec")
    freeze_dur = float(cfg.get("vision_freeze_duration_sec", 0.0) or 0.0)
    freeze_done = False
    frames = 0
    rate_hz = max(1.0, float(cfg.get("vision_hz", ACTIVE_CONTROL_HZ)))
    period_s = 1.0 / rate_hz

    try:
        while not stop_event.is_set():
            t_loop = time.perf_counter()
            if gazebo_sitl_mode:
                zbus.poll(timeout_ms=0)
            if (
                freeze_after is not None
                and not freeze_done
                and (time.monotonic() - start_t) >= float(freeze_after)
            ):
                freeze_done = True
                # YOLO çıkarım donmasını simüle et (stop_event gelirse erken çık)
                stop_event.wait(timeout=max(0.0, freeze_dur))
                continue

            ts = now_ms()
            frame_msg = cam.read_message(timestamp_ms=ts)
            if frame_msg is not None:
                if yolo.vehicle_net is not None and frame_msg.raw_frame is not None:
                    yolo.run_yolo_inference(frame_msg.raw_frame)
                zbus.publish(Topics.SENSOR_CAMERA, frame_msg)
                zbus.publish(
                    Topics.VISION_TARGET,
                    {
                        "timestamp_ms": frame_msg.timestamp_ms,
                        "frame_id": frame_msg.frame_id,
                        "target_detected": frame_msg.target_detected,
                        "target_pixel_u": frame_msg.target_pixel_u,
                        "target_pixel_v": frame_msg.target_pixel_v,
                        "target_confidence": frame_msg.target_confidence,
                        "verifier_ready": verifier is not None,
                    },
                )
                frames += 1

            rem = period_s - (time.perf_counter() - t_loop)
            if rem > 0.0:
                stop_event.wait(timeout=rem)
    finally:
        if rtsp_pub is not None:
            try:
                rtsp_pub.stop()
            except Exception:
                pass
        cam.stop()
        report_q.put({"proc": "vision_proc", "frames": frames, "freeze_injected": freeze_done})
        zbus.close()


# ==============================================================================
# SÜREÇ 2: mavlink_proc (Pixhawk'a tek yazma yetkisi + çift katmanlı self-failsafe)
# ==============================================================================
def _mavlink_process_main(cfg: Dict[str, Any], stop_event: Any, ready_event: Any, report_q: Any) -> None:
    from control.pixhawk_bridge import PixhawkBridge
    from core.pubsub import PubSubBus
    from sensors import (
        BatteryPdbPublisher,
        GpsRtkPublisher,
        LidarPublisher,
        MotorPowerPublisher,
        RadarAltimeterPublisher,
    )

    local_bus = PubSubBus()
    zbus = ZmqBus(
        base_port=cfg.get("base_port"),
        transport=cfg.get("transport"),
        namespace=cfg.get("namespace", ""),
        deliver_local=True,
        connect_pub_topics=(Topics.SAFETY_EVENTS,),
    )
    for t in (
        Topics.SENSOR_GPS,
        Topics.SENSOR_RADAR,
        Topics.SENSOR_LIDAR,
        Topics.SENSOR_MOTORS,
        Topics.TELEMETRY_BATTERY,
        Topics.SAFETY_EVENTS,
        Topics.SITL_TELEMETRY,
    ):
        zbus.ensure_publisher(t)

    gazebo_sitl_mode = bool(cfg.get("gazebo_sitl_mode", False))
    sim_mode = bool(cfg.get("simulation_mode", True))
    hb_timeout_ms = (
        4000.0
        if gazebo_sitl_mode
        else float(cfg.get("pixhawk_hb_timeout_ms", 1000.0))
    )
    pixhawk = PixhawkBridge(
        local_bus,
        connection_string=str(cfg.get("connection_string", "/dev/ttyAMA0")),
        baudrate=int(cfg.get("baudrate", 921600)),
        heartbeat_timeout_ms=hb_timeout_ms,
        simulation_mode=sim_mode,
        auto_poll_telemetry=False,
    )
    gps = GpsRtkPublisher(local_bus, rate_hz=ACTIVE_CONTROL_HZ, simulation_mode=sim_mode)
    radar = RadarAltimeterPublisher(local_bus, rate_hz=ACTIVE_CONTROL_HZ, simulation_mode=sim_mode)
    lidar = LidarPublisher(local_bus, rate_hz=ACTIVE_CONTROL_HZ, simulation_mode=sim_mode, enabled=True)
    motors = MotorPowerPublisher(local_bus, rate_hz=ACTIVE_MOTOR_TELEMETRY_HZ, simulation_mode=sim_mode)
    battery = BatteryPdbPublisher(local_bus, rate_hz=2.0, simulation_mode=sim_mode)

    if cfg.get("sim_target_detected", False):
        gps.set_simulated_position_ned(19.5, 0.0, -3.2)
        radar.set_simulated_radar(surface_distance_m=3.2, vertical_velocity_mps=0.2)
        motors.set_simulated_motor_and_imu(throttle_pct=62.0)
        lidar.set_simulated_obstacle((99.0, 0.0, 0.0))
    else:
        gps.set_simulated_position_ned(0.0, 0.0, -10.0)
        radar.set_simulated_radar(surface_distance_m=10.0, vertical_velocity_mps=0.0)
        motors.set_simulated_motor_and_imu(throttle_pct=65.0)
        lidar.set_simulated_obstacle((99.0, 0.0, 0.0))

    pixhawk.attach_hardware_publishers(gps=gps, radar=radar, lidar=lidar, motors=motors, battery=battery)
    if not gazebo_sitl_mode:
        pixhawk.connect()
    for s in (gps, radar, lidar, motors, battery):
        s.start()

    cmd_timeout_ms = float(cfg.get("mavlink_cmd_timeout_ms", WATCHDOG_TIMEOUT_MS))
    state: Dict[str, Any] = {
        "last_cmd_rx_ms": None,
        "ever_cmd_rx": False,
        "self_failsafe_count": 0,
        "self_failsafe_active": False,
        "self_failsafe_latency_ms": None,
        "override_count": 0,
        "last_override": None,
        "cmd_rx_count": 0,
        "emergency_events": [],
    }

    sitl_state: Dict[str, Any] = {
        "stage": "BOOTING" if gazebo_sitl_mode else "READY",
        "items": [],
        "waypoints": [],
        "home_ned_m": (0.0, 0.0),
        "home_lat": -35.363261,
        "home_lon": 149.165230,
        "in_menu": True,
        "manual_disarmed": False,
        "mission_phase": MissionPhase.IDLE.value if gazebo_sitl_mode else MissionPhase.CRUISE_TO_TARGET.value,
        "target_alt_m": float(cfg.get("target_alt_m", 10.0)),
        "last_takeoff_cmd_time": 0.0,
        "last_arm_retry_time": 0.0,
        "last_guided_sync_time": 0.0,
        "armed_started_ms": None,
        "last_land_phase_sent": False,
    }

    # local_bus üzerindeki güvenlik olaylarını ZeroMQ'ya da ilet
    local_safety_codes: List[str] = []
    local_bus.subscribe(
        Topics.SAFETY_EVENTS,
        lambda ev: (local_safety_codes.append(ev.event_code), zbus.publish(Topics.SAFETY_EVENTS, ev)),
    )

    def _exec_mavlink_action(msg: Dict[str, Any]) -> None:
        action = str(msg.get("action", "")).upper()
        if action == "SET_MODE":
            pixhawk.set_mode(str(msg.get("mode", "GUIDED")))
        elif action == "ARM":
            sitl_state["manual_disarmed"] = False
            pixhawk.arm(force=bool(msg.get("force", True)))
        elif action == "DISARM":
            sitl_state["manual_disarmed"] = bool(msg.get("manual_disarmed", True))
            sitl_state["in_menu"] = True
            pixhawk.disarm(force=bool(msg.get("force", True)))
        elif action == "TAKEOFF":
            alt_m = float(msg.get("alt_m", sitl_state["target_alt_m"]))
            sitl_state["target_alt_m"] = alt_m
            sitl_state["manual_disarmed"] = False
            sitl_state["in_menu"] = False
            pixhawk.set_mode("GUIDED")
            pixhawk.arm(force=True)
            pixhawk.takeoff(alt_m)
            sitl_state["last_takeoff_cmd_time"] = time.time()
        elif action == "LAND":
            pixhawk.set_mode("LAND")
        elif action == "LOITER":
            pixhawk.set_mode("LOITER")

    def _on_mission_ctrl_m(msg: Any) -> None:
        if not isinstance(msg, dict):
            return
        cmd_t = str(msg.get("type", "")).upper()
        if "manual_disarmed" in msg:
            sitl_state["manual_disarmed"] = bool(msg["manual_disarmed"])
        if "in_menu" in msg:
            sitl_state["in_menu"] = bool(msg["in_menu"])
        if "items" in msg and isinstance(msg["items"], list):
            from simulation.gokay_random_item import GokayRandomItem

            sitl_state["items"] = [GokayRandomItem.from_dict(d) for d in msg["items"]]
        if "waypoints" in msg and isinstance(msg["waypoints"], list):
            sitl_state["waypoints"] = [
                (float(w[0]), float(w[1])) for w in msg["waypoints"] if isinstance(w, (list, tuple)) and len(w) >= 2
            ]
        if "home_ned_m" in msg and isinstance(msg["home_ned_m"], (list, tuple)) and len(msg["home_ned_m"]) >= 2:
            sitl_state["home_ned_m"] = (float(msg["home_ned_m"][0]), float(msg["home_ned_m"][1]))

        if cmd_t == "START_AUTONOMOUS":
            alt_m = float(msg.get("target_alt_m", sitl_state["target_alt_m"]))
            sitl_state["target_alt_m"] = alt_m
            sitl_state["in_menu"] = False
            sitl_state["manual_disarmed"] = False
            sitl_state["last_land_phase_sent"] = False
            sitl_state["mission_phase"] = MissionPhase.TAKEOFF.value
            sitl_state["armed_started_ms"] = now_ms()
            if hasattr(pixhawk, "_safe_mode_latched"):
                pixhawk._safe_mode_latched = False
            pixhawk.set_mode("GUIDED")
            pixhawk.arm(force=True)
            pixhawk.takeoff(alt_m)
            sitl_state["last_takeoff_cmd_time"] = time.time()
            sitl_state["last_arm_retry_time"] = time.time()
        elif cmd_t == "SET_MANUAL":
            sitl_state["in_menu"] = bool(msg.get("in_menu", False))
            sitl_state["manual_disarmed"] = bool(msg.get("manual_disarmed", False))
            if hasattr(pixhawk, "_safe_mode_latched"):
                pixhawk._safe_mode_latched = False
            pixhawk.set_mode("GUIDED")
            if bool(msg.get("arm", False)):
                pixhawk.arm(force=True)
        elif cmd_t == "MAVLINK_ACTION":
            _exec_mavlink_action(msg)

    def _on_gcs_cmd_m(msg: Any) -> None:
        if not isinstance(msg, dict):
            return
        cmd_t = str(msg.get("type", "")).upper()
        if "manual_disarmed" in msg:
            sitl_state["manual_disarmed"] = bool(msg["manual_disarmed"])
        if cmd_t == "MAVLINK_ACTION":
            sitl_state["in_menu"] = False
            _exec_mavlink_action(msg)
        elif cmd_t == "SET_OPERATING_MODE":
            if not bool(msg.get("waiting_for_menu", False)):
                sitl_state["in_menu"] = False

    def _on_fc_status_m(msg: Any) -> None:
        if not isinstance(msg, dict):
            return
        prev_phase = sitl_state["mission_phase"]
        phase = str(msg.get("mission_phase", sitl_state["mission_phase"]))
        sitl_state["mission_phase"] = phase
        if (
            gazebo_sitl_mode
            and prev_phase == MissionPhase.EMERGENCY_HOLD.value
            and phase != MissionPhase.EMERGENCY_HOLD.value
        ):
            if hasattr(pixhawk, "_safe_mode_latched"):
                pixhawk._safe_mode_latched = False
            if phase in (MissionPhase.TAKEOFF.value, MissionPhase.CRUISE_TO_TARGET.value, MissionPhase.RETURN_TO_HOME.value):
                pixhawk.set_mode("GUIDED")
                if phase == MissionPhase.TAKEOFF.value and sitl_telem is not None and sitl_telem.current_alt < (sitl_state["target_alt_m"] - 1.5):
                    pixhawk.arm(force=True)
                    pixhawk.takeoff(sitl_state["target_alt_m"])
        if (
            gazebo_sitl_mode
            and phase == MissionPhase.PRECISION_LANDING.value
            and bool(msg.get("all_waypoints_completed", False))
            and not sitl_state["last_land_phase_sent"]
        ):
            sitl_state["last_land_phase_sent"] = True
            pixhawk.set_mode("LAND")

    def _on_final_cmd(cmd: FinalFlightCommandMsg) -> None:
        rx_now = now_ms()
        state["cmd_rx_count"] += 1
        state["last_cmd_rx_ms"] = rx_now
        state["ever_cmd_rx"] = True
        if not cmd.watchdog_tripped and cmd.mission_phase != MissionPhase.EMERGENCY_HOLD.value:
            state["self_failsafe_active"] = False
        pixhawk.simulate_heartbeat_received(rx_now) if sim_mode else None
        local_bus.publish(Topics.FINAL_PIXHAWK_CMD, cmd)

    def _on_emergency_override(ov: EmergencyOverrideMsg) -> None:
        rx_now = now_ms()
        state["override_count"] += 1
        state["last_override"] = ov.to_dict()
        if sim_mode:
            pixhawk.simulate_heartbeat_received(rx_now)
        elif gazebo_sitl_mode and (sitl_state["in_menu"] or sitl_state["manual_disarmed"]):
            # Menüde/yerde disarmed beklemedeyken otopilotu zorla LOITER'a kilitleme
            pass
        else:
            pixhawk.set_mode(ov.target_mode)
        hold_cmd = FinalFlightCommandMsg(
            timestamp_ms=rx_now,
            dominant_source=ov.source,
            combined_effective_score=100.0,
            applied_braking_factor=0.0,
            vx_mps=0.0,
            vy_mps=0.0,
            vz_mps=0.0,
            yaw_rate_dps=0.0,
            ika_claw_open_approved=False,
            watchdog_tripped=True,
            mission_phase=MissionPhase.EMERGENCY_HOLD.value,
        )
        local_bus.publish(Topics.FINAL_PIXHAWK_CMD, hold_cmd)
        state["emergency_events"].append(
            {
                "source": ov.source,
                "reason": ov.reason,
                "ts_ms": rx_now,
                "claw_pwm": (pixhawk.last_mavlink_payload or {}).get("claw_pwm", 1100),
            }
        )

    zbus.subscribe(Topics.FINAL_PIXHAWK_CMD, _on_final_cmd)
    zbus.subscribe(Topics.EMERGENCY_OVERRIDE, _on_emergency_override)
    if gazebo_sitl_mode:
        zbus.subscribe(Topics.MISSION_CONTROL, _on_mission_ctrl_m)
        zbus.subscribe(Topics.GCS_PILOT_CMD, _on_gcs_cmd_m)
        zbus.subscribe(Topics.FLIGHT_CORE_STATUS, _on_fc_status_m)

    ready_event.set()
    proc_start_ms = now_ms()
    startup_grace_ms = float(cfg.get("startup_grace_ms", 450.0))
    last_ping_s = 0.0
    pings_sent = 0

    sitl_sync = None
    sitl_telem = None
    step_last_t = time.time()
    last_sitl_pub_s = 0.0
    wsl_live_thread = None
    wsl_live_cache: Dict[str, Any] = {"coords": None}
    if gazebo_sitl_mode:
        import threading as _th
        from simulation.gokay_random_item import (
            compute_nearest_item_lidar_frd,
            read_wsl_live_items_snapshot,
            step_dynamic_items,
        )

        _wsl_cache_lock = _th.Lock()

        def _wsl_live_reader_loop() -> None:
            while not stop_event.is_set():
                snap = read_wsl_live_items_snapshot()
                if snap is not None:
                    with _wsl_cache_lock:
                        wsl_live_cache["coords"] = snap
                stop_event.wait(timeout=0.05)

        wsl_live_thread = _th.Thread(
            target=_wsl_live_reader_loop,
            name="GokayWslLiveReader",
            daemon=True,
        )
        wsl_live_thread.start()
        from simulation.sitl_profile import (
            HOME_LAT_DEFAULT,
            HOME_LON_DEFAULT,
            SitlFsmSynchronizer,
            SitlTelemetrySnapshot,
        )

        sitl_sync = SitlFsmSynchronizer()
        sitl_telem = SitlTelemetrySnapshot()
        sitl_proxy = type(
            "SitlInitProxy",
            (),
            {
                "pixhawk": pixhawk,
                "watchdog": type("W", (), {"timeout_ms": 1500.0, "feed": lambda *a, **k: None})(),
                "motors": motors,
                "mission_fsm": None,
                "arbiter": type("A", (), {"set_mission_phase": lambda *a, **k: None})(),
            },
        )()
        sitl_sync.configure_system(sitl_proxy, target_alt_m=sitl_state["target_alt_m"])

        def _pub_sitl_stage(stage: str, err: str = "") -> None:
            sitl_state["stage"] = stage
            zbus.publish(
                Topics.SITL_TELEMETRY,
                {
                    "timestamp_ms": now_ms(),
                    "stage": stage,
                    "error": err,
                    "connected": bool(pixhawk.is_connected),
                    "home_north": sitl_state["home_ned_m"][0],
                    "home_east": sitl_state["home_ned_m"][1],
                    "home_lat": sitl_state["home_lat"],
                    "home_lon": sitl_state["home_lon"],
                    "curr_north": sitl_telem.curr_north,
                    "curr_east": sitl_telem.curr_east,
                    "current_alt": sitl_telem.current_alt,
                    "curr_vx": sitl_telem.curr_vx,
                    "curr_vy": sitl_telem.curr_vy,
                    "curr_vz": sitl_telem.curr_vz,
                    "curr_roll_deg": sitl_telem.curr_roll_deg,
                    "curr_pitch_deg": sitl_telem.curr_pitch_deg,
                    "curr_yaw_deg": sitl_telem.curr_yaw_deg,
                    "curr_lat": sitl_telem.curr_lat,
                    "curr_lon": sitl_telem.curr_lon,
                    "drone_is_armed": sitl_telem.drone_is_armed,
                    "battery_v": sitl_telem.battery_v,
                    "battery_pct": sitl_telem.battery_pct,
                    "nearest_tree_label": "TEMİZ",
                    "in_menu": sitl_state["in_menu"],
                },
            )

        _pub_sitl_stage("CONNECTING")
        hb_deadline = time.monotonic() + 45.0
        hb_ok = False
        while not stop_event.is_set() and time.monotonic() < hb_deadline:
            if not pixhawk.is_connected:
                pixhawk.connect()
            if pixhawk.is_connected and pixhawk.wait_for_heartbeat(timeout_sec=1.5):
                hb_ok = True
                break
            _pub_sitl_stage("WAIT_HEARTBEAT")
            stop_event.wait(timeout=0.35)

        if not stop_event.is_set() and not hb_ok:
            _pub_sitl_stage("FAILED", "45 saniye icinde Pixhawk SITL HEARTBEAT alinamadi.")
        elif not stop_event.is_set() and hb_ok:
            _pub_sitl_stage("WAIT_EKF")
            conn = pixhawk._mav_conn
            sitl_sync.apply_sitl_params(conn)
            ekf_deadline = time.monotonic() + 25.0
            ekf_ready = False
            while not stop_event.is_set() and time.monotonic() < ekf_deadline and conn is not None:
                pixhawk.recv_match(blocking=False)
                loc = conn.messages.get("LOCAL_POSITION_NED")
                glob = conn.messages.get("GLOBAL_POSITION_INT")
                if loc is not None or (glob is not None and (glob.lat != 0 or glob.lon != 0)):
                    if loc is not None:
                        sitl_telem.curr_north = round(float(loc.x), 2)
                        sitl_telem.curr_east = round(float(loc.y), 2)
                        sitl_telem.current_alt = round(max(0.0, float(-loc.z)), 2)
                    if glob is not None and (glob.lat != 0 or glob.lon != 0):
                        sitl_telem.curr_lat = float(glob.lat) / 1e7
                        sitl_telem.curr_lon = float(glob.lon) / 1e7
                        sitl_state["home_lat"] = sitl_telem.curr_lat
                        sitl_state["home_lon"] = sitl_telem.curr_lon
                    ekf_ready = True
                    break
                _pub_sitl_stage("WAIT_EKF")
                stop_event.wait(timeout=0.1)

            pixhawk.set_mode("GUIDED")
            sitl_state["home_ned_m"] = (sitl_telem.curr_north, sitl_telem.curr_east)
            proc_start_ms = now_ms()
            # İlk sensör örneğini hemen yayınla ki FlightCore ilk tick'te taze veri görsün
            for sensor, topic in (
                (motors, Topics.SENSOR_MOTORS),
                (gps, Topics.SENSOR_GPS),
                (radar, Topics.SENSOR_RADAR),
                (lidar, Topics.SENSOR_LIDAR),
                (battery, Topics.TELEMETRY_BATTERY),
            ):
                if sensor.enabled:
                    init_msg = sensor.read_message(timestamp_ms=proc_start_ms)
                    if init_msg is not None:
                        sensor._last_publish_ms = proc_start_ms
                        sensor._published_count += 1
                        zbus.publish(topic, init_msg)
            if ekf_ready:
                _pub_sitl_stage("READY")
            else:
                # Yine de READY geç ve varsa döngüde telemetri al
                _pub_sitl_stage("READY")

    try:
        while not stop_event.is_set():
            ts = now_ms()
            zbus.poll(timeout_ms=0)

            nearest_tree_label = "TEMİZ"
            if gazebo_sitl_mode and sitl_sync is not None and sitl_telem is not None:
                now_step = time.time()
                step_dt = now_step - step_last_t
                step_last_t = now_step

                if not sim_mode:
                    if pings_sent < 12 and (time.monotonic() - last_ping_s) >= 0.08:
                        if pixhawk.send_timesync_ping():
                            pings_sent += 1
                        last_ping_s = time.monotonic()
                    conn = pixhawk._mav_conn
                    sitl_telem = sitl_sync.ingest_sitl_telemetry(
                        system=type(
                            "IngestTarget",
                            (),
                            {
                                "pixhawk": pixhawk,
                                "gps": gps,
                                "radar": radar,
                                "motors": motors,
                                "battery": battery,
                            },
                        )(),
                        conn=conn,
                        curr_ms=ts,
                        home_lat=HOME_LAT_DEFAULT,
                        home_lon=HOME_LON_DEFAULT,
                        prev=sitl_telem,
                        manual_disarmed=sitl_state["manual_disarmed"],
                    )
                    pixhawk.check_link_health(ts)
                else:
                    pixhawk.simulate_heartbeat_received(ts)

                if sitl_state["items"]:
                    with _wsl_cache_lock:
                        cached_live = wsl_live_cache["coords"]
                    step_dynamic_items(
                        sitl_state["items"],
                        dt_sec=step_dt,
                        home_ned_m=sitl_state["home_ned_m"],
                        waypoints=sitl_state["waypoints"],
                        live_coords=cached_live,
                        allow_disk_sync=False,
                    )
                    vec_frd, nearest_it, nearest_dist = compute_nearest_item_lidar_frd(
                        curr_north_m=sitl_telem.curr_north,
                        curr_east_m=sitl_telem.curr_east,
                        curr_alt_m=sitl_telem.current_alt,
                        yaw_deg=sitl_telem.curr_yaw_deg,
                        items=sitl_state["items"],
                    )
                    lidar.set_simulated_obstacle(vec_frd)
                    if nearest_it is not None and nearest_dist < 50.0:
                        nearest_tree_label = f"{nearest_it.name} ({nearest_dist:04.1f}m)"

                # TAKEOFF fazında yerden kesilme auto-retry
                if (
                    not sim_mode
                    and sitl_state["mission_phase"] == MissionPhase.TAKEOFF.value
                    and not sitl_state["in_menu"]
                    and not sitl_state["manual_disarmed"]
                    and sitl_telem.current_alt < 0.50
                ):
                    now_loop = time.time()
                    if not sitl_telem.drone_is_armed:
                        if (now_loop - sitl_state["last_arm_retry_time"]) >= 1.2:
                            pixhawk.set_mode("GUIDED")
                            pixhawk.arm(force=True)
                            sitl_state["last_arm_retry_time"] = now_loop
                    elif (now_loop - sitl_state["last_takeoff_cmd_time"]) >= 1.5:
                        pixhawk.takeoff(sitl_state["target_alt_m"])
                        sitl_state["last_takeoff_cmd_time"] = now_loop

                # SITL konsol / vision / gcs için özet telemetri yayınla (~25 Hz)
                if (time.monotonic() - last_sitl_pub_s) >= 0.04:
                    last_sitl_pub_s = time.monotonic()
                    zbus.publish(
                        Topics.SITL_TELEMETRY,
                        {
                            "timestamp_ms": ts,
                            "stage": sitl_state["stage"],
                            "error": "",
                            "connected": bool(pixhawk.is_connected),
                            "home_north": sitl_state["home_ned_m"][0],
                            "home_east": sitl_state["home_ned_m"][1],
                            "home_lat": sitl_state["home_lat"],
                            "home_lon": sitl_state["home_lon"],
                            "curr_north": sitl_telem.curr_north,
                            "curr_east": sitl_telem.curr_east,
                            "current_alt": sitl_telem.current_alt,
                            "curr_vx": sitl_telem.curr_vx,
                            "curr_vy": sitl_telem.curr_vy,
                            "curr_vz": sitl_telem.curr_vz,
                            "curr_roll_deg": sitl_telem.curr_roll_deg,
                            "curr_pitch_deg": sitl_telem.curr_pitch_deg,
                            "curr_yaw_deg": sitl_telem.curr_yaw_deg,
                            "curr_lat": sitl_telem.curr_lat,
                            "curr_lon": sitl_telem.curr_lon,
                            "drone_is_armed": sitl_telem.drone_is_armed,
                            "battery_v": sitl_telem.battery_v,
                            "battery_pct": sitl_telem.battery_pct,
                            "nearest_tree_label": nearest_tree_label,
                            "in_menu": sitl_state["in_menu"],
                        },
                    )
            else:
                if not sim_mode:
                    if pings_sent < 12 and (time.monotonic() - last_ping_s) >= 0.06:
                        if pixhawk.send_timesync_ping():
                            pings_sent += 1
                        last_ping_s = time.monotonic()
                    pixhawk.poll_telemetry(ts)
                    pixhawk.check_link_health(ts)
                else:
                    pixhawk.simulate_heartbeat_received(ts)

            # Sensör verilerini periyoduna göre yayınla (Pixhawk -> FlightCore/GCS)
            for sensor, topic in (
                (motors, Topics.SENSOR_MOTORS),
                (gps, Topics.SENSOR_GPS),
                (radar, Topics.SENSOR_RADAR),
                (lidar, Topics.SENSOR_LIDAR),
                (battery, Topics.TELEMETRY_BATTERY),
            ):
                if sensor.enabled and (ts - sensor._last_publish_ms) >= sensor._period_ms:
                    msg = sensor.read_message(timestamp_ms=ts)
                    if msg is not None:
                        sensor._last_publish_ms = ts
                        sensor._published_count += 1
                        zbus.publish(topic, msg)

            # ÇİFT KATMANLI GÜVENLİK: Normal komut akışı >200 ms kesilirse KENDİ İÇİNDE güvenli moda geç!
            sitl_failsafe_armed = (
                (not gazebo_sitl_mode)
                or (
                    not sitl_state["in_menu"]
                    and not sitl_state["manual_disarmed"]
                    and sitl_state["stage"] == "READY"
                    and (sitl_telem is not None and (sitl_telem.drone_is_armed or sitl_telem.current_alt > 0.4))
                )
            )
            ref_ms = state["last_cmd_rx_ms"] if state["ever_cmd_rx"] else proc_start_ms
            allow_check = sitl_failsafe_armed and (state["ever_cmd_rx"] or ((ts - proc_start_ms) > startup_grace_ms))
            if allow_check and ref_ms is not None:
                silence_ms = ts - ref_ms
                if silence_ms > cmd_timeout_ms:
                    if not state["self_failsafe_active"]:
                        state["self_failsafe_active"] = True
                        state["self_failsafe_count"] += 1
                        state["self_failsafe_latency_ms"] = round(silence_ms, 2)
                        if not sim_mode:
                            pixhawk.set_mode("LOITER")
                        hold_cmd = FinalFlightCommandMsg(
                            timestamp_ms=ts,
                            dominant_source="MAVLINK_PROC_SELF_FAILSAFE",
                            combined_effective_score=100.0,
                            applied_braking_factor=0.0,
                            vx_mps=0.0,
                            vy_mps=0.0,
                            vz_mps=0.0,
                            yaw_rate_dps=0.0,
                            ika_claw_open_approved=False,
                            watchdog_tripped=True,
                            mission_phase=MissionPhase.EMERGENCY_HOLD.value,
                        )
                        local_bus.publish(Topics.FINAL_PIXHAWK_CMD, hold_cmd)
                        ev = SafetyEventMsg(
                            timestamp_ms=ts,
                            severity="CRITICAL",
                            event_code="MAVLINK_PROC_CMD_TIMEOUT_FAILSAFE",
                            description=(
                                f"mavlink_proc komut akisi {silence_ms:.1f} ms boyunca kesildi "
                                f"(limit={cmd_timeout_ms:.1f} ms). Kendi icinde LOITER + Hiz=0 + 1100 PWM aktif!"
                            ),
                        )
                        zbus.publish(Topics.SAFETY_EVENTS, ev)
                        state["emergency_events"].append(
                            {
                                "source": "MAVLINK_PROC_SELF_FAILSAFE",
                                "reason": "CMD_STREAM_TIMEOUT",
                                "ts_ms": ts,
                                "silence_ms": silence_ms,
                                "claw_pwm": (pixhawk.last_mavlink_payload or {}).get("claw_pwm", 1100),
                            }
                        )

            stop_event.wait(timeout=0.004 if gazebo_sitl_mode else 0.01)
    finally:
        if wsl_live_thread is not None and wsl_live_thread.is_alive():
            wsl_live_thread.join(timeout=0.5)
        hw_summary = pixhawk.hardware_telemetry_summary
        for s in (gps, radar, lidar, motors, battery):
            s.stop()
        pixhawk.close()
        report_q.put(
            {
                "proc": "mavlink_proc",
                "sent_packet_count": pixhawk.sent_packet_count,
                "last_mavlink_payload": pixhawk.last_mavlink_payload,
                "cmd_rx_count": state["cmd_rx_count"],
                "override_count": state["override_count"],
                "self_failsafe_count": state["self_failsafe_count"],
                "self_failsafe_latency_ms": state["self_failsafe_latency_ms"],
                "emergency_events": state["emergency_events"],
                "hardware_telemetry_summary": hw_summary,
                "local_safety_codes": local_safety_codes,
            }
        )
        zbus.close()


# ==============================================================================
# SÜREÇ 3: flight_core_proc (Sync, TF, Algoritmalar, Arbiter, Filter, FSM, Supervisor, Interlock)
# ==============================================================================
def _flight_core_process_main(cfg: Dict[str, Any], stop_event: Any, ready_event: Any, report_q: Any) -> None:
    from algorithms import (
        AutonomousNavSubscriber,
        CollisionAvoidanceSubscriber,
        PilotCommandSubscriber,
        PrecisionLandingSubscriber,
    )
    from control import (
        CommandArbiter,
        ControlWatchdog,
        DensityConsensusFilter,
        MissionStateMachine,
        SafetyInterlock,
        SafetySupervisor,
        SensorHealthEvaluator,
        SystemFaultMonitor,
    )
    from core.centroid_tf import CentroidTransformEngine
    from core.profiler import SystemPerformanceMonitor
    from core.pubsub import PubSubBus
    from core.rate_controller import AdaptiveRateController
    from core.time_synchronizer import TimeSynchronizer

    local_bus = PubSubBus()
    latest_store = LatestStore()

    zbus = ZmqBus(
        base_port=cfg.get("base_port"),
        transport=cfg.get("transport"),
        namespace=cfg.get("namespace", ""),
        deliver_local=False,
        connect_pub_topics=(Topics.SAFETY_EVENTS,),
    )
    for pub_t in (
        Topics.SYNCED_BUNDLE,
        Topics.FINAL_PIXHAWK_CMD,
        Topics.FLIGHT_CORE_HEARTBEAT,
        Topics.TELEMETRY_SYSTEM_HEALTH,
        Topics.DECISION_AUDIT,
        Topics.SAFETY_EVENTS,
        Topics.FLIGHT_CORE_STATUS,
    ):
        zbus.ensure_publisher(pub_t)

    # Alıcı thread YOK: tick başında zbus.poll(timeout_ms=0) bu callback'ler üzerinden LatestStore'a yazar
    for sub_t in (
        Topics.SENSOR_CAMERA,
        Topics.SENSOR_GPS,
        Topics.SENSOR_RADAR,
        Topics.SENSOR_MOTORS,
        Topics.SENSOR_LIDAR,
        Topics.TELEMETRY_BATTERY,
    ):
        zbus.subscribe(sub_t, lambda msg, t=sub_t: latest_store.put(t, msg))

    gazebo_sitl_mode = bool(cfg.get("gazebo_sitl_mode", False))
    init_phase = MissionPhase.IDLE if gazebo_sitl_mode else MissionPhase.CRUISE_TO_TARGET

    tf_engine = CentroidTransformEngine()
    synchronizer = TimeSynchronizer(local_bus, tf_engine=tf_engine, auto_subscribe=False)
    rate_ctrl = AdaptiveRateController(target_waypoint_ned_m=(20.0, 0.0, -10.0))

    density_filter = DensityConsensusFilter(local_bus)
    interlock = SafetyInterlock(local_bus)
    fault_monitor = SystemFaultMonitor(local_bus)
    watchdog = ControlWatchdog(local_bus, auto_subscribe=False)
    if gazebo_sitl_mode:
        watchdog.timeout_ms = 1500.0
    arbiter = CommandArbiter(local_bus, mission_phase=init_phase)
    sensor_health = SensorHealthEvaluator(local_bus, auto_subscribe=False)
    mission_fsm = MissionStateMachine(local_bus, arbiter, pixhawk=None, initial_phase=init_phase)
    if gazebo_sitl_mode:
        mission_fsm.takeoff_min_alt_m = max(2.0, float(cfg.get("target_alt_m", 10.0)) - 1.5)
    safety_supervisor = SafetySupervisor(
        local_bus,
        interlock=interlock,
        fault_monitor=fault_monitor,
        watchdog=watchdog,
        sensor_health=sensor_health,
        mission_fsm=mission_fsm,
        pixhawk=None,
    )
    arbiter.set_safety_filter(safety_supervisor.enforce)

    nav_algo = AutonomousNavSubscriber(local_bus, target_ned_m=(20.0, 0.0, -10.0))
    landing_algo = PrecisionLandingSubscriber(local_bus)
    CollisionAvoidanceSubscriber(local_bus)
    pilot_algo = PilotCommandSubscriber(local_bus)
    if gazebo_sitl_mode:
        nav_algo.enabled = False
        landing_algo.enabled = False

    fc_state: Dict[str, Any] = {
        "waiting_for_menu": gazebo_sitl_mode,
        "operating_mode": "MANUAL" if gazebo_sitl_mode else "AUTONOMOUS",
        "current_alt_m": 0.0,
        "manual_disarmed": False,
        "pixhawk_connected": True,
    }

    def _fc_sync_phase(target: MissionPhase, reason: str, ts_ms: float, force: bool = False) -> None:
        was_emg = mission_fsm.current_phase == MissionPhase.EMERGENCY_HOLD
        if was_emg and not force:
            return
        changed = mission_fsm.transition_to(target, reason, ts_ms)
        if changed:
            arbiter.evaluate_now(ts_ms)

    if gazebo_sitl_mode:
        def _clear_pilot_state() -> None:
            pilot_algo.set_pilot_input(active=False)
            with arbiter._lock:
                arbiter._active_inputs.pop("PILOT", None)
            with density_filter._lock:
                density_filter._buffers.pop("PILOT", None)

        def _on_mission_ctrl_fc(msg: Any) -> None:
            if not isinstance(msg, dict):
                return
            ts_now = now_ms()
            cmd_t = str(msg.get("type", "")).upper()
            if cmd_t == "START_AUTONOMOUS":
                fc_state["waiting_for_menu"] = False
                fc_state["operating_mode"] = "AUTONOMOUS"
                fc_state["manual_disarmed"] = False
                alt_m = float(msg.get("target_alt_m", cfg.get("target_alt_m", 10.0)))
                home_ned = msg.get("home_ned_m", (0.0, 0.0))
                wps = msg.get("waypoints", [])
                nav_algo.latch_home_position(float(home_ned[0]), float(home_ned[1]), timestamp_ms=ts_now)
                if wps:
                    nav_algo.set_waypoint_list([(float(w[0]), float(w[1]), float(w[2])) for w in wps], has_rtl_leg=True)
                nav_algo.cruise_alt_agl_m = alt_m
                nav_algo.enabled = True
                landing_algo.enabled = False
                _clear_pilot_state()
                with arbiter._lock:
                    arbiter._active_inputs.pop("PRECISION_LANDING", None)
                mission_fsm.takeoff_min_alt_m = max(2.0, alt_m - 1.5)
                _fc_sync_phase(MissionPhase.TAKEOFF, "SITL_MULTIPROC_START", ts_now, force=True)
            elif cmd_t == "SET_MANUAL":
                fc_state["waiting_for_menu"] = bool(msg.get("waiting_for_menu", False))
                fc_state["operating_mode"] = "MANUAL"
                fc_state["manual_disarmed"] = bool(msg.get("manual_disarmed", False))
                nav_algo.enabled = False
                landing_algo.enabled = False
                with arbiter._lock:
                    arbiter._active_inputs.pop("AUTONOMOUS_NAV", None)
                    arbiter._active_inputs.pop("PRECISION_LANDING", None)
                if not fc_state["manual_disarmed"]:
                    pilot_algo.set_pilot_input(active=True, vx_mps=0.0, vy_mps=0.0, vz_mps=0.0, yaw_rate_dps=0.0)
                else:
                    _clear_pilot_state()
                target_ph = MissionPhase.IDLE if fc_state["current_alt_m"] < 0.45 else MissionPhase.CRUISE_TO_TARGET
                _fc_sync_phase(target_ph, "SITL_SET_MANUAL", ts_now, force=True)
            elif cmd_t == "SET_PHASE":
                ph_str = str(msg.get("phase", "IDLE"))
                try:
                    target_ph = MissionPhase(ph_str)
                except ValueError:
                    target_ph = MissionPhase.IDLE
                if "manual_disarmed" in msg:
                    fc_state["manual_disarmed"] = bool(msg["manual_disarmed"])
                if target_ph == MissionPhase.IDLE:
                    fc_state["waiting_for_menu"] = bool(msg.get("waiting_for_menu", True))
                    fc_state["operating_mode"] = "MANUAL"
                    nav_algo.enabled = False
                    landing_algo.enabled = False
                    if fc_state["waiting_for_menu"]:
                        _clear_pilot_state()
                        with arbiter._lock:
                            arbiter._active_inputs.pop("AUTONOMOUS_NAV", None)
                            arbiter._active_inputs.pop("PRECISION_LANDING", None)
                _fc_sync_phase(target_ph, str(msg.get("reason", "MISSION_CTRL")), ts_now, force=bool(msg.get("force", True)))
            elif cmd_t == "MAVLINK_ACTION":
                act = str(msg.get("action", "")).upper()
                if act == "DISARM":
                    fc_state["manual_disarmed"] = True
                    _clear_pilot_state()

        def _on_gcs_cmd_fc(msg: Any) -> None:
            if not isinstance(msg, dict):
                return
            ts_now = now_ms()
            cmd_t = str(msg.get("type", "")).upper()
            if cmd_t == "PILOT_INPUT":
                active = bool(msg.get("active", False))
                vx = float(msg.get("vx_mps", 0.0))
                vy = float(msg.get("vy_mps", 0.0))
                vz = float(msg.get("vz_mps", 0.0))
                yaw = float(msg.get("yaw_rate_dps", 0.0))
                req_rel = bool(msg.get("request_ika_release", False))
                src_mode = str(msg.get("source_mode", "")).upper()
                ovr = bool(msg.get("override_active", False))
                hl = bool(msg.get("hover_locked", False))
                if active and fc_state["operating_mode"] == "AUTONOMOUS":
                    # Otonom moda gecerken yolda kalmis eski MANUAL veya bos sifir-hiz paketlerini yoksay
                    if src_mode == "MANUAL":
                        return
                    if (
                        not ovr
                        and not hl
                        and abs(vx) < 1e-3
                        and abs(vy) < 1e-3
                        and abs(vz) < 1e-3
                        and abs(yaw) < 1e-3
                        and not req_rel
                    ):
                        return
                if not active:
                    _clear_pilot_state()
                else:
                    pilot_algo.set_pilot_input(
                        active=True,
                        vx_mps=vx,
                        vy_mps=vy,
                        vz_mps=vz,
                        yaw_rate_dps=yaw,
                        request_ika_release=req_rel,
                    )
            elif cmd_t == "SET_OPERATING_MODE":
                mode = str(msg.get("mode", "MANUAL")).upper()
                fc_state["operating_mode"] = mode
                fc_state["waiting_for_menu"] = bool(msg.get("waiting_for_menu", False))
                fc_state["manual_disarmed"] = bool(msg.get("manual_disarmed", False))
                if mode == "MANUAL":
                    nav_algo.enabled = False
                    landing_algo.enabled = False
                    with arbiter._lock:
                        arbiter._active_inputs.pop("AUTONOMOUS_NAV", None)
                        arbiter._active_inputs.pop("PRECISION_LANDING", None)
                else:
                    pilot_algo.set_pilot_input(active=False)
                    with arbiter._lock:
                        arbiter._active_inputs.pop("PILOT", None)
                    nav_algo.enabled = True
            elif cmd_t == "NAV_CMD":
                act = str(msg.get("action", "")).upper()
                if "enabled" in msg:
                    nav_algo.enabled = bool(msg["enabled"])
                if "cruise_alt_agl_m" in msg:
                    nav_algo.cruise_alt_agl_m = float(msg["cruise_alt_agl_m"])
                if act == "TRIGGER_RTL":
                    nav_algo.trigger_rtl_to_home(timestamp_ms=ts_now)
                    nav_algo.enabled = True
                    _fc_sync_phase(MissionPhase.RETURN_TO_HOME, "AIK_CMD_RTL", ts_now)
                elif act == "REPLAN":
                    wps = msg.get("waypoints", [])
                    if wps:
                        nav_algo.set_waypoint_list([(float(w[0]), float(w[1]), float(w[2])) for w in wps], has_rtl_leg=True)
                        nav_algo.enabled = True
                    pilot_algo.set_pilot_input(active=False)
                    with arbiter._lock:
                        arbiter._active_inputs.pop("PILOT", None)
                    _fc_sync_phase(MissionPhase.CRUISE_TO_TARGET, "AIK_PILOT_RELEASE_RESUME", ts_now)
            elif cmd_t == "SET_PHASE":
                ph_str = str(msg.get("phase", "IDLE"))
                try:
                    target_ph = MissionPhase(ph_str)
                except ValueError:
                    return
                fc_state["waiting_for_menu"] = False
                if "takeoff_min_alt_m" in msg:
                    mission_fsm.takeoff_min_alt_m = float(msg["takeoff_min_alt_m"])
                _fc_sync_phase(target_ph, str(msg.get("reason", "AIK_CMD")), ts_now, force=bool(msg.get("force", False)))

        def _on_sitl_telem_fc(msg: Any) -> None:
            if isinstance(msg, dict):
                fc_state["current_alt_m"] = float(msg.get("current_alt", fc_state["current_alt_m"]))
                fc_state["pixhawk_connected"] = bool(msg.get("connected", True))

        zbus.subscribe(Topics.MISSION_CONTROL, _on_mission_ctrl_fc)
        zbus.subscribe(Topics.GCS_PILOT_CMD, _on_gcs_cmd_fc)
        zbus.subscribe(Topics.SITL_TELEMETRY, _on_sitl_telem_fc)

    fault_monitor.set_callbacks(
        on_rtl_request=lambda ts_ms: (
            nav_algo.trigger_rtl_to_home(timestamp_ms=ts_ms),
            mission_fsm.transition_to(MissionPhase.RETURN_TO_HOME, "FAULT_RTL", ts_ms),
        ),
        on_evaluate_now=arbiter.evaluate_now,
    )
    fault_monitor.set_target_verifier(landing_algo.verifier, allow_vision_gps_fallback=True)
    sensor_health.set_target_verifier(landing_algo.verifier)
    mission_fsm.target_verifier = landing_algo.verifier
    mission_fsm.nav_algo = nav_algo
    mission_fsm.landing_algo = landing_algo
    safety_supervisor.nav_algo = nav_algo

    profiler = SystemPerformanceMonitor(
        local_bus, rate_controller=rate_ctrl, rate_hz=2.0, resource_sample_interval_ms=500.0
    )

    # Çıktıları ZeroMQ üzerinden diğer süreçlere aktar
    local_bus.subscribe(Topics.SYNCED_BUNDLE, lambda b: (rate_ctrl.evaluate_bundle(b), zbus.publish(Topics.SYNCED_BUNDLE, b)))
    local_bus.subscribe(Topics.FINAL_PIXHAWK_CMD, lambda c: (mission_fsm.on_final_command(c), zbus.publish(Topics.FINAL_PIXHAWK_CMD, c)))
    local_bus.subscribe(Topics.SAFETY_EVENTS, lambda e: zbus.publish(Topics.SAFETY_EVENTS, e))
    local_bus.subscribe(Topics.DECISION_AUDIT, lambda a: zbus.publish(Topics.DECISION_AUDIT, a))
    local_bus.subscribe(Topics.TELEMETRY_SYSTEM_HEALTH, lambda h: zbus.publish(Topics.TELEMETRY_SYSTEM_HEALTH, h))

    ready_event.set()
    start_t = time.monotonic()
    freeze_after = cfg.get("flight_core_freeze_after_sec")
    freeze_dur = float(cfg.get("flight_core_freeze_duration_sec", 0.0) or 0.0)
    freeze_done = False
    kill_after = cfg.get("kill_flight_core_after_sec")

    tick_seq = 0
    last_bat_seq = 0
    vision_stale_ticks = 0
    tick_dt_ms: List[float] = []
    active_tick_dt_ms: List[float] = []
    standby_tick_dt_ms: List[float] = []
    tick_jitter_ms: List[float] = []
    tick_proc_ms_samples: List[float] = []
    e2e_ms_samples: List[float] = []
    last_tick_perf: Optional[float] = None
    prev_tick_active: Optional[bool] = None
    next_deadline = time.perf_counter()

    try:
        while not stop_event.is_set():
            elapsed_s = time.monotonic() - start_t
            if kill_after is not None and elapsed_s >= float(kill_after):
                os._exit(2)

            if freeze_after is not None and not freeze_done and elapsed_s >= float(freeze_after):
                freeze_done = True
                stop_event.wait(timeout=max(0.0, freeze_dur))
                next_deadline = time.perf_counter()
                last_tick_perf = None
                continue

            # Tick başında tüm ZeroMQ SUB soketlerini alıcı thread olmadan boşalt
            zbus.poll(timeout_ms=0)

            ts = now_ms()
            now_p = time.perf_counter()
            cam = latest_store.get(Topics.SENSOR_CAMERA, now_ms=ts, max_age_ms=SENSOR_MAX_AGE_MS[Topics.SENSOR_CAMERA])
            lidar = latest_store.get(Topics.SENSOR_LIDAR, now_ms=ts, max_age_ms=SENSOR_MAX_AGE_MS[Topics.SENSOR_LIDAR])
            gps = latest_store.get(Topics.SENSOR_GPS, now_ms=ts, max_age_ms=SENSOR_MAX_AGE_MS[Topics.SENSOR_GPS])
            radar = latest_store.get(Topics.SENSOR_RADAR, now_ms=ts, max_age_ms=SENSOR_MAX_AGE_MS[Topics.SENSOR_RADAR])
            motors = latest_store.get(Topics.SENSOR_MOTORS, now_ms=ts, max_age_ms=SENSOR_MAX_AGE_MS[Topics.SENSOR_MOTORS])
            bat = latest_store.get(Topics.TELEMETRY_BATTERY, now_ms=ts, max_age_ms=SENSOR_MAX_AGE_MS[Topics.TELEMETRY_BATTERY])
            bat_seq = latest_store.get_seq(Topics.TELEMETRY_BATTERY)

            vision_stale = cam is None
            if vision_stale:
                vision_stale_ticks += 1
                if landing_algo.verifier.is_verified:
                    landing_algo.verifier.reset()

            if bat is not None and bat_seq != last_bat_seq:
                last_bat_seq = bat_seq
                local_bus.publish(Topics.TELEMETRY_BATTERY, bat)

            watchdog.heartbeat_flight_core(ts)
            if gazebo_sitl_mode:
                rate_ctrl.target_waypoint_ned_m = nav_algo.target_ned_m
                # Tüm gerçek arızalar temizlendiyse EMERGENCY_HOLD'dan kontrollü kurtar
                if mission_fsm.current_phase == MissionPhase.EMERGENCY_HOLD:
                    if (
                        not watchdog.is_tripped
                        and not fault_monitor.gps_fault_active
                        and not fault_monitor.lidar_fault_active
                        and fault_monitor.battery_state != "CRITICAL"
                        and fc_state["pixhawk_connected"]
                    ):
                        if fc_state["current_alt_m"] < 0.45:
                            target_rec = MissionPhase.IDLE if fc_state["waiting_for_menu"] else MissionPhase.TAKEOFF
                        elif fc_state["operating_mode"] == "AUTONOMOUS" and fc_state["current_alt_m"] < (nav_algo.cruise_alt_agl_m - 1.5):
                            target_rec = MissionPhase.TAKEOFF
                        else:
                            target_rec = MissionPhase.CRUISE_TO_TARGET
                        _fc_sync_phase(target_rec, "SITL_EMERGENCY_CLEARED_RECOVERY", ts, force=True)
                # Menüde veya manuel modda sahte faz zaman aşımını önle
                if fc_state["waiting_for_menu"] and fc_state["current_alt_m"] < 0.45:
                    if mission_fsm.current_phase not in (MissionPhase.IDLE, MissionPhase.TAKEOFF, MissionPhase.EMERGENCY_HOLD):
                        _fc_sync_phase(MissionPhase.IDLE, "SITL_MENU_STANDBY", ts)
                elif fc_state["operating_mode"] == "MANUAL" and mission_fsm.current_phase == MissionPhase.CRUISE_TO_TARGET:
                    with mission_fsm._lock:
                        if (ts - mission_fsm._phase_entered_ms) >= 60000.0:
                            mission_fsm._phase_entered_ms = float(ts)

            bundle = synchronizer.synchronize_from_latest(
                sync_ts_ms=ts, camera=cam, gps=gps, radar=radar, motors=motors, lidar=lidar
            )
            if bundle is not None:
                local_bus.publish(Topics.SYNCED_BUNDLE, bundle)
                last_cmd = arbiter.last_command
                if last_cmd is not None and last_cmd.source_capture_ns is not None:
                    e2e_ms_samples.append(max(0.0, (time.perf_counter_ns() - last_cmd.source_capture_ns) / 1e6))

                if gazebo_sitl_mode:
                    # 1) Kalkış tamamlanma kontrolü (TAKEOFF -> CRUISE_TO_TARGET)
                    if (
                        mission_fsm.current_phase == MissionPhase.TAKEOFF
                        and not fc_state["manual_disarmed"]
                        and bundle.centroid_altitude_agl_m >= (nav_algo.cruise_alt_agl_m - 1.5)
                    ):
                        _fc_sync_phase(
                            MissionPhase.CRUISE_TO_TARGET,
                            f"SITL_CRUISE_ALT_REACHED({bundle.centroid_altitude_agl_m:.2f}m)",
                            ts,
                        )
                    # 2) Tüm waypoint'ler bitti -> HOME inişi
                    if (
                        nav_algo.enabled
                        and nav_algo.all_waypoints_completed
                        and fc_state["operating_mode"] != "MANUAL"
                        and mission_fsm.current_phase not in (MissionPhase.PRECISION_LANDING, MissionPhase.IDLE, MissionPhase.COMPLETED)
                    ):
                        nav_algo.enabled = False
                        _fc_sync_phase(MissionPhase.PRECISION_LANDING, "SITL_HOME_ARRIVED_LAND", ts)
                    # 3) Menüye dönüldüğünde bayat bundle verisi IDLE -> TAKEOFF sıçraması yapmasın
                    if (
                        fc_state["waiting_for_menu"]
                        and (fc_state["manual_disarmed"] or fc_state["current_alt_m"] < 0.55)
                        and mission_fsm.current_phase == MissionPhase.TAKEOFF
                    ):
                        _fc_sync_phase(MissionPhase.IDLE, "SITL_MENU_DISARMED_HOLD", ts, force=True)

            tick_seq += 1
            hz = float(rate_ctrl.current_rate_hz)
            if gazebo_sitl_mode:
                wp_idx = nav_algo.current_waypoint_index + 1
                tot_wps = nav_algo.total_waypoints
                if fc_state["manual_disarmed"]:
                    wp_lbl = "DISARMED"
                elif fc_state["waiting_for_menu"]:
                    wp_lbl = "BEKLEME (MENÜ)"
                elif fc_state["operating_mode"] == "MANUAL" and mission_fsm.current_phase != MissionPhase.RETURN_TO_HOME:
                    wp_lbl = "MANUEL (AIK)"
                elif nav_algo.is_returning_home:
                    wp_lbl = f"HOME ({wp_idx}/{tot_wps})"
                else:
                    wp_lbl = f"WP-{wp_idx} ({wp_idx}/{tot_wps})"
                last_c = arbiter.last_command
                dom_src = last_c.dominant_source if last_c is not None else "AUTONOMOUS_NAV"
                zbus.publish(
                    Topics.FLIGHT_CORE_STATUS,
                    {
                        "timestamp_ms": ts,
                        "mission_phase": mission_fsm.current_phase.value,
                        "dominant_source": dom_src,
                        "target_ned_m": list(nav_algo.target_ned_m),
                        "wp_index": wp_idx,
                        "total_waypoints": tot_wps,
                        "wp_label": wp_lbl,
                        "all_waypoints_completed": bool(nav_algo.all_waypoints_completed),
                        "is_returning_home": bool(nav_algo.is_returning_home),
                        "target_hz": hz,
                        "tick_seq": tick_seq,
                        "watchdog_tripped": bool(watchdog.is_tripped),
                        "operating_mode": fc_state["operating_mode"],
                        "waiting_for_menu": fc_state["waiting_for_menu"],
                    },
                )
            zbus.publish(
                Topics.FLIGHT_CORE_HEARTBEAT,
                FlightCoreHeartbeatMsg(
                    timestamp_ms=ts,
                    tick_seq=tick_seq,
                    mission_phase=mission_fsm.current_phase.value,
                    target_hz=hz,
                    vision_stale=vision_stale,
                ),
            )
            profiler.step_if_due(ts)

            expected_period_ms = 1000.0 / max(1.0, hz)
            cur_active = bool(rate_ctrl.is_active_mode)
            tick_proc_ms_samples.append((time.perf_counter() - now_p) * 1000.0)
            if last_tick_perf is not None and prev_tick_active == cur_active and tick_seq > 2:
                dt = (now_p - last_tick_perf) * 1000.0
                tick_dt_ms.append(dt)
                if cur_active:
                    active_tick_dt_ms.append(dt)
                else:
                    standby_tick_dt_ms.append(dt)
                tick_jitter_ms.append(abs(dt - expected_period_ms))
            last_tick_perf = now_p
            prev_tick_active = cur_active

            period = 1.0 / max(1.0, hz)
            next_deadline += period
            cur_p = time.perf_counter()
            if next_deadline < cur_p - period:
                next_deadline = cur_p + period
            last_hb_p = cur_p
            while not stop_event.is_set():
                cur_p = time.perf_counter()
                rem = next_deadline - cur_p
                if rem <= 0.0:
                    break
                if (cur_p - last_hb_p) >= 0.08:
                    hb_ts = now_ms()
                    zbus.publish(
                        Topics.FLIGHT_CORE_HEARTBEAT,
                        FlightCoreHeartbeatMsg(
                            timestamp_ms=hb_ts,
                            tick_seq=tick_seq,
                            mission_phase=mission_fsm.current_phase.value,
                            target_hz=hz,
                            vision_stale=vision_stale,
                        ),
                    )
                    last_hb_p = cur_p
                if rem > 0.08:
                    stop_event.wait(timeout=0.06)
                elif rem > 0.017:
                    stop_event.wait(timeout=rem - 0.016)
                else:
                    while not stop_event.is_set() and time.perf_counter() < next_deadline:
                        pass
                    break
    finally:
        avg_dt = (sum(tick_dt_ms) / len(tick_dt_ms)) if tick_dt_ms else 0.0
        avg_act_dt = (sum(active_tick_dt_ms) / len(active_tick_dt_ms)) if active_tick_dt_ms else 0.0
        avg_std_dt = (sum(standby_tick_dt_ms) / len(standby_tick_dt_ms)) if standby_tick_dt_ms else 0.0
        jit_sorted = sorted(tick_jitter_ms)
        e2e_sorted = sorted(e2e_ms_samples)
        proc_sorted = sorted(tick_proc_ms_samples)

        def _pct(vals: List[float], q: float) -> float:
            if not vals:
                return 0.0
            return round(vals[min(len(vals) - 1, max(0, int(q * (len(vals) - 1))))], 4)

        report_q.put(
            {
                "proc": "flight_core_proc",
                "tick_count": tick_seq,
                "active_tick_count": len(active_tick_dt_ms),
                "standby_tick_count": len(standby_tick_dt_ms),
                "achieved_hz": round(1000.0 / avg_dt, 2) if avg_dt > 0 else 0.0,
                "active_achieved_hz": round(1000.0 / avg_act_dt, 2) if avg_act_dt > 0 else 0.0,
                "standby_achieved_hz": round(1000.0 / avg_std_dt, 2) if avg_std_dt > 0 else 0.0,
                "jitter_p50_ms": _pct(jit_sorted, 0.50),
                "jitter_p95_ms": _pct(jit_sorted, 0.95),
                "jitter_p99_ms": _pct(jit_sorted, 0.99),
                "jitter_max_ms": round(jit_sorted[-1], 4) if jit_sorted else 0.0,
                "tick_proc_avg_ms": round(sum(proc_sorted) / len(proc_sorted), 4) if proc_sorted else 0.0,
                "tick_proc_p95_ms": _pct(proc_sorted, 0.95),
                "e2e_avg_ms": round(sum(e2e_sorted) / len(e2e_sorted), 4) if e2e_sorted else 0.0,
                "e2e_p50_ms": _pct(e2e_sorted, 0.50),
                "e2e_p95_ms": _pct(e2e_sorted, 0.95),
                "e2e_p99_ms": _pct(e2e_sorted, 0.99),
                "e2e_max_ms": round(e2e_sorted[-1], 4) if e2e_sorted else 0.0,
                "vision_stale_ticks": vision_stale_ticks,
                "final_phase": mission_fsm.current_phase.value,
                "target_verified": landing_algo.is_target_verified,
                "bundles_published": synchronizer.stats["synced_bundles_published"],
                "last_command": arbiter.last_command.to_dict() if arbiter.last_command else None,
            }
        )
        zbus.close()


# ==============================================================================
# SÜREÇ 4: watchdog_proc (200 ms FlightCore heartbeat -> EMERGENCY_HOLD)
# ==============================================================================
def _watchdog_process_main(cfg: Dict[str, Any], stop_event: Any, ready_event: Any, report_q: Any) -> None:
    zbus = ZmqBus(
        base_port=cfg.get("base_port"),
        transport=cfg.get("transport"),
        namespace=cfg.get("namespace", ""),
        deliver_local=False,
        connect_pub_topics=(Topics.SAFETY_EVENTS,),
    )
    zbus.ensure_publisher(Topics.EMERGENCY_OVERRIDE)
    zbus.ensure_publisher(Topics.SAFETY_EVENTS)

    timeout_ms = float(cfg.get("watchdog_timeout_ms", WATCHDOG_TIMEOUT_MS))
    startup_grace_ms = float(cfg.get("startup_grace_ms", 1200.0))
    state: Dict[str, Any] = {
        "last_hb_rx_ms": None,
        "hb_count": 0,
        "tripped": False,
        "trip_count": 0,
        "first_trip_dt_ms": None,
        "last_hb_seq": 0,
    }

    def _on_hb(msg: FlightCoreHeartbeatMsg) -> None:
        rx_now = now_ms()
        state["last_hb_rx_ms"] = rx_now
        state["hb_count"] += 1
        state["last_hb_seq"] = msg.tick_seq
        if state["tripped"]:
            state["tripped"] = False
            zbus.publish(
                Topics.SAFETY_EVENTS,
                SafetyEventMsg(
                    timestamp_ms=rx_now,
                    severity="INFO",
                    event_code="WATCHDOG_RECOVERED",
                    description="FlightCore heartbeat normale dondu, watchdog sifirlandi.",
                ),
            )

    zbus.subscribe(Topics.FLIGHT_CORE_HEARTBEAT, _on_hb)
    ready_event.set()
    proc_start_ms = now_ms()

    try:
        while not stop_event.is_set():
            zbus.poll(timeout_ms=0)
            ts = now_ms()
            ref_ms = state["last_hb_rx_ms"]
            if ref_ms is None and (ts - proc_start_ms) > startup_grace_ms:
                ref_ms = proc_start_ms

            if ref_ms is not None:
                dt_ms = ts - ref_ms
                if dt_ms > timeout_ms:
                    if not state["tripped"]:
                        state["tripped"] = True
                        state["trip_count"] += 1
                        if state["first_trip_dt_ms"] is None:
                            state["first_trip_dt_ms"] = round(dt_ms, 2)
                        zbus.publish(
                            Topics.EMERGENCY_OVERRIDE,
                            EmergencyOverrideMsg(
                                timestamp_ms=ts,
                                source="WATCHDOG_PROC",
                                reason=f"FLIGHT_CORE_HEARTBEAT_TIMEOUT ({dt_ms:.1f} ms)",
                                target_mode="LOITER",
                                vx_mps=0.0,
                                vy_mps=0.0,
                                vz_mps=0.0,
                                yaw_rate_dps=0.0,
                                claw_pwm=1100,
                                mission_phase=MissionPhase.EMERGENCY_HOLD.value,
                            ),
                        )
                        zbus.publish(
                            Topics.SAFETY_EVENTS,
                            SafetyEventMsg(
                                timestamp_ms=ts,
                                severity="CRITICAL",
                                event_code="WATCHDOG_TIMEOUT",
                                description=(
                                    f"watchdog_proc: FlightCore heartbeat {dt_ms:.1f} ms gelmedi "
                                    f"(limit={timeout_ms:.1f} ms). EMERGENCY_HOLD (LOITER + 1100 PWM) gonderildi."
                                ),
                            ),
                        )

            stop_event.wait(timeout=0.008)
    finally:
        report_q.put(
            {
                "proc": "watchdog_proc",
                "hb_count": state["hb_count"],
                "tripped": state["tripped"],
                "trip_count": state["trip_count"],
                "first_trip_dt_ms": state["first_trip_dt_ms"],
            }
        )
        zbus.close()


# ==============================================================================
# SÜREÇ 5: gcs_logger_proc (SQLite Kara Kutu, GCS UDP 14550, RF UDP 14555)
# ==============================================================================
def _gcs_logger_process_main(cfg: Dict[str, Any], stop_event: Any, ready_event: Any, report_q: Any) -> None:
    from core.pubsub import PubSubBus
    from storage.sql_logger import BlackBoxSqlLogger

    local_bus = PubSubBus()
    logger = BlackBoxSqlLogger(
        local_bus,
        db_filename=str(cfg.get("db_filename", "gokay_multiprocess.db")),
        log_dir=Path(cfg["log_dir"]) if cfg.get("log_dir") else STORAGE_LOGS_DIR,
    )

    zbus = ZmqBus(
        base_port=cfg.get("base_port"),
        transport=cfg.get("transport"),
        namespace=cfg.get("namespace", ""),
        deliver_local=False,
        bind_sub_topics=(Topics.SAFETY_EVENTS,),
    )

    safety_codes: List[str] = []
    override_count = 0
    final_cmds: List[Dict[str, Any]] = []

    def _forward(topic: str, msg: Any) -> None:
        nonlocal override_count
        local_bus.publish(topic, msg)
        if topic == Topics.SAFETY_EVENTS and isinstance(msg, SafetyEventMsg):
            safety_codes.append(msg.event_code)
        elif topic == Topics.EMERGENCY_OVERRIDE:
            override_count += 1
        elif topic == Topics.FINAL_PIXHAWK_CMD and isinstance(msg, FinalFlightCommandMsg):
            final_cmds.append(
                {
                    "ts": msg.timestamp_ms,
                    "source": msg.dominant_source,
                    "phase": msg.mission_phase,
                    "claw": msg.ika_claw_open_approved,
                    "wd": msg.watchdog_tripped,
                }
            )

    for sub_t in (
        Topics.SENSOR_CAMERA,
        Topics.SENSOR_GPS,
        Topics.SENSOR_RADAR,
        Topics.SENSOR_MOTORS,
        Topics.SENSOR_LIDAR,
        Topics.SYNCED_BUNDLE,
        Topics.FINAL_PIXHAWK_CMD,
        Topics.EMERGENCY_OVERRIDE,
        Topics.TELEMETRY_BATTERY,
        Topics.TELEMETRY_SYSTEM_HEALTH,
        Topics.SAFETY_EVENTS,
        Topics.DECISION_AUDIT,
    ):
        zbus.subscribe(sub_t, lambda m, t=sub_t: _forward(t, m))

    gcs_gw = None
    rf_bridge = None
    if cfg.get("enable_gcs_udp", False):
        try:
            from mavlink.gcs_gateway import AiKameraMavlinkUdpBridge
            from rf.spectrum_telemetry import AiKameraRfSpectrumBridge

            gazebo_sitl_mode = bool(cfg.get("gazebo_sitl_mode", False))
            if gazebo_sitl_mode:
                zbus.ensure_publisher(Topics.GCS_PILOT_CMD)

                class _ZmqPixhawkProxy:
                    def __init__(self) -> None:
                        self.is_connected: bool = True
                        self._safe_mode_latched: bool = False
                        self.simulation_mode: bool = False
                        self._mav_conn: Any = object()

                    def set_mode(self, mode: str = "GUIDED") -> bool:
                        zbus.publish(Topics.GCS_PILOT_CMD, {"type": "MAVLINK_ACTION", "action": "SET_MODE", "mode": mode})
                        return True

                    def arm(self, force: bool = True) -> bool:
                        zbus.publish(Topics.GCS_PILOT_CMD, {"type": "MAVLINK_ACTION", "action": "ARM", "force": bool(force)})
                        return True

                    def disarm(self, force: bool = True) -> bool:
                        zbus.publish(Topics.GCS_PILOT_CMD, {"type": "MAVLINK_ACTION", "action": "DISARM", "force": bool(force), "manual_disarmed": True})
                        return True

                    def takeoff(self, alt_m: float = 10.0) -> bool:
                        zbus.publish(Topics.GCS_PILOT_CMD, {"type": "MAVLINK_ACTION", "action": "TAKEOFF", "alt_m": float(alt_m)})
                        return True

                class _ZmqNavProxy:
                    def __init__(self, proxy_root: Any) -> None:
                        self._root = proxy_root
                        self._enabled: bool = False
                        self._cruise_alt: float = float(cfg.get("target_alt_m", 10.0))
                        self.home_ned_m: Tuple[float, float] = (0.0, 0.0)

                    @property
                    def enabled(self) -> bool:
                        return self._enabled

                    @enabled.setter
                    def enabled(self, val: bool) -> None:
                        self._enabled = bool(val)
                        zbus.publish(Topics.GCS_PILOT_CMD, {"type": "NAV_CMD", "action": "SET_ENABLED", "enabled": self._enabled})

                    @property
                    def cruise_alt_agl_m(self) -> float:
                        return self._cruise_alt

                    @cruise_alt_agl_m.setter
                    def cruise_alt_agl_m(self, val: float) -> None:
                        self._cruise_alt = float(val)
                        zbus.publish(Topics.GCS_PILOT_CMD, {"type": "NAV_CMD", "action": "SET_ALT", "cruise_alt_agl_m": self._cruise_alt})

                    def trigger_rtl_to_home(self, timestamp_ms: float = 0.0) -> Tuple[float, float, float]:
                        home_wp = (self.home_ned_m[0], self.home_ned_m[1], -max(5.0, self._cruise_alt))
                        zbus.publish(Topics.GCS_PILOT_CMD, {"type": "NAV_CMD", "action": "TRIGGER_RTL", "enabled": True})
                        return home_wp

                    def replan_from_current_position(
                        self,
                        curr_north_m: float,
                        curr_east_m: float,
                        curr_alt_m: float,
                        timestamp_ms: float = 0.0,
                    ) -> List[Tuple[float, float, float]]:
                        import math as _m
                        import random as _r

                        base_n, base_e = self.home_ned_m
                        alt = max(5.0, float(curr_alt_m))
                        wps: List[Tuple[float, float, float]] = []
                        for _ in range(2):
                            ang = _r.uniform(0.0, 2.0 * _m.pi)
                            dist = _r.uniform(10.0, 22.0)
                            wps.append((round(curr_north_m + dist * _m.cos(ang), 2), round(curr_east_m + dist * _m.sin(ang), 2), -round(alt, 2)))
                        wps.append((round(base_n, 2), round(base_e, 2), -round(alt, 2)))
                        zbus.publish(
                            Topics.GCS_PILOT_CMD,
                            {"type": "NAV_CMD", "action": "REPLAN", "waypoints": [list(w) for w in wps], "enabled": True},
                        )
                        return wps

                class _ZmqGcsSystemProxy:
                    def __init__(self) -> None:
                        import threading as _th

                        self.watchdog = type("W", (), {"is_tripped": False})()
                        self.fault_monitor = type("F", (), {"gps_fault_active": False, "lidar_fault_active": False, "battery_state": "NOMINAL"})()
                        self.pixhawk = _ZmqPixhawkProxy()
                        self.nav_algo = _ZmqNavProxy(self)
                        self.home_ned_m: Tuple[float, float] = (0.0, 0.0)
                        self._phase = MissionPhase.IDLE
                        self._lock = _th.Lock()
                        self._active_inputs: Dict[str, Any] = {}
                        self._takeoff_min_alt_m = 2.0
                        self._gcs_gw: Any = None

                        class _LandingProxy:
                            def __init__(self) -> None:
                                self._enabled = False

                            @property
                            def enabled(self) -> bool:
                                return self._enabled

                            @enabled.setter
                            def enabled(self, v: bool) -> None:
                                self._enabled = bool(v)

                        class _PilotProxy:
                            def __init__(self, root: Any) -> None:
                                self._root = root
                                self._last_sent_key: Optional[Tuple[Any, ...]] = None
                                self._last_sent_t: float = 0.0

                            def reset_cache(self) -> None:
                                self._last_sent_key = None
                                self._last_sent_t = 0.0

                            def set_pilot_input(
                                self,
                                active: bool,
                                vx_mps: float = 0.0,
                                vy_mps: float = 0.0,
                                vz_mps: float = 0.0,
                                yaw_rate_dps: float = 0.0,
                                request_ika_release: bool = False,
                            ) -> None:
                                gw = self._root._gcs_gw
                                src_mode = str(getattr(gw, "operating_mode", "MANUAL")).upper()
                                ovr = bool(getattr(gw, "pilot_override_active", False))
                                hl = bool(getattr(gw, "pilot_hover_locked", False))
                                b_active = bool(active)
                                f_vx = float(vx_mps)
                                f_vy = float(vy_mps)
                                f_vz = float(vz_mps)
                                f_yaw = float(yaw_rate_dps)
                                b_req = bool(request_ika_release)
                                now_m = time.monotonic()
                                if (
                                    b_active
                                    and abs(f_vx) < 1e-4
                                    and abs(f_vy) < 1e-4
                                    and abs(f_vz) < 1e-4
                                    and abs(f_yaw) < 1e-4
                                    and not b_req
                                ):
                                    key: Tuple[Any, ...] = (
                                        b_active,
                                        round(f_vx, 3),
                                        round(f_vy, 3),
                                        round(f_vz, 3),
                                        round(f_yaw, 2),
                                        b_req,
                                        src_mode,
                                        ovr,
                                        hl,
                                    )
                                    if self._last_sent_key == key and (now_m - self._last_sent_t) < 0.50:
                                        return
                                    self._last_sent_key = key
                                    self._last_sent_t = now_m
                                else:
                                    self._last_sent_key = None
                                    self._last_sent_t = now_m
                                zbus.publish(
                                    Topics.GCS_PILOT_CMD,
                                    {
                                        "type": "PILOT_INPUT",
                                        "active": b_active,
                                        "vx_mps": f_vx,
                                        "vy_mps": f_vy,
                                        "vz_mps": f_vz,
                                        "yaw_rate_dps": f_yaw,
                                        "request_ika_release": b_req,
                                        "source_mode": src_mode,
                                        "override_active": ovr,
                                        "hover_locked": hl,
                                    },
                                )

                        class _ArbiterProxy:
                            def __init__(self, root: Any) -> None:
                                self._root = root
                                self._lock = root._lock
                                self._active_inputs = root._active_inputs

                            @property
                            def mission_phase(self) -> MissionPhase:
                                return self._root._phase

                            @mission_phase.setter
                            def mission_phase(self, p: MissionPhase) -> None:
                                self._root._phase = p
                                zbus.publish(Topics.GCS_PILOT_CMD, {"type": "SET_PHASE", "phase": p.value, "reason": "AIK_ARBITER"})

                            def evaluate_now(self, ts: float = 0.0) -> None:
                                pass

                        class _FsmProxy:
                            def __init__(self, root: Any) -> None:
                                self._root = root

                            @property
                            def current_phase(self) -> MissionPhase:
                                return self._root._phase

                            @property
                            def takeoff_min_alt_m(self) -> float:
                                return self._root._takeoff_min_alt_m

                            @takeoff_min_alt_m.setter
                            def takeoff_min_alt_m(self, v: float) -> None:
                                self._root._takeoff_min_alt_m = float(v)

                            def transition_to(self, phase: MissionPhase, reason: str, ts: float = 0.0) -> bool:
                                self._root._phase = phase
                                zbus.publish(
                                    Topics.GCS_PILOT_CMD,
                                    {
                                        "type": "SET_PHASE",
                                        "phase": phase.value,
                                        "reason": reason,
                                        "takeoff_min_alt_m": self._root._takeoff_min_alt_m,
                                    },
                                )
                                return True

                        self.landing_algo = _LandingProxy()
                        self.pilot_algo = _PilotProxy(self)
                        self.arbiter = _ArbiterProxy(self)
                        self.mission_fsm = _FsmProxy(self)

                proxy: Any = _ZmqGcsSystemProxy()
                gcs_gw = AiKameraMavlinkUdpBridge(proxy)
                proxy._gcs_gw = gcs_gw
                gcs_gw.start()
                rf_bridge = AiKameraRfSpectrumBridge(proxy)
                rf_bridge.start()

                def _on_sitl_telem_gcs(msg: Any) -> None:
                    if not isinstance(msg, dict) or gcs_gw is None:
                        return
                    hn = float(msg.get("home_north", 0.0))
                    he = float(msg.get("home_east", 0.0))
                    proxy.home_ned_m = (hn, he)
                    proxy.nav_algo.home_ned_m = (hn, he)
                    proxy.pixhawk.is_connected = bool(msg.get("connected", True))
                    cn = float(msg.get("curr_north", 0.0))
                    ce = float(msg.get("curr_east", 0.0))
                    calt = float(msg.get("current_alt", 0.0))
                    thr_pct = 68.0 if calt > 0.4 else 15.0
                    gcs_gw.update_telemetry(
                        lat_deg=float(msg.get("curr_lat", -35.363261)),
                        lon_deg=float(msg.get("curr_lon", 149.165230)),
                        alt_m=calt,
                        vx_mps=float(msg.get("curr_vx", 0.0)),
                        vy_mps=float(msg.get("curr_vy", 0.0)),
                        vz_mps=float(msg.get("curr_vz", 0.0)),
                        throttle_pct=thr_pct,
                        battery_v=float(msg.get("battery_v", 48.8)),
                        battery_pct=float(msg.get("battery_pct", 95.0)),
                        is_armed=bool(msg.get("drone_is_armed", False)),
                        curr_north_m=cn,
                        curr_east_m=ce,
                        yaw_deg=float(msg.get("curr_yaw_deg", 0.0)),
                    )
                    if rf_bridge is not None:
                        dist_h = ((cn - hn) ** 2 + (ce - he) ** 2) ** 0.5
                        rf_bridge.drone_distance_m = (dist_h ** 2 + calt ** 2) ** 0.5

                def _on_fc_status_gcs(msg: Any) -> None:
                    if not isinstance(msg, dict):
                        return
                    ph_s = str(msg.get("mission_phase", "IDLE"))
                    try:
                        proxy._phase = MissionPhase(ph_s)
                    except ValueError:
                        pass
                    proxy.watchdog.is_tripped = bool(msg.get("watchdog_tripped", False))

                def _on_mission_ctrl_gcs(msg: Any) -> None:
                    if not isinstance(msg, dict) or gcs_gw is None:
                        return
                    cmd_t = str(msg.get("type", "")).upper()
                    if cmd_t == "START_AUTONOMOUS":
                        gcs_gw.operating_mode = "AUTONOMOUS"
                        gcs_gw.pilot_override_active = False
                        gcs_gw.pilot_hover_locked = False
                        gcs_gw.manual_disarmed = False
                        proxy.pilot_algo.reset_cache()
                        proxy.pilot_algo.set_pilot_input(active=False)
                    elif cmd_t == "SET_MANUAL":
                        gcs_gw.operating_mode = "MANUAL"
                        gcs_gw.pilot_override_active = True
                        proxy.pilot_algo.reset_cache()
                        if "manual_disarmed" in msg:
                            gcs_gw.manual_disarmed = bool(msg["manual_disarmed"])
                    elif cmd_t == "SET_PHASE":
                        if str(msg.get("phase", "")).upper() == "IDLE" and bool(msg.get("waiting_for_menu", False)):
                            gcs_gw.operating_mode = "MANUAL"
                            gcs_gw.pilot_override_active = False
                            gcs_gw.pilot_hover_locked = False
                            if "manual_disarmed" in msg:
                                gcs_gw.manual_disarmed = bool(msg["manual_disarmed"])
                    elif cmd_t == "MAVLINK_ACTION":
                        if str(msg.get("action", "")).upper() == "DISARM":
                            gcs_gw.manual_disarmed = True
                            gcs_gw.pilot_override_active = False
                            gcs_gw.pilot_hover_locked = False

                zbus.subscribe(Topics.MISSION_CONTROL, _on_mission_ctrl_gcs)
                zbus.subscribe(Topics.SITL_TELEMETRY, _on_sitl_telem_gcs)
                zbus.subscribe(Topics.FLIGHT_CORE_STATUS, _on_fc_status_gcs)
            else:
                class _LightProxy:
                    def __init__(self) -> None:
                        self.watchdog = type("W", (), {"is_tripped": False})()
                        self.fault_monitor = type("F", (), {"gps_fault_active": False, "lidar_fault_active": False, "battery_state": "NOMINAL"})()
                        self.pixhawk = type("P", (), {"is_connected": True})()
                        self.arbiter = type("A", (), {"mission_phase": MissionPhase.IDLE, "evaluate_now": lambda *a, **k: None})()

                proxy = _LightProxy()
                gcs_gw = AiKameraMavlinkUdpBridge(proxy)
                gcs_gw.start()
                rf_bridge = AiKameraRfSpectrumBridge(proxy)
                rf_bridge.start()
        except Exception:
            pass

    ready_event.set()
    try:
        while not stop_event.is_set():
            zbus.poll(timeout_ms=0)
            stop_event.wait(timeout=0.015)
    finally:
        # Son bekleyen olayları da boşalt
        zbus.poll(timeout_ms=0)
        if gcs_gw is not None:
            try:
                gcs_gw.stop()
            except Exception:
                pass
        if rf_bridge is not None:
            try:
                rf_bridge.stop()
            except Exception:
                pass
        logger.stop()
        report_q.put(
            {
                "proc": "gcs_logger_proc",
                "logged_count": logger.logged_count,
                "db_path": str(logger.db_path),
                "safety_codes": safety_codes,
                "override_count": override_count,
                "final_cmd_count": len(final_cmds),
            }
        )
        zbus.close()


# ==============================================================================
# ORKESTRATÖR: inproc & multiprocess
# ==============================================================================
class MultiprocessOrchestrator:
    """5 süreci başlatan, CPU/RAM ölçen ve çöken süreci raporlayan orkestratör."""

    def __init__(
        self,
        *,
        simulation_mode: bool = True,
        connection_string: str = "/dev/ttyAMA0",
        baudrate: int = 921600,
        db_filename: str = "gokay_multiprocess.db",
        log_dir: Optional[Path] = None,
        base_port: int = 5650,
        transport: Optional[str] = None,
        namespace: str = "",
        realistic_vision: bool = False,
        enable_rtsp: bool = False,
        enable_gcs_udp: bool = False,
        watchdog_timeout_ms: float = WATCHDOG_TIMEOUT_MS,
        mavlink_cmd_timeout_ms: float = WATCHDOG_TIMEOUT_MS,
        vision_hz: float = ACTIVE_CONTROL_HZ,
        sim_target_detected: bool = False,
        enable_watchdog_proc: bool = True,
        enable_flight_core_proc: bool = True,
        vision_freeze_after_sec: Optional[float] = None,
        vision_freeze_duration_sec: float = 0.0,
        flight_core_freeze_after_sec: Optional[float] = None,
        flight_core_freeze_duration_sec: float = 0.0,
        kill_flight_core_after_sec: Optional[float] = None,
        startup_grace_ms: float = 1200.0,
        pixhawk_hb_timeout_ms: float = 1000.0,
        vision_simulation_mode: Optional[bool] = None,
        gazebo_sitl_mode: bool = False,
        camera_source: str = "auto",
        rtsp_url: Optional[str] = None,
        target_alt_m: float = 10.0,
    ) -> None:
        self.cfg: Dict[str, Any] = {
            "simulation_mode": bool(simulation_mode),
            "vision_simulation_mode": (
                bool(simulation_mode) if vision_simulation_mode is None else bool(vision_simulation_mode)
            ),
            "gazebo_sitl_mode": bool(gazebo_sitl_mode),
            "camera_source": str(camera_source),
            "rtsp_url": rtsp_url,
            "target_alt_m": float(target_alt_m),
            "connection_string": connection_string,
            "baudrate": int(baudrate),
            "pixhawk_hb_timeout_ms": float(pixhawk_hb_timeout_ms),
            "db_filename": db_filename,
            "log_dir": str(log_dir) if log_dir is not None else str(STORAGE_LOGS_DIR),
            "base_port": int(base_port),
            "transport": transport,
            "namespace": namespace,
            "realistic_vision": bool(realistic_vision),
            "enable_rtsp": bool(enable_rtsp),
            "enable_gcs_udp": bool(enable_gcs_udp),
            "watchdog_timeout_ms": float(watchdog_timeout_ms),
            "mavlink_cmd_timeout_ms": float(mavlink_cmd_timeout_ms),
            "vision_hz": float(vision_hz),
            "sim_target_detected": bool(sim_target_detected),
            "vision_freeze_after_sec": vision_freeze_after_sec,
            "vision_freeze_duration_sec": float(vision_freeze_duration_sec),
            "flight_core_freeze_after_sec": flight_core_freeze_after_sec,
            "flight_core_freeze_duration_sec": float(flight_core_freeze_duration_sec),
            "kill_flight_core_after_sec": kill_flight_core_after_sec,
            "startup_grace_ms": float(startup_grace_ms),
        }
        self.enable_watchdog_proc = bool(enable_watchdog_proc)
        self.enable_flight_core_proc = bool(enable_flight_core_proc)

        self._ctx = mp.get_context("spawn")
        self._stop_event = _SharedStopFlag(self._ctx.RawValue("b", 0))
        self._report_q = self._ctx.Queue()
        self._procs: Dict[str, Any] = {}
        self._ready_events: Dict[str, Any] = {}
        self._psutil_procs: Dict[str, Any] = {}
        self.crashed_processes: List[Tuple[str, int]] = []
        self.reports: Dict[str, Dict[str, Any]] = {}
        self.per_process_resources: Dict[str, Dict[str, float]] = {}

    def start(self, ready_timeout_sec: float = 10.0) -> None:
        specs: List[Tuple[str, Any]] = [
            ("gcs_logger_proc", _gcs_logger_process_main),
            ("mavlink_proc", _mavlink_process_main),
            ("vision_proc", _vision_process_main),
        ]
        if self.enable_watchdog_proc:
            specs.append(("watchdog_proc", _watchdog_process_main))
        if self.enable_flight_core_proc:
            specs.append(("flight_core_proc", _flight_core_process_main))

        for name, target in specs:
            ev = _SharedStopFlag(self._ctx.RawValue("b", 0))
            p = self._ctx.Process(
                target=target,
                args=(self.cfg, self._stop_event, ev, self._report_q),
                name=f"gokay_{name}",
                daemon=True,
            )
            p.start()
            self._procs[name] = p
            self._ready_events[name] = ev

        deadline = time.monotonic() + ready_timeout_sec
        for name, ev in self._ready_events.items():
            proc = self._procs[name]
            while not ev.is_set() and time.monotonic() < deadline:
                if not proc.is_alive():
                    break
                time.sleep(0.01)

    def poll_health_and_resources(self) -> None:
        """Çöken süreçleri denetler (flight_core yeniden başlatılmaz) ve CPU/RAM örnekler."""
        try:
            import psutil  # type: ignore
        except ImportError:
            psutil = None  # type: ignore

        for name, proc in self._procs.items():
            if not proc.is_alive() and proc.exitcode not in (None, 0):
                entry = (name, int(proc.exitcode))
                if entry not in self.crashed_processes:
                    self.crashed_processes.append(entry)
                    print(
                        f"[ORCHESTRATOR][CRASH] '{name}' sureci coktu (exitcode={proc.exitcode}). "
                        + (
                            "Ucus sirasinda flight_core yeniden baslatilmaz; guvenli mod korunuyor!"
                            if name == "flight_core_proc"
                            else "Olay loglandi."
                        )
                    )
            elif proc.is_alive() and psutil is not None and proc.pid is not None:
                try:
                    p = self._psutil_procs.get(name)
                    if p is None:
                        p = psutil.Process(proc.pid)
                        p.cpu_percent(interval=None)
                        self._psutil_procs[name] = p
                        rss_mb = float(p.memory_info().rss) / (1024.0 * 1024.0)
                        rec = self.per_process_resources.setdefault(
                            name, {"cpu_samples": [], "ram_samples": []}  # type: ignore[arg-type]
                        )
                        rec["ram_samples"].append(rss_mb)  # type: ignore[attr-defined]
                        continue
                    cpu = float(p.cpu_percent(interval=None)) / max(1, psutil.cpu_count(logical=True) or 1)
                    rss_mb = float(p.memory_info().rss) / (1024.0 * 1024.0)
                    rec = self.per_process_resources.setdefault(
                        name, {"cpu_samples": [], "ram_samples": []}  # type: ignore[arg-type]
                    )
                    rec["cpu_samples"].append(cpu)  # type: ignore[attr-defined]
                    rec["ram_samples"].append(rss_mb)  # type: ignore[attr-defined]
                except Exception:
                    pass

    def run_for(self, duration_sec: float) -> Dict[str, Dict[str, Any]]:
        self.start()
        end_t = time.monotonic() + max(0.2, float(duration_sec))
        try:
            while time.monotonic() < end_t:
                self.poll_health_and_resources()
                time.sleep(0.08)
        finally:
            self.stop()
        return self.reports

    def stop(self, timeout_sec: float = 4.0) -> Dict[str, Dict[str, Any]]:
        self._stop_event.set()
        deadline = time.monotonic() + timeout_sec

        def _drain_reports() -> None:
            while True:
                try:
                    rep = self._report_q.get_nowait()
                    if isinstance(rep, dict) and "proc" in rep:
                        self.reports[str(rep["proc"])] = rep
                except Exception:
                    break

        # Pipe doluluğundan kaynaklanan join() kilitlenmesini önlemek için beklerken kuyruğu boşalt
        while time.monotonic() < deadline:
            _drain_reports()
            if all(not proc.is_alive() for proc in self._procs.values()):
                break
            time.sleep(0.03)

        for name, proc in self._procs.items():
            if proc.is_alive():
                proc.terminate()
                proc.join(timeout=1.0)
            else:
                proc.join(timeout=0.1)
            if proc.exitcode not in (None, 0):
                entry = (name, int(proc.exitcode))
                if entry not in self.crashed_processes:
                    self.crashed_processes.append(entry)

        _drain_reports()
        return self.reports

    def get_resource_summary(self) -> Dict[str, Dict[str, float]]:
        out: Dict[str, Dict[str, float]] = {}
        for name, raw in self.per_process_resources.items():
            cpus = raw.get("cpu_samples", [])  # type: ignore[assignment]
            rams = raw.get("ram_samples", [])  # type: ignore[assignment]
            out[name] = {
                "cpu_avg_pct": round(sum(cpus) / len(cpus), 2) if cpus else 0.0,
                "cpu_max_pct": round(max(cpus), 2) if cpus else 0.0,
                "ram_avg_mb": round(sum(rams) / len(rams), 2) if rams else 0.0,
                "ram_peak_mb": round(max(rams), 2) if rams else 0.0,
            }
        return out


def run_inproc_mode(
    *,
    duration_sec: float = 2.0,
    simulation_mode: bool = True,
    realistic_vision: bool = False,
    db_filename: str = "gokay_inproc.db",
    log_dir: Optional[Path] = None,
    verbose_terminal: bool = True,
) -> Dict[str, Any]:
    """Tek süreçte deterministik `FlightCore` + `VisionWorker` + `ControlWatchdog` modunu koşar."""
    from runtime.main import GokayAutonomySystem

    sys_inst = GokayAutonomySystem(
        simulation_mode=simulation_mode,
        enable_lidar=True,
        enable_sql_logger=True,
        db_filename=db_filename,
        log_dir=log_dir,
        verbose_terminal=verbose_terminal,
        synthetic_cv_workload=realistic_vision,
        manual_tick=False,
    )
    sys_inst.start()
    try:
        time.sleep(max(0.2, float(duration_sec)))
        timing = sys_inst.flight_core.get_timing_stats()
        perf = sys_inst.profiler.get_summary(sql_logger=sys_inst.sql_logger)
    finally:
        sys_inst.stop()
    return {
        "mode": "inproc",
        "timing": timing,
        "perf": perf,
        "vision_frames": sys_inst.vision_worker.processed_frames,
        "watchdog_tripped": sys_inst.watchdog.is_tripped,
    }


def main() -> None:
    ensure_utf8_stdio()
    parser = argparse.ArgumentParser(description="Gökay İHA Tek/Çok Süreçli Orkestratör")
    parser.add_argument("--mode", choices=["inproc", "multiprocess"], default="inproc")
    parser.add_argument("--duration-sec", type=float, default=2.5)
    parser.add_argument("--sim", action="store_true", help="Donanım yerine simülasyon modunu zorla")
    parser.add_argument("--connection", type=str, default="/dev/ttyAMA0")
    parser.add_argument("--baud", type=int, default=921600)
    parser.add_argument("--db-filename", type=str, default="gokay_multiprocess.db")
    parser.add_argument("--log-dir", type=str, default="")
    parser.add_argument("--base-port", type=int, default=5650)
    parser.add_argument("--realistic-vision", action="store_true")
    parser.add_argument("--disable-rtsp", action="store_true")
    parser.add_argument("--disable-gcs-udp", action="store_true")
    args = parser.parse_args()

    log_dir = Path(args.log_dir) if args.log_dir else None
    sim_mode = bool(args.sim or args.mode == "inproc")

    if args.mode == "inproc":
        res = run_inproc_mode(
            duration_sec=args.duration_sec,
            simulation_mode=sim_mode,
            realistic_vision=args.realistic_vision,
            db_filename=args.db_filename,
            log_dir=log_dir,
            verbose_terminal=True,
        )
        print(f"[INPROC] Tamamlandi: ticks={res['timing']['tick_count']:.0f}, hz={res['timing']['achieved_hz']:.2f}")
        return

    orch = MultiprocessOrchestrator(
        simulation_mode=sim_mode,
        connection_string=args.connection,
        baudrate=args.baud,
        db_filename=args.db_filename,
        log_dir=log_dir,
        base_port=args.base_port,
        realistic_vision=args.realistic_vision,
        enable_rtsp=(not args.disable_rtsp),
        enable_gcs_udp=(not args.disable_gcs_udp),
    )
    reports = orch.run_for(args.duration_sec)
    fc = reports.get("flight_core_proc", {})
    mv = reports.get("mavlink_proc", {})
    wd = reports.get("watchdog_proc", {})
    gl = reports.get("gcs_logger_proc", {})
    print(
        f"[MULTIPROCESS] Tamamlandi | "
        f"FlightCore ticks={fc.get('tick_count', 0)} ({fc.get('achieved_hz', 0.0)} Hz) | "
        f"MAVLink tx={mv.get('sent_packet_count', 0)} | "
        f"Watchdog trips={wd.get('trip_count', 0)} | "
        f"SQLite rows={gl.get('logged_count', 0)}"
    )
    if orch.crashed_processes:
        print(f"[MULTIPROCESS][UYARI] Coken surecler: {orch.crashed_processes}")


if __name__ == "__main__":
    mp.freeze_support()
    main()
