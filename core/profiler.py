"""
GÖKAY İHA TAKIMI - Gerçek Zamanlı Performans, Frekans ve Kaynak Ölçüm Motoru (SystemPerformanceMonitor)
5 Hz (Nöbet) / 30 Hz (Aktif Sensör & Kontrol) / 50 Hz (Motor & IMU) modlarında:
  - Gerçekleşen frekansları (achieved Hz)
  - CPU, RAM, GPU kullanımını ve sıcaklığı (+ Raspberry Pi vcgencmd throttle durumunu)
  - Kare işleme süresini (frame_proc_ms)
  - Uçtan uca sensör -> Pixhawk MAVLink komut gecikmesini (e2e_cmd_latency_ms)
  - Pub/Sub telemetri teslim gecikmesini (telemetry_latency_ms)
ölçer ve Topics.TELEMETRY_SYSTEM_HEALTH topiğine SystemHealthMsg yayınlar.
"""

from collections import deque
import ctypes
import math
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import threading
import time
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

from config.settings import Topics
from core.clock import now_ms
from core.messages import (
    CameraFrameMsg,
    FinalFlightCommandMsg,
    MotorPowerStateMsg,
    SafetyEventMsg,
    SyncedSensorBundle,
    SystemHealthMsg,
)
from core.pubsub import PubSubBus

try:
    import psutil  # type: ignore
    HAS_PSUTIL = True
except ImportError:
    psutil = None  # type: ignore
    HAS_PSUTIL = False


_THROTTLED_ACTIVE_BITS: Tuple[Tuple[int, str], ...] = (
    (0x1, "UNDERVOLTAGE_NOW"),
    (0x2, "ARM_FREQ_CAPPED_NOW"),
    (0x4, "THROTTLED_NOW"),
    (0x8, "SOFT_TEMP_LIMIT_NOW"),
)

_THROTTLED_HISTORY_BITS: Tuple[Tuple[int, str], ...] = (
    (0x10000, "UNDERVOLTAGE_OCCURRED"),
    (0x20000, "ARM_FREQ_CAPPED_OCCURRED"),
    (0x40000, "THROTTLING_OCCURRED"),
    (0x80000, "SOFT_TEMP_LIMIT_OCCURRED"),
)


def decode_rpi_throttled(hex_str: str) -> Dict[str, Any]:
    """
    Raspberry Pi `vcgencmd get_throttled` hex çıktısını ayrıştırır.
    Örn: 'throttled=0x0' veya '0x50005'.
    """
    cleaned = str(hex_str).strip()
    if "=" in cleaned:
        cleaned = cleaned.split("=", 1)[1].strip()
    try:
        value = int(cleaned, 16) if cleaned.lower().startswith("0x") else int(cleaned, 16)
    except ValueError:
        return {
            "raw_hex": hex_str,
            "is_healthy": False,
            "active_flags": ["PARSE_ERROR"],
            "history_flags": [],
        }

    active_flags = [name for mask, name in _THROTTLED_ACTIVE_BITS if (value & mask) != 0]
    history_flags = [name for mask, name in _THROTTLED_HISTORY_BITS if (value & mask) != 0]
    return {
        "raw_hex": hex(value),
        "is_healthy": value == 0,
        "active_flags": active_flags,
        "history_flags": history_flags,
    }


def _compute_stats(values: Sequence[float]) -> Dict[str, float]:
    """Ortalama, P95 ve maksimum istatistiklerini hesaplar."""
    if not values:
        return {"avg": 0.0, "p95": 0.0, "max": 0.0, "count": 0}
    sorted_vals = sorted(float(v) for v in values)
    n = len(sorted_vals)
    avg = sum(sorted_vals) / n
    p95_idx = min(n - 1, max(0, math.ceil(0.95 * n) - 1))
    return {
        "avg": round(avg, 4),
        "p95": round(sorted_vals[p95_idx], 4),
        "max": round(sorted_vals[-1], 4),
        "count": n,
    }


def _avg_hz_from_dt_ms(dt_samples: Sequence[float]) -> float:
    if not dt_samples:
        return 0.0
    avg_dt = sum(dt_samples) / len(dt_samples)
    if avg_dt <= 0.0:
        return 0.0
    return round(1000.0 / avg_dt, 2)


def _detect_platform() -> Tuple[str, bool]:
    """Çalışılan donanım platformunu ve Raspberry Pi olup olmadığını algılar."""
    for model_path in (
        Path("/proc/device-tree/model"),
        Path("/sys/firmware/devicetree/base/model"),
    ):
        try:
            if model_path.exists():
                model_str = model_path.read_text(encoding="utf-8", errors="ignore").replace("\x00", "").strip()
                if model_str:
                    return model_str, ("raspberry pi" in model_str.lower())
        except OSError:
            pass

    sys_name = platform.system() or "UnknownOS"
    machine = platform.machine() or "UnknownArch"
    proc_name = platform.processor().strip()
    tag = f"{sys_name} {machine}"
    if proc_name and proc_name != machine:
        tag = f"{tag} ({proc_name})"
    return tag, False


def _subprocess_kwargs() -> Dict[str, Any]:
    kwargs: Dict[str, Any] = {"capture_output": True, "text": True}
    creation_flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
    if creation_flags:
        kwargs["creationflags"] = creation_flags
    return kwargs


class _WindowsMemoryStatusEx(ctypes.Structure):
    _fields_ = [
        ("dwLength", ctypes.c_ulong),
        ("dwMemoryLoad", ctypes.c_ulong),
        ("ullTotalPhys", ctypes.c_ulonglong),
        ("ullAvailPhys", ctypes.c_ulonglong),
        ("ullTotalPageFile", ctypes.c_ulonglong),
        ("ullAvailPageFile", ctypes.c_ulonglong),
        ("ullTotalVirtual", ctypes.c_ulonglong),
        ("ullAvailVirtual", ctypes.c_ulonglong),
        ("sullAvailExtendedVirtual", ctypes.c_ulonglong),
    ]


class _WindowsProcessMemoryCounters(ctypes.Structure):
    _fields_ = [
        ("cb", ctypes.c_ulong),
        ("PageFaultCount", ctypes.c_ulong),
        ("PeakWorkingSetSize", ctypes.c_size_t),
        ("WorkingSetSize", ctypes.c_size_t),
        ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
        ("QuotaPagedPoolUsage", ctypes.c_size_t),
        ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
        ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
        ("PagefileUsage", ctypes.c_size_t),
        ("PeakPagefileUsage", ctypes.c_size_t),
    ]


class SystemPerformanceMonitor:
    """
    Pub/Sub hattındaki frekansları, işlem sürelerini, uçtan uca gecikmeleri ve
    CPU/RAM/GPU/Raspberry Pi sağlık metriklerini gerçek zamanlı izleyen sınıf.
    """

    def __init__(
        self,
        bus: PubSubBus,
        rate_controller: Optional[Any] = None,
        rate_hz: float = 2.0,
        resource_sample_interval_ms: float = 1000.0,
        enable_gpu_probe: bool = True,
    ) -> None:
        self.bus = bus
        self.rate_controller = rate_controller
        self._rate_hz = max(0.5, float(rate_hz))
        self._period_ms = 1000.0 / self._rate_hz
        self._resource_interval_ms = max(250.0, float(resource_sample_interval_ms))
        self._enable_gpu_probe = bool(enable_gpu_probe)

        self._lock = threading.RLock()
        self.platform_tag, self.is_raspberry_pi = _detect_platform()
        self._has_vcgencmd = shutil.which("vcgencmd") is not None
        self._nvidia_smi_path = shutil.which("nvidia-smi")

        # Süreç CPU/RAM izleme başlatma (psutil varsa ilk warm-up okumasını al)
        self._psutil_proc = psutil.Process(os.getpid()) if (HAS_PSUTIL and psutil is not None) else None
        if self._psutil_proc is not None:
            try:
                self._psutil_proc.cpu_percent(interval=None)
                psutil.cpu_percent(interval=None)
            except Exception:
                pass
        self._prev_proc_time_s = time.process_time()
        self._prev_wall_time_s = time.perf_counter()

        # Önbellekli donanım kaynak değerleri
        self._last_resource_sample_ms: float = -1e9
        self._last_publish_ms: float = -1e9
        self._cpu_process_pct: float = 0.0
        self._cpu_system_pct: float = 0.0
        self._cpu_temp_c: Optional[float] = None
        self._rpi_throttled_hex: str = "N/A"
        self._ram_rss_mb: float = 0.0
        self._peak_ram_rss_mb: float = 0.0
        self._ram_system_pct: float = 0.0
        self._gpu_util_pct: Optional[float] = None
        self._gpu_mem_mb: Optional[float] = None
        self._gpu_backend: str = "CPU-Only"
        self._gpu_probe_inflight: bool = False

        # Yüksek çözünürlüklü gecikme ve frekans tamponları
        self._cam_ingest_ns: Dict[float, int] = {}
        self._cam_proc_by_ts: Dict[float, float] = {}

        self._last_bundle_ts_ms: Optional[float] = None
        self._last_bundle_mode: Optional[bool] = None
        self._last_motor_ts_ms: Optional[float] = None
        self._last_motor_mode: Optional[bool] = None

        self._standby_sensor_dt_ms: Deque[float] = deque(maxlen=512)
        self._active_sensor_dt_ms: Deque[float] = deque(maxlen=1024)
        self._standby_motor_dt_ms: Deque[float] = deque(maxlen=512)
        self._active_motor_dt_ms: Deque[float] = deque(maxlen=1536)

        self._frame_proc_ms: Deque[float] = deque(maxlen=1024)
        self._standby_frame_proc_ms: Deque[float] = deque(maxlen=512)
        self._active_frame_proc_ms: Deque[float] = deque(maxlen=1024)

        self._e2e_cmd_ms: Deque[float] = deque(maxlen=1024)
        self._standby_e2e_cmd_ms: Deque[float] = deque(maxlen=512)
        self._active_e2e_cmd_ms: Deque[float] = deque(maxlen=1024)

        self._telemetry_ms: Deque[float] = deque(maxlen=1024)
        self._standby_telemetry_ms: Deque[float] = deque(maxlen=512)
        self._active_telemetry_ms: Deque[float] = deque(maxlen=1024)

        self._standby_cpu_samples: Deque[float] = deque(maxlen=256)
        self._active_cpu_samples: Deque[float] = deque(maxlen=256)
        self._standby_ram_samples: Deque[float] = deque(maxlen=256)
        self._active_ram_samples: Deque[float] = deque(maxlen=256)

        self._last_health_msg: Optional[SystemHealthMsg] = None

        # Veri yolu abonelikleri
        self.bus.subscribe(Topics.SENSOR_CAMERA, self._on_camera)
        self.bus.subscribe(Topics.SENSOR_MOTORS, self._on_motors)
        self.bus.subscribe(Topics.SYNCED_BUNDLE, self._on_synced_bundle)
        self.bus.subscribe(Topics.FINAL_PIXHAWK_CMD, self._on_final_command)
        self.bus.subscribe(Topics.TELEMETRY_BATTERY, self._on_async_telemetry)
        self.bus.subscribe(Topics.SAFETY_EVENTS, self._on_async_telemetry)

    def _is_active_mode(self) -> bool:
        if self.rate_controller is not None:
            return bool(getattr(self.rate_controller, "is_active_mode", False))
        return True

    def _on_camera(self, msg: CameraFrameMsg) -> None:
        ingest_ns = time.perf_counter_ns()
        with self._lock:
            self._cam_ingest_ns[msg.timestamp_ms] = ingest_ns
            self._cam_proc_by_ts[msg.timestamp_ms] = float(msg.processing_time_ms)
            while len(self._cam_ingest_ns) > 128:
                oldest_key = next(iter(self._cam_ingest_ns))
                self._cam_ingest_ns.pop(oldest_key, None)
                self._cam_proc_by_ts.pop(oldest_key, None)

    def _on_motors(self, msg: MotorPowerStateMsg) -> None:
        is_active = self._is_active_mode()
        with self._lock:
            if self._last_motor_ts_ms is not None and self._last_motor_mode == is_active:
                dt_ms = msg.timestamp_ms - self._last_motor_ts_ms
                if 0.5 <= dt_ms <= 250.0:
                    if is_active:
                        self._active_motor_dt_ms.append(dt_ms)
                    else:
                        self._standby_motor_dt_ms.append(dt_ms)
            self._last_motor_ts_ms = msg.timestamp_ms
            self._last_motor_mode = is_active

    def _on_synced_bundle(self, bundle: SyncedSensorBundle) -> None:
        now_ns = time.perf_counter_ns()
        is_active = self._is_active_mode()
        with self._lock:
            if self._last_bundle_ts_ms is not None and self._last_bundle_mode == is_active:
                dt_ms = bundle.sync_timestamp_ms - self._last_bundle_ts_ms
                if 0.5 <= dt_ms <= 250.0:
                    if is_active:
                        self._active_sensor_dt_ms.append(dt_ms)
                    else:
                        self._standby_sensor_dt_ms.append(dt_ms)
            self._last_bundle_ts_ms = bundle.sync_timestamp_ms
            self._last_bundle_mode = is_active

            frame_total_ms = max(0.0, (now_ns - bundle.camera.capture_perf_ns) / 1e6)
            bus_tf_ms = max(0.0, frame_total_ms - float(bundle.camera.processing_time_ms))

            self._frame_proc_ms.append(frame_total_ms)
            self._telemetry_ms.append(bus_tf_ms)
            if is_active:
                self._active_frame_proc_ms.append(frame_total_ms)
                self._active_telemetry_ms.append(bus_tf_ms)
            else:
                self._standby_frame_proc_ms.append(frame_total_ms)
                self._standby_telemetry_ms.append(bus_tf_ms)

    def _on_final_command(self, cmd: FinalFlightCommandMsg) -> None:
        now_ns = time.perf_counter_ns()
        cap_ns = cmd.source_capture_ns
        if cap_ns is None:
            return
        is_active = self._is_active_mode()
        with self._lock:
            e2e_ms = max(0.0, (now_ns - cap_ns) / 1e6)
            self._e2e_cmd_ms.append(e2e_ms)
            if is_active:
                self._active_e2e_cmd_ms.append(e2e_ms)
            else:
                self._standby_e2e_cmd_ms.append(e2e_ms)

    def _on_async_telemetry(self, msg: Any) -> None:
        if not hasattr(msg, "timestamp_ms"):
            return
        delivery_ms = now_ms() - float(getattr(msg, "timestamp_ms"))
        if 0.0 <= delivery_ms <= 250.0:
            is_active = self._is_active_mode()
            with self._lock:
                self._telemetry_ms.append(delivery_ms)
                if is_active:
                    self._active_telemetry_ms.append(delivery_ms)
                else:
                    self._standby_telemetry_ms.append(delivery_ms)

    def _read_cpu_ram_fallback(self) -> Tuple[float, float, float, float]:
        """psutil yoksa stdlib /proc veya Windows API üzerinden CPU & RAM okur."""
        now_wall = time.perf_counter()
        now_proc = time.process_time()
        dt_wall = max(1e-6, now_wall - self._prev_wall_time_s)
        dt_proc = max(0.0, now_proc - self._prev_proc_time_s)
        self._prev_wall_time_s = now_wall
        self._prev_proc_time_s = now_proc

        cpu_count = max(1, os.cpu_count() or 1)
        proc_cpu_pct = min(100.0, (dt_proc / dt_wall) * 100.0 / cpu_count)
        sys_cpu_pct = proc_cpu_pct
        rss_mb = 0.0
        sys_ram_pct = 0.0

        if os.name == "nt":
            try:
                mem_status = _WindowsMemoryStatusEx()
                mem_status.dwLength = ctypes.sizeof(_WindowsMemoryStatusEx)
                if ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(mem_status)):
                    sys_ram_pct = float(mem_status.dwMemoryLoad)

                pmc = _WindowsProcessMemoryCounters()
                pmc.cb = ctypes.sizeof(_WindowsProcessMemoryCounters)
                h_proc = ctypes.windll.kernel32.GetCurrentProcess()
                if ctypes.windll.psapi.GetProcessMemoryInfo(h_proc, ctypes.byref(pmc), pmc.cb):
                    rss_mb = float(pmc.WorkingSetSize) / (1024.0 * 1024.0)
            except Exception:
                pass
        else:
            try:
                status_text = Path("/proc/self/status").read_text(encoding="utf-8", errors="ignore")
                match = re.search(r"VmRSS:\s+(\d+)\s+kB", status_text)
                if match:
                    rss_mb = float(match.group(1)) / 1024.0
            except OSError:
                pass
            try:
                meminfo = Path("/proc/meminfo").read_text(encoding="utf-8", errors="ignore")
                tot = re.search(r"MemTotal:\s+(\d+)\s+kB", meminfo)
                avail = re.search(r"MemAvailable:\s+(\d+)\s+kB", meminfo)
                if tot and avail and int(tot.group(1)) > 0:
                    total_kb = float(tot.group(1))
                    avail_kb = float(avail.group(1))
                    sys_ram_pct = ((total_kb - avail_kb) / total_kb) * 100.0
            except OSError:
                pass

        return proc_cpu_pct, sys_cpu_pct, rss_mb, sys_ram_pct

    def _read_thermal_and_gpu(self) -> Tuple[Optional[float], str, Optional[float], Optional[float], str]:
        """SoC sıcaklığı, Raspberry Pi throttle durumu ve GPU kullanım/belleğini okur."""
        temp_c: Optional[float] = None
        throttled_hex = "N/A"
        gpu_util: Optional[float] = None
        gpu_mem: Optional[float] = None
        gpu_backend = "CPU-Only"

        # 1. Linux sysfs termal sensörü (hızlı, alt süreç gerektirmez)
        thermal_path = Path("/sys/class/thermal/thermal_zone0/temp")
        try:
            if thermal_path.exists():
                temp_c = round(float(thermal_path.read_text(encoding="utf-8").strip()) / 1000.0, 1)
        except (OSError, ValueError):
            pass

        if not self._enable_gpu_probe:
            return temp_c, throttled_hex, gpu_util, gpu_mem, gpu_backend

        # 2. Raspberry Pi vcgencmd
        if self._has_vcgencmd:
            gpu_backend = "VideoCore-VI"
            try:
                res_thr = subprocess.run(
                    ["vcgencmd", "get_throttled"], timeout=0.25, **_subprocess_kwargs()
                )
                if res_thr.returncode == 0 and res_thr.stdout:
                    decoded = decode_rpi_throttled(res_thr.stdout)
                    throttled_hex = str(decoded["raw_hex"])
            except Exception:
                pass

            if temp_c is None:
                try:
                    res_tmp = subprocess.run(
                        ["vcgencmd", "measure_temp"], timeout=0.25, **_subprocess_kwargs()
                    )
                    match = re.search(r"temp=([0-9.]+)", res_tmp.stdout or "")
                    if match:
                        temp_c = round(float(match.group(1)), 1)
                except Exception:
                    pass

            try:
                res_gpu = subprocess.run(
                    ["vcgencmd", "get_mem", "gpu"], timeout=0.25, **_subprocess_kwargs()
                )
                match = re.search(r"gpu=([0-9.]+)M", res_gpu.stdout or "")
                if match:
                    gpu_mem = round(float(match.group(1)), 1)
            except Exception:
                pass

            return temp_c, throttled_hex, gpu_util, gpu_mem, gpu_backend

        # 3. NVIDIA Jetson iGPU yükü
        jetson_gpu = Path("/sys/devices/gpu.0/load")
        try:
            if jetson_gpu.exists():
                gpu_util = round(float(jetson_gpu.read_text(encoding="utf-8").strip()) / 10.0, 1)
                gpu_backend = "Jetson-iGPU"
                return temp_c, throttled_hex, gpu_util, gpu_mem, gpu_backend
        except (OSError, ValueError):
            pass

        # 4. Masaüstü / Laptop NVIDIA GPU (nvidia-smi)
        if self._nvidia_smi_path:
            try:
                res = subprocess.run(
                    [
                        self._nvidia_smi_path,
                        "--query-gpu=utilization.gpu,memory.used,name",
                        "--format=csv,noheader,nounits",
                    ],
                    timeout=0.35,
                    **_subprocess_kwargs(),
                )
                if res.returncode == 0 and res.stdout.strip():
                    first_line = res.stdout.strip().splitlines()[0]
                    parts = [p.strip() for p in first_line.split(",")]
                    if len(parts) >= 3:
                        gpu_util = round(float(parts[0]), 1)
                        gpu_mem = round(float(parts[1]), 1)
                        gpu_backend = parts[2]
            except Exception:
                pass

        return temp_c, throttled_hex, gpu_util, gpu_mem, gpu_backend

    def _refresh_thermal_and_gpu_worker(self) -> None:
        try:
            temp_c, thr_hex, gpu_util, gpu_mem, gpu_backend = self._read_thermal_and_gpu()
            with self._lock:
                self._cpu_temp_c = temp_c
                self._rpi_throttled_hex = thr_hex
                self._gpu_util_pct = gpu_util
                self._gpu_mem_mb = gpu_mem
                self._gpu_backend = gpu_backend
        finally:
            with self._lock:
                self._gpu_probe_inflight = False

    def sample_resources(
        self,
        current_ms: Optional[float] = None,
        force: bool = False,
        sync_gpu: bool = False,
    ) -> None:
        """CPU, RAM, GPU ve sıcaklık değerlerini önbellekli (<= 1 Hz) günceller."""
        ts = now_ms() if current_ms is None else float(current_ms)
        with self._lock:
            if not force and (ts - self._last_resource_sample_ms) < self._resource_interval_ms:
                return
            self._last_resource_sample_ms = ts

        if self._psutil_proc is not None and psutil is not None:
            try:
                cpu_count = max(1, psutil.cpu_count(logical=True) or 1)
                proc_cpu = min(100.0, float(self._psutil_proc.cpu_percent(interval=None)) / cpu_count)
                sys_cpu = float(psutil.cpu_percent(interval=None))
                rss_mb = float(self._psutil_proc.memory_info().rss) / (1024.0 * 1024.0)
                sys_ram_pct = float(psutil.virtual_memory().percent)
            except Exception:
                proc_cpu, sys_cpu, rss_mb, sys_ram_pct = self._read_cpu_ram_fallback()
        else:
            proc_cpu, sys_cpu, rss_mb, sys_ram_pct = self._read_cpu_ram_fallback()

        if sync_gpu:
            temp_c, thr_hex, gpu_util, gpu_mem, gpu_backend = self._read_thermal_and_gpu()
            with self._lock:
                self._cpu_temp_c = temp_c
                self._rpi_throttled_hex = thr_hex
                self._gpu_util_pct = gpu_util
                self._gpu_mem_mb = gpu_mem
                self._gpu_backend = gpu_backend
        else:
            should_spawn = False
            with self._lock:
                if not self._gpu_probe_inflight:
                    self._gpu_probe_inflight = True
                    should_spawn = True
            if should_spawn:
                threading.Thread(
                    target=self._refresh_thermal_and_gpu_worker,
                    name="GokayGpuProbeThread",
                    daemon=True,
                ).start()

        is_active = self._is_active_mode()

        with self._lock:
            self._cpu_process_pct = round(proc_cpu, 2)
            self._cpu_system_pct = round(sys_cpu, 2)
            self._ram_rss_mb = round(rss_mb, 2)
            self._peak_ram_rss_mb = round(max(self._peak_ram_rss_mb, rss_mb), 2)
            self._ram_system_pct = round(sys_ram_pct, 1)

            if is_active:
                self._active_cpu_samples.append(self._cpu_process_pct)
                self._active_ram_samples.append(self._ram_rss_mb)
            else:
                self._standby_cpu_samples.append(self._cpu_process_pct)
                self._standby_ram_samples.append(self._ram_rss_mb)

    def publish_once(self, timestamp_ms: Optional[float] = None) -> SystemHealthMsg:
        """Anlık performans ve kaynak kullanım özetini Topics.TELEMETRY_SYSTEM_HEALTH'e basar."""
        ts = now_ms() if timestamp_ms is None else float(timestamp_ms)
        first_sample = self._last_resource_sample_ms < 0
        self.sample_resources(current_ms=ts, force=first_sample, sync_gpu=first_sample)

        is_active = self._is_active_mode()
        with self._lock:
            sensor_hz = _avg_hz_from_dt_ms(
                self._active_sensor_dt_ms if is_active else self._standby_sensor_dt_ms
            )
            motor_hz = _avg_hz_from_dt_ms(
                self._active_motor_dt_ms if is_active else self._standby_motor_dt_ms
            )
            frame_stats = _compute_stats(self._frame_proc_ms)
            e2e_stats = _compute_stats(self._e2e_cmd_ms)
            tel_stats = _compute_stats(self._telemetry_ms)

            msg = SystemHealthMsg(
                timestamp_ms=ts,
                platform_tag=self.platform_tag,
                is_raspberry_pi=self.is_raspberry_pi,
                rate_mode="ACTIVE_30_50HZ" if is_active else "STANDBY_5HZ",
                achieved_sensor_hz=sensor_hz,
                achieved_motor_hz=motor_hz,
                cpu_process_pct=self._cpu_process_pct,
                cpu_system_pct=self._cpu_system_pct,
                cpu_temp_c=self._cpu_temp_c,
                rpi_throttled_hex=self._rpi_throttled_hex,
                ram_rss_mb=self._ram_rss_mb,
                ram_system_pct=self._ram_system_pct,
                gpu_util_pct=self._gpu_util_pct,
                gpu_mem_mb=self._gpu_mem_mb,
                gpu_backend=self._gpu_backend,
                frame_proc_avg_ms=frame_stats["avg"],
                frame_proc_p95_ms=frame_stats["p95"],
                e2e_cmd_avg_ms=e2e_stats["avg"],
                e2e_cmd_p95_ms=e2e_stats["p95"],
                e2e_cmd_max_ms=e2e_stats["max"],
                telemetry_avg_ms=tel_stats["avg"],
                telemetry_p95_ms=tel_stats["p95"],
            )
            self._last_publish_ms = ts
            self._last_health_msg = msg

        self.bus.publish(Topics.TELEMETRY_SYSTEM_HEALTH, msg)
        return msg

    def step_if_due(self, current_ms: Optional[float] = None) -> Optional[SystemHealthMsg]:
        """Periyodu dolduğunda SystemHealthMsg yayınlar."""
        ts = now_ms() if current_ms is None else float(current_ms)
        if (ts - self._last_publish_ms) >= self._period_ms:
            return self.publish_once(timestamp_ms=ts)
        return None

    def get_summary(self, sql_logger: Optional[Any] = None) -> Dict[str, Any]:
        """Mod kırılımlı kapsamlı performans, frekans ve gecikme özet sözlüğü döndürür."""
        self.sample_resources(force=True, sync_gpu=True)
        with self._lock:
            queue_lat = (
                round(float(getattr(sql_logger, "last_queue_latency_ms", 0.0)), 4)
                if sql_logger is not None
                else 0.0
            )
            standby_cpu_avg = (
                round(sum(self._standby_cpu_samples) / len(self._standby_cpu_samples), 2)
                if self._standby_cpu_samples
                else self._cpu_process_pct
            )
            active_cpu_avg = (
                round(sum(self._active_cpu_samples) / len(self._active_cpu_samples), 2)
                if self._active_cpu_samples
                else self._cpu_process_pct
            )
            standby_ram_avg = (
                round(sum(self._standby_ram_samples) / len(self._standby_ram_samples), 2)
                if self._standby_ram_samples
                else self._ram_rss_mb
            )
            active_ram_avg = (
                round(sum(self._active_ram_samples) / len(self._active_ram_samples), 2)
                if self._active_ram_samples
                else self._ram_rss_mb
            )

            return {
                "platform_tag": self.platform_tag,
                "is_raspberry_pi": self.is_raspberry_pi,
                "gpu_backend": self._gpu_backend,
                "gpu_util_pct": self._gpu_util_pct,
                "gpu_mem_mb": self._gpu_mem_mb,
                "cpu_process_pct": self._cpu_process_pct,
                "cpu_system_pct": self._cpu_system_pct,
                "cpu_temp_c": self._cpu_temp_c,
                "rpi_throttled_hex": self._rpi_throttled_hex,
                "ram_rss_mb": self._ram_rss_mb,
                "peak_ram_rss_mb": self._peak_ram_rss_mb,
                "ram_system_pct": self._ram_system_pct,
                "sql_queue_latency_ms": queue_lat,
                "frame_proc": _compute_stats(self._frame_proc_ms),
                "e2e_cmd": _compute_stats(self._e2e_cmd_ms),
                "telemetry": _compute_stats(self._telemetry_ms),
                "standby_5hz": {
                    "achieved_sensor_hz": _avg_hz_from_dt_ms(self._standby_sensor_dt_ms),
                    "achieved_motor_hz": _avg_hz_from_dt_ms(self._standby_motor_dt_ms),
                    "cpu_process_pct": standby_cpu_avg,
                    "ram_rss_mb": standby_ram_avg,
                    "frame_proc": _compute_stats(self._standby_frame_proc_ms),
                    "e2e_cmd": _compute_stats(self._standby_e2e_cmd_ms),
                    "telemetry": _compute_stats(self._standby_telemetry_ms),
                },
                "active_30_50hz": {
                    "achieved_sensor_hz": _avg_hz_from_dt_ms(self._active_sensor_dt_ms),
                    "achieved_motor_hz": _avg_hz_from_dt_ms(self._active_motor_dt_ms),
                    "cpu_process_pct": active_cpu_avg,
                    "ram_rss_mb": active_ram_avg,
                    "frame_proc": _compute_stats(self._active_frame_proc_ms),
                    "e2e_cmd": _compute_stats(self._active_e2e_cmd_ms),
                    "telemetry": _compute_stats(self._active_telemetry_ms),
                },
            }

    @property
    def last_health_msg(self) -> Optional[SystemHealthMsg]:
        with self._lock:
            return self._last_health_msg
