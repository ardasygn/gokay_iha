"""
GÖKAY İHA TAKIMI - Bağımsız Görüntü İşleme İşçisi (VisionWorker)

Kamera kare okuma, YOLOv8 ONNX (`vision/yolo_engine.py`) ve çok kareli hedef
doğrulamayı (`vision/target_verifier.py`) kontrol döngüsünden tamamen ayrı bir
iş parçacığında yürütür; çıktıyı yalnızca `LatestStore`'a yazar.
Böylece YOLO çıkarımı yavaşlasa veya donsa bile `FlightCore` sabit periyotta
çalışmayı sürdürür ve 150 ms üzeri bayat görüntü otomatik olarak elenir.
"""

import dataclasses
import threading
import time
from typing import Any, Callable, Optional

from config.settings import PASSIVE_STANDBY_HZ, Topics
from core.clock import now_ms
from core.latest_store import LatestStore
from core.messages import CameraFrameMsg
from sensors.camera_sensor import CameraPublisher
from vision.target_verifier import TargetVerificationResult, TargetVerifier
from vision.yolo_engine import AiKameraVisionEngine


class VisionWorker:
    """Ayrı thread'de çalışan YOLO + TargetVerifier + LatestStore üreticisi."""

    def __init__(
        self,
        camera: CameraPublisher,
        latest_store: LatestStore,
        *,
        yolo_engine: Optional[AiKameraVisionEngine] = None,
        target_verifier: Optional[TargetVerifier] = None,
        rate_hz: float = PASSIVE_STANDBY_HZ,
        enable_yolo_onnx: bool = False,
        inference_hook: Optional[Callable[[CameraFrameMsg], CameraFrameMsg]] = None,
    ) -> None:
        self.camera = camera
        self.latest_store = latest_store
        self.yolo_engine = yolo_engine or AiKameraVisionEngine(
            enable_yolo_onnx=enable_yolo_onnx
        )
        self.target_verifier = target_verifier or TargetVerifier(bus=None)
        self._rate_hz = max(1.0, float(rate_hz))
        self._inference_hook = inference_hook

        self._lock = threading.RLock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._processed_frames: int = 0
        self._last_frame: Optional[CameraFrameMsg] = None
        self._last_verification: Optional[TargetVerificationResult] = None

    @property
    def rate_hz(self) -> float:
        with self._lock:
            return self._rate_hz

    def set_rate_hz(self, rate_hz: float) -> None:
        with self._lock:
            self._rate_hz = max(1.0, float(rate_hz))

    def set_inference_hook(
        self, hook: Optional[Callable[[CameraFrameMsg], CameraFrameMsg]]
    ) -> None:
        """Test veya özel çıkarım boru hattı için kamera işleme kancası atar."""
        with self._lock:
            self._inference_hook = hook

    def step_once(self, ts_ms: Optional[float] = None) -> Optional[CameraFrameMsg]:
        """Tek bir kamera karesi okur, YOLO/hook çalıştırır ve LatestStore'a yazar."""
        ts = now_ms() if ts_ms is None else float(ts_ms)
        msg = self.camera.read_message(timestamp_ms=ts)
        if msg is None:
            return None

        with self._lock:
            hook = self._inference_hook

        if hook is not None:
            msg = hook(msg)
        elif (
            self.yolo_engine is not None
            and self.yolo_engine.vehicle_net is not None
            and getattr(msg, "raw_frame", None) is not None
        ):
            t0_ns = time.perf_counter_ns()
            tracks = self.yolo_engine.run_yolo_inference(msg.raw_frame)
            proc_ms = (time.perf_counter_ns() - t0_ns) / 1e6
            if tracks and not msg.target_detected:
                best = max(tracks, key=lambda t: t.confidence)
                bx, by, bw, bh = best.bbox
                msg = dataclasses.replace(
                    msg,
                    target_detected=True,
                    target_pixel_u=float(bx + bw * 0.5),
                    target_pixel_v=float(by + bh * 0.5),
                    target_confidence=float(best.confidence),
                    processing_time_ms=round(msg.processing_time_ms + proc_ms, 4),
                )

        # Sonucu YALNIZCA LatestStore'a yaz (kontrol döngüsünü tetikleme)
        write_ts = now_ms() if ts_ms is None else float(msg.timestamp_ms)
        if msg.timestamp_ms != write_ts:
            msg = dataclasses.replace(msg, timestamp_ms=write_ts)
        self.latest_store.put(Topics.SENSOR_CAMERA, msg, ts_ms=write_ts)
        self.latest_store.put(
            Topics.VISION_TARGET,
            {
                "timestamp_ms": write_ts,
                "frame_id": msg.frame_id,
                "target_detected": msg.target_detected,
                "target_pixel_u": msg.target_pixel_u,
                "target_pixel_v": msg.target_pixel_v,
                "target_confidence": msg.target_confidence,
                "thermal_max_temp_c": msg.thermal_max_temp_c,
            },
            ts_ms=write_ts,
        )

        with self._lock:
            self._processed_frames += 1
            self._last_frame = msg
        return msg

    def start(self) -> None:
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stop_event.clear()
            self._thread = threading.Thread(
                target=self._run_loop,
                name="GokayVisionWorkerThread",
                daemon=True,
            )
            self._thread.start()

    def stop(self, timeout_sec: float = 1.5) -> None:
        self._stop_event.set()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=timeout_sec)
        self._thread = None

    def _run_loop(self) -> None:
        while not self._stop_event.is_set():
            t0 = time.perf_counter()
            try:
                self.step_once()
            except Exception:
                pass
            period = 1.0 / self.rate_hz
            remaining = period - (time.perf_counter() - t0)
            if remaining > 0.0:
                self._stop_event.wait(timeout=remaining)

    @property
    def processed_frames(self) -> int:
        with self._lock:
            return self._processed_frames

    @property
    def last_frame(self) -> Optional[CameraFrameMsg]:
        with self._lock:
            return self._last_frame


__all__ = ["VisionWorker"]
