"""
GÖKAY İHA TAKIMI - Dinamik Öncelik ve Çarpan Tabanlı Komut Hakemi (CommandArbiter)
Topics.DENSITY_FILTERED_OUTPUT üzerinden gelen filtrelenmiş algoritma çıktılarını toplar:
  - effective_score = base_score * dynamic_multiplier
  - Tüm aktif kaynakları öncelik ağırlıklarıyla birleştirir
  - En düşük braking_damping_factor (frenleme çarpanı α ∈ [0.0, 1.0]) değerini uygular.
Böylece Pilot (100 öncelik) komut verse bile çarpışma sınırında (öncelik 80 -> 100, α -> 0.0)
drone kademeli olarak yavaşlar ve tamamen durur.
"""

import threading
from typing import Callable, Dict, Optional

from config.settings import DENSITY_WINDOW_MS, Topics
from core.clock import now_ms
from core.messages import AlgorithmOutputMsg, FinalFlightCommandMsg, MissionPhase
from core.pubsub import PubSubBus


class CommandArbiter:
    """
    Öncelik ve çarpan ağırlıklı komut hakemi.
    Üretilen FinalFlightCommandMsg paketini (varsa SafetyInterlock onayından geçirerek)
    Topics.FINAL_PIXHAWK_CMD topiğine yayınlar.
    """

    def __init__(
        self,
        bus: PubSubBus,
        active_timeout_ms: float = DENSITY_WINDOW_MS * 1.5,
        mission_phase: MissionPhase = MissionPhase.CRUISE_TO_TARGET,
        safety_filter_fn: Optional[Callable[[FinalFlightCommandMsg], FinalFlightCommandMsg]] = None,
    ) -> None:
        self.bus = bus
        self.active_timeout_ms = max(50.0, float(active_timeout_ms))
        self.mission_phase: MissionPhase = mission_phase
        self._safety_filter_fn = safety_filter_fn

        self._active_inputs: Dict[str, AlgorithmOutputMsg] = {}
        self._last_final_cmd: Optional[FinalFlightCommandMsg] = None
        self._lock = threading.RLock()

        self.bus.subscribe(Topics.DENSITY_FILTERED_OUTPUT, self._on_filtered_output)

    def set_safety_filter(
        self, safety_filter_fn: Callable[[FinalFlightCommandMsg], FinalFlightCommandMsg]
    ) -> None:
        """
        Adım 5'teki SafetyInterlock ve Watchdog doğrulayıcısını hakem çıkışına bağlar.
        """
        with self._lock:
            self._safety_filter_fn = safety_filter_fn

    def set_mission_phase(self, phase: MissionPhase) -> None:
        """Görev durum makinesi (FSM) aşamasını günceller."""
        with self._lock:
            self.mission_phase = phase

    def _purge_stale_inputs(self, current_ts_ms: float) -> None:
        """Zaman aşımına uğramış algoritma girdilerini temizler."""
        cutoff = current_ts_ms - self.active_timeout_ms
        stale_keys = [
            src for src, msg in self._active_inputs.items() if msg.timestamp_ms < cutoff
        ]
        for key in stale_keys:
            del self._active_inputs[key]

    def _on_filtered_output(self, msg: AlgorithmOutputMsg) -> None:
        """
        Yoğunluk filtresinden çıkan komutu alır, aktif kaynaklarla ağırlıklı olarak
        birleştirir ve FinalFlightCommandMsg üretir.
        """
        with self._lock:
            current_ts = max(now_ms(), msg.timestamp_ms)
            self._purge_stale_inputs(current_ts)
            self._active_inputs[msg.source_name] = msg
            final_cmd = self._compute_arbitrated_command(current_ts)
            if self._safety_filter_fn is not None:
                final_cmd = self._safety_filter_fn(final_cmd)
            self._last_final_cmd = final_cmd

        # Kilit dışında yayınla
        self.bus.publish(Topics.FINAL_PIXHAWK_CMD, final_cmd)

    def evaluate_now(self, current_ts_ms: Optional[float] = None) -> FinalFlightCommandMsg:
        """
        Yeni mesaj gelmese bile (ör. Watchdog periyodik kontrolünde) o anki
        hakem çıktısını hesaplar ve yayınlar.
        """
        with self._lock:
            ts = now_ms() if current_ts_ms is None else current_ts_ms
            self._purge_stale_inputs(ts)
            final_cmd = self._compute_arbitrated_command(ts)
            if self._safety_filter_fn is not None:
                final_cmd = self._safety_filter_fn(final_cmd)
            self._last_final_cmd = final_cmd

        self.bus.publish(Topics.FINAL_PIXHAWK_CMD, final_cmd)
        return final_cmd

    def _compute_arbitrated_command(self, current_ts_ms: float) -> FinalFlightCommandMsg:
        """
        Aktif kaynakların effective_score = base_score * dynamic_multiplier ağırlıklı
        bileşkesini ve braking_damping_factor frenlemesini uygular.
        """
        # Yalnızca pozitif effective_score'a sahip aktif kaynakları hesaba kat
        valid_msgs = [
            m for m in self._active_inputs.values() if m.effective_score > 0.0
        ]

        if not valid_msgs:
            # Güvenli taraf (Fail-Safe): Aktif komut yoksa hızlar sıfır, kepçe kapalı
            return FinalFlightCommandMsg(
                timestamp_ms=current_ts_ms,
                dominant_source="NONE",
                combined_effective_score=0.0,
                applied_braking_factor=1.0,
                vx_mps=0.0,
                vy_mps=0.0,
                vz_mps=0.0,
                yaw_rate_dps=0.0,
                ika_claw_open_approved=False,
                watchdog_tripped=False,
                mission_phase=self.mission_phase.value,
            )

        total_score: float = 0.0
        weighted_vx: float = 0.0
        weighted_vy: float = 0.0
        weighted_vz: float = 0.0
        weighted_yaw: float = 0.0
        min_braking_factor: float = 1.0
        dominant_msg: AlgorithmOutputMsg = valid_msgs[0]
        release_requested: bool = False

        for m in valid_msgs:
            eff_score = m.effective_score
            total_score += eff_score
            weighted_vx += eff_score * m.vx_mps
            weighted_vy += eff_score * m.vy_mps
            weighted_vz += eff_score * m.vz_mps
            weighted_yaw += eff_score * m.yaw_rate_dps

            # En sıkı (en düşük) frenleme çarpanını al (0.0 = Tam duruş)
            clamped_brake = max(0.0, min(1.0, m.braking_damping_factor))
            if clamped_brake < min_braking_factor:
                min_braking_factor = clamped_brake

            if eff_score >= dominant_msg.effective_score:
                dominant_msg = m

            if m.request_ika_release:
                release_requested = True

        inv_total = 1.0 / total_score if total_score > 0.0 else 0.0

        # Ağırlıklı hız ortalamasını frenleme çarpanı (min_braking_factor) ile sönümle
        final_vx = (weighted_vx * inv_total) * min_braking_factor
        final_vy = (weighted_vy * inv_total) * min_braking_factor
        final_vz = (weighted_vz * inv_total) * min_braking_factor
        final_yaw = (weighted_yaw * inv_total) * min_braking_factor

        latest_ts = max(m.timestamp_ms for m in valid_msgs)
        latest_capture_ns = max(
            (m.source_capture_ns for m in valid_msgs if m.source_capture_ns is not None),
            default=None,
        )

        # Not: SafetyInterlock devreye girene kadar (veya SafetyInterlock onayı yoksa)
        # kepçe açma talebi doğrudan onaylanmaz; _safety_filter_fn bağlıysa o karar verir,
        # bağlı değilse güvenli taraf olarak False tutulur (veya ham talep SafetyInterlock'a iletilir).
        return FinalFlightCommandMsg(
            timestamp_ms=current_ts_ms,
            dominant_source=dominant_msg.source_name,
            combined_effective_score=round(total_score, 3),
            applied_braking_factor=round(min_braking_factor, 4),
            vx_mps=round(final_vx, 4),
            vy_mps=round(final_vy, 4),
            vz_mps=round(final_vz, 4),
            yaw_rate_dps=round(final_yaw, 4),
            ika_claw_open_approved=release_requested if self._safety_filter_fn is not None else False,
            watchdog_tripped=False,
            mission_phase=self.mission_phase.value,
            source_sensor_ts_ms=latest_ts,
            source_capture_ns=latest_capture_ns,
        )

    @property
    def last_command(self) -> Optional[FinalFlightCommandMsg]:
        with self._lock:
            return self._last_final_cmd
