"""
GÖKAY İHA TAKIMI - 100 ms Kayan Pencere ve Yoğunluk Seçici (DensityConsensusFilter)
Abone algoritmalardan (Topics.ALGO_RAW_OUTPUT) gelen çıktıları son 100 ms (DENSITY_WINDOW_MS)
boyunca bellekte tutar, VELOCITY_BIN_WIDTH_MPS aralıklı histogram kümelemesi ile
en yoğun (baskın) kümenin ortalamasını seçer ve anlık sensör/görüntü sıçramalarını (outlier)
eleyerek Topics.DENSITY_FILTERED_OUTPUT topiğine yayınlar.
"""

import math
import threading
from collections import deque
from typing import Callable, Deque, Dict, List, Optional, Tuple

from config.settings import (
    DENSITY_WINDOW_MS,
    VELOCITY_BIN_WIDTH_MPS,
    Topics,
)
from core.clock import now_ms
from core.messages import AlgorithmOutputMsg
from core.pubsub import PubSubBus


class DensityConsensusFilter:
    """
    100 ms zaman penceresi içinde gelen komutları histogram kutularına (bin) ayırarak
    en yoğun kümeyi seçen gerçek zamanlı filtre.
    """

    def __init__(
        self,
        bus: PubSubBus,
        window_ms: float = DENSITY_WINDOW_MS,
        velocity_bin_width_mps: float = VELOCITY_BIN_WIDTH_MPS,
        yaw_bin_width_dps: float = 2.0,
    ) -> None:
        self.bus = bus
        self.window_ms = max(10.0, float(window_ms))
        self.velocity_bin_width_mps = max(0.01, float(velocity_bin_width_mps))
        self.yaw_bin_width_dps = max(0.1, float(yaw_bin_width_dps))

        # Her algoritma kaynağı (source_name) için ayrı 100ms dairesel tampon
        self._buffers: Dict[str, Deque[AlgorithmOutputMsg]] = {}
        self._lock = threading.RLock()
        self._filtered_count: int = 0

        self.bus.subscribe(Topics.ALGO_RAW_OUTPUT, self._on_raw_output)

    @staticmethod
    def _dominant_bin_mean(
        samples: Deque[AlgorithmOutputMsg],
        extractor: Callable[[AlgorithmOutputMsg], float],
        bin_width: float,
    ) -> float:
        """
        Verilen örnekleri bin_width genişlikli histogram kutularına ayırır.
        En fazla örnek içeren (en yoğun) kutudaki değerlerin aritmetik ortalamasını döndürür.
        Eşitlik durumunda en son gelen örneğe daha yakın olan kutuyu tercih eder.
        """
        n = len(samples)
        if n == 0:
            return 0.0
        if n == 1:
            return extractor(samples[0])

        inv_bin = 1.0 / bin_width
        # bin_index -> [count, sum_of_values, last_seen_order]
        bins: Dict[int, List[float]] = {}

        for idx, msg in enumerate(samples):
            val = extractor(msg)
            bin_idx = math.floor((val * inv_bin) + 0.5)
            entry = bins.get(bin_idx)
            if entry is None:
                bins[bin_idx] = [1.0, val, float(idx)]
            else:
                entry[0] += 1.0
                entry[1] += val
                entry[2] = float(idx)

        # En yüksek frekansa (count) sahip, eşitlikte en güncel (last_seen_order) kutuyu seç
        best_entry = max(bins.values(), key=lambda item: (item[0], item[2]))
        return best_entry[1] / best_entry[0]

    def _purge_expired(self, buf: Deque[AlgorithmOutputMsg], ref_ts_ms: float) -> None:
        """100 ms penceresinin dışına çıkmış eski çıktıları temizler."""
        cutoff_ms = ref_ts_ms - self.window_ms
        while buf and buf[0].timestamp_ms < cutoff_ms:
            buf.popleft()

    def _on_raw_output(self, msg: AlgorithmOutputMsg) -> None:
        """
        Ham algoritma çıktısını alır, 100 ms penceresindeki baskın değeri hesaplar
        ve kilit dışında Topics.DENSITY_FILTERED_OUTPUT'a yayınlar.
        """
        with self._lock:
            buf = self._buffers.get(msg.source_name)
            if buf is None:
                buf = deque(maxlen=64)
                self._buffers[msg.source_name] = buf

            ref_ts = max(now_ms(), msg.timestamp_ms)
            self._purge_expired(buf, ref_ts)
            buf.append(msg)

            bw = self.velocity_bin_width_mps
            vx_dom = self._dominant_bin_mean(buf, lambda m: m.vx_mps, bw)
            vy_dom = self._dominant_bin_mean(buf, lambda m: m.vy_mps, bw)
            vz_dom = self._dominant_bin_mean(buf, lambda m: m.vz_mps, bw)
            yaw_dom = self._dominant_bin_mean(buf, lambda m: m.yaw_rate_dps, self.yaw_bin_width_dps)
            mult_dom = self._dominant_bin_mean(buf, lambda m: m.dynamic_multiplier, 0.05)
            brake_dom = self._dominant_bin_mean(buf, lambda m: m.braking_damping_factor, 0.05)

            # Kepçe açma talebi için çoğunluk oyu (Güvenli taraf: eşitlikte False)
            release_votes = sum(1 for m in buf if m.request_ika_release)
            release_consensus = (release_votes * 2) > len(buf)

            self._filtered_count += 1
            filtered_msg = AlgorithmOutputMsg(
                timestamp_ms=msg.timestamp_ms,
                source_name=msg.source_name,
                base_score=msg.base_score,
                dynamic_multiplier=round(mult_dom, 4),
                braking_damping_factor=round(max(0.0, min(1.0, brake_dom)), 4),
                vx_mps=round(vx_dom, 4),
                vy_mps=round(vy_dom, 4),
                vz_mps=round(vz_dom, 4),
                yaw_rate_dps=round(yaw_dom, 4),
                request_ika_release=release_consensus,
                source_capture_ns=msg.source_capture_ns,
            )

        # Kilit dışında yayınla (deadlock önlemi)
        self.bus.publish(Topics.DENSITY_FILTERED_OUTPUT, filtered_msg)

    def get_window_snapshot(self, source_name: str) -> Tuple[AlgorithmOutputMsg, ...]:
        """Belirli bir kaynağın o anki 100 ms bellek içeriğini döndürür."""
        with self._lock:
            buf = self._buffers.get(source_name)
            if not buf:
                return ()
            self._purge_expired(buf, now_ms())
            return tuple(buf)

    @property
    def filtered_count(self) -> int:
        return self._filtered_count
