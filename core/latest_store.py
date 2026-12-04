"""
GÖKAY İHA TAKIMI - Thread-Safe Son Değer Deposu (LatestStore)

Her topic için yalnızca en güncel `(msg, ts_ms)` çiftini bellek kopyası olmadan O(1)
saklar. Kontrol döngüsü (FlightCore) kendi sabit periyodunda buradan okuyarak
`max_age_ms` süresini aşmış bayat verileri eler (`None` döndürür).
"""

from threading import Lock
from typing import Any, Dict, List, Optional, Tuple

from core.clock import now_ms as clock_now_ms


class LatestStore:
    """Kopyasız O(1) yazma ve yaş kontrollü okuma sunan thread-safe depo."""

    def __init__(self) -> None:
        self._entries: Dict[str, Tuple[Any, float]] = {}
        self._seq: Dict[str, int] = {}
        self._lock = Lock()

    def put(self, topic: str, msg: Any, ts_ms: Optional[float] = None) -> int:
        """
        Belirli bir topic için en son mesajı kopyalama yapmadan O(1) sürede saklar.
        Dönen değer topic'in artan sıra numarasıdır.
        """
        if ts_ms is None:
            raw_ts = getattr(msg, "timestamp_ms", None)
            if raw_ts is None:
                raw_ts = getattr(msg, "sync_timestamp_ms", None)
            ts = clock_now_ms() if raw_ts is None else float(raw_ts)
        else:
            ts = float(ts_ms)

        with self._lock:
            self._entries[topic] = (msg, ts)
            seq = self._seq.get(topic, 0) + 1
            self._seq[topic] = seq
            return seq

    def get(
        self,
        topic: str,
        now_ms: Optional[float] = None,
        max_age_ms: Optional[float] = None,
    ) -> Optional[Any]:
        """
        Topic'teki en son mesajı döndürür. Kayıt yoksa veya `(now_ms - ts_ms) > max_age_ms`
        ise (bayat veri) `None` döndürür.
        """
        with self._lock:
            entry = self._entries.get(topic)
            if entry is None:
                return None
            msg, ts_ms = entry

        if max_age_ms is not None:
            cur_now = clock_now_ms() if now_ms is None else float(now_ms)
            if (cur_now - ts_ms) > float(max_age_ms):
                return None
        return msg

    def get_with_ts(
        self,
        topic: str,
        now_ms: Optional[float] = None,
        max_age_ms: Optional[float] = None,
    ) -> Optional[Tuple[Any, float]]:
        """Mesajla birlikte saklanan `ts_ms` değerini döndürür; bayatsa `None`."""
        with self._lock:
            entry = self._entries.get(topic)
            if entry is None:
                return None
            msg, ts_ms = entry

        if max_age_ms is not None:
            cur_now = clock_now_ms() if now_ms is None else float(now_ms)
            if (cur_now - ts_ms) > float(max_age_ms):
                return None
        return msg, ts_ms

    def is_fresh(
        self,
        topic: str,
        now_ms: Optional[float] = None,
        max_age_ms: Optional[float] = None,
    ) -> bool:
        return self.get_with_ts(topic, now_ms=now_ms, max_age_ms=max_age_ms) is not None

    def get_seq(self, topic: str) -> int:
        with self._lock:
            return self._seq.get(topic, 0)

    def topics(self) -> List[str]:
        with self._lock:
            return list(self._entries.keys())

    def clear(self) -> None:
        with self._lock:
            self._entries.clear()
            self._seq.clear()


__all__ = ["LatestStore"]
