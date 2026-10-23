"""
GÖKAY İHA TAKIMI - Yüksek Hassasiyetli Monotonik Zaman Saati
Tüm sensörler, TimeSynchronizer ve 100ms Yoğunluk Filtresi aynı zaman tabanını kullanır.
"""

import time

_BOOT_PERF_COUNTER = time.perf_counter()
_BOOT_WALL_TIME_MS = time.time() * 1000.0


def now_ms() -> float:
    """
    Sistem başlangıcından itibaren kesintisiz ve geri sıçrama yapmayan
    milisaniye (ms) cinsinden zaman damgası döndürür.
    """
    return (time.perf_counter() - _BOOT_PERF_COUNTER) * 1000.0


def wall_timestamp_ms() -> float:
    """SQL loglama için gerçek dünya (UTC epoch) milisaniye zaman damgası."""
    return _BOOT_WALL_TIME_MS + now_ms()
