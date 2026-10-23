"""
GÖKAY İHA TAKIMI - Thread-Safe Publish/Subscribe Mesajlaşma Veri Yolu (EventBus)
"""

import threading
from collections import defaultdict
from typing import Callable, Dict, List, Any


class PubSubBus:
    """
    Sıfır gecikmeli, thread-safe Publish/Subscribe veri yolu.
    Hem zaman eşlemeli (Synced) kontrol hattını hem de bağımsız (Async)
    batarya/telemetri hatlarını aynı çatı altında yönetir.
    """

    def __init__(self) -> None:
        self._subscribers: Dict[str, List[Callable[[Any], None]]] = defaultdict(list)
        self._global_listeners: List[Callable[[str, Any], None]] = []
        self._msg_counts: Dict[str, int] = defaultdict(int)
        self._lock = threading.RLock()

    def subscribe(self, topic: str, callback: Callable[[Any], None]) -> None:
        """Belirli bir topic'e abone (subscriber) ekler."""
        with self._lock:
            if callback not in self._subscribers[topic]:
                self._subscribers[topic].append(callback)

    def unsubscribe(self, topic: str, callback: Callable[[Any], None]) -> None:
        """Belirli bir topic'ten aboneliği kaldırır."""
        with self._lock:
            if callback in self._subscribers[topic]:
                self._subscribers[topic].remove(callback)

    def subscribe_all(self, callback: Callable[[str, Any], None]) -> None:
        """
        Tüm topic'leri dinleyen genel abone (Örn: SQL Kara Kutu Logger için).
        callback(topic_name, message) şeklinde çağrılır.
        """
        with self._lock:
            if callback not in self._global_listeners:
                self._global_listeners.append(callback)

    def publish(self, topic: str, message: Any) -> None:
        """Bir topic'e zaman damgalı mesaj yayınlar."""
        with self._lock:
            callbacks = list(self._subscribers.get(topic, []))
            global_cbs = list(self._global_listeners)
            self._msg_counts[topic] += 1

        for cb in callbacks:
            try:
                cb(message)
            except Exception as exc:
                # Bir abonenin çökmesi diğer kritik aboneleri (Çarpışma/Interlock) engellememeli
                print(f"[PubSubBus][HATA] '{topic}' abonesinde istisna: {exc}")

        for g_cb in global_cbs:
            try:
                g_cb(topic, message)
            except Exception as exc:
                print(f"[PubSubBus][HATA] Global dinleyicide ('{topic}') istisna: {exc}")

    def get_topic_counts(self) -> Dict[str, int]:
        """Her topic'ten kaç mesaj geçtiğini döndürür."""
        with self._lock:
            return dict(self._msg_counts)
