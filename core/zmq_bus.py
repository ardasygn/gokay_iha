"""
GÖKAY İHA TAKIMI - ZeroMQ Tabanlı Dağıtık Pub/Sub Veri Yolu (ZmqBus)

`PubSubBus` ile aynı arayüzü (`publish`, `subscribe`, `unsubscribe`, `subscribe_all`,
`get_topic_counts`) uygular ve şu gerçek zamanlı kurallara uyar:
  1. Topic başına ayrı PUB / SUB soketi (`config/endpoints.py`).
  2. Sensör ve durum topic'lerinde `ZMQ_CONFLATE=1` (daima `connect/bind` öncesi
     ayarlanır; tek çerçeveli `msgpack` zarfı kullanıldığı için multipart yoktur).
  3. Kontrol komutları ve güvenlik olayları (`SAFETY_EVENTS`, `FINAL_PIXHAWK_CMD`,
     `EMERGENCY_OVERRIDE`, `DECISION_AUDIT`) için CONFLATE KULLANILMAZ; sınırlı
     bir HWM (`rcvhwm=hwm`, `sndhwm=hwm`) ile kayıpsız normal SUB kullanılır.
  4. Ayrı bir alıcı thread YOKTUR; FlightCore veya süreç döngüsü tick başında
     `poll(timeout_ms=0)` çağırarak bekleyen tüm mesajları boşaltır.
"""

from collections import defaultdict
import threading
from typing import Any, Callable, Dict, Iterable, List, Optional, Set

import zmq

from config.endpoints import get_endpoint, is_lossless_topic
from core.messages import pack_envelope, unpack_envelope


class ZmqBus:
    """`PubSubBus` arayüzüyle uyumlu, ZeroMQ + MsgPack tabanlı veri yolu."""

    def __init__(
        self,
        *,
        base_port: Optional[int] = None,
        transport: Optional[str] = None,
        namespace: str = "",
        lossless_hwm: int = 256,
        deliver_local: bool = True,
        bind_sub_topics: Iterable[str] = (),
        connect_pub_topics: Iterable[str] = (),
        pre_subscribe_topics: Iterable[str] = (),
    ) -> None:
        self.base_port = base_port
        self.transport = transport
        self.namespace = namespace
        self.lossless_hwm = max(8, int(lossless_hwm))
        self.deliver_local = bool(deliver_local)
        self._bind_sub_topics: Set[str] = set(bind_sub_topics)
        self._connect_pub_topics: Set[str] = set(connect_pub_topics)

        self._ctx = zmq.Context()
        self._poller = zmq.Poller()
        self._pub_sockets: Dict[str, zmq.Socket] = {}
        self._sub_sockets: Dict[str, zmq.Socket] = {}
        self._sub_topic_by_sock: Dict[zmq.Socket, str] = {}

        self._subscribers: Dict[str, List[Callable[[Any], None]]] = defaultdict(list)
        self._global_listeners: List[Callable[[str, Any], None]] = []
        self._msg_counts: Dict[str, int] = defaultdict(int)
        self._lock = threading.RLock()
        self._closed = False

        for topic in pre_subscribe_topics:
            self._ensure_sub_socket(topic)

    def _endpoint_for(self, topic: str) -> str:
        return get_endpoint(
            topic,
            base_port=self.base_port,
            transport=self.transport,
            namespace=self.namespace,
        )

    def _ensure_pub_socket(self, topic: str) -> zmq.Socket:
        sock = self._pub_sockets.get(topic)
        if sock is not None:
            return sock
        sock = self._ctx.socket(zmq.PUB)
        sock.setsockopt(zmq.LINGER, 0)
        if is_lossless_topic(topic):
            sock.setsockopt(zmq.SNDHWM, self.lossless_hwm)
        else:
            # Sensör/durum PUB tarafında da CONFLATE=1: yeni kare gelirse eskiyi ez, en yeniyi tut
            sock.setsockopt(zmq.CONFLATE, 1)
            sock.setsockopt(zmq.SNDHWM, 4)
        endpoint = self._endpoint_for(topic)
        if topic in self._connect_pub_topics:
            sock.connect(endpoint)
        else:
            sock.bind(endpoint)
        self._pub_sockets[topic] = sock
        return sock

    def _ensure_sub_socket(self, topic: str) -> zmq.Socket:
        sock = self._sub_sockets.get(topic)
        if sock is not None:
            return sock
        sock = self._ctx.socket(zmq.SUB)
        sock.setsockopt(zmq.LINGER, 0)
        if is_lossless_topic(topic):
            # Kayıpsız topic: CONFLATE yok, sınırlı HWM
            sock.setsockopt(zmq.RCVHWM, self.lossless_hwm)
        else:
            # Son-durum topic'i: CONFLATE=1 (connect/bind öncesi tek çerçeve kuralı!)
            sock.setsockopt(zmq.CONFLATE, 1)
            sock.setsockopt(zmq.RCVHWM, 4)
        sock.setsockopt(zmq.SUBSCRIBE, b"")
        endpoint = self._endpoint_for(topic)
        if topic in self._bind_sub_topics:
            sock.bind(endpoint)
        else:
            sock.connect(endpoint)
        self._sub_sockets[topic] = sock
        self._sub_topic_by_sock[sock] = topic
        self._poller.register(sock, zmq.POLLIN)
        return sock

    def ensure_publisher(self, topic: str) -> None:
        with self._lock:
            if not self._closed:
                self._ensure_pub_socket(topic)

    def ensure_subscriber(self, topic: str) -> None:
        with self._lock:
            if not self._closed:
                self._ensure_sub_socket(topic)

    def subscribe(self, topic: str, callback: Callable[[Any], None]) -> None:
        """Belirli bir topic'e abone ekler ve o topic için ayrı SUB soketi açar."""
        with self._lock:
            if not self._closed:
                self._ensure_sub_socket(topic)
            if callback not in self._subscribers[topic]:
                self._subscribers[topic].append(callback)

    def unsubscribe(self, topic: str, callback: Callable[[Any], None]) -> None:
        with self._lock:
            if callback in self._subscribers[topic]:
                self._subscribers[topic].remove(callback)

    def subscribe_all(self, callback: Callable[[str, Any], None]) -> None:
        with self._lock:
            if callback not in self._global_listeners:
                self._global_listeners.append(callback)

    def _dispatch_local(self, topic: str, message: Any) -> None:
        with self._lock:
            callbacks = list(self._subscribers.get(topic, ()))
            global_cbs = list(self._global_listeners)
            self._msg_counts[topic] += 1

        for cb in callbacks:
            try:
                cb(message)
            except Exception as exc:
                print(f"[ZmqBus][HATA] '{topic}' abonesinde istisna: {exc}")

        for g_cb in global_cbs:
            try:
                g_cb(topic, message)
            except Exception as exc:
                print(f"[ZmqBus][HATA] Global dinleyicide ('{topic}') istisna: {exc}")

    def publish(self, topic: str, message: Any) -> None:
        """
        Mesajı tek çerçeveli MsgPack zarfına sararak ZeroMQ PUB soketinden basar.
        `deliver_local=True` ise süreç içi aboneleri de senkron günceller.
        """
        frame = pack_envelope(topic, message)
        with self._lock:
            if self._closed:
                return
            sock = self._ensure_pub_socket(topic)
            sock.send(frame, flags=zmq.NOBLOCK)
            should_local = self.deliver_local

        if should_local:
            self._dispatch_local(topic, message)

    def poll(self, timeout_ms: int = 0, max_drain_per_socket: int = 256) -> int:
        """
        Ayrı alıcı thread olmadan tüm SUB soketlerini tek seferde boşaltır.
        FlightCore tick başında `poll(timeout_ms=0)` ile çağrılır.
        Dönen değer işlenen mesaj sayısıdır.
        """
        with self._lock:
            if self._closed or not self._sub_sockets:
                return 0
            events = dict(self._poller.poll(timeout=max(0, int(timeout_ms))))

        if not events:
            return 0

        drained_frames: List[bytes] = []
        with self._lock:
            for sock in events:
                if sock not in self._sub_topic_by_sock:
                    continue
                for _ in range(max_drain_per_socket):
                    try:
                        frame = sock.recv(flags=zmq.NOBLOCK)
                    except zmq.Again:
                        break
                    drained_frames.append(frame)

        delivered = 0
        for frame in drained_frames:
            try:
                topic, _ts_ms, msg_obj = unpack_envelope(frame)
            except Exception as exc:
                print(f"[ZmqBus][HATA] MsgPack zarf acma hatasi: {exc}")
                continue
            self._dispatch_local(topic, msg_obj)
            delivered += 1

        return delivered

    def get_topic_counts(self) -> Dict[str, int]:
        with self._lock:
            return dict(self._msg_counts)

    def close(self) -> None:
        """Tüm ZeroMQ soketlerini LINGER=0 ile kapatır ve context'i sonlandırır."""
        with self._lock:
            if self._closed:
                return
            self._closed = True
            for sock in list(self._sub_sockets.values()):
                try:
                    self._poller.unregister(sock)
                except Exception:
                    pass
                try:
                    sock.close(linger=0)
                except Exception:
                    pass
            for sock in list(self._pub_sockets.values()):
                try:
                    sock.close(linger=0)
                except Exception:
                    pass
            self._sub_sockets.clear()
            self._sub_topic_by_sock.clear()
            self._pub_sockets.clear()
            try:
                self._ctx.term()
            except Exception:
                pass


__all__ = ["ZmqBus"]
