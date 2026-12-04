"""
GÖKAY İHA TAKIMI - Merkezi ZeroMQ Uç Nokta (Endpoint) ve Port Tablosu

Linux üzerinde sıfır TCP yığını maliyeti için `ipc:///tmp/gokay_<topic>.sock`,
Windows üzerinde ise `tcp://127.0.0.1:<port>` otomatik seçilir.
Tüm port numaraları yalnızca bu dosyadaki `TOPIC_PORTS` tablosunda tutulur.
"""

import os
import re
from typing import Dict, FrozenSet, Optional

from config.settings import Topics


DEFAULT_BASE_PORT: int = 5550

# Tek merkezi port tablosu (her topic için sabit ofset)
TOPIC_PORT_OFFSETS: Dict[str, int] = {
    Topics.SENSOR_CAMERA: 1,
    Topics.SENSOR_GPS: 2,
    Topics.SENSOR_RADAR: 3,
    Topics.SENSOR_MOTORS: 4,
    Topics.SENSOR_LIDAR: 5,
    Topics.VISION_TARGET: 6,
    Topics.SYNCED_BUNDLE: 7,
    Topics.ALGO_RAW_OUTPUT: 8,
    Topics.DENSITY_FILTERED_OUTPUT: 9,
    Topics.FINAL_PIXHAWK_CMD: 10,
    Topics.FLIGHT_CORE_HEARTBEAT: 11,
    Topics.EMERGENCY_OVERRIDE: 12,
    Topics.TELEMETRY_BATTERY: 13,
    Topics.TELEMETRY_SYSTEM_HEALTH: 14,
    Topics.SAFETY_EVENTS: 15,
    Topics.DECISION_AUDIT: 16,
    Topics.MISSION_CONTROL: 17,
    Topics.GCS_PILOT_CMD: 18,
    Topics.SITL_TELEMETRY: 19,
    Topics.FLIGHT_CORE_STATUS: 20,
}

TOPIC_PORTS: Dict[str, int] = {
    topic: DEFAULT_BASE_PORT + offset for topic, offset in TOPIC_PORT_OFFSETS.items()
}

# Kayıpsız teslimat gerektiren kontrol komutları ve olaylar (CONFLATE KULLANILMAZ!)
LOSSLESS_TOPICS: FrozenSet[str] = frozenset(
    {
        Topics.FINAL_PIXHAWK_CMD,
        Topics.EMERGENCY_OVERRIDE,
        Topics.SAFETY_EVENTS,
        Topics.DECISION_AUDIT,
        Topics.MISSION_CONTROL,
        Topics.GCS_PILOT_CMD,
    }
)

# Yüksek frekanslı son-durum akışları (ZMQ_CONFLATE=1 ile yalnızca en güncel kare)
CONFLATE_TOPICS: FrozenSet[str] = frozenset(
    {
        Topics.SENSOR_CAMERA,
        Topics.SENSOR_GPS,
        Topics.SENSOR_RADAR,
        Topics.SENSOR_MOTORS,
        Topics.SENSOR_LIDAR,
        Topics.VISION_TARGET,
        Topics.SYNCED_BUNDLE,
        Topics.ALGO_RAW_OUTPUT,
        Topics.DENSITY_FILTERED_OUTPUT,
        Topics.FLIGHT_CORE_HEARTBEAT,
        Topics.TELEMETRY_BATTERY,
        Topics.TELEMETRY_SYSTEM_HEALTH,
        Topics.SITL_TELEMETRY,
        Topics.FLIGHT_CORE_STATUS,
    }
)


def is_lossless_topic(topic: str) -> bool:
    """Topic kayıpsız kuyruk (NO CONFLATE + sınırlı HWM) gerektiriyorsa True."""
    return topic in LOSSLESS_TOPICS


def _topic_slug(topic: str) -> str:
    return re.sub(r"[^a-zA-Z0-9]+", "_", topic).strip("_").lower()


def _topic_port(topic: str, base_port: int) -> int:
    offset = TOPIC_PORT_OFFSETS.get(topic)
    if offset is None:
        # Bilinmeyen dinamik topic'ler için deterministik port aralığı
        offset = 100 + (abs(hash(topic)) % 800)
    return int(base_port) + offset


def resolve_transport(transport: Optional[str] = None) -> str:
    """Platforma göre varsayılan taşıma katmanını seçer ('ipc' Linux'ta, 'tcp' Windows'ta)."""
    env_tr = (transport or os.environ.get("GOKAY_ZMQ_TRANSPORT", "")).strip().lower()
    if env_tr in ("ipc", "tcp"):
        return env_tr
    return "tcp" if os.name == "nt" else "ipc"


def get_endpoint(
    topic: str,
    *,
    base_port: Optional[int] = None,
    transport: Optional[str] = None,
    namespace: str = "",
) -> str:
    """
    Verilen topic için platforma uygun ZeroMQ uç nokta adresini döndürür:
      - Linux (varsayılan): `ipc:///tmp/gokay_<ns><topic>.sock`
      - Windows (varsayılan): `tcp://127.0.0.1:<port>`
    """
    eff_transport = resolve_transport(transport)
    ns_clean = _topic_slug(namespace) + "_" if namespace else ""
    if eff_transport == "ipc":
        slug = _topic_slug(topic)
        return f"ipc:///tmp/gokay_{ns_clean}{slug}.sock"

    eff_base = (
        int(base_port)
        if base_port is not None
        else int(os.environ.get("GOKAY_ZMQ_BASE_PORT", DEFAULT_BASE_PORT))
    )
    port = _topic_port(topic, eff_base)
    return f"tcp://127.0.0.1:{port}"


__all__ = [
    "CONFLATE_TOPICS",
    "DEFAULT_BASE_PORT",
    "LOSSLESS_TOPICS",
    "TOPIC_PORTS",
    "TOPIC_PORT_OFFSETS",
    "get_endpoint",
    "is_lossless_topic",
    "resolve_transport",
]
