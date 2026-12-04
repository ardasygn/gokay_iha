"""
GÖKAY İHA TAKIMI - Yer Kontrol İstasyonu MAVLink Ağ Geçidi Paketi (mavlink)
"""

from mavlink.gcs_gateway import (
    DEFAULT_VDS_DRONE_PORT,
    DEFAULT_VDS_HOST,
    MAVLINK_UDP_PORT,
    AiKameraMavlinkUdpBridge,
    GcsMavlinkGateway,
)

__all__ = [
    "DEFAULT_VDS_DRONE_PORT",
    "DEFAULT_VDS_HOST",
    "MAVLINK_UDP_PORT",
    "AiKameraMavlinkUdpBridge",
    "GcsMavlinkGateway",
]
