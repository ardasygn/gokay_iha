"""
GÖKAY İHA TAKIMI - 4 Bant RF Spektrum ve GNSS Jammer Telemetri Modülü
(`drivers/aikamera_bridge.py` ayrıştırması -> `rf/spectrum_telemetry.py`)
"""

import json
import math
import socket
import threading
import time
from typing import Any, Optional

RF_SPECTRUM_UDP_PORT = 14555


class AiKameraRfSpectrumBridge:
    """
    rfcontroller.xaml.cs sınıfının beklediği UDP 14555 RF Spektrum & GNSS Jammer Telemetri Üreticisi.
    4 Bantta (2.4 GHz RC, 5.8 GHz FPV, 1575.42 MHz GNSS L1, 868 MHz LoRa) canlı Esp32RfPacket JSON basar.
    """

    BANDS = [
        ("ISM 2.4 GHz (Drone RC)", 2400.0, 2483.5, 2442.0),
        ("FPV 5.8 GHz (Video)", 5725.0, 5875.0, 5800.0),
        ("GNSS GPS L1", 1560.0, 1590.0, 1575.42),
        ("LoRa / Telemetri", 863.0, 870.0, 868.0),
    ]

    def __init__(self, system: Any, udp_port: int = RF_SPECTRUM_UDP_PORT) -> None:
        self.system = system
        self.udp_port = udp_port
        self.sock: Optional[socket.socket] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None

        self.rx_gain_db: float = 20.0
        self.drone_distance_m: float = 1.0
        self.esc_temp_c: float = 38.5
        self.supply_volt_v: float = 5.02
        self.simulate_gnss_jammer: bool = False
        self.last_rssi_dbm: float = -48.0

    def start(self) -> None:
        if self._running:
            return
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.sock.setblocking(False)
            self._running = True
            self._thread = threading.Thread(target=self._loop, daemon=True, name="AiKameraRfUDP")
            self._thread.start()
        except Exception:
            self.sock = None
            self._running = False

    def stop(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self.sock:
            try:
                self.sock.close()
            except Exception:
                pass
            self.sock = None

    def _loop(self) -> None:
        band_idx = 0
        sweep_step = 0
        while self._running and self.sock is not None:
            # Gelen SET_GAIN komutlarını kontrol et
            try:
                data, _ = self.sock.recvfrom(1024)
                cmd_obj = json.loads(data.decode("utf-8", errors="ignore"))
                if cmd_obj.get("cmd") == "SET_GAIN":
                    self.rx_gain_db = float(cmd_obj.get("gain", 20.0))
            except Exception:
                pass

            band_name, f_min, f_max, f_center = self.BANDS[band_idx]
            band_idx = (band_idx + 1) % len(self.BANDS)
            sweep_step += 1

            # Mesafeye bağlı gerçekçi serbest uzay yol kaybı (FSPL) + kazanç modeli
            dist = max(1.0, self.drone_distance_m)
            path_loss = 20.0 * math.log10(dist)
            jitter = math.sin(sweep_step * 0.35) * 2.5

            if "GNSS" in band_name:
                freq = 1575.42
                if self.simulate_gnss_jammer:
                    rssi = -36.0 + jitter  # > -45 dBm -> rfcontroller.xaml.cs içinde JAMMER TEHDİDİ!
                    snr = -5.0
                else:
                    rssi = -64.0 - 0.15 * path_loss + (self.rx_gain_db - 20.0) * 0.3 + jitter
                    snr = 18.5 + jitter * 0.5
            else:
                freq = round(f_center + math.sin(sweep_step * 0.2) * ((f_max - f_min) * 0.25), 2)
                rssi = round(-38.0 - 0.55 * path_loss + (self.rx_gain_db - 20.0) * 0.4 + jitter, 1)
                snr = round(max(5.0, 95.0 + rssi), 1)

            self.last_rssi_dbm = rssi
            pkt = {
                "freq": round(freq, 2),
                "band": band_name,
                "rssi": round(rssi, 1),
                "snr": round(snr, 1),
                "volt": round(self.supply_volt_v, 2),
                "temp": round(self.esc_temp_c, 1),
            }
            payload = json.dumps(pkt).encode("utf-8")
            try:
                self.sock.sendto(payload, ("127.0.0.1", self.udp_port))
            except Exception:
                pass

            time.sleep(0.08)


RfSpectrumTelemetry = AiKameraRfSpectrumBridge

__all__ = [
    "RF_SPECTRUM_UDP_PORT",
    "AiKameraRfSpectrumBridge",
    "RfSpectrumTelemetry",
]
