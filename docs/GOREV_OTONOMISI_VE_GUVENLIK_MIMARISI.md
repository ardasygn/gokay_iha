# GÖKAY İHA — Görev Otonomisi, Modüler Mimari ve Bağımsız Güvenlik Amiri

## 1. Windows CP1254 Uyumluluğu ve Kod Modülerleştirme

### 1.1 Varsayılan Windows Terminali (CP1254) Koruması
- [core/terminal.py](../core/terminal.py) içindeki `ensure_utf8_stdio()`, gerçek konsol akışlarını (`io.TextIOWrapper`) güvenli biçimde `UTF-8 + errors="replace"` moduna geçirir (testlerdeki `io.StringIO` yakalamalarına dokunmaz).
- Çalışma zamanı günlüklerinde CP1254 dışındaki karakterler (`Δ` -> `dt=` / `fark=`) kaldırılmıştır (`main.py`, `control/watchdog.py`, `control/fault_monitor.py`).

### 1.2 `drivers/aikamera_bridge.py` Ayrıştırması (1.692 Satır -> 162 Satır + 5 Paket)
`drivers/aikamera_bridge.py` bakım yükünü düşürmek için tek sorumluluklu 5 modüle ayrılmış, tüm eski sınıflar ve sabitler geriye dönük uyumluluk amacıyla `drivers.aikamera_bridge` üzerinden de korunmuştur:

| Modül | Sorumluluk | Öne Çıkan Sınıflar |
|---|---|---|
| [vision/yolo_engine.py](../vision/yolo_engine.py) | YOLOv8 ONNX araç/plaka çıkarımı, mesafe kestirimi, bulut Gemini analiz ve güvenlik başlıkları | `AiKameraVisionEngine` (`YoloVisionEngine`), `AiKameraSecurityAndCloud`, `DetectedVehicleTrack` |
| [video/rtsp_publisher.py](../video/rtsp_publisher.py) | MediaMTX H.264 RTSP akışı (USB/CSI kamera veya Gazebo 3B FPV yedekleme) | `MediaMtxRtspPublisher` |
| [mavlink/gcs_gateway.py](../mavlink/gcs_gateway.py) | UDP 14550 AIKamera GCS / VDS çift yönlü MAVLink telemetri ve manuel kontrol köprüsü | `AiKameraMavlinkUdpBridge` (`GcsMavlinkGateway`) |
| [rf/spectrum_telemetry.py](../rf/spectrum_telemetry.py) | UDP 14555 4-bant RF spektrum (2.4G/5.8G/GNSS L1/LoRa) & jammer telemetrisi | `AiKameraRfSpectrumBridge` (`RfSpectrumTelemetry`) |
| [simulation/camera_renderer.py](../simulation/camera_renderer.py) | 3B NED-piksel perspektif FPV projeksiyonu ve AI/HUD OSD çizimi | `GazeboCameraRenderer`, `SimGroundVehicle` |

---

## 2. Görev Otonomisi ve 7 Katmanlı Güvence Mimarisi

### 2.1 Tek ve Açık Görev Durum Makinesi (`control/mission_fsm.py`)
Tüm fazlar `MISSION_FSM_TABLE` üzerinde açık giriş koşulu, çıkış koşulu, zaman aşımı ve hata davranışıyla tanımlanmıştır:

| Faz | Giriş Koşulu | Çıkış Koşulu | Zaman Aşımı | Aşım / Hata Davranışı |
|---|---|---|---|---|
| `IDLE` | Sistem başlatıldı | ARM veya gaz/irtifa kalkışı -> `TAKEOFF` | Yok | `EMERGENCY_HOLD` |
| `TAKEOFF` | ARM=True | `centroid_altitude_agl_m >= 2.0 m` -> `CRUISE_TO_TARGET` | `25.0 s` | `EMERGENCY_HOLD` |
| `CRUISE_TO_TARGET` | Kalkış tamamlandı | Hedef adayı (`alt<=8 m`, `conf>=0.65`) -> `TARGET_VERIFY`; rota sonu -> `RETURN_TO_HOME` | `120.0 s` | `RTL` |
| `TARGET_VERIFY` | İlk hedef adayı görüldü | 3 ardışık tutarlı kare (`TargetVerifier`) -> `DESCEND_AND_ALIGN` | `2.5 s` | `CRUISE_TO_TARGET` |
| `DESCEND_AND_ALIGN` | Hedef doğrulandı | `alt<=0.50 m` & yatay hata `<=0.27 m` -> `RELEASE_IKA` | `20.0 s` | `CRUISE_TO_TARGET` / `RTL` |
| `RELEASE_IKA` | Düşük irtifada hizalı (`release_lockout=False`) | 5 ölçülebilir kriter tamam -> `RETURN_TO_HOME`; ayrılma yok -> `RTL` + kilit | `4.0 s` (ayrılma `0.6 s`) | `RTL` (+ kalıcı kilit) |
| `RETURN_TO_HOME` | Yük bırakıldı / rota bitti | HOME üzeri + `alt<=1.2 m` -> `PRECISION_LANDING`; `alt<=0.25 m` -> `COMPLETED` | `90.0 s` | `RTL` / `EMERGENCY_HOLD` |
| `RTL` | Batarya düşük / MAVLink uzun kesinti / yük kilidi | HOME üzeri teker koyma (`alt<=0.25 m`) -> `COMPLETED` | `90.0 s` | `EMERGENCY_HOLD` |
| `PRECISION_LANDING` | HOME üzeri son alçalma | `alt<=0.25 m` ve `|vz|<=0.20 m/s` -> `COMPLETED` | `30.0 s` | `EMERGENCY_HOLD` |
| `EMERGENCY_HOLD` | Watchdog / kritik GPS-LiDAR arızası | Arıza kalkarsa kontrollü kurtarma | Yok | `EMERGENCY_HOLD` |
| `COMPLETED` | Güvenli teker koyma doğrulandı | Terminal durum | Yok | — |

### 2.2 Ölçülebilir Yük Bırakma Kriterleri ve Tek-Denemelik Kilit
"Yük bırakıldı" kabulü `evaluate_payload_release_criteria()` ile şu **5 fiziksel şarta** bağlanmıştır:
1. `centroid_altitude_agl_m <= 0.35 m`
2. Toplam gövde eğimi `hypot(roll, pitch) <= 8.0°`
3. Dikey hız `|vz| <= 0.20 m/s`
4. Servo geri bildirimi (`servo_readback_pwm`) açık (`1900 PWM`, `>= 1800`)
5. Yük ayrılma doğrulaması (`PixhawkBridge.payload_separated == True`)

Kepçe açıldığı halde `600 ms` içinde yük ayrılmazsa (veya servo sıkışırsa), `PAYLOAD_RELEASE_ABORTED_LOCKOUT` fırlatılır, `release_lockout = True` kilitlenir, kepçe tekrar `1100 PWM`'e çekilir ve `MissionPhase.RTL` zorlanır. İkinci bırakma denemesine izin verilmez (`RELEASE_SECOND_ATTEMPT_DENIED` / `SUPERVISOR_RELEASE_LOCKED_OUT`).

### 2.3 Sensör Sağlık Puanlama ve Kontrollü Degradasyon (`control/sensor_health.py`)
`SensorHealthEvaluator` her pakette GPS, LiDAR, Radar ve Kamera için `[0.0, 1.0]` güven skoru üretir:
- `NOMINAL`: Tüm sensörler sağlıklı.
- `DEGRADED_VISION_ONLY`: GPS fix kaybında kamera hedefi doğrulanmış, `alt <= 8.0 m` ve radar güvenilir (`>= 0.70`) ise yatay hız `<= 0.8 m/s` sınırıyla kontrollü görsel hizalama devam eder (`GPS_DEGRADED_VISION_FALLBACK`); hedef kaybolursa anında `EMERGENCY_HOLD` devreye girer.
- `DEGRADED_CAUTIOUS`: Kısmi LiDAR (`5..49` nokta) veya zayıf GPS (`HDOP/Fix`) durumunda yatay hız `<= 1.2 m/s` tavanına düşürülür.
- `RTL_REQUIRED`: İrtifada radar güveni kritik düşerse zorunlu eve dönüş tetiklenir.
- `EMERGENCY_HOLD`: Yedeksiz GPS kaybı/spoofing veya LiDAR körleşmesinde anında duruş uygulanır.

### 2.4 Bağımsız En Yüksek Öncelikli Güvenlik Amiri (`control/safety_supervisor.py`)
`SafetySupervisor`, `CommandArbiter` çıkışında **algoritmalardan ve 100 öncelikli pilot kumandasından bağımsız** son güvenlik bariyeri olarak çalışır:
- `SafetyInterlock` -> `SystemFaultMonitor` -> `ControlWatchdog` (200 ms) zinciri
- **MAVLink Kesinti Eskalasyonu:** Bağlantı kesildiğinde hızlar sıfırlanır ve kepçe kilitlenir; kesinti `>= 1500 ms` sürerse `MAVLINK_LOSS_RTL_TRIGGERED` ile görev `RTL` fazına kilitlenir.
- **Fiziksel Uçuş Zarfı:** Geofence yarıçapı (`120.0 m`, dışarı yönlü hız kesilir), irtifa tavanı (`45.0 m` AGL), aşırı eğim (`> 35°` yatay hız sıfırlama), hız sınırı (`6.0 m/s`, degradasyonda `1.2 m/s`, tırmanış `2.5 m/s`, alçalma `1.5 m/s`) ve yaw hız sınırı (`±60°/sn`).

### 2.5 Çok Kareli Hedef Doğrulaması (`vision/target_verifier.py`)
Tek kareye görev bağlanmasını önler: piksel sonluluk/sınır kontrolü (`GECERSIZ_PIKSEL`), güven eşiği (`>= 0.65`, `DUSUK_GUVEN_SKORU`), seyir irtifası kapısı (`<= 8.0 m`, `YUKSEK_SEYIR_IRTIFASI`), **3 ardışık tutarlı kare** (`TARGET_VERIFIED`), mekansal sıçrama reddi (`> 1.2 m`, `MEKAN_TUTARSIZLIGI`) ve kayıp anında `400 ms` sıfır-alçalma beklemesi + güvenli kurtarma (`CAMERA_TARGET_LOST_FALLBACK`).

### 2.6 Çok Süreçli ZeroMQ Mimarisi ve "Neden ROS 2 Yerine ZeroMQ?"

```mermaid
flowchart LR
    VP["vision_proc\n(Kamera + YOLO + TargetVerifier)"] -- "ZMQ_CONFLATE=1" --> FC["flight_core_proc\n(LatestStore + Sync + TF + Supervisor)"]
    MP["mavlink_proc\n(Tek Pixhawk Yazicisi + 200ms Oz-Failsafe)"] -- "ZMQ_CONFLATE=1" --> FC
    FC -- "FINAL_PIXHAWK_CMD (Kayipsiz HWM)" --> MP
    FC -- "Heartbeat" --> WD["watchdog_proc\n(200ms Izleyici)"]
    WD -- "EMERGENCY_OVERRIDE (Kayipsiz HWM)" --> MP
    FC -. "SAFETY_EVENTS / AUDIT (Kayipsiz)" .-> GL["gcs_logger_proc\n(SQLite + UDP 14550/14555)"]
    MP -. "SAFETY_EVENTS (Kayipsiz)" .-> GL
```

- **Neden ROS 2 yerine ZeroMQ?** Windows ve Raspberry Pi 4 arasında aynı `pyzmq` + `msgpack` (`schema_v=1`) sözleşmesiyle sıfır DDS derleme/discovery yüküyle çalışır; `ZMQ_CONFLATE=1` ile sensör kuyruğu şişmeden en taze veriyi alırken kritik güvenlik olaylarını kayıpsız taşır (`30.00 Hz`, P95 jitter `0.130 ms`, E2E ort `25.046 ms`, 5 süreç toplam `%2.89` CPU / `339.1 MB` RAM — Aşama 4 Masaüstü ölçümü; RPi 4 `TODO(takım): RPi üzerinde çalıştır`).

---

## 3. Görev Seviyesi Testler ve "Bu Karar Neden Verildi?" Denetim Aracı

### 3.1 Kritik Arıza & Görev Otonomisi Testleri ([test_mission_autonomy.py](../tests/test_mission_autonomy.py))
- `test_01_nominal_fsm_lifecycle_and_measurable_release_criteria`
- `test_02_gps_loss_with_verified_camera_target_degradation`
- `test_03_lidar_blinding_and_degradation_under_pilot_override`
- `test_04_low_battery_blocks_release_and_forces_rtl`
- `test_05_mavlink_disconnect_safe_hold_and_rtl_escalation`
- `test_06_payload_not_separated_lockout_forbids_second_attempt`
- `test_07_safety_supervisor_envelope_geofence_speed_and_tilt`
- `test_08_aikamera_split_modules_and_cp1254_subprocess`
- `test_09_flight_decision_explainability_cli_and_replay`

### 3.2 Tek Komutlu Karar Açıklama & Replay Doğrulama (`scripts/explain_flight_decisions.py`)
`SafetySupervisor` her önemli karar ve faz değişiminde SQLite `decision_audit` tablosuna kayıt düşer. Uçuş sonunda tek komutla nedensel rapor ve tam yeniden oynatma (`BlackBoxSqlLogger.replay()`) doğrulaması alınabilir:

```bash
python main.py --sim-duration-sec 5
python scripts/explain_flight_decisions.py --db storage/logs/gokay_demo_run.db --replay-verify
```
