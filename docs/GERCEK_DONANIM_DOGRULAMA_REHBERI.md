# GÖKAY İHA TAKIMI — Gerçek Donanım Doğrulama ve Masaüstü Kabul Rehberi

Bu doküman; **Pixhawk 6C**, **Here4 RTK GPS**, **24GHz mmWave Radar**, **3B LiDAR**, **4x Hobbywing X8 ESC**, **150A PDB** ve **WGM46-A kepçe bırakma düzeneğinin** yazılımla bütünleşik doğrulama durumunu ve fiziksel donanım bağlıyken alınacak hakem kanıt prosedürünü açıklar.

---

## 1. Mevcut Doğrulama Kapsamı (Dürüst Durum Özeti)

- **Tamamlanan Protokol / HIL Doğrulaması (`simulation_mode=False`):**
  - `PixhawkBridge` (`control/pixhawk_bridge.py`) artık gerçek **MAVLink 2.0 (`ardupilotmega`)** akışında `TIMESYNC` RTT gecikmesini ölçer, yalnızca yeni wire zaman damgalı `HEARTBEAT` geldiğinde bağlantıyı canlı sayar (`PIXHAWK_LINK_LOST` / `PIXHAWK_LINK_RESTORED` hatasını giderir), `GPS_RAW_INT` / `LOCAL_POSITION_NED` / `DISTANCE_SENSOR` / `OBSTACLE_DISTANCE` / `ATTITUDE` / `ESC_TELEMETRY_1_TO_4` / `SERVO_OUTPUT_RAW` (`servo9_raw`) / `SYS_STATUS` telemetrilerini sensör yayıncılarına işler ve `EMERGENCY_HOLD` anında otopilota gerçek **`MAV_CMD_NAV_LOITER_UNLIM` + `Vx=Vy=Vz=0` + `1100 PWM` kepçe kilidi** (`PIXHAWK_SAFE_MODE_ENGAGED`) gönderir.
  - Bu davranışlar `tests/test_hardware_mavlink_hil.py` ve `scripts/hardware_bench_verify.py --hil-loopback` ile çift yönlü gerçek `pymavlink` MAVLink 2.0 soketleri üzerinde doğrulanmıştır.
- **Fiziksel Saha / Masaüstü Donanım Logu & Videosu:**
  - Geliştirme ortamında fiziksel Pixhawk 6C / RTK / LiDAR / ESC donanımı bağlı olmadığı için depoda henüz fiziksel donanımdan alınmış saha logu veya videosu bulunmamaktadır. Aşağıdaki Bölüm 2 prosedürü fiziksel donanım bağlandığında tek komutla hakem kabul raporunu oluşturur.

---

## 2. Fiziksel Donanım Masaüstü Test Prosedürü (Pervanesiz)

> **Güvenlik Uyarısı:** Tüm motor/ESC ve kepçe masaüstü testlerinde **pervaneleri mutlaka sökün** ve kepçe test düzeneğini güvenli kelepçe ile sabitleyin.

1. **Bağlantı ve Port Keşfi:**
   - Pixhawk 6C TELEM2 hattını Raspberry Pi 4 UART'ına (`/dev/ttyAMA0` @ `921600`) veya USB'ye (`COMx` / `/dev/ttyACM0`) bağlayın.
   - Tek komutla port keşfi, RTT ölçümü, alt sistem telemetri kontrolü ve `LOITER` + `1100 PWM` güvenli mod doğrulamasını çalıştırın:

```bash
python scripts/hardware_bench_verify.py --port auto --duration-sec 5.0 --test-cable-pull --report-out storage/logs/physical_bench_report.md --json-out storage/logs/physical_bench_report.json
```

2. **Hakem Kanıt Videosu ve Log Kontrol Listesi:**
   - **Adım A — Bağlantı & RTT:** Terminalde `MAVLink TIMESYNC RTT` değerinin ve `HEARTBEAT`, `GPS_RAW_INT`, `DISTANCE_SENSOR`, `ESC_TELEMETRY_1_TO_4`, `SERVO_OUTPUT_RAW` (`1100 PWM`), `SYS_STATUS` sayaçlarının arttığını kamerayla kaydedin.
   - **Adım B — Bağlantı Kopması & Güvenli Mod:** `--test-cable-pull` aşamasında TELEM2 / USB kablosunu 2 saniye çıkarıp yeniden takın; `PIXHAWK_LINK_LOST` → motor duruşu + kepçe `1100 PWM` kilitli kalışı → kablo takılınca `PIXHAWK_LINK_RESTORED` geçişini kaydedin.
   - **Adım C — WGM46-A Kepçe Güvenlik Bariyeri:** `0.35 m` üstü irtifa/eğim varken kepçe servo kanalının (`AUX/Servo 9`) `1100 PWM`'de kaldığını, tüm şartlar sağlanınca `1900 PWM` açıldığını doğrulayın.

---

## 3. Otomatik HIL Soket Doğrulama Komutları

Fiziksel kart bağlı değilken gerçek `pymavlink` MAVLink 2.0 ikili protokol katmanını test etmek için:

```bash
python -B -m unittest tests/test_hardware_mavlink_hil.py -v
python scripts/hardware_bench_verify.py --hil-loopback
```
