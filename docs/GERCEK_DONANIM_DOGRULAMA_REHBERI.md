# GÖKAY İHA TAKIMI — Gerçek Donanım Doğrulama ve Masaüstü Kabul Rehberi

Bu doküman; aktif **Native C11/C++20** uçuş yazılımının (`gokay_safetyd` + `gokay_cpp_core`) güncel donanım BOM'u ([PARÇA.docx](../elektronik%20devre%20bilgi/PAR%C3%87A.docx) ve [ee info.txt](../elektronik%20devre%20bilgi/ee%20info.txt)) ile bire bir uyumunu, **SITL/Birim Testi** ile **Gerçek Donanım (Bekleyen)** sınırını ve pervanesiz masaüstü (bench) kabul prosedürünü tanımlar.

> [!NOTE]
> **Eski Python v1 Arşivi:** Önceki Python prototipine ait `control/pixhawk_bridge.py`, `runtime/main.py`, `tests/test_hardware_mavlink_hil.py`, `tests/test_realtime_and_multiprocess.py` ve `scripts/hardware_bench_verify.py` dosyaları aktif `main` / `native-c-cpp` dalından kaldırılmış olup tarihsel referans olarak **`eski-python-ilk-mimari`** dalında arşivlenmiştir. Aktif yazılım yığını yalnızca CMake/CTest (`cpp/tests/`, 20 hedef) ve `tests/test_ardupilot_params.py` (`2/2`) ile doğrulanır.

---

## 1. Güncel Donanım BOM Mutabakatı (`PARÇA.docx` & `ee info.txt`)

### 1.1 BOM'da Mevcut ve Aktif Desteklenen Donanımlar
| Alt Sistem | BOM'daki Fiziksel Parça | Aktif Native C11/C++20 Karşılığı |
| :--- | :--- | :--- |
| **Uçuş Kontrol Kartı** | **Pixhawk 6C** (ArduCopter, dahili yedekli IMU & barometre) | [pixhawk_mavlink.cpp](../cpp/src/comms/pixhawk_mavlink.cpp), [gokay_failsafe.param](../config/ardupilot/gokay_failsafe.param) |
| **Görev Bilgisayarı** | **Raspberry Pi 4 (4 GB)** (`PREEMPT_RT` + `isolcpus=3`) | [gokay_safetyd.c](../c/safety_daemon/gokay_safetyd.c), [gokay_launcher.cpp](../cpp/src/runtime/gokay_launcher.cpp) |
| **GNSS / RTK & Pusula** | **Holybro U-Blox ZED-F9P RTK GPS** + harici pusula | `0x05` SHM GPS/RTK + [telemetry_sensors.cpp](../cpp/src/sensors/telemetry_sensors.cpp) |
| **Mesafe Ölçer (Rangefinder)** | **Benewake TFmini-S / TF02-Pro** *(tek nokta mesafe ölçer — **360°/3B LiDAR DEĞİLDİR**)* | [rangefinder_uart.cpp](../cpp/src/sensors/rangefinder_uart.cpp) (`0x59 0x59` UART / `DISTANCE_SENSOR`) |
| **Optik Akış** | **HereFlow / PMW3901** | [telemetry_sensors.cpp](../cpp/src/sensors/telemetry_sensors.cpp) (`OpticalFlowSensorDriver`) |
| **Kamera & Analog VTX** | **Raspberry Pi Camera Module 3 (Sony IMX708)** + Rush Tank Solo 1.6W 5.8 GHz VTX + 12S LC Filter | [camera_capture.cpp](../cpp/src/vision/camera_capture.cpp) (`libcamerasrc + tee`, `66°×41°`), [rtsp_streamer.cpp](../cpp/src/video/rtsp_streamer.cpp) |
| **İtki Sistemi (Quadcopter X)** | **4 aktif + 2 yedek Hobbywing X8 G2** (entegre motor/ESC/pervane) | `FRAME_CLASS=1`, `FRAME_TYPE=1`, `kDefaultMotorCount = 4U` ([config.hpp](../cpp/include/gokay/config.hpp)) |
| **Batarya & Güç Dağıtımı** | **12S8P Aspilsan INR18650A28** (`96 aktif + 48 yedek = 144` hücre, `44.4 V` nom / `50.4 V` tam, `22400 mAh`), **Matek FCHUB-12S V2** PDB, **Matek MikroBEC 5V/12V** (`1+1`) | `BATT_CAPACITY=22400`, `BATT_LOW_VOLT=43.2`, `BATT_CRT_VOLT=41.4` |
| **Haberleşme & Kumanda** | **Holybro SiK Telemetry Radio V3**, **RadioMaster Boxer CC2500** (+ İHA tarafı RC Alıcı), FTDI FT232RL / CP2102 | [rf_bridge.cpp](../cpp/src/comms/rf_bridge.cpp), [gcs_gateway.cpp](../cpp/src/comms/gcs_gateway.cpp) |
| **Aktif Modüler Faydalı Yükler (3 Profil)** | **`MODE1` Gaz Tespiti** (MQ-4, BME680, ADS1115, 5V mikro vakum pompası), **`MODE2` Zirai İlaçlama** (FL-2203 12V pompa, YF-S401 debimetre, AOD4184/IRF520 MOSFET, 12V 5A Buck), **`MODE3` Arazi Tohumlama** (EMAX ES08MD II dijital servo, TCST2103/ITR9606 optokuplör, GX12-4, 5V 3A UBEC) | [module_interface.hpp](../cpp/include/gokay/module_interface.hpp), [module_profiles.cpp](../cpp/src/control/module_profiles.cpp), [modes.json](../config/modules/modes.json) |

### 1.2 BOM'da Bulunmayan / Arşivlenmiş Donanımlar (Zorunlu Kapıdan Çıkarılmıştır)
- **24 GHz mmWave Radar:** **YOK** (BOM'da bulunmaz; zorunlu sensör kapısında değildir).
- **360° / 3B LiDAR:** **YOK** (BOM'daki TFmini-S/TF02-Pro yalnızca **tek nokta rangefinder**'dır; `SensorHealthConfig::lidar_installed = false` varsayılandır).
- **FLIR Lepton Termal Kamera:** **YOK** (`CMakeLists.txt` içinde `GOKAY_HAS_THERMAL=OFF` varsayılandır; açılışta sahte termal hatası üretmez).
- **Fiziksel NFC Okuyucu Çipi (PN532 / RC522 vb.):** **BOM'DA YOK / TANIMSIZ** (BOM'da yalnızca `MODÜL BAĞLANTI KONNEKTÖRÜ` vardır). Donanım seçilip pinout belgelenene kadar `UnconfiguredHwNfcProvider` **fail-closed (`ModuleMode::None` / `SAFE_IDLE`)** olarak kalır.
- **Eski 8 kg İKA & WGM46-A Kepçe Mekanizması:** **ARŞİVLENDİ / KALDIRILDI** (bkz. [IKA_GEREKSINIMLERI.md](./IKA_GEREKSINIMLERI.md); yerine genel `PAYLOAD_ARM_INTERLOCK` ve `IModuleProfile` kullanılmaktadır).

---

## 2. AÇIK DONANIM BLOKERİ: `2× XR 6S 30A` BMS Güç Hattı Riski

> [!CAUTION]
> **OPEN HARDWARE BLOCKER — ENERJİLİ MOTOR TESTİ ENGELLİDİR (`2× XR 6S 30A` BMS):**
> 1. **Doğrulanmış BOM Bulgusu:** [PARÇA.docx](../elektronik%20devre%20bilgi/PAR%C3%87A.docx) tablosu `BMS | BATARYA VE GÜÇ SİSTEMİ | XR 6S 30A | 2` kaydını ([ee info.txt](../elektronik%20devre%20bilgi/ee%20info.txt) satır 16: `XR 6S 30A (2 adet)`) listelemektedir.
> 2. **Akım Uyumsuzluğu:** `~28 kg` MTOW `4× Hobbywing X8 G2` quadcopter'in hover ve tırmanış akımı **`~70–140+ A`** aralığındadır. `30 A` sürekli akım sınırlı `XR 6S 30A` BMS modüllerinin ana itki deşarj hattına seri bağlanması uçuş ortası ani güç kesintisi, aşırı ısınma ve MOSFET arızası riski doğurur.
> 3. **Şema Belirsizliği:** [sema1.png](../elektronik%20devre%20bilgi/sema1.png) ve [sema2.png](../elektronik%20devre%20bilgi/sema2.png) çizimleri **BMS bağlantı topolojisini (yalnız şarj/dengeleme mi, yoksa deşarj hattı üzerinde mi olduğunu) GÖSTERMEMEKTEDİR**.
> 4. **Zorunlu Kural:** BMS bağlantısının "yalnız şarj" veya "deşarj" olduğu **varsayılmayacaktır**. Elektrik/elektronik ekibi güncel güç bağlantı şemasını teslim edip fiziksel masaüstü yük doğrulamasıyla ana itki deşarj yolunun tam uçuş akımına (`>= 165 A` tepe) dayanıklı olduğunu ve `30 A` BMS MOSFET'lerinden geçmediğini yazılı olarak kanıtlamadan **hiçbir enerjili motor testi başlatılamaz**.

---

## 3. Doğrulama Durumu Özeti (Dürüst Durum Matrisi)

| Doğrulama Katmanı | Kapsam / Komut | Durum |
| :--- | :--- | :--- |
| **Native C11/C++20 Birim, ABI, Güvenlik & SITL/HIL Testleri** | CMake + `ctest` (`cpp/tests/`, **20 hedef**: `test_shm_abi_c` + 19 C++20 GoogleTest — `test_safety_daemon`, `test_pixhawk_mavlink`, `test_fault_injection`, `test_sitl_hil` vb.) + ASan/UBSan/TSan | **SITL / Birim Testi Doğrulandı (SITL/Unit Verified)** |
| **ArduPilot `.param` ↔ Doküman Parite Testi** | `python -B -m unittest tests/test_ardupilot_params.py -v` (`2/2 OK`) | **Birim Testi Doğrulandı (Unit Verified)** |
| **`gokay_safetyd` Statik Hijyen Kapısı** | `nm -u` ile `0 malloc/free`, `0 libstdc++`, `0 libzmq`; `gokay_launcher --verify-plan` ile `0` Python süreci | **Build / Statik Analiz Doğrulandı** |
| **Raspberry Pi 4 `PREEMPT_RT` Benchmark & Termal Ölçüm** | `scripts/run_rpi_benchmark.sh` (`achieved_hz`, `jitter_p95_ms`, `vcgencmd get_throttled`, `SoC < 75 °C`) | **Gerçek Donanım Gerekli (Pervanesiz Masaüstü Testi Bekleniyor)** |
| **Fiziksel Pixhawk 6C TELEM2 UART + `gokay_safetyd <= 200 ms` Röle Kesme** | RPi 4 `/dev/ttyAMA0` @ `921600` ↔ Pixhawk 6C `TELEM2`, `SIGSTOP`/`SIGKILL` röle kesme & UART devralma | **Gerçek Donanım Gerekli (Pervanesiz Masaüstü Testi Bekleniyor)** |
| **Güç Sistemi & `2× XR 6S 30A` BMS Topoloji Doğrulaması** | Elektrik şeması + fiziksel güç hattı ölçümü (`Matek FCHUB-12S V2`, `Matek MikroBEC` 5V rayı) | **AÇIK DONANIM BLOKERİ (Enerjili Motor Testi Öncesi Zorunlu)** |
| **Gerçek Sensör & Modüler Faydalı Yük Masaüstü Testi** | ZED-F9P, TFmini-S/TF02-Pro, HereFlow, IMX708 + Rush Tank Solo VTX, `MODE1`/`MODE2`/`MODE3` | **Gerçek Donanım Gerekli (Pervanesiz Masaüstü Testi Bekleniyor)** |

> [!IMPORTANT]
> Depoda henüz fiziksel Raspberry Pi 4 veya Pixhawk 6C donanımından alınmış bench/saha logu veya RPi 4 gerçek zamanlı benchmark raporu bulunmamaktadır. SITL ve CTest sonuçları gerçek donanım doğrulamasının yerine geçmez.

---

## 4. Pervanesiz Fiziksel Masaüstü (Bench) Test Prosedürü

> **Güvenlik Uyarısı:** Tüm masaüstü doğrulamalarında **4× Hobbywing X8 G2 pervaneleri mutlaka sökülü** olmalı, modüler faydalı yük aktüatörleri güvenli kelepçe/kilit altında tutulmalı ve Bölüm 2'deki **`2× XR 6S 30A` BMS donanım blokeri** çözülmeden motorlara güç verilmemelidir.

1. **Ön Yazılım ve Parametre Doğrulaması (Geliştirme PC / RPi 4):**
   ```bash
   cmake -S . -B build -DGOKAY_BUILD_TESTS=ON -DGOKAY_HAS_THERMAL=OFF
   cmake --build build -j
   ctest --test-dir build --output-on-failure
   python3 -B -m unittest tests/test_ardupilot_params.py -v
   ```
2. **Pixhawk 6C Parametre Yükleme & Bağlantı:**
   - [gokay_failsafe.param](../config/ardupilot/gokay_failsafe.param) dosyasını Pixhawk 6C'ye yükleyin (`FRAME_CLASS=1`, `FRAME_TYPE=1`, `SERIAL2_PROTOCOL=2`, `SERIAL2_BAUD=921`, `BATT_CAPACITY=22400`, `SERVO9_TRIM=1100`).
   - Pixhawk 6C `TELEM2` hattını Raspberry Pi 4 `/dev/ttyAMA0` (`921600` baud) portuna bağlayın; `Matek MikroBEC` 5V rayının yük altında `>= 4.95 V` olduğunu (`vcgencmd get_throttled == 0x0`) ölçün.
3. **Süreç Planı & RT Başlatma Kontrolü (`0` Python Süreci):**
   ```bash
   ./scripts/start_gokay_cpp.sh --check
   ./build/gokay_launcher --verify-plan
   ```
4. **Hata Enjeksiyonu & Donanım Kabul Adımları (Bkz. [SAHA_TEST_PLANI.md](./SAHA_TEST_PLANI.md) Kademe (a)):**
   - **Adım A — Telemetri & Sensör Tazeliği:** `0x05` (ZED-F9P), `0x06` (TFmini-S/TF02-Pro `0x59 0x59` / `DISTANCE_SENSOR`), `0x07` (4× ESC/IMU) ve `SYS_STATUS` paketlerinin CRC32 hatasız aktığını kaydedin.
   - **Adım B — `gokay_safetyd` Durum A (`flight_core` `SIGSTOP`/`SIGKILL`):** `<= 200 ms` içinde `PAYLOAD_ARM_INTERLOCK` röle GPIO'sunun `LOW` olduğunu ve `MAV_CMD_NAV_LOITER_UNLIM` + `v=0` gönderildiğini doğrulayın.
   - **Adım C — `gokay_safetyd` Durum B (`pixhawk_mavlink` `SIGSTOP`/`SIGKILL`):** `> 200 ms` heartbeat kesintisinde `SIGKILL + ESRCH` sonrası `/dev/ttyAMA0` portunun devralınarak statik `LOITER` gönderildiğini doğrulayın.
   - **Adım D — Modüler Faydalı Yük (`IModuleProfile`) & ARMED Kilidi:** `ModuleMode::None` iken çıkışın `%100 LOW` kaldığını, `MODE1`/`MODE2`/`MODE3` profillerinin zarf dışı durumda kesildiğini ve `ARMED` iken mod değişiminin `RejectedArmed` ile engellendiğini kaydedin.
   - **Adım E — RPi 4 Benchmark Raporu:**
     ```bash
     ./scripts/run_rpi_benchmark.sh
     ```
     Çıktı (`storage/logs/rpi_native_benchmark_report.{md,json}`), SQLite kara kutu `.db` ve ArduPilot `.bin` logları hakem kanıt paketine eklenir.
