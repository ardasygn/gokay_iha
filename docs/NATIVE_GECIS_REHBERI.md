# GÖKAY İHA — Native (C11 / C++20) Geçiş ve Mimari Rehberi

> [!IMPORTANT]
> Bu belge, GÖKAY İHA uçuş bilgisayarı (**Raspberry Pi 4**) yazılımının Python tabanından **hibrit C11 / C++20** tabanlı gerçek zamanlı (native) mimariye geçişindeki kesinleştirilmiş teknik kuralları, dil ve ABI sınırlarını, çekirdek dağılımını, haberleşme mimarisini, kamera/görüntü standartlarını ve ARM64 derleme/CI politikasını tanımlar. Tüm alt bileşenler için bu belge ile birlikte [IPC_CONTRACT.md](./IPC_CONTRACT.md) ve [ARCHITECTURE_DECISIONS.md](./ARCHITECTURE_DECISIONS.md) bağlayıcıdır.

> [!NOTE]
> Bu belgede yer alan tüm frekans, gecikme, jitter, FPS, sıcaklık ve CPU/RAM sayıları **garanti edilen değerler değil, gerçek Raspberry Pi 4 + Pixhawk 6C donanımı üzerinde doğrulanacak mühendislik hedefleridir**. Masaüstü (`ctest`) veya SITL/HIL doğrulaması gerçek uçuşa elverişlilik anlamına gelmez; uçuşa elverişlilik yalnızca aşamalı saha test kapıları ile kanıtlanır.

---

## 1. Neden Native (C11 / C++20) Mimariye Geçiyoruz?

* **Zamanlama Determinizmi:** CPython GIL (Global Interpreter Lock) çekişmesini ve Garbage Collector (GC) duraksamalarını ortadan kaldırarak uçuş kontrol ve güvenlik döngülerinde öngörülebilir zamanlama sağlamak (RPi 4 hedefi: aktif kontrolde `50–100 Hz`, güvenlik servisinde `200 Hz`, jitter P95 `< 5 ms`).
* **Bellek ve Termal Yönetim:** Çoklu Python yorumlayıcılarının bellek ayak izini ve yorumlama yükünü azaltarak BCM2711 SoC üzerinde ısıl kısılmayı (`throttled == 0x0`, SoC `< 75 °C`) önlemeye yardımcı olmak.
* **Doğrudan Donanım ve Sistem Erişimi:** POSIX paylaşımlı bellek (`/dev/shm`), `mlockall`, `SCHED_FIFO`, seri UART (`/dev/ttyAMA0`), `libcamera` + GStreamer (`v4l2h264enc`), `libsqlite3`, `/dev/watchdog` ve GPIO hatlarına aracı katman olmadan doğrudan erişmek.

---

## 2. Kesinleşmiş Dil Ayrımı ve C11 / C++20 ABI Sınırı

### 2.1 Üç Katmanlı Dil Sınırı
Önceki taslakta (`NATIVE_GECIS_REHBERI` uzak sürüm) yer alan `sensors/`, `rf/`, `storage/` ve `video/` modüllerinin Saf C'ye çevrilmesi kararı **kaldırılmıştır**. Kesinleşmiş dil ayrımı şu şekildedir:

1. **YALNIZCA `gokay_safetyd` — Saf C11 (`-std=c11 -Wall -Wextra -Werror`):**
   * **Hedef:** `c/safety_daemon/gokay_safetyd.c` (bağımsız Güvenilir Hesaplama Tabanı — TCB).
   * **Zorunlu Kısıtlar:** Dinamik bellek tahsisi yasaktır (`malloc`, `calloc`, `realloc`, `free` yok); `libstdc++` ve `libzmq` bağlanmaz; özyineleme (recursion) ve `goto` yasaktır; yalnızca sabit genişlikli `<stdint.h>` tipleri ve kritik güvenlik karşılaştırmalarında sabit noktalı tamsayılar (`mm`, `mm/s`, `cdeg`) kullanılır; tüm döngüler üst sınırlıdır (`bounded loops`); başlangıçta `mlockall(MCL_CURRENT | MCL_FUTURE)` + yığın ön-hatalama (stack pre-faulting) uygulanır ve yalnızca `CLOCK_MONOTONIC_RAW` zaman tabanı kullanılır.
2. **Tüm Diğer RPi 4 Uçuş, Sensör, Haberleşme, Video ve Görüntü Modülleri — C++20:**
   * `core/`, `algorithms/`, `control/`, `sensors/`, `mavlink/`, `rf/`, `storage/` (`libsqlite3` üzerinde RAII), `video/` (GStreamer C API üzerinde RAII), `vision/` (NCNN + OpenCV) ve `runtime/` başlatıcısı **C++20** ile yazılır.
   * Düşük seviye C kütüphaneleri (`libsqlite3`, `libcamera`/GStreamer, `termios`, POSIX soketleri, `MAVLink c_library_v2`) C++20 RAII sarmalayıcılarıyla yönetilir; gereksiz manuel bellek hataları önlenir.
3. **Geliştirme PC'si — Python 3.12 Doğrulama & YKİ — C# .NET:**
   * Aktif `main` / `native-c-cpp` dalı temiz C11/C++20 CMake yığınıdır (`cpp/tests/`, 20 CTest hedefi); Python yalnızca ArduPilot `.param` parite doğrulamasında (`scripts/verify_ardupilot_params.py` ve `tests/test_ardupilot_params.py`, `2/2 OK`) kullanılır. Eski v1 Python prototipinin tüm dosyaları (`runtime/`, `control/`, `core/`, `simulation/`, eski `tests/` ve `scripts/`) **`eski-python-ilk-mimari`** dalında arşivlenmiştir; Raspberry Pi 4 uçuş ortamında Python çalıştırılmaz.
   * Yer Kontrol İstasyonu (YKİ) uygulamaları: `apps/aikamera/` (WPF C# `.NET 9`) ve `apps/GokayNavControl/` (`.NET MAUI`).

### 2.2 C11 / C++20 Ortak ABI Sınır Kuralları
`gokay_safetyd` (C11) ve C++20 süreçleri `/dev/shm/gokay_*` üzerinde bellek paylaştığı için aşağıdaki ABI kuralları zorunludur:

* **Tek Ortak ABI Başlığı:** `c/include/gokay/shm_abi.h` (`#ifdef __cplusplus extern "C" { #endif` korumalı).
* **Sabit Düzen:** Yapılarda yalnızca `<stdint.h>` sabit genişlikli tipleri (`uint8_t`, `uint16_t`, `uint32_t`, `int32_t`, `uint64_t`) ve açık dolgu (`_pad`) alanları kullanılır; `#pragma pack(1)` **yasaktır**; `bool`, derleyiciye bağlı `enum` boyutları veya C++ sınıfları ABI yapısına konmaz.
* **Hizalama ve Doğrulama:** Yapılar `alignas(8)` veya önbellek satırı izolasyonu gereken kontrol başlıklarında `alignas(64)` hizalanır; her iki dilde de `sizeof` ve `offsetof` için `_Static_assert` / `static_assert` zorunludur.
* **Atomik Erişim Köprüsü:** C11 `<stdatomic.h>` `_Atomic` tipleri doğrudan C++20 başlığına açılmaz. Paylaşımlı kontrol kelimeleri düz `uint32_t` / `uint64_t` olarak tanımlanır ve C11 ile derlenen ince atomik erişim katmanı (`c/include/gokay/shm_atomic_ops.h` + `c/src/shm_atomic_ops.c`, `extern "C"` bağlantılı) veya `std::atomic_ref<uint32_t>::is_always_lock_free` doğrulaması üzerinden erişilir (ayrıntılar: [IPC_CONTRACT.md](./IPC_CONTRACT.md)).

---

## 3. Raspberry Pi 4 Çekirdek Dağılımı, Gerçek Zamanlılık ve UART Güvenliği

### 3.1 Çekirdek (CPU) İzolasyonu ve `SCHED_FIFO` Hiyerarşisi
Çekirdek komut satırı parametreleri (`isolcpus=domain,managed_irq,3 nohz_full=3 rcu_nocbs=3 irqaffinity=0`) ve süreç başlatıcı (`gokay_launcher` / `systemd`) ile 4 çekirdek şu şekilde ayrılır:

| Çekirdek | Çalışan Süreçler / Görevler | Dil / Motor | Zamanlama / Öncelik |
| :--- | :--- | :--- | :--- |
| **Core 0** | Linux OS, donanım kesmeleri (`irqaffinity=0`), ağ (UDP `14550`/`14555`, MediaMTX), GStreamer kamera yakalama + RTSP (`v4l2h264enc`), `blackbox_sqlite`, `gcs_gateway`, `rf_bridge`, `module_mgr`, `gokay_launcher` | C++20 (GStreamer, `libsqlite3`, ZMQ) | Standart CFS (`SCHED_OTHER`). SD kart ve ağ gecikmeleri Core 3'ü etkilemez. |
| **Core 1 & 2** | `vision_proc` (NCNN çıkarım + asenkron takipçi + `target_verifier`, `num_threads=2`) | C++20 (NCNN, OpenCV) | `SCHED_OTHER` / `taskset -c 1,2`. Yüksek CPU yükünde Core 3'ü kilitlemez. |
| **Core 3** | `gokay_safetyd` (`200 Hz` hedef)<br>`pixhawk_mavlink` + kritik UART I/O<br>`flight_core` (`MissionFSM`, `Arbiter`, `SafetySupervisor`, `50–100 Hz` hedef) | **Saf C11** (`gokay_safetyd`)<br>**C++20** (`pixhawk_mavlink`, `flight_core`) | `SCHED_FIFO`: **`gokay_safetyd` (80)** > **`pixhawk_mavlink` (65)** > **`flight_core` (60)**. Tüm Core 3 süreçlerinde `mlockall`. |

> **Önemli Gerçek Zamanlılık Notları:**
> 1. `pixhawk_mavlink` önceliğinin (`65`) `flight_core`'dan (`60`) yüksek olması, `flight_core` döngüsü aşırı yüklendiğinde `gokay_safetyd` Durum A acil komutunun `pixhawk_mavlink` üzerinden Pixhawk'a ulaşmasının aç bırakılmasını (starvation) önler; `pixhawk_mavlink` her döngüde sınırlı (`< 0.5 ms`) non-blocking I/O yapar.
> 2. Çekirdek ataması (`isolcpus`/`taskset`) tek başına sert gerçek zamanlılık (hard RT) garantisi vermez: Raspberry Pi OS Bookworm standart `PREEMPT` çekirdek kullanır ve BCM2711 üzerindeki 4 çekirdek **1 MB ortak L2 önbelleği** ile SDRAM bellek veriyolunu paylaşır (`sched_rt_runtime_us = 950000` korunur). Gerçek gecikme ve jitter sınırları donanım üzerinde `cyclictest` + tam kamera/NCNN/disk yükü altında doğrulanacaktır.
> 3. **Bloklanmayan (Non-blocking) Kural:** Core 3 üzerindeki `flight_core`, Core 1–2'deki `vision_proc`'tan yeni kare gelmesini **asla beklemez**; daima SHM üzerindeki son geçerli hedef durumunu (`Wait-Free Triple Buffer`) okur.

### 3.2 TELEM2 UART (`/dev/ttyAMA0`) Tek-Yazıcı Tahkim Protokolü
Pixhawk 6C TELEM2 hattında paket çarpışmasını önlemek için tek-yazıcı sahipliği zorunludur:
* **Normal Çalışma:** `/dev/ttyAMA0` portu `flock(LOCK_EX | LOCK_NB)` ve `ioctl(TIOCEXCL)` ile yalnızca `pixhawk_mavlink` tarafından tutulur; `gokay_safetyd` normal durumda UART'a yazmaz.
* **Durum A (`flight_core` dondu, `pixhawk_mavlink` canlı):** `gokay_safetyd`, `SHM_SAFETY_STATE` zaman aşımını (`> 200 ms`) veya CRC hatasını tespit ettiğinde faydalı yük röle GPIO'sunu derhal `LOW` yapar ve `SHM_EMERGENCY_OVERRIDE` (Lock-Free SPSC Ring Buffer) üzerinden `pixhawk_mavlink`'e `MAV_CMD_NAV_LOITER_UNLIM` + sıfır hız komutu bastırır. Tek UART yazıcısı korunur.
* **Durum B (`pixhawk_mavlink` dondu/çöktü):** `gokay_safetyd`, `SHM_MAVLINK_HEARTBEAT` (`0x0C`) üzerinden `pixhawk_mavlink` kalp atışının `> 200 ms` kesildiğini görürse önce faydalı yük rölesini `LOW` yapar, ardından `mavlink_pid` sürecine `SIGKILL` gönderip `kill(pid, 0) == -1 && errno == ESRCH` ile sürecin tamamen kapandığını doğruladıktan **sonra** `/dev/ttyAMA0` portunu devralır ve statik bayt dizisinden `MAV_CMD_NAV_LOITER_UNLIM` gönderir.
* **Katman 3 Donanım Koruması:** Pixhawk 6C üzerinde `GUID_TIMEOUT`, `FS_GCS_ENABLE`, `FS_THR_ENABLE`, `BATT_FS_*` ve `FENCE_*` parametreleri son savunma hattıdır.

---

## 4. Hibrit IPC Mimarisi Özeti

> Tüm bellek düzenleri, CRC32 kapsamı, kanal ID'leri ve kurtarma kuralları [IPC_CONTRACT.md](./IPC_CONTRACT.md) belgesinde normatif olarak tanımlanmıştır.

* **Tekil Taşıma Sahipliği:** Her veri kanalının tek bir birincil taşıma mekanizması vardır; aynı veri hem POSIX SHM hem ZeroMQ üzerinden çift yayınlanmaz.
* **POSIX SHM (`/dev/shm/gokay_*`) — Zaman-Kritik & Yüksek Frekanslı Yol (Sıfır ZeroMQ):**
  * `gokay_safetyd <-> flight_core <-> pixhawk_mavlink` hattında **`libzmq` kesinlikle yoktur**.
  * **Geleneksel SeqLock Yasaktır:** Atomik olmayan veri yükü (payload) okumalarının yazıcıyla yarışması C11/C++20 bellek modelinde **Data Race / Undefined Behavior (UB)** oluşturduğu için geleneksel `SeqLock` reddedilmiştir.
  * **Onaylı Primitifler:** Son-durum SPSC kanalları (`0x01`, `0x02`, `0x05`..`0x0A`, `0x0C`) için **Wait-Free Triple Buffering** (3 özel slot + 1 atomik `ctrl_state`), sıralı komut/override SPSC kanalları (`0x03`, `0x04`) için **Lock-Free SPSC Ring Buffer** ve kamera kareleri (`0x0B`) için tekil GStreamer `shmsink` soketi (`/run/gokay/cam_shm.sock`).
  * **Zorunlu Alanlar ve Revizyonlar:** Tüm SHM yapıları `CLOCK_MONOTONIC_RAW` (`timestamp_ns`), IEEE 802.3 CRC32 ve `schema_version = 1U` taşır. `SHM_MAVLINK_HEARTBEAT` (`0x0C`) `pixhawk_mavlink` canlılığını `gokay_safetyd`'ye bildirir; `SHM_SENSOR_MOTORS_IMU` (`0x07`) 4 aktif Quadcopter (+2 yedek BOM) ve gelecek çok-rotor genişlemesi için `MAX_ESC_CHANNELS = 8` rezervi taşır; `SHM_SAFETY_STATE` (`0x01`) İKA yerine modüler faydalı yük alanları (`active_module_mode`, `is_armed`, `request_payload_actuate`, `payload_safety_ok_mask`) taşır.
  * **Saat ve 5 Hz Stale Düzeltmesi:** Süreç-göreli `_BOOT_PERF_COUNTER` kaldırılır; `STANDBY_5HZ` (`200 ms` periyot) modunda sensör tazelik sınırı `max(active_max_age_ms, 350 ms)` olarak ölçeklenir (`gokay_safetyd` kalp atışı ise her modda sabit `200 ms` kalır).
* **ZeroMQ (`ipc:///run/gokay/*.sock` lokal / `tcp://` opsiyonel) — Kontrol Düzlemi & Non-RT:**
  * `Z01..Z08`: `telemetry/battery_pdb`, `telemetry/safety_events` (**PUSH connect -> PULL bind**, çoklu üreticide `EADDRINUSE` önlemek için), `telemetry/decision_audit`, `telemetry/system_health`, `telemetry/blackbox_snapshot`, `gcs/pilot_cmd`, `flight_core/status` ve yalnızca PC SITL için `sitl/telemetry`.
  * Core 3 RT döngüsü ZMQ soketlerinde asla bloklanmaz (`ZMQ_DONTWAIT`).
  * C# YKİ (`apps/aikamera`, `apps/GokayNavControl`) `NetMQ` kullanmaz; YKİ bağlantısı MAVLink v2 UDP `14550`, RF JSON UDP `14555` ve RTSP `8554` / HLS `8888` üzerindendir.

---

## 5. Gerçek Dosya Bazlı Dönüşüm Listesi ve Python Emeklilik Kuralı

Önceki dokümanlarda tespit edilen dizin tutarsızlıkları (`sensors/` konumunun kökte olması, `drivers/pixhawk_bridge.py` dosyasının yalnızca 8 satırlık re-export olması, `runtime/main.py` ve `runtime/run_multiprocess.py` dosyalarının kökte değil `runtime/` altında bulunması) düzeltilmiş tam dönüşüm tablosu aşağıdadır:

### A. Saf C11 Hedefi (1 Yeni İkili + 1 Ortak ABI Katmanı)
| Kaynak / Tasarım | Hedef C11 Dosyası | Sorumluluk |
| :--- | :--- | :--- |
| `docs/SAFETY_C_DAEMON_DESIGN.md` | `c/safety_daemon/gokay_safetyd.c` | `200 Hz` `SCHED_FIFO(80)` bağımsız güvenlik daemon'ı, `/dev/watchdog`, röle GPIO, Durum A/B UART tahkimi |
| `core/messages.py` (güvenlik/SHM ABI) | `c/include/gokay/shm_abi.h`, `c/include/gokay/shm_atomic_ops.h`, `c/src/shm_atomic_ops.c` | C11/C++20 ortak sabit genişlikli SHM yapıları, CRC32, Wait-Free Triple Buffer & SPSC Ring Buffer atomik işlemleri |

### B. Tarihsel Python v1 -> Native C++20 Dönüşüm Haritası (v1 Python `eski-python-ilk-mimari` Dalında Arşivlenmiştir)
| Mevcut Python Dosyası | Önerilen Hedef C++20 Modülü | Not |
| :--- | :--- | :--- |
| `sensors/base.py`, `gps_sensor.py`, `lidar_sensor.py`, `battery_sensor.py`, `motor_sensor.py`, `radar_sensor.py` (6) | `cpp/src/sensors/telemetry_sensors.cpp`, `cpp/src/sensors/radar_uart.cpp` | `TFmini-S`/`TF02-Pro` (`0x59 0x59`) + MAVLink sensörleri -> SHM |
| `sensors/camera_sensor.py` (1) | `cpp/src/vision/camera_capture.cpp` (ve `gokay_camd`) | V4L2/OpenCV yerine tek sahipli `libcamerasrc + tee` |
| `rf/spectrum_telemetry.py` (1) | `cpp/src/comms/rf_bridge.cpp` | Yapılandırılabilir YKI IP'si + UDP `14555` |
| `storage/sql_logger.py` (1) | `cpp/src/storage/blackbox_sqlite.cpp` | `libsqlite3` + sabit kapasiteli halka tampon (`Core 0`) |
| `video/rtsp_publisher.py` (1) | `cpp/src/video/rtsp_streamer.cpp` | Linux GStreamer (`libcamerasrc -> v4l2h264enc -> rtsp`), `wsl` ve `simulation/` bağımlılıkları yok |
| `runtime/main.py`, `runtime/run_multiprocess.py` (2) | `cpp/src/runtime/flight_core_main.cpp`, `cpp/src/runtime/gokay_launcher.cpp` | `Core 3` uçuş döngüsü + çekirdek atamalı süreç başlatıcı |
| `vision/yolo_engine.py`, `target_verifier.py`, `vision_worker.py` (3) | `cpp/src/vision/ncnn_yolo.cpp`, `tracker.cpp`, `target_verifier.cpp`, `vision_worker.cpp` | `Core 1–2` NCNN + Kalman/IoU (+ opsiyonel MOSSE) + 3 kare kilidi |
| `control/arbiter.py`, `density_filter.py`, `fault_monitor.py`, `mission_fsm.py`, `safety_interlock.py`, `safety_supervisor.py`, `sensor_health.py`, `watchdog.py` (8) | `cpp/src/control/*.cpp` + `module_manager.cpp` | `Core 3` uçuş karar, güvenlik amiri ve modüler `IModuleProfile` yönetimi |
| `control/pixhawk_bridge.py` (1) | `cpp/src/comms/pixhawk_mavlink.cpp` | `MAVLink c_library_v2`, tek UART yazıcısı, `OBSTACLE_DISTANCE` sektör açısı koruması |
| `drivers/pixhawk_bridge.py` (1) | *(Birleştirildi — ayrı C++ dosyası oluşturulmaz)* | `control/pixhawk_bridge.py` için 8 satırlık ince re-export idi |
| `drivers/aikamera_bridge.py` (1) | *(Dağıtıldı — `comms/`, `video/`, `vision/` içine taşındı)* | Simülasyon bağımlılığı temizlenir |
| `mavlink/gcs_gateway.py` (1) | `cpp/src/comms/gcs_gateway.cpp` | Çift yönlü YKI UDP `14550`, aktif modül modu + gerçek `COMMAND_ACK` |
| `core/centroid_tf.py`, `clock.py`, `latest_store.py`, `messages.py`, `profiler.py`, `pubsub.py`, `rate_controller.py`, `time_synchronizer.py`, `zmq_bus.py` (9) | `cpp/src/core/*.cpp` + `cpp/include/gokay/*.hpp` | `CLOCK_MONOTONIC_RAW`, `centroid_tf` (`rot_rpy_deg` + lens distorsiyonu), SHM + ZMQ kontrol düzlemi |
| `core/terminal.py` (1) | *(RPi'ye taşınmaz — Python dev-only betiklerde kalır)* | Yalnız Windows konsol UTF-8 yardımcısı |
| `algorithms/base.py`, `autonomous_nav.py`, `collision_avoidance.py`, `pilot_override.py`, `precision_landing.py` (5) | `cpp/src/algorithms/*.cpp` | Sistematik tarama, yanal kaçış vektörü, PD hassas iniş |
| `config/settings.py`, `config/endpoints.py` (2) | `cpp/include/gokay/config.hpp` + çalışma zamanı profilleri | Saha / SITL / donanım yapılandırmaları |

### C. Eski Python v1 Araçlarının Arşivlenmesi (`eski-python-ilk-mimari`) ve Aktif Doğrulama
* Eski v1 Python simülasyon/test/betik paketleri (`simulation/*`, `tests/test_unit_components.py`, `test_preflight_scenarios.py`, `test_mission_autonomy.py`, `test_realtime_and_multiprocess.py`, `test_hardware_mavlink_hil.py`, `test_gazebo_sitl_mode.py`, `scripts/benchmark_performance.py`, `explain_flight_decisions.py`, `flight_report.py`, `hardware_bench_verify.py`, `verify_sensor_fusion.py`) geçiş tamamlandıktan sonra aktif native daldan çıkarılmış ve **`eski-python-ilk-mimari`** dalında arşivlenmiştir.
* Aktif native dalda doğrulama yalnızca CMake/CTest (`cpp/tests/`, 20 hedef) ve `tests/test_ardupilot_params.py` (`2/2 OK`, `scripts/verify_ardupilot_params.py`) ile yürütülür.

> [!NOTE]
> **Python Emekliliği Tamamlandı (Issue #15):** RPi 4 hedefinde `0` Python uçuş süreci kuralı aktiftir; eski Python uçuş paketleri aktif daldan temizlenmiş ve tarihsel referans olarak `eski-python-ilk-mimari` dalında korunmaktadır.

---

## 6. Kamera, Görüntü İşleme Bütçesi ve Donanım Mutabakatı

### 6.1 Tek Sahipli `libcamerasrc + tee` Kamera Hattı
* **Tek Sahip Kuralı:** Raspberry Pi Camera Module 3 (Sony IMX708) yalnızca `gokay_camd` (veya tek bir GStreamer yakalama süreci) tarafından açılır; çift `VideoCapture(0)` yasaktır.
* **Odak Kilidi:** `libcamerasrc` üzerinde manuel sonsuz odak (`af-mode=manual`, `lens-position=0.0`) uygulanır. Özellik adları hedef RPi OS Bookworm üzerinde `gst-inspect-1.0 libcamerasrc` ile doğrulanacak; GStreamer eklentisi desteklemiyorsa `libcamera` C++ API (`controls::AfModeManual` + `controls::LensPosition = 0.0f`) geri dönüşü (fallback) kullanılacaktır.
* **Dağıtım Topolojisi (`tee` + `leaky=downstream`):**
  * **Kol 1 (Core 0 — RTSP):** `queue max-size-buffers=2 leaky=downstream -> v4l2convert -> v4l2h264enc -> h264parse -> rtspclientsink` (MediaMTX `8554`, `720p/1080p @ 30 FPS` hedefi).
  * **Kol 2 (Core 1–2 — Vision):** `queue max-size-buffers=1 leaky=downstream -> v4l2convert/videoconvert -> videoscale -> shmsink socket-path=/run/gokay/cam_shm.sock shm-size=16777216 wait-for-connection=false sync=false`.
  * **Dürüstlük Notu:** `shmsink`/`shmsrc`, DMA-buf paylaşımı yapılmadıkça otomatik zero-copy değildir (`416x416` BGR karede ~519 KB bellek kopyası olur); ancak yavaş RTSP ağı veya yavaş YOLO çıkarımı `leaky=downstream` sayesinde diğer kolu asla tıkamaz.
* **Analog 5.8 GHz VTX:** BOM'daki `Rush Tank Solo 1.6W` için TRRS kompozit video çıkışı (`enable_tvout=1`) BCM2711 bellek/saat davranışını etkileyebileceğinden `enable_tvout=1` açık vs kapalı RPi 4 benchmark karşılaştırması yapılacaktır.

### 6.2 RPi 4 Görüntü İşleme Bütçesi ve BCM2711 Gerçeği
* **Ayrık Ölçütler:**
  * **Takipçi çıkış temposu hedefi:** `25–30 FPS` — Birincil takipçi asenkron **Kalman + IoU**, `opencv_contrib` kurulabilirse opsiyonel `MOSSE` geri dönüşüdür.
  * **YOLO anahtar-kare çıkarım hedefi:** `<= 100 ms` (her `4–5` karede bir veya asenkron arka plan worker).
* **Cortex-A72 (ARMv8.0-A) Donanım Sınırı:** BCM2711 çekirdekleri ARMv8.2 `SDOT`/`UDOT` (INT8 nokta çarpımı) ve donanımsal `FP16` NEON komutlarını içermez. Bu nedenle `YOLOv8n` vs `YOLO11n`, `320x320` vs `416x416` ve `NCNN FP32` vs `INT8` seçenekleri `taskset -c 1,2` (`num_threads=2`) altında gerçek RPi 4 üzerinde ölçülerek seçilecektir.
* **Plaka Modeli Politikası:** Tam kare üzerinde ikinci bir model (`yolov8_plate`) RPi 4 üzerinde çalıştırılmaz; varsayılan kapalıdır veya yalnızca onaylı büyük araç kutusunun ROI bölgesinde seyrek (`<= 1–2 Hz`) tetiklenir ya da RTSP üzerinden YKİ (`apps/aikamera` DirectML GPU) tarafına devredilir.

### 6.3 Donanım BOM Mutabakatı (`PARÇA.docx` & `ee info.txt` Restorasyonu)
Depodaki `elektronik devre bilgi/` (`PARÇA.docx`, `ee info.txt`, `sema1.png`, `sema2.png`) incelemesi sonucunda aşağıdaki donanım gerçekleri ve açık noktalar kayıt altına alınmıştır:
1. **NFC Donanımı BOM'da Yoktur:** `mode1/mode2/mode3` etiket okuma gereksinimi için fiziksel NFC okuyucu çipi (PN532/RC522/vb.), veri yolu (`I2C`/`SPI`/`UART`) ve pinout BOM'da tanımlı değildir. Yazılımda `IModuleProfile` ve `IModuleIdentityProvider` soyutlamaları yazılır; fiziksel NFC sürücüsü donanım mutabakatı sağlanana kadar donanım kapısında tutulur.
2. **FLIR Lepton BOM'da Yoktur:** Zorunlu termal kamera kapısı kaldırılır (`GOKAY_HAS_THERMAL=OFF`); kamera optik parametreleri IMX219 (`62.2° x 48.8°`) yerine IMX708 (`66.0° x 41.0°` + kalibre `K, D` + `rot_rpy_deg`) olarak güncellenir.
3. **Motor Sayısı (4× Aktif Quadcopter + 2× Yedek):** `PARÇA.docx` `Hobbywing X8 G2: 6 (2'si yedek)` belirterek `sema2.png` ile uyumlu **4 aktif motorlu Quadcopter** mimarisini doğrular (`kDefaultMotorCount = 4`). SHM yapısı gelecek genişlemeler için `MAX_ESC_CHANNELS = 8` rezervi korur ve `.param` (`FRAME_CLASS`/`FRAME_TYPE`) mutabakatı zorunludur.
4. **Altimetre / Engel (TFmini-S + HereFlow vs 24 GHz Radar / 360° LiDAR):** BOM'da `Benewake TFmini-S / TF02-Pro` *(tek nokta mesafe ölçer / rangefinder — **360°/3B LiDAR DEĞİLDİR**; `0x59 0x59` UART/I2C)* ve `HereFlow / PMW3901` vardır; 24 GHz mmWave radar ve 360°/3B LiDAR yoktur. Sürücüler `TFmini-S` ve MAVLink `DISTANCE_SENSOR` öncelikli tasarlanır, `SystemFaultMonitor` BOM'da olmayan 360° LiDAR yüzünden sahte `LIDAR_BLINDED` üretmeyecek şekilde güncellenir.
5. **Güç, Batarya (`2× XR 6S 30A` BMS AÇIK DONANIM BLOKERİ) & RC Alıcı:**
   * Batarya: **Aspilsan INR18650A28** (`3.7 V`, `2800 mAh` Li-Ion) — `144` hücre (**96 aktif [12S8P]**, 48 yedek) → nominal `44.4 V`, tam şarj `50.4 V`, `22400 mAh` (`~994.6 Wh`).
   * PDB & BEC: **Matek FCHUB-12S V2** PDB + **Matek MikroBEC (5V/12V)** (`1 aktif + 1 yedek`, eski 5V BEC eksiği giderildi; RPi 4 + Pixhawk birleşik 5V akım bütçesi saha testinde doğrulanacaktır) + `12S->9V-12V 2A BEC` (VTX) + `FPV LC Power Filter (12S)`.
   * **AÇIK DONANIM BLOKERİ (`2× XR 6S 30A` BMS):** `PARÇA.docx` `BMS | XR 6S 30A | 2` listeler; `30 A` sürekli akım limiti 28 kg MTOW `4× Hobbywing X8 G2` quadcopter'in hover/tırmanış akımının (`~70–140+ A`) çok altındadır ve `sema1.png` / `sema2.png` çizimleri **BMS bağlantı topolojisini göstermemektedir**. Bağlantının yalnız şarj veya deşarj hattında olduğu **varsayılmaz**; elektrik ekibinin güncel güç şeması + fiziksel bench doğrulaması olmadan hiçbir enerjili motor testi yapılamaz.
   * RC & Pusula: `ee info.txt` artık `Radiomaster Boxer CC2500 Kumanda (+ İHA tarafı RC Alıcı)` içermektedir (kesin RX protokol/modeli kalibrasyonda yazılacaktır). `PARÇA.docx` içindeki `DAHİLİ PUSULA` yazım hatası düzeltilmiştir.
6. **Faydalı Yük BOM Durumu:** `Mode1` (Gaz Tespiti), `Mode2` (Zirai İlaçlama) ve `Mode3` (**Arazi Tohumlama**: `EMAX ES08MD II` servo, `Vishay TCST2103`/`ITR9606` yarık optokuplör, `GX12-4` 4-pin konnektör, `MCP1700-3302E` 3.3V LDO, `470pF + 2x100nF` kondansatör, metal film direnç, `12S->5V 3A` UBEC) BOM ile doldurulmuştur. `YG Hattı Korozyon Uzaklaştırma` (`profile_id >= 4`) halen BOM-boş (`UNVERIFIED`) durumdadır.

---

## 7. ARM64 Çapraz Derleme ve 4-Hatlı CI Stratejisi

Masaüstü x86_64 (`ubuntu-latest` / `windows-latest`) derlemeleri ARMv8.0-A mimari farklarını (`char` işaretsizliği, NEON/SIMD davranışları, RPi `libcamera`/`v4l2h264enc`/GPIO/`mlockall` bağımlılıkları) yakalayamaz. Bu nedenle:

* **Çapraz Derleme (Cross-Compilation):** `cmake/toolchains/aarch64-rpi4.cmake` üzerinden `aarch64-linux-gnu-gcc` (C11) ve `aarch64-linux-gnu-g++` (C++20) + `-mcpu=cortex-a72 -mtune=cortex-a72` bayrakları ile Raspberry Pi OS Bookworm 64-bit (`arm64`) sysroot'una (`libcamera`, GStreamer, OpenCV, NCNN, `libsqlite3`, `libzmq`, `libgpiod`, `MAVLink c_library_v2`) karşı derleme yapılır.
* **4 Ayrık CI Hattı:**
  1. **CI-1 Masaüstü C++20/C11 Unit + SITL (`ubuntu-latest`):** `-DGOKAY_BUILD_RPI_HW=OFF`, ASan+UBSan+TSan altında `ctest` (SHM ABI, Triple Buffer/SPSC, FSM, Arbiter, `gokay_safetyd` sahte donanım enjeksiyonu).
  2. **CI-2 ARM64 Cross-Compile Kapısı (`ubuntu-latest`):** Tüm RPi 4 hedeflerinin `aarch64` ELF üretmesi + `gokay_safetyd` ikilisinde `malloc`/`free`/`calloc`/`realloc`/`libstdc++`/`libzmq` sembollerinin bulunmadığının (`nm -u`) otomatik kontrolü.
  3. **CI-3 Python Simülasyon & Regresyon:** `simulation/`, `tests/` ve `scripts/` için Python 3.12 doğrulama hattı.
  4. **CI-4 .NET YKİ Derleme (`windows-latest`):** `apps/aikamera` ve `apps/GokayNavControl` `dotnet build`.
* **Fiziksel Hedef Doğrulaması:** Gerçek RPi 4 üzerinde kamera (`libcamerasrc` + `v4l2h264enc`), NCNN benchmark, `cyclictest` ve `gokay_safetyd` `SIGSTOP <= 200 ms` testi saha kapısı olarak yürütülür.

---

## 8. Geçiş Fazları, Erken MVP Sınırı ve Takım Kuralları

### Fazlama ve Erken MVP Sınırı
1. **Faz 1 — Altyapı & Ortak ABI (`#1`, `#2`, `#3`):** `CMakeLists.txt`, `aarch64-rpi4.cmake`, `shm_abi.h` + `shm_atomic_ops.c`, Wait-Free Triple Buffer + SPSC Ring Buffer, `CLOCK_MONOTONIC_RAW`, `IModuleProfile` (İKA kavramının çıkarılması).
2. **Faz 2 — Erken MVP Native Uçuş Çekirdeği (`#5`, `#6`, `#7`, `#8`, `#9`):** **Görüntü işleme (`#11–#13`) ve fiziksel NFC donanımı (`#4`) olmadan** çalışabilen güvenli native C11/C++20 uçuş çekirdeği (`gokay_safetyd`, `.param` failsafe, `pixhawk_mavlink`, sensörler, `MissionFSM` + `SafetySupervisor` + `Arbiter`). Erken MVP yalnızca masaüstü `ctest` + ArduPilot SITL/HIL ile doğrulanır.
3. **Faz 3 — Görüntü, Video, Kara Kutu & YKI (`#10`, `#11`, `#12`, `#13`, `#14`, `#16`, `#17`):** `libcamerasrc + tee`, NCNN + Kalman/IoU, RTSP, SQLite3 kara kutu, YKİ/RF ve gelişmiş otonomi algoritmaları.
4. **Faz 4 — Entegrasyon, Python Ayrıştırma & RPi 4 Saha Kapısı (`#15`, `#18`, `#19`, `#20`, `#4`):** `gokay_launcher`, Python simülasyon/betik bağımlılıklarının ayrıştırılarak uçuş Python kodlarının emekliye ayrılması, RPi 4 benchmark ve aşamalı saha testleri.

### Takım Kuralları
* Mevcut Python uçuş modüllerine **yeni uçuş özelliği eklenmez**; yalnızca C++ doğrulama referansı ve mevcut `simulation/`/`tests/` sürekliliği için korunur.
* `c/include/gokay/shm_abi.h` üzerinde yapılan her değişiklikte hem C11 hem C++20 hedefleri ve `ctest` ABI boyut/hizalama testleri eşzamanlı güncellenir.
* Donanım doğrulama hedefleri (hedef değerler — garanti değildir):
  * `gokay_safetyd` döngüsü: `200 Hz`, `SIGSTOP` / heartbeat kaybı müdahalesi `<= 200 ms`
  * `flight_core` aktif kontrol döngüsü: `50–100 Hz` (en az `>= 30 Hz`), jitter P95 `< 5 ms`
  * Takipçi çıkış temposu: `25–30 FPS`; YOLO anahtar-kare çıkarımı: `<= 100 ms`
  * RPi 4 termal & güç durumu: `SoC < 75 °C`, `vcgencmd get_throttled == 0x0`
