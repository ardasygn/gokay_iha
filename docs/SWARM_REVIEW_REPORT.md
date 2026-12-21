# GÖKAY İHA — Çoklu Uzman Mimari İnceleme, Hakemlik ve Tutarlılık Raporu (`SWARM_REVIEW_REPORT.md`)

> **Belge Durumu:** Faz 3 Sentez Raporu (Tarihsel İnceleme Kaydı) + **Yeni BOM Restorasyonu (`PARÇA.docx` & `ee info.txt`)** (`ARCH_LOCK.md` ile uyumlu)  
> **İnceleme Kapsamı:** Depo kökü (`gökay-safe`) kaynak kodu, `apps/aikamera`, `apps/GokayNavControl`, `docs/*.md`, `elektronik devre bilgi/*`, `.github/workflows/tests.yml` ve GitHub Issue #1–#20.  
> **Aktif Native Dal & Arşiv Notu:** Bu rapor Faz 1–3 mimari denetiminin (Python v1 -> Native C11/C++20 geçişi öncesi) tarihsel sentezidir. Eski v1 Python dosyaları **`eski-python-ilk-mimari`** dalında arşivlenmiş olup, aktif native C11/C++20 yığını CMake/CTest (`cpp/tests/`, 20 hedef) ve `tests/test_ardupilot_params.py` (`2/2`) ile doğrulanmaktadır. Fiziksel RPi 4 ve Pixhawk 6C pervanesiz bench/saha testleri henüz beklenmektedir.

> [!IMPORTANT]
> **Performans Hedefleri vs. Garanti Ayrımı:** Bu raporda geçen tüm hız, gecikme, titreşim ve termal değerler (`50–100 Hz` uçuş kontrolü, `200 Hz` `gokay_safetyd`, `25–30 FPS` takipçi çıkış temposu, `<= 100 ms` YOLO anahtar-kare çıkarımı, `< 5.0 ms` P95 jitter, `SoC < 75 °C`, `vcgencmd get_throttled == 0x0`) **Raspberry Pi 4 donanımı üzerinde ölçülerek doğrulanacak hedeflerdir (hardware-verifiable targets)**; kesin garanti olarak sunulmaz.  
> **Doğrulama Sınırı:** Masaüstü birim testleri (`ctest`), hata enjeksiyonları ve ArduPilot/Gazebo SITL testleri mantıksal/protokol doğruluğunu kanıtlar; **gerçek donanım uçuşa elverişliliğini kanıtlamaz**.

---

## 1. İnceleme Metodolojisi ve 5 Uzman Ajanın Bulgu Özeti

Bu rapor, 5 alan uzmanının Faz 1 salt-okunur denetimlerinin Faz 2'de koordinatör hakemliğiyle (`ARCH_LOCK.md`) tekilleştirilmesi sonucu hazırlanmıştır:

| Ajan | Rol | Ana Bulgular |
|---|---|---|
| **Agent 1 (`repo-auditor`)** | Depo, Dil, CI ve BOM Uyum Denetçisi | Yerel `main` (`0512f4c`) ile `origin/main` (`5b6747d` / `8647d0e`) ayrışması; 4 dosyada `"12345"` sabit anahtar gerilemesi; bozuk `refs/tags/release`; 74 `.py` dosyasının AST haritası (`simulation/`, `tests/`, `scripts/` silinecek 10 Python klasörüne %100 bağımlı); yalnız `gokay_safetyd` Saf C11, diğer RPi modülleri C++20 kararı; AArch64 cross-compile + 4'lü ayrık CI hattı; BOM'da NFC ve FLIR Lepton yokluğu. |
| **Agent 2 (`ipc-architect`)** | IPC ve Haberleşme Mimarı | 20 topic'li `ZmqBus` vs POSIX SHM çatışması; `apps/aikamera` / `GokayNavControl` içinde `NetMQ` bulunmadığının kanıtlanması (yalnız UDP `14550`/`14555` + RTSP `8554`); klasik non-atomic `SeqLock`'un C11/C++20'de Data Race UB üretmesi nedeniyle yasaklanması ve **Wait-Free Triple Buffer + Lock-Free SPSC Ring Buffer** tasarımı; `core/clock.py` süreç-içi `_BOOT_PERF_COUNTER` sapması; 5 Hz modunda `100–150 ms` yanlış stale hatası; `SAFETY_EVENTS` için `PUSH -> PULL` önerisi. |
| **Agent 3 (`rt-safety`)** | Gerçek Zamanlı Sistemler ve Güvenlik Uzmanı | Core 3 üzerinde `gokay_safetyd` (`SCHED_FIFO 80`) > `pixhawk_mavlink` (`65`) > `flight_core` (`60`) hiyerarşisi; CPU affinity'nin tek başına hard RT garantilemediği (`PREEMPT` çekirdek, 1 MB ortak L2 cache); TELEM2 UART (`/dev/ttyAMA0`) **Tek-Yazıcı Tehlikesi** ve Durum A/B devralma protokolü; `WGM46-A` İKA kilidinin modüler `PAYLOAD_ARM_INTERLOCK` yapısına çevrilmesi; ilk incelemedeki `6×` vs `4×` motor farkının yeni `PARÇA.docx` ile **4 aktif + 2 yedek Quadcopter** olarak netleşmesi ve `TFmini-S` + `ZED-F9P` + `Boxer CC2500` uyumu. |
| **Agent 4 (`vision-camera`)** | Kamera ve Görüntü İşleme Uzmanı | Python tarafında çift `VideoCapture(0)` açılışı, `wsl ffmpeg` bağımlılığı ve `raw_frame=None` yüzünden YOLO'nun hiç çalışmaması; RPi OS Bookworm'da **IMX708** için tek sahipli `libcamerasrc` (`af-mode=manual lens-position=0.0`) + `tee` (`queue leaky=downstream`) + `v4l2h264enc` / `shmsink` hattı; `shmsink` kopya gerçeği; TRRS analog VTX (`enable_tvout=1`) BCM2711 saat etkisi; IMX219 FOV (`62.2°×48.8°`) hatası; **BCM2711 Cortex-A72 (ARMv8.0-A)** `SDOT`/`FP16` yokluğu nedeniyle RPi 4 `INT8 vs FP32` ve `320×320 vs 416×416` benchmark zorunluluğu; `25–30 FPS` takipçi vs `<= 100 ms` YOLO ayrımı ve plaka/OCR'ın YKİ'ye offload edilmesi. |
| **Agent 5 (`issue-pm`)** | GitHub Issue ve Proje Yönetimi Uzmanı | `#1` ve `#2`'nin `P1-onemli` iken bunlara bağımlı `#5`, `#6`, `#12`'nin `P0-kritik` olması (öncelik tersliği); `#1/#2/#7/#9 -> P0-kritik`, `#12 -> P1-onemli (M3)`; `#9` ve `#14` üzerinden `#4` (NFC donanım belirsizliği) blokajının kaldırılması; `#18` temel CI kurulumunun `#1`'e çekilmesi; `#16/#17` paralel YKİ hattı; görüntüsüz **Erken MVP** (`#1, #2, #3, #5, #6, #7, #8, #9`) ile **Donanım/Vision/Saha (`#4, #10–#20`)** sınırının çizilmesi. |

---

## 2. Ajanlar Arası Tartışma ve Faz 2 Hakemlik Kararları

1. **Dil Sınırı (`Agent 1` vs. `NATIVE_GECIS_REHBERI_origin.md`):** Uzak rehberin `sensors/`, `rf/`, `storage/`, `video/` için önerdiği "10 dosya Saf C" kuralı, gereksiz manuel bellek riski doğurduğu gerekçesiyle reddedildi. **Karar:** Yalnızca `gokay_safetyd` Saf C11; kalan tüm RPi 4 modülleri **C++20**; PC simülasyon/test/analiz araçları **Python 3.12**; paylaşımlı ABI ise `c/include/gokay/shm_abi.h` + `shm_atomic_ops.c` / `std::atomic_ref` ile sınırlandı.
2. **IPC ve UART Tek-Yazıcı Tahkimi (`Agent 2` + `Agent 3`):** Agent 2'nin başlangıçtaki `SHM_EMERGENCY_OVERRIDE` tasarımında hem `pixhawk_mavlink` hem `gokay_safetyd` aynı UART'a yazma riski taşıyordu; ayrıca `mavlink_proc` önceliği (`50`) `flight_core`'dan (`60`) düşük kalıyordu. **Hakemlik Kararı:**
   - `SHM_MAVLINK_HEARTBEAT` (`0x0C`) eklendi.
   - Core 3 üzerinde `pixhawk_mavlink` (`SCHED_FIFO 65`), `flight_core`'dan (`SCHED_FIFO 60`) yüksek önceliğe alındı.
   - Normalde `/dev/ttyAMA0` tek yazıcısı `pixhawk_mavlink`'tir (`flock` + `TIOCEXCL`). `flight_core` donarsa (Durum A) `gokay_safetyd` röleyi `LOW` yapar ve `SHM_EMERGENCY_OVERRIDE` ile `pixhawk_mavlink` üzerinden `LOITER` basar. `pixhawk_mavlink` donarsa (Durum B) `gokay_safetyd` önce röleyi `LOW` yapar, `mavlink_pid`'ye `SIGKILL` gönderir, `kill(pid, 0) == -1 && errno == ESRCH` doğruladıktan sonra UART'ı devralır.
3. **Quadcopter (4 Aktif + 2 Yedek) ve Modüler Payload (`Agent 1` + `Agent 3` + `Agent 5`):** `PARÇA.docx` restorasyonuyla motor konfigürasyonu `4 aktif + 2 yedek Quadcopter` (`kDefaultMotorCount = 4`) olarak teyit edilirken `SHM_SENSOR_MOTORS_IMU` (`0x07`) gelecek genişlemeler için `MAX_ESC_CHANNELS = 8` rezervini korur; `SHM_SAFETY_STATE` (`0x01`) İKA/WGM46-A sabitleri yerine modüler `active_module_mode` + `payload_safety_ok_mask` yapısına geçirildi.
4. **Kamera Soket Adı ve ZeroMQ Çakışma Önlemi (`Agent 2` + `Agent 4`):** GStreamer `shmsink` soket yolu `/tmp` yerine systemd `RuntimeDirectory=gokay` altında `/run/gokay/cam_shm.sock` olarak standartlaştırıldı; `SAFETY_EVENTS` (`Z02`) için çoklu üretici `EADDRINUSE` riskine karşı `PUSH connect -> PULL bind` kalıbı kilitlendi.

---

## 3. Tespit Edilen 7 Ana Tutarsızlık (Tam 7-Başlıklı Çözüm Matrisi)

### Tutarsızlık #1: Hibrit IPC Mimarisi (ZeroMQ vs. POSIX SHM ve `SeqLock` UB)

1. **Mevcut durum:** `core/zmq_bus.py`, `config/endpoints.py`, `runtime/run_multiprocess.py`, `docs/MIMARI_VE_DIZIN_YAPISI.md` ve `NATIVE_GECIS_REHBERI_origin.md` Bölüm 3 tüm süreçler arası iletişimi ZeroMQ + MsgPack (20 topic) üzerine kurarken; `docs/SAFETY_C_DAEMON_DESIGN.md`, `NATIVE_GECIS_REHBERI_origin.md` Bölüm 5 (`shmsink`) ve Issue #2/#6/#9 POSIX SHM (`/dev/shm`) istemektedir. Ayrıca `docs/MIMARI_VE_DIZIN_YAPISI.md` C# YKİ'nin `NetMQ` kullandığını iddia etmekte; `core/clock.py` süreç-göreli `_BOOT_PERF_COUNTER` kullanmakta; `config/settings.py` ise `5 Hz` (`200 ms`) modunda `100–150 ms` stale eşikleriyle yanlış bayatlama üretmektedir.
2. **Çelişkinin kaynağı:** Python prototipinde çok süreçlilik için tek tip `ZmqBus` seçilmiş, ardından paralel açılan `SAFETY_C_DAEMON_DESIGN.md` ve Issue #2/#6 kritik yol için POSIX SHM getirmiş; ancak bu iki tasarım birleştirilmemiş, geleneksel `SeqLock` seçiminin C11/C++20 bellek modeli etkisi incelenmemiştir.
3. **Teknik risk:**
   - `libzmq` arka plan thread'leri, `malloc` tahsisleri ve MsgPack serileştirmesi `gokay_safetyd` sıfır-heap/determinizm kuralını bozar.
   - Aynı verinin hem SHM hem ZMQ'dan taşınması çift kopya ve split-brain üretir.
   - Non-atomic payload okuyan geleneksel `SeqLock`, C11 (§5.1.2.4) ve C++20 (`[intro.races]`) altında **Data Race / Undefined Behavior (UB)** doğurur; yazıcı ortada `SIGKILL` alırsa okuyucu spin-wait'e takılabilir.
   - `core/clock.py` süreçler arası saat kaymasına, `5 Hz` `100–150 ms` eşikleri ise sahte sensör kaybına yol açar; `SAFETY_EVENTS`'te çoklu `PUB` bind edilmesi `EADDRINUSE` riski yaratır.
4. **Önerilen karar:** **Hibrit IPC ve Tekil Taşıma Sahipliği (`docs/IPC_CONTRACT.md`):**
   - **POSIX SHM (`/dev/shm/gokay_*`, `0x01`–`0x0C`):** `gokay_safetyd <-> flight_core <-> pixhawk_mavlink` hattında **%0 ZeroMQ**. SPSC son-durum kanallarında **Wait-Free Triple Buffering**, sıralı komut/override kanallarında **Lock-Free SPSC Ring Buffer**, `CLOCK_MONOTONIC_RAW`, IEEE 802.3 CRC32, `mlockall` + pre-faulting, `alignas(64)` zorunludur. Geleneksel `SeqLock` yasaktır.
   - **ZeroMQ (`ipc:///run/gokay/*.sock`, `Z01`–`Z08`):** Yalnızca kontrol düzlemi, `blackbox_sqlite` akışı, `SAFETY_EVENTS` (`PUSH -> PULL`), GCS komut/durum ve PC SITL (`Z08`). Core 3 RT döngüsü ZMQ'ya asla bloklanmaz (`ZMQ_DONTWAIT`).
   - **YKİ:** `NetMQ` kullanılmaz; YKİ yalnızca UDP `14550` (MAVLink v2), UDP `14555` (RF JSON) ve RTSP `8554` / HLS `8888` kullanır.
   - **Stale düzeltmesi:** `STANDBY_5HZ` modunda sensör stale eşiği `max(active_max_age_ms, 350 ms)`; `gokay_safetyd` heartbeat ise her modda sabit `200 ms`dir.
5. **Düzeltilmesi gereken dosyalar:** `docs/IPC_CONTRACT.md`, `docs/NATIVE_GECIS_REHBERI.md`, `docs/SAFETY_C_DAEMON_DESIGN.md`, `docs/MIMARI_VE_DIZIN_YAPISI.md`, `docs/GOREV_OTONOMISI_VE_GUVENLIK_MIMARISI.md`, gelecek `c/include/gokay/shm_abi.h`, `cpp/src/core/clock.cpp`, `cpp/src/core/shm_bus.cpp`.
6. **İlgili GitHub Issue'ları:** `#1`, `#2`, `#6`, `#7`, `#9`, `#11`, `#12`, `#13`, `#14`, `#15`.
7. **Kabul kriterleri:**
   - `gokay_safetyd` ikilisinde `nm`/`ldd` ile `libzmq` ve `malloc`/`free` sembolü **0** olur.
   - TSan + UBSan altında eşzamanlı Triple Buffer / SPSC testleri **0 data race / 0 UB** ile geçer.
   - `flight_core` `SIGSTOP`/`SIGKILL` testinde `gokay_safetyd` `<= 200 ms` içinde güvenli duruma geçer ve bozuk CRC/versiyon/stale paketler %100 reddedilir.
   - 5 Hz bekleme modunda 60 s testte `0` yanlış stale sensör düşümü doğrulanır.

---

### Tutarsızlık #2: Dil Ayrımı (Saf C11 vs. C++20 vs. Python ve C11/C++20 ABI Sınırı)

1. **Mevcut durum:** Yerel `main` Python uçuş kodu + C# .NET YKİ içerir; `NATIVE_GECIS_REHBERI_origin.md` Bölüm 4A 10 dosyayı (`sensors/*`, `rf/`, `storage/`, `video/`) C'ye, 35 dosyayı C++'a ayırır (üstelik kökte olmayan `main.py`, `run_multiprocess.py`, `aikamera_bridge.py` yollarını ve çift `pixhawk_bridge.py`'yi sayar); `gokay-uav yazılım rapor.docx` ise Core 0 için C, Core 1–2 için C++, Core 3 için C/C++ yazar.
2. **Çelişkinin kaynağı:** Harici C kütüphanesi (`libsqlite3`, GStreamer, POSIX socket/UART) kullanan her modül `NATIVE_GECIS_REHBERI_origin.md`'de yanlışlıkla "Saf C" sınıfına konmuş, C11 `<stdatomic.h>` ile C++20 `<atomic>` arasındaki ABI sınırı ise tanımlanmamıştır.
3. **Teknik risk:**
   - SQLite kuyruğu, GStreamer veya RF soketlerinin Saf C11'de yazılması manuel bellek yönetimi (`malloc`/`free` sızıntısı, buffer overflow) riskini büyütür; tersine `gokay_safetyd`'ye `libstdc++` sokulması determinizmi bozar.
   - C11 `_Atomic` ile C++20 `std::atomic` ortak başlıkta doğrudan paylaşılırsa ABI uyumsuzluğu ve sessiz bellek bozulması oluşabilir.
4. **Önerilen karar:** Kesin 3 katmanlı dil sınırı:
   - **Yalnızca `gokay_safetyd` (`c/safety_daemon/gokay_safetyd.c`) -> Saf C11:** `-std=c11 -Wall -Wextra -Werror`, sıfır heap, sıfır `libstdc++`/`libzmq`, özyineleme/goto yok, sabit-noktalı tamsayı (`mm`, `mm/s`, `cdeg`).
   - **Tüm diğer RPi 4 uçuş/sensör/haberleşme/video/kayıt/görüntü modülleri -> C++20 + RAII:** `sensors/`, `rf/`, `storage/`, `video/` dahil tüm modüller C++20'ye geçer (`drivers/pixhawk_bridge.py` `control/pixhawk_bridge.py` ile tekilleşir; `core/terminal.py` taşınmaz).
   - **Ortak ABI Sınırı:** `c/include/gokay/shm_abi.h` (`#ifdef __cplusplus extern "C"`, yalnız `<stdint.h>`, `#pragma pack(1)` yasak, `alignas(8)`/`alignas(64)`, `_Static_assert`/`static_assert`) + ince C11 atomik köprüsü `c/src/shm_atomic_ops.c` (veya `std::atomic_ref::is_always_lock_free` doğrulanmış erişim).
   - **Geliştirme PC'si -> Python 3.12 (`simulation/`, `tests/`, `scripts/`) & YKİ -> C# .NET 9 / MAUI (`apps/aikamera`, `apps/GokayNavControl`).**
5. **Düzeltilmesi gereken dosyalar:** `docs/NATIVE_GECIS_REHBERI.md`, `docs/MIMARI_VE_DIZIN_YAPISI.md`, `docs/SAFETY_C_DAEMON_DESIGN.md`, `docs/GOKAY_IHA_Yazilim_ve_Algoritma_Rehberi.pdf`, `gokay-uav yazılım rapor.docx`, yeni `c/include/gokay/shm_abi.h`.
6. **İlgili GitHub Issue'ları:** `#1`, `#2`, `#6`, `#7`, `#8`, `#9`, `#10`, `#11`, `#12`, `#13`, `#14`, `#15`, `#20`.
7. **Kabul kriterleri:**
   - `docs/NATIVE_GECIS_REHBERI.md` içindeki 44 mevcut Python modülü + 1 yeni Saf C11 `gokay_safetyd` (+ ortak ABI) tablosunda yalnız `gokay_safetyd` Saf C11, diğer RPi hedefleri C++20 ve gerçek dosya yollarıyla eşleşir.
   - Hem `gcc -std=c11` hem `g++ -std=c++20` ile derlenen `shm_abi.h` `sizeof`/`offsetof`/`alignof` testleri `ctest` içinde %100 geçer.
   - `gokay_safetyd` sembol tablosunda `malloc`, `free`, `calloc`, `realloc`, `libstdc++` bulunmaz.

---

### Tutarsızlık #3: Tek Sahipli `libcamerasrc + tee` Yakalama Hattı vs. V4L2/OpenCV, Analog VTX ve Olmayan FLIR Lepton

1. **Mevcut durum:**
   - `sensors/camera_sensor.py` ve `video/rtsp_publisher.py` her ikisi de `cv2.VideoCapture(0)` (V4L2) açar; `runtime/run_multiprocess.py` içinde iki modül aynı aygıtı eşzamanlı açmaya çalışır.
   - `sensors/camera_sensor.py` gerçek kamerada bile `raw_frame=None` döndürdüğü için `VisionWorker` / `run_multiprocess.py` içindeki YOLO hiç çalışmaz; `video/rtsp_publisher.py` ise Linux/RPi 4'te çalışmayan `wsl -d Ubuntu-22.04 -- bash -c ffmpeg` çağrısı yapar.
   - `config/settings.py` `CAMERA_WIDTH_PX=640`, `CAMERA_HEIGHT_PX=480`, `CAMERA_HFOV_DEG=62.2`, `CAMERA_VFOV_DEG=48.8` (eski IMX219 v2 değerleri) kullanır ve `core/centroid_tf.py` lens distorsiyonu ile `rot_rpy_deg` uygulamaz.
   - `PARÇA.docx` (önceki `parça.pdf`) ve `ee info.txt` yalnız **1× Raspberry Pi Camera Module 3 (Sony IMX708)** ve **Rush Tank Solo 1.6 W 5.8 GHz Analog VTX (3.5 mm TRRS kompozit)** içerir; **FLIR Lepton termal kamera BOM'da yoktur**. Buna rağmen Issue #11 V4L2/OpenCV RGB yakalama ve zorunlu FLIR Lepton istemektedir.
2. **Çelişkinin kaynağı:** `NATIVE_GECIS_REHBERI_origin.md` Bölüm 5 IMX708 için `libcamerasrc + tee` (`AfMode=Manual`, `LensPosition=0.0`, `shmsink` "sıfır kopyalama") belirlerken, Issue #11 ve #13 eski V4L2/OpenCV + Lepton tasarımında kalmış ve `enable_tvout=1` kompozit VTX etkisi hiç analiz edilmemiştir.
3. **Teknik risk:**
   - RPi OS Bookworm (64-bit) üzerinde doğrudan V4L2 `VideoCapture(0)` ISP pazarlığında çöker veya ikinci açılışta `Device or resource busy` verir.
   - IMX708 mekanik VCM lensi sonsuz manuel odağa (`af-mode=manual lens-position=0.0`) kilitlenmezse motor titreşiminde jöle efekti (jello) üretir (*not: `gst-inspect-1.0 libcamerasrc` ile hedefte property desteği doğrulanmalıdır*).
   - `tee` sonrası kollarda `queue leaky=downstream` olmazsa yavaş RTSP istemcisi Vision kolunu (veya yavaş YOLO RTSP kolunu) kilitler.
   - `shmsink`/`shmsrc` DMA-buf olmadan otomatik zero-copy değildir (~519 KB/kare kopya ve IPC framing içerir).
   - `enable_tvout=1` (3.5 mm TRRS analog VTX) BCM2711 çekirdek/bellek saat PLL'lerini 108 MHz katlarına kilitleyerek bellek-yoğun iş yüklerini ~%20'ye kadar yavaşlatabilir.
   - Olmayan FLIR Lepton için zorunlu sağlık kapısı ve yanlış IMX219 FOV değerleri sistemde sahte hata ve hedef konum sapması yaratır.
4. **Önerilen karar:**
   - **Tek Sahipli GStreamer Hattı (`gokay_camd` / `camera_capture.cpp` + `rtsp_streamer.cpp`):** Yalnızca tek süreç `libcamerasrc` (`1280x720@30`, `NV12`, `af-mode=manual lens-position=0.0`, yoksa libcamera C++ API fallback) açar -> `tee`:
     - **Kol 1 (Core 0 — RTSP):** `queue max-size-buffers=2 leaky=downstream -> v4l2convert -> v4l2h264enc (level=4) -> h264parse -> rtspclientsink` (MediaMTX `8554`, `wsl` yok).
     - **Kol 2 (Core 1–2 — Vision):** `queue max-size-buffers=1 leaky=downstream -> videoconvert/v4l2convert -> videoscale (416x416 veya 320x320) -> shmsink socket-path=/run/gokay/cam_shm.sock wait-for-connection=false sync=false`.
   - RPi OS Bookworm'da `gstreamer1.0-libcamera`, `gstreamer1.0-plugins-good`, `gstreamer1.0-plugins-bad` eklentileri doğrulanır; `shmsink` bellek kopyası olduğu açıkça belgelenir.
   - **FLIR Lepton** zorunlu listeden çıkarılıp opsiyonel (`GOKAY_HAS_THERMAL=OFF`) yapılır; `config/settings.py` / `config.hpp` ve `centroid_tf.cpp` **IMX708** (`66.0° × 41.0°` + kalibre `K, D` + `rot_rpy_deg`) olarak güncellenir.
   - **Analog VTX:** `enable_tvout=1` açık vs kapalı RPi 4 benchmarkı zorunlu tutulur; bütçeyi bozarsa harici HDMI-AV veya ayrı FPV kamera tercih edilir.
5. **Düzeltilmesi gereken dosyalar:** `sensors/camera_sensor.py`, `video/rtsp_publisher.py`, `runtime/run_multiprocess.py`, `config/settings.py`, `core/centroid_tf.py`, `core/messages.py`, `docs/NATIVE_GECIS_REHBERI.md`, gelecek `cpp/src/vision/camera_capture.cpp`, `cpp/src/video/rtsp_streamer.cpp`.
6. **İlgili GitHub Issue'ları:** `#2`, `#11`, `#13`, `#19`.
7. **Kabul kriterleri:**
   - Hedef RPi OS üzerinde `gst-inspect-1.0` ile `libcamerasrc` (`af-mode`, `lens-position`), `v4l2h264enc`, `shmsink`/`shmsrc` doğrulanır.
   - Kamera tek süreçten açılır; RTSP istemcisi kesilse/yavaşlatılsa bile Kol 2 kare akışı 0 stall ile devam eder (`720p@30` / `1080p@30` hedefi).
   - Titreşim testinde odak sabit kalır; FLIR Lepton yokken 0 sahte hata üretilir; `enable_tvout=1` açık/kapalı benchmark farkı raporlanır.

---

### Tutarsızlık #4: YOLO + Plaka + Takipçi RPi 4 (BCM2711 Cortex-A72) CPU ve Termal Bütçesi

1. **Mevcut durum:** `vision/yolo_engine.py` 640×640 boyutunda OpenCV DNN FP32 `yolov8n.onnx` çalıştırır, `yolov8_plate.onnx`'i yükler ama hiç çağırmaz, ara karelerde takipçi olmadan eski kutuları döndürür ve her 4 karede `track_id`'yi sıfırlar. `apps/aikamera/0_source/motorlar/PlakaTespitMotoru.cs` ise RTX 4070 DirectML GPU + Windows OCR + Tesseract ile çift 640×640 model çalıştırır. `NATIVE_GECIS_REHBERI_origin.md` 3 sınıflı (`insan, arac, drone`) `416×416 NCNN INT8 + MOSSE/KCF` isterken; Issue #12 Core 1–2 üzerinde `NCNN INT8 YOLOv8n (416×416) + Plaka Modeli + MOSSE/IoU` ve `<= 100 ms` hedeflemektedir.
2. **Çelişkinin kaynağı:** Masaüstü DirectML GPU (RTX 4070) plaka/OCR yükünün RPi 4'e taşınabileceğinin varsayılması, takipçi çıkış hızı (`25–30 FPS`) ile YOLO çıkarım gecikmesinin (`<= 100 ms`) ayrıştırılmaması ve ARMv8.0-A üzerinde NCNN INT8 hızlanma beklentisinin doğrulanmaması.
3. **Teknik risk:**
   - **BCM2711 Cortex-A72 (ARMv8.0-A) Kısıtı:** İşlemcide ARMv8.2 **`SDOT`/`UDOT`** ve donanımsal **FP16 NEON** komutları **yoktur**. Dolayısıyla `NCNN INT8`'in `FP32`'ye göre hızlanması sınırlı kalabilir; Core 1–2 (`num_threads=2`) ile `416×416` çıkarımında `<= 100 ms` hedefi gerçek RPi 4'te ölçülmeden garanti edilemez (`640×640` ise ~400–500 ms olup kesinlikle uygun değildir).
   - Tam karede ikinci model (`yolov8_plate`) + OCR çalıştırmak CPU ve 1 MB ortak L2 önbelleğini tüketir, SoC sıcaklığını `> 75 °C` üzerine çıkarıp `get_throttled` ısıl kısılmayı tetikler.
   - `cv::legacy::TrackerMOSSE` `opencv_contrib` (`tracking`) derlemesine bağımlıdır; KCF ise çoklu nesnede CPU'yu boğabilir. Ara karelerde kutu güncellenmezse `TargetVerifier` (`TARGET_VERIFY_MAX_JUMP_M = 1.2 m`) hareketli hedefte `MEKAN_TUTARSIZLIGI` reddi verir.
4. **Önerilen karar:**
   - **Ayrık Zamanlama:** **25–30 FPS** hedefi asenkron hafif takipçi çıkış temposudur; **<= 100 ms** hedefi ise arka plan/anahtar-kare (`K = 4–5` karede bir) YOLO çıkarım süresidir. Takipçi Core 3'e (`SHM_VISION_TARGET`) kesintisiz 25–30 FPS besler, YOLO sonucu geldiğinde `track_id` IoU eşlemeyle güncellenir.
   - **Zorunlu RPi 4 Benchmark Matrisi:** `YOLOv8n` vs `YOLO11n`, `320×320` vs `416×416`, `NCNN FP32` vs `INT8` (`taskset -c 1,2`, `num_threads=2`) ölçülüp en hızlı/doğru profil seçilir (`416×416` `<= 100 ms` tutturamazsa `320×320` seçilir).
   - **Takipçi:** Harici `opencv_contrib` gerektirmeyen **Kalman Filtresi + IoU** (+ opsiyonel `calcOpticalFlowPyrLK`) birincil takipçi; `MOSSE` yalnızca `OpenCV_TRACKING_FOUND` varsa opsiyonel fallback olarak tutulur.
   - **Plaka Politikası:** RPi 4'te varsayılan **kapalı**; ihtiyaç varsa yalnızca `TargetVerifier` onaylı ve büyük araç ROI'si içinde seyrek (`<= 1–2 Hz`) tetiklenir veya doğrudan **YKİ (`apps/aikamera` DirectML GPU)** tarafına RTSP üzerinden offload edilir. RPi 4'te OCR çalıştırılmaz.
5. **Düzeltilmesi gereken dosyalar:** `vision/yolo_engine.py`, `vision/vision_worker.py`, `docs/NATIVE_GECIS_REHBERI.md`, `docs/PERFORMANS_VE_KAYNAK_OLCUMU.md`, `scripts/run_rpi_benchmark.sh`, gelecek `cpp/src/vision/{ncnn_yolo.cpp, mosse_tracker.cpp, target_verifier.cpp}`.
6. **İlgili GitHub Issue'ları:** `#12`, `#15`, `#19`.
7. **Kabul kriterleri:**
   - Gerçek RPi 4'te (`taskset -c 1,2`) `YOLOv8n vs YOLO11n`, `320×320 vs 416×416`, `FP32 vs INT8` tablosu ölçülür ve seçilen profil `<= 100 ms` anahtar-kare hedefi açısından raporlanır.
   - Asenkron YOLO + Kalman+IoU/MOSSE hattında `track_id` >= 30 kare korunur, `TargetVerifier` 3 kare kilidiyle `TARGET_LOCKED` üretir ve `25–30 FPS` hedef çıkış temposu gözlemlenir.
   - 10 dakikalık RTSP + Vision + FlightCore testinde `SoC < 75 °C` ve `vcgencmd get_throttled == 0x0` ölçülür; Vision durduğunda Core 3 0 tick kaçırır.

---

### Tutarsızlık #5: GitHub Issue Öncelik Tersliği, Kritik Bağımlılık Zinciri ve Erken MVP Sınırı

1. **Mevcut durum:** `gh_issues_raw.json` içinde temel altyapı/SHM issue'ları `#1` ve `#2` `P1-onemli` iken, onlara bağımlı `#5`, `#6` ve `#12` `P0-kritik` etiketlidir; uçuş çekirdeği `#7` ve `#9` ise `P1-onemli`dir. `#9` ve `#14` donanımı belirsiz `#4`'e (NFC) bağlanmıştır. C++/NET CI kurulumu (`#18`) `M4`'te `#9` ve `#16` arkasına konmuştur. `#16` UI temizliği tamamen `#13+#14` arkasına bloke edilmiştir. Erken MVP ile görüntü/saha hedefleri ayrıştırılmamıştır.
2. **Çelişkinin kaynağı:** `create_issues.ps1` içinde altyapı görevlerine `P1`, son kullanıcı/güvenlik çıktılarına `P0` verilmesi; `NATIVE_GECIS_REHBERI_origin.md` Faz 1–4 sıralamasıyla issue etiketlerinin eşlenmemesi ve masaüstü/SITL ile saha donanımının tek kapıda birleştirilmesi.
3. **Teknik risk:**
   - `#1` ve `#2` tamamlanmadan `P0` `#6` yazılamaz; ekip öncelik sıralamasında kök bloklayıcılar geride kalır.
   - `M1–M3` boyunca CMake/CTest/ARM64 CI çalışmaz (kör geliştirme).
   - NFC donanım belirsizliği (`#4`) veya kamera/NCNN gecikmesi (`#11`, `#12`) görüntüsüz uçuş çekirdeğinin (`#6–#9`) erken SITL/HIL doğrulamasını kilitler.
   - SITL başarısının gerçek uçuşa elverişlilik sanılması riski doğar.
4. **Önerilen karar:**
   - **Öncelik Terfisi:** `#1`, `#2`, `#7`, `#9` -> **`P0-kritik`** yapılır; `#12` -> **`P1-onemli` (M3)** olarak Erken MVP dışına alınır.
   - **Doğrulanmış Bağımlılık Zincirleri:**
     - Zincir A: `#1 -> #2 -> #6 -> #9 -> #15 -> #19` (ve `#1 -> #2 -> #7 -> #8 -> #9 -> #15 -> #19`).
     - Zincir B: `#1 -> #3 -> #5 -> #6`.
     - `#9` ve `#14` üzerindeki `#4` blokajı kaldırılıp `#3` (`IModuleProfile`) + `#7` bağlanır; temel CMake/CTest CI `#1`'e çekilir, `#18` (`FI-01..FI-14` + ARM64 CI) `#9`'a bağlanır (`#16` blokajı kalkar).
     - **Paralel YKİ:** `#17` (bağımsız) ve `#16` UI/protokol temizliği M1–M3 ile paralel ilerler; `#16` yalnız E2E entegrasyonda `#13+#14`'e bağlanır.
   - **Erken MVP Sınırı:** Görüntü işleme (`#11–#13`) ve fiziksel NFC (`#4`) olmadan güvenli native C11/C++20 uçuş çekirdeği (`#1, #2, #3, #5, #6, #7, #8, #9`) önce masaüstü CTest + SITL/HIL loopback ile doğrulanır; ardından M3/M4 donanım bench (`#19` Kademe a–d) ve saha uçuş kapısına geçilir.
5. **Düzeltilmesi gereken dosyalar:** `create_issues.ps1`, `docs/ISSUE_SYNC_PROPOSALS.md`, `docs/NATIVE_GECIS_REHBERI.md`, `docs/SAHA_TEST_PLANI.md`, `.github/workflows/tests.yml`.
6. **İlgili GitHub Issue'ları:** `#1`–`#20` tümü (birincil: `#1, #2, #4, #5, #6, #7, #9, #12, #15, #16, #17, #18, #19`).
7. **Kabul kriterleri:**
   - Hiçbir `P0-kritik` issue daha düşük öncelikli (`P1`/`P2`) bir issue tarafından bloklanmaz (`#1, #2, #5, #6, #7, #9` tamamı `P0-kritik`).
   - Erken MVP (`#1–#3, #5–#9`) görüntü/NFC tamamlanmadan `ctest` + SITL/HIL ile geçebilir.
   - `#16` ve `#17` paralel YKİ PR'ları ile ilerleyebilir; `ISSUE_SYNC_PROPOSALS.md` ile GitHub Issue #1–#20 %100 senkronize olur.

---

### Tutarsızlık #6: ARM64 Çapraz Derleme (Cross-Compile) ve Ayrık CI Stratejisi

1. **Mevcut durum:** `.github/workflows/tests.yml` yalnızca Python 3.12 (`ubuntu-latest` / `windows-latest`) çalıştırır. Issue #1 ve #18 yalnız masaüstü `cmake && ctest` ister; Raspberry Pi 4 (`aarch64` / ARMv8.0-A Cortex-A72) için toolchain, sysroot veya ayrık donanım kapısı yoktur.
2. **Çelişkinin kaynağı:** Masaüstü x86_64/Windows geliştirme ortamı ile hedef RPi OS Bookworm 64-bit (`arm64`) donanım/ABI ortamının aynı sanılması.
3. **Teknik risk:** x86_64 üzerinde geçen kod `aarch64`'te `unsigned char` farkı, eksik Bookworm `libcamera`/`v4l2`/`ncnn`/`libgpiod` bağlama hataları veya Cortex-A72 SIMD/cache performans düşüşü nedeniyle çöker; RPi 4 üzerinde doğrudan sıfırdan derleme ise yavaştır ve OOM riski taşır.
4. **Önerilen karar:** `cmake/toolchains/aarch64-rpi4.cmake` (`aarch64-linux-gnu-gcc`/`g++`, `-mcpu=cortex-a72 -mtune=cortex-a72` + Bookworm `arm64` sysroot) ve **4 ayrık CI hattı**:
   1. **Desktop C++20/C11 Unit & SITL (`ubuntu-latest`):** `-DGOKAY_BUILD_RPI_HW=OFF`, ASan + UBSan + TSan ile `ctest`.
   2. **ARM64 Cross-Compile Kapısı (`ubuntu-latest` + `aarch64-linux-gnu`):** Tüm RPi 4 ELF ikililerinin linklenmesi + `gokay_safetyd` üzerinde `malloc`/`free`/`libstdc++`/`libzmq` yokluk denetimi.
   3. **Python Simülasyon & Regresyon (`ubuntu-latest` + `windows-latest`):** `simulation/`, `tests/`, `scripts/`.
   4. **`.NET` YKİ Build (`windows-latest`):** `apps/aikamera` + `apps/GokayNavControl`.
   - Gerçek RPi 4 saha testi (`#19`) masaüstü CI'dan kesin ayrılır.
5. **Düzeltilmesi gereken dosyalar:** `.github/workflows/tests.yml` (ve/veya yeni `cpp-arm64.yml`, `dotnet-yki.yml`), yeni `CMakeLists.txt`, `cmake/toolchains/aarch64-rpi4.cmake`, `docs/NATIVE_GECIS_REHBERI.md`.
6. **İlgili GitHub Issue'ları:** `#1`, `#12`, `#13`, `#18`, `#19`.
7. **Kabul kriterleri:**
   - Her PR'da `aarch64-linux-gnu` ile tüm RPi 4 C11/C++20 ikilileri sıfır hatayla derlenip `AArch64` ELF üretir.
   - Masaüstü `ctest` ASan+UBSan+TSan ile %100 geçer ve `.NET` build hatasız tamamlanır.
   - Desktop CI başarısı hiçbir belgede "RPi 4 uçuşa hazır" olarak raporlanmaz.

---

### Tutarsızlık #7: NFC Donanım Belirsizliği, WGM46-A İKA Kalıntıları ve Issue #15 Python Silme Riski

1. **Mevcut durum:**
   - Issue #3/#4/#5/#9/#14/#16/#18/#19/#20 `mode1/mode2/mode3` NFC etiketi ve okuyucusu isterken, `SAFETY_C_DAEMON_DESIGN.md` ve `control/*.py` `WGM46-A` İKA kepçe kilidine gömülüdür; oysa `PARÇA.docx` (eski `parça.pdf`), `ee info.txt`, `sema1.png`, `sema2.png` içinde **ne WGM46-A ne de NFC çip/veri yolu/pinout** vardır (`PARÇA.docx` `MODÜL BAĞLANTI KONNEKTÖRÜ` + 3 dolu faydalı yük [Gaz Tespiti, Zirai İlaçlama, Arazi Tohumlama] içerir; Yüksek Gerilim Korozyon halen boş/`UNVERIFIED` durumdadır).
   - Issue #15, `runtime/`, `core/`, `control/`, `algorithms/`, `vision/`, `sensors/`, `mavlink/`, `rf/`, `video/`, `storage/` klasörlerinin silinmesini ister; oysa AST analizi PC'de kalacak `simulation/`, `tests/`, `scripts/` ve `.github/workflows/tests.yml`'in bu 10 klasöre (ve `drivers/`'a) %100 bağımlı olduğunu kanıtlamıştır.
2. **Çelişkinin kaynağı:** 8 kg İKA tasarımından modüler sisteme ve sonradan NFC fikrine geçilirken donanım BOM/şemaları ile yazılım dokümanları güncellenmemiş; PC simülasyon/test betiklerinin mevcut Python paketlerinden import zinciri ise incelenmemiştir.
3. **Teknik risk:**
   - Çipi (PN532/RC522 vb.), veri yolu (I2C/SPI/UART) ve pinout'u tanımlı olmayan NFC sürücüsü sahada çalışmaz; `#6` yanlışlıkla `WGM46-A` ile yazılırsa `#3` ile derleme/arayüz çakışması yaşanır.
   - Issue #15 mevcut haliyle bu 10 Python klasörünü silerse `simulation/`, `tests/`, `scripts/` (`flight_report.py`, `explain_flight_decisions.py` dahil) ve CI anında `ModuleNotFoundError` ile kırılır.
4. **Önerilen karar:**
   - **NFC & Modülerlik:** NFC donanımı BOM/şemalarda **UNVERIFIED** olarak işaretlenir. `#3` ile `IModuleProfile` + `ModuleMode` (`NONE`, `MODE1..3`) soyutlaması kurulur; `#6` `gokay_safetyd` genel `PAYLOAD_ARM_INTERLOCK` (röle/GPIO `LOW` varsayılanı) kullanır (`IKA`/`WGM46-A` tamamen çıkarılır). `#4` yalnız donanım ekibi NFC çip+bus+pinout'u BOM'a eklediğinde donanım sürücüsünü birleştirir; o zamana kadar `IModuleIdentityProvider` mock/config sağlayıcısıyla çalışır.
   - **İki Aşamalı Python Emekliliği (`#15`):** RPi 4 çalışma zamanında (`systemd` / `gokay_launcher`) Python tamamen devre dışı bırakılır (`pgrep python == 0`). Ancak depodan Python klasörleri **ancak** (1) `ctest` %100 parity sağladıktan, (2) `simulation/` yalnız C++ ikililerine MAVLink/ZMQ ile bağlandıktan, (3) `scripts/flight_report.py` ve `explain_flight_decisions.py` eski Python modüllerini import etmeden saf SQLite `.db` okur hale geldikten ve (4) `.github/workflows/tests.yml` güncellendikten sonra silinir.
5. **Düzeltilmesi gereken dosyalar:** `docs/SAFETY_C_DAEMON_DESIGN.md`, `docs/IKA_GEREKSINIMLERI.md` (arşiv), `docs/SARTNAME_UYUM_TABLOSU.md`, `docs/SAHA_TEST_PLANI.md`, `docs/MODULER_SISTEM_MIMARISI.md` (yeni), `simulation/*.py`, `scripts/*.py`, `tests/*.py`, `.github/workflows/tests.yml`, `elektronik devre bilgi/PARÇA.docx` & `sema1.png`.
6. **İlgili GitHub Issue'ları:** `#3`, `#4`, `#5`, `#6`, `#9`, `#14`, `#15`, `#18`, `#19`, `#20`.
7. **Kabul kriterleri:**
   - `c/` ve `cpp/` altında `0` adet `IKA`/`WGM46` sembolü bulunur; `SAFE_IDLE`/hata/`ARMED` mod değişimi reddi testlerden geçer.
   - Donanım ekibi NFC çip/bus/pinout'u BOM'a işlemeden fiziksel NFC sürücüsü `merge` edilmez.
   - RPi 4 hedefte `pgrep python == 0` sağlanırken, Python klasörleri kaldırılmadan önce korunan `simulation/` ve `scripts/` dosyalarının silinecek paketlere `0` bağımlılığı kaldığı AST/grep ve CI ile doğrulanır.

---

## 4. Git Yerel vs. Uzak Depo Ayrışması ve Güvenlik Bulguları

| Konu | Gözlem | Gerekli Aksiyon |
|---|---|---|
| **Dal Ayrışması** | Yerel `main` (`0512f4c`) ile yerel önbellek `origin/main` (`5b6747d`) ve GitHub uzak `origin/main` (`8647d0e`) farklı geçmişlere sahip. Uzaktaki `docs/NATIVE_GECIS_REHBERI.md` yerelde yoktu (Faz 3'te senkronize edildi). | `git fetch` sonrası kontrollü mutabakat; Force-push veya geçmiş kaybı olmadan tek `main` tarihçesi oluşturulmalı. |
| **Sabit `"12345"` Anahtar Gerilemesi** | `5b6747d` commit'inde `vision/yolo_engine.py`, `apps/aikamera/0_source/motorlar/gemini.cs` ve `hesap.cs` içine düz metin `"12345"` lisans anahtarı eklenmiş (`0512f4c`'de env okuma/yorum idi). | Düz metin `"12345"` anahtarları kaldırılıp Issue #17 kapsamında DPAPI / env değişkenine alınmalı. |
| **Bozuk Tag Referansı** | `refs/tags/release` (`de947cf8575660949bcb36aa0d09d0d8365bc4fe`) bozuk `bad ref` veriyor. | Geçersiz tag referansı temizlenmeli. |
| **İzlenmeyen Dosyalar** | `create_issues.ps1` (satır 308'de `yazlm` CP1254 encoding hatası var), `docs/anatomy/`, `elektronik devre bilgi/`, `gokay-uav yazılım rapor.docx` henüz Git'e işlenmemiş. | Faz 3/5 tamamlanınca encoding düzeltilip kontrollü commit edilmeli. |
| **Doküman Yol Hataları** | `MIMARI_VE_DIZIN_YAPISI.md` `sensors/`'ı `drivers/sensors/` gösterir; `NATIVE_GECIS_REHBERI_origin.md` kökte olmayan `main.py`, `run_multiprocess.py`, `aikamera_bridge.py` yazar ve `pixhawk_bridge.py`'yi çift sayar. | `docs/NATIVE_GECIS_REHBERI.md` (Faz 3) ile düzeltildi; `MIMARI_VE_DIZIN_YAPISI.md` Issue #20'de güncellenecek. |

---

## 5. Donanım BOM vs. Yazılım / Doküman Tutarsızlıkları (`PARÇA.docx` Restorasyonu)

> [!NOTE]
> **Geçmiş İnceleme vs. Yeni BOM Restorasyonu:** Faz 1–3 incelemesinde `parça.pdf` üzerinden `6× Hexacopter`, `DAHİLİ BAROMETRE` yazım hatası, eksik `5V BEC` ve eksik `SBUS RX` raporlanmıştı. Güncellenen `PARÇA.docx` + `ee info.txt` dosyalarıyla `4 aktif + 2 yedek Quadcopter`, `Aspilsan INR18650A28 (12S8P)`, `Matek FCHUB-12S V2`, `Matek MikroBEC`, `Boxer + İHA RC Alıcı`, `DAHİLİ PUSULA` ve `Arazi Tohumlama (Mode3)` netleştirilmiştir; ancak `XR 6S 30A` BMS için kritik akım uyarısı doğmuştur.

| Bileşen | Doğrulanmış Donanım BOM (`PARÇA.docx`, `ee info.txt`, `sema2.png`) | Mevcut Kod & Eski Dokümanlar | Nihai Karar / Mutabakat Gereksinimi |
|---|---|---|---|
| **Motor / Gövde** | **Hobbywing X8 G2: 6 (4 aktif + 2 yedek = Quadcopter)** (`sema2.png` ile uyumlu; eski `parça.pdf` fazında `6×` Hexa sanılmıştı) | `4×` Quad (`MotorPowerStateMsg`) vs eski Faz 3 `6×` Hexa notu | Yazılım `kDefaultMotorCount = 4`, ABI `MAX_ESC_CHANNELS = 8` rezervi ile hizalandı; `.param` (`FRAME_CLASS`/`FRAME_TYPE`) Quadcopter doğrulaması zorunlu. |
| **Batarya, PDB, BEC & BMS** | **Aspilsan INR18650A28** (`96 aktif [12S8P] + 48 yedek = 144`, `44.4 V` nom / `50.4 V` tam, `22.4 Ah`), **Matek FCHUB-12S V2**, **Matek MikroBEC (5V/12V)** (`1 aktif + 1 yedek`), **12S->9V-12V 2A BEC** + **LC Filter**, **XR 6S 30A BMS (2 adet)** | Eski `150A PDB` / eksik `5V BEC` notları | Eski 5V BEC eksiği giderildi (5V birleşik akım bütçesi sahada test edilecek). **AÇIK DONANIM BLOKERİ:** `XR 6S 30A` (`30 A` sürekli) 28 kg Quadcopter hover/tırmanış akımının (`~70–140+ A`) çok altındadır ve `sema1.png` / `sema2.png` BMS bağlantı topolojisini göstermemektedir; bağlantı varsayılmaz, elektrik şeması + fiziksel bench doğrulaması olmadan enerjili motor testi yapılamaz. |
| **Altimetre / Engel** | **Benewake TFmini-S / TF02-Pro** *(tek nokta rangefinder — 360°/3B LiDAR DEĞİL)* + **HereFlow / PMW3901** | **24 GHz mmWave Radar** (`0x59 0x59` `/dev/ttyAMA1`) + **360° 3B LiDAR** (`MIN_LIDAR_POINTS=5`) | BOM'da 24 GHz radar ve 360°/3B LiDAR yok; TFmini-S/TF02-Pro (`0x59 0x59`) ve `DISTANCE_SENSOR` birincil yapılır, sahte `LIDAR_BLINDED` engellenir. |
| **GNSS / RTK & Pusula** | **Holybro U-blox ZED-F9P** + Harici Pusula (`PARÇA.docx`: **`DAHİLİ PUSULA`** düzeltildi) | **Here3+ / Here4 RTK GPS** ve eski `DAHİLİ BAROMETRE` yazım hatası | `SENSOR_MOUNTS` ZED-F9P gerçek şasi ofsetlerine güncellenmeli; pusula yazım hatası giderildi. |
| **RC Kumanda / Alıcı** | **RadioMaster Boxer CC2500 (+ İHA tarafı RC Alıcı)** (`ee info.txt` satır 20 güncellendi) | **Herelink** (ve eski eksik RX uyarısı) | Kesin RX protokolü/modeli kalibrasyonda yazılmalı ve `FS_THR_VALUE` gerçek RX failsafe ile test edilmelidir. |
| **Kamera / Optik / Termal** | **1× RPi Camera Module 3 (IMX708)** + **Rush Tank Solo 5.8 GHz TRRS Analog VTX**. **FLIR Lepton YOK.** | `62.2°×48.8°` (IMX219), `FLIR Lepton` (`thermal_max_temp_c`), Issue #11 V4L2+Lepton | IMX708 FOV (`66.0°×41.0°`) + kalibre `K, D` kullanılır; Lepton opsiyonel (`OFF`); `enable_tvout=1` benchmarkı yapılır. |
| **NFC / Faydalı Yük** | `GX12-4` / `4-pin` konnektör + **3 dolu profil** (`Mode1` Gaz, `Mode2` Zirai İlaçlama, `Mode3` **Arazi Tohumlama**: `EMAX ES08MD II`, `TCST2103`/`ITR9606`, `MCP1700-3302E`, `5V 3A UBEC`); `YG Korozyon` BOM-boş. **NFC çip/bus YOK, WGM46-A YOK.** | `WGM46-A Kepçe`, `RELEASE_IKA` (kod) vs `NFC mode1/2/3` (Issue #3/#4) | İKA/WGM46 kaldırıldı; `Mode3 -> SeedingPayloadProfile`, `CorrosionPayloadProfile (profile_id=4)` opsiyonel; fiziksel NFC çipi donanım ekibince BOM'a eklenmelidir. |

---

## 6. Çözülmüş Mimari Konular vs. Açık Kalan Donanım/Saha Kararları

### Çözülmüş ve Faz 3 / BOM Restorasyon Dokümanlarına İşlenmiş Konular
- **Tekil Mimari Kilit (`ARCH_LOCK.md`):** C11 (`gokay_safetyd`) / C++20 / Python 3.12 dil sınırları, Hibrit POSIX SHM (Wait-Free Triple Buffer + Lock-Free SPSC Ring) vs ZeroMQ (`PUSH -> PULL`), UART TELEM2 Tek-Yazıcı Tahkimi (`SHM_MAVLINK_HEARTBEAT` `0x0C` + `SCHED_FIFO` `80 > 65 > 60`), `libcamerasrc + tee` tek kamera sahipliği, BCM2711 vision bütçe ayrımı, AArch64 cross-compile + 4'lü CI, Erken MVP vs Donanım/Saha ayrımı kesinleştirildi.
- **Senkronize Belgeler:** `docs/NATIVE_GECIS_REHBERI.md`, `docs/IPC_CONTRACT.md`, `docs/ARCHITECTURE_DECISIONS.md`, `docs/ISSUE_SYNC_PROPOSALS.md` ve bu rapor (`docs/SWARM_REVIEW_REPORT.md`).

### Açık Kalan Kararlar (Donanım Ekibi & RPi 4 Saha Kapısı Gerektirenler)
1. **Donanım Mutabakatı:** (a) **AÇIK DONANIM BLOKERİ — `2× XR 6S 30A` BMS** (`30 A` vs `~70–140+ A` uçuş yükü; `sema1.png`/`sema2.png` BMS bağlantı topolojisini göstermemektedir — herhangi bir enerjili motor testi öncesi elektrik ekibi şeması + fiziksel bench doğrulaması zorunludur), (b) NFC okuyucu IC modeli (`PN532`/`RC522`/EEPROM ID) ve veri yolu/pinout, (c) `YG Hattı Korozyon` mekanik/elektrik BOM tamamlaması, (d) Boxer CC2500 İHA tarafı RX kesin modeli/protokolü ve `Matek MikroBEC` 5V birleşik yük testi.
2. **RPi 4 Donanım Ölçümleri (Issue #19 Kapısı):** (a) `gst-inspect-1.0 libcamerasrc` (`af-mode`, `lens-position`) doğrulaması, (b) `enable_tvout=1` açık vs kapalı performans ölçümü, (c) Core 1–2 (`num_threads=2`) üzerinde `YOLOv8n vs YOLO11n`, `320×320 vs 416×416`, `NCNN FP32 vs INT8` benchmarkı, (d) Core 3 `cyclictest` + `SoC < 75 °C` + `get_throttled == 0x0` + `<= 200 ms` `SIGSTOP` kablo/süreç kesme kanıtları.
3. **Git Depo Temizliği:** `origin/main` ile yerel `main` birleştirmesi, `"12345"` anahtarlarının temizlenmesi ve bozuk `refs/tags/release` düzeltmesi.
