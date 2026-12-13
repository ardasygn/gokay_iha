# GÖKAY İHA — Mimari Karar Kayıtları (`ARCHITECTURE_DECISIONS.md`)

> **Durum:** Kilitli Mimari Referans (`ADR-001` – `ADR-010`)  
> **Dayanak Belgeler:** [NATIVE_GECIS_REHBERI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/NATIVE_GECIS_REHBERI.md), [IPC_CONTRACT.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IPC_CONTRACT.md), [SAFETY_C_DAEMON_DESIGN.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/SAFETY_C_DAEMON_DESIGN.md), [ARDUPILOT_FAILSAFE_PARAMETRELERI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/ARDUPILOT_FAILSAFE_PARAMETRELERI.md), [ee info.txt](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/ee%20info.txt), [PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx), [sema1.png](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/sema1.png), [sema2.png](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/sema2.png)  
> **Ölçüm ve Güvenlik İlkesi:** Bu belgedeki tüm frekans, gecikme, sıcaklık ve throttling değerleri (`50–100 Hz`, `200 Hz`, `25–30 FPS`, `<= 100 ms`, `< 75 °C`, `0x0`) **donanım üzerinde ölçülerek doğrulanacak hedeflerdir**; masaüstü/SITL testleriyle garanti olarak kabul edilmezler.

---

## Özet Karar Matrisi

| ADR | Başlık | Durum | Etkilenen Ana Issue'lar |
|---|---|---|---|
| **ADR-001** | Programlama Dili Sınırı ve C11/C++20 ABI Sözleşmesi | Kabul Edildi | `#1`, `#2`, `#6`, `#7`, `#8`, `#9`, `#14`, `#15` |
| **ADR-002** | Hibrit IPC Mimarisi (POSIX SHM vs ZeroMQ Tekil Sahiplik) | Kabul Edildi | `#2`, `#6`, `#7`, `#9`, `#11`, `#13`, `#14`, `#16` |
| **ADR-003** | SHM Eşzamanlılık Primitifleri: Wait-Free Triple Buffer + SPSC Ring | Kabul Edildi | `#1`, `#2`, `#6`, `#7`, `#8`, `#9` |
| **ADR-004** | Tek Sahipli `libcamerasrc + tee` Kamera Hattı ve Analog VTX | Kabul Edildi | `#2`, `#11`, `#12`, `#13` |
| **ADR-005** | RPi 4 Core 0–3 RT Tasarım, `SCHED_FIFO` ve UART Tek-Yazıcı Tahkimi | Kabul Edildi | `#5`, `#6`, `#7`, `#9`, `#15`, `#19` |
| **ADR-006** | RPi 4 (BCM2711) Görüntü İşleme Bütçesi ve Seyrek Plaka Politikası | Kabul Edildi | `#12`, `#15`, `#19` |
| **ADR-007** | AArch64 Çapraz Derleme ve Ayrıştırılmış 4-Hatlı CI Stratejisi | Kabul Edildi | `#1`, `#12`, `#13`, `#18`, `#19` |
| **ADR-008** | İKA Kaldırma, Modüler Faydalı Yük Soyutlaması ve Python Koruması | Kabul Edildi | `#3`, `#4`, `#5`, `#6`, `#9`, `#14`, `#15`, `#18` |
| **ADR-009** | Donanım BOM Mutabakatı (4× Aktif Quadcopter, 12S8P Güç/BMS Uyarısı, TFmini-S) | Kabul Edildi | `#1`, `#4`, `#5`, `#7`, `#8`, `#11`, `#19`, `#20` |
| **ADR-010** | Erken MVP Sınırı, Issue Öncelikleri ve SITL vs Uçuş Ayrımı | Kabul Edildi | `#1`–`#20` |

---

## ADR-001: Programlama Dili Sınırı ve C11/C++20 ABI Sözleşmesi

### Durum
Kabul Edildi (Mimari Kilit).

### Bağlam
Önceki taslak rehberler (`sensors/`, `rf/`, `storage/`, `video/` için 10 dosyayı Saf C'ye, geri kalan 35 dosyayı C++'a ayıran yaklaşım) ile `create_issues.ps1` Issue `#8`, `#11`, `#13`, `#14` (tamamı C++ ister) arasında dil çelişkisi oluşmuştur. Ayrıca mevcut depoda [pixhawk_bridge.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/control/pixhawk_bridge.py) ve `drivers/pixhawk_bridge.py` çift sayılmış, [terminal.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/core/terminal.py) gibi yalnızca Windows konsolu için yazılmış dosyalar taşınacak listeye alınmıştır.

### Karar
Sistemde **3 katmanlı kesin dil sınırı** uygulanır:
1. **YALNIZCA `gokay_safetyd` → Saf C11 (`-std=c11 -Wall -Wextra -Werror`):**
   - Hedef: `c/safety_daemon/gokay_safetyd.c`.
   - Kısıtlar: Sıfır dinamik bellek (`malloc`, `calloc`, `realloc`, `free` yasak), sıfır `libstdc++`, sıfır `libzmq`, özyineleme ve `goto` yasak, yalnızca `<stdint.h>` sabit genişlikli tipler, güvenlik karşılaştırmalarında sabit noktalı tamsayı (`mm`, `mm/s`, `cdeg`), sınırlı döngüler (`bounded loops`), `mlockall(MCL_CURRENT | MCL_FUTURE)` + stack pre-faulting ve `CLOCK_MONOTONIC_RAW`.
2. **Tüm Diğer Raspberry Pi 4 Native Modülleri → C++20 + RAII:**
   - Sensör sürücüleri (`cpp/src/sensors/`), MAVLink (`cpp/src/comms/pixhawk_mavlink.cpp`), YKİ/RF köprüsü (`cpp/src/comms/gcs_gateway.cpp`, `rf_bridge.cpp`), SQLite3 kara kutu (`cpp/src/storage/blackbox_sqlite.cpp`), RTSP yöneticisi (`cpp/src/video/rtsp_streamer.cpp`), çekirdek/kontrol/algoritma (`cpp/src/core/`, `control/`, `algorithms/`), görüntü işleme (`cpp/src/vision/`) ve başlatıcı (`gokay_launcher.cpp`) C++20 ile yazılır.
   - `drivers/pixhawk_bridge.py` yalnızca [control/pixhawk_bridge.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/control/pixhawk_bridge.py) re-export sarmalayıcısı olduğu için tek C++ modülünde birleşir; [terminal.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/core/terminal.py) RPi 4 hedefine taşınmaz.
3. **Ortak C11 / C++20 ABI Sınırı (`c/include/gokay/shm_abi.h`):**
   - `#ifdef __cplusplus extern "C" #endif` korumalı tek ortak başlık; içinde yalnız `<stdint.h>` tipleri, açık `_pad` alanları, `#pragma pack(1)` **yasak**, her yapıda `alignas(8)` / `alignas(64)` ve `_Static_assert` / `static_assert` boyut/ofset doğrulaması bulunur.
   - Paylaşımlı atomik kontrol kelimeleri düz `uint32_t` / `uint64_t` olarak tanımlanır ve C11 derlenen ince atomik köprü (`c/include/gokay/shm_atomic_ops.h` + `c/src/shm_atomic_ops.c`, `extern "C"`) veya C++20 `std::atomic_ref` (`is_always_lock_free` doğrulamalı) üzerinden erişilir; `_Atomic` doğrudan C++ başlıklarına açılmaz.
4. **Geliştirme PC'si → Python 3.12 (`simulation/`, `tests/`, `scripts/`) & YKİ → C# .NET (`apps/aikamera/`, `apps/GokayNavControl/`).**

### Gerekçe
`gokay_safetyd` güvenlik çekirdeğini (TCB) mümkün olan en küçük, denetlenebilir ve heap-free C11 ikilisinde tutarken; GStreamer, `libsqlite3`, `MAVLink c_library_v2`, NCNN ve ağ soketi yöneten modüllerde C++20 RAII kullanarak manuel bellek sızıntısı ve arabellek taşması riskini azaltır.

### Reddedilen Alternatifler
- *10 I/O modülünü (`sensors/`, `rf/`, `storage/`, `video/`) Saf C'de yazmak:* `libsqlite3`, GStreamer ve JSON/socket kodunda gereksiz manuel kaynak yönetimi karmaşıklığı ve hata yüzeyi yaratır.
- *`gokay_safetyd`'yi C++20 ile yazmak:* `libstdc++` çalışma zamanı, istisna tabloları ve gizli heap tahsisleri MISRA-C benzeri deterministik güvenlik denetimini bozar.

### Teknik Riskler
- C11 `<stdatomic.h>` ile C++20 `std::atomic` arasındaki olası ABI farkları (`shm_atomic_ops.c` / `std::atomic_ref` köprüsü kullanılmazsa).
- Yanlışlıkla CMake hedef bağlantısında `gokay_safetyd` ikilisine `libstdc++` veya `libzmq` bağlanması (CI'da `nm`/`ldd` sembol kontrolü ile engellenir).

### Gelecekte Değiştirilebilir Noktalar
- İleri aşamada `flight_core` içinde de sıkı `no-heap-in-loop` politikası benimsenirse mevcut C++20 modül sınırını bozmadan özel arena/havuz tahsisçilerine geçilebilir.

---

## ADR-002: Hibrit IPC Mimarisi (POSIX SHM vs ZeroMQ Tekil Taşıma Sahipliği)

### Durum
Kabul Edildi (Mimari Kilit). Ayrıntılı kanal şeması [IPC_CONTRACT.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IPC_CONTRACT.md) içindedir.

### Bağlam
Mevcut Python mimarisi ([zmq_bus.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/core/zmq_bus.py), [endpoints.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/config/endpoints.py), [run_multiprocess.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/runtime/run_multiprocess.py)) tüm 20 topic'i ZeroMQ + MsgPack üzerinden taşırken, [SAFETY_C_DAEMON_DESIGN.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/SAFETY_C_DAEMON_DESIGN.md) ve Issue `#2` / `#6` POSIX Shared Memory (`/dev/shm`) öngörmektedir. Ayrıca [MIMARI_VE_DIZIN_YAPISI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/MIMARI_VE_DIZIN_YAPISI.md) yanlış biçimde C# YKİ'nin `NetMQ` kullandığını iddia etmektedir (gerçekte `apps/aikamera` ve `apps/GokayNavControl` yalnızca UDP `14550`/`14555` ve RTSP `8554` kullanır).

### Karar
**Tekil Taşıma Sahipliği (Single Transport Ownership per Channel)** ilkesiyle Hibrit IPC benimsenir:
1. **POSIX SHM (`/dev/shm/gokay_*` — %0 ZeroMQ):**
   - Kapsam: `gokay_safetyd <-> flight_core <-> pixhawk_mavlink` güvenlik ve komut kanalları (`0x01`–`0x04`, `0x0C`), sensör durumları (`0x05`–`0x08`), `VisionTarget` (`0x09`), `ModuleIdentity` (`0x0A`) ve kamera piksel akışı (`0x0B` `/run/gokay/cam_shm.sock`).
   - Güvenlik yolunda `libzmq` link edilmez ve `msgpack` serileştirmesi yapılmaz.
2. **ZeroMQ (`ipc:///run/gokay/*.sock` — Non-RT Kontrol & Log Düzlemi):**
   - Kapsam: `telemetry/battery_pdb` (`Z01`), `telemetry/safety_events` (`Z02` — çoklu üreticiden `EADDRINUSE` riskini önlemek için **`PUSH connect -> PULL bind`**), `telemetry/decision_audit` (`Z03`), `telemetry/system_health` (`Z04`), `telemetry/blackbox_snapshot` (`Z05`), `gcs/pilot_cmd` & `mission/control` (`Z06`), `flight_core/status` (`Z07`) ve yalnızca PC SITL için `sitl/telemetry` (`Z08`).
   - Core 3 RT döngüsü ZeroMQ soketine asla bloklanmaz (`ZMQ_DONTWAIT`).
3. **Saat & Stale Düzeltmesi:**
   - [clock.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/core/clock.py) içindeki süreç-göreli `_BOOT_PERF_COUNTER` ofseti native sistemde yasaklanır; tüm süreçler ham `CLOCK_MONOTONIC_RAW` (`uint64_t timestamp_ns`) kullanır.
   - [settings.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/config/settings.py) içindeki `PASSIVE_STANDBY_HZ = 5.0` (`200 ms`) modunda `100–150 ms` `SENSOR_MAX_AGE_*` eşiklerinin sahte bayatlama üretmesi hatası, `STANDBY_5HZ` için `max(active_max_age_ms, 350 ms)` kuralıyla giderilir (`gokay_safetyd` kalp atışı ise her modda sabit `200 ms` kalır).

### Gerekçe
`libzmq` dahili heap tahsisi (`malloc`), arka plan I/O thread'leri ve TCP/IPC tamponlama gecikmeleri taşır; bu nedenle `200 Hz` C11 güvenlik döngüsü ve `50–100 Hz` uçuş çekirdeği için uygun değildir. Buna karşın düşük frekanslı çoklu-abone olay/denetim/kara kutu akışlarında ZeroMQ `PUSH/PULL` ve `PUB/SUB` gereksiz SHM çoğaltmasını önler.

### Reddedilen Alternatifler
- *Her şey ZeroMQ:* `gokay_safetyd`'de sıfır heap kuralını ve `<= 200 ms` deterministik güvenlik zincirini bozar.
- *Her şey POSIX SHM:* `blackbox_sqlite` + `gcs_gateway` + `rtsp_streamer` için çoklu okuyuculu değişken uzunluklu olay/log kuyruklarını karmaşıklaştırır.
- *Çift Yayın (Aynı kanalı hem SHM hem ZMQ basmak):* Split-brain ve gereksiz CPU/RAM kopyası üretir.

### Teknik Riskler
- Süreç çökmesi sonrası `/dev/shm/gokay_*` veya `/run/gokay/*.sock` kalıntılarının açılışta temizlenmemesi (`gokay-preinit` zorunlu temizlik servisi ile çözülür).

### Gelecekte Değiştirilebilir Noktalar
- İleri fazda yüksek hızlı `blackbox_snapshot` (`Z05`) yükü ZMQ'da CPU tüketirse Core 3'ten Core 0'a ayrı bir SPSC SHM halka tamponuna geçirilebilir.

---

## ADR-003: SHM Eşzamanlılık Primitifleri — Wait-Free Triple Buffer + Lock-Free SPSC Ring vs Geleneksel SeqLock

### Durum
Kabul Edildi (Mimari Kilit).

### Bağlam
[SAFETY_C_DAEMON_DESIGN.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/SAFETY_C_DAEMON_DESIGN.md) ve Issue `#2` `/dev/shm` üzerinden `SeqLock` önermiştir. Klasik `SeqLock`, yazıcı `seq`'i tek sayı yapıp non-atomic payload yazdıktan sonra çift sayı yapmasına ve okuyucunun `seq1 == seq2` olana dek dönüp non-atomic payload okumasına dayanır.

### Karar
1. **Geleneksel non-atomic payload'lu `SeqLock` YASAKLANIR.**
2. **Son-Durum (Latest-State) SPSC Kanalları İçin → Wait-Free Triple Buffering:**
   - 3 özdeş sabit boyutlu slot (`slots[3]`) ve tek bir atomik `uint32_t ctrl_state` (`[bit 31: fresh | bits 1..0: latest_idx]`).
   - Yazıcı yalnızca kendi özel `writer_idx` slotuna yazar, `CRC32` hesaplar ve `atomic_exchange_explicit(..., memory_order_acq_rel)` ile yayınlar. Okuyucu yalnızca `fresh` bayrağı açıksa `exchange` ile yeni `reader_idx` alır; veri slotuna iki taraf aynı anda asla erişmez.
3. **Sıralı Komut / Override SPSC Kanalları İçin (`0x03`, `0x04`) → Lock-Free SPSC Ring Buffer:**
   - Güç-of-2 kapasiteli slotlar, `alignas(64)` ile önbellek satırına ayrılmış `write_idx` ve `read_idx` (`acquire`/`release`).
4. **Bütünlük ve Bellek Sabitleme:**
   - IEEE 802.3 CRC32 (yapının son 4 baytı), `magic = 0x474B5931U`, `schema_version = 1U`, başlangıçta tüm SHM sayfalarının pre-fault edilmesi ve `mlockall(MCL_CURRENT | MCL_FUTURE)`.

### Gerekçe
C11 (§5.1.2.4) ve C++20 (`[intro.races]`) bellek modellerinde eşzamanlı non-atomic yazma ve okuma (okuyucu yırtılmış veriyi sonradan atsa bile) **Data Race / Undefined Behavior (UB)** oluşturur. Derleyici optimizasyonları okumaları `seq` kontrolü dışına taşıyabilir ve `ThreadSanitizer` (`TSan`) başarısız olur. Ayrıca yazıcı `seq` tek sayı iken ölürse okuyucu timeout'a kadar spin atar. Wait-Free Triple Buffer ise tam race-free, $O(1)$ sabit süreli ve yazıcı çökmesine %100 bağışıktır.

### Reddedilen Alternatifler
- *Klasik `SeqLock`:* C11/C++20 UB üretmesi ve yazıcı ölünce takılma riski nedeniyle reddedildi.
- *`PTHREAD_MUTEX_ROBUST` (`PROCESS_SHARED`):* Futex sistem çağrısı, öncelik terslenmesi (`PI` gereksinimi) ve `EOWNERDEAD` kurtarma maliyeti nedeniyle RT yolda reddedildi.

### Teknik Riskler
- Triple Buffer yalnızca **SPSC (1 yazıcı, 1 okuyucu)** topolojisi için geçerlidir; aynı kanala ikinci okuyucu doğrudan bağlanırsa slot sahipliği bozulur (`blackbox_sqlite` için veriler `flight_core` üzerinden ZMQ `Z05`'e aktarılır).

### Gelecekte Değiştirilebilir Noktalar
- İleri aşamada aynı SHM verisine gerçek SPMC (birden fazla bağımsız RT okuyucu) gerekirse, her okuyucu için ayrı SPSC Triple Buffer örneği veya tüm kelimeleri atomik kopyalayan `atomic-word-only` yapı kullanılabilir.

---

## ADR-004: Tek Sahipli `libcamerasrc + tee` Kamera Hattı ve Analog VTX

### Durum
Kabul Edildi (Mimari Kilit).

### Bağlam
Mevcut Python sisteminde [camera_sensor.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/sensors/camera_sensor.py) ve [rtsp_publisher.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/video/rtsp_publisher.py) her ikisi de `cv2.VideoCapture(0)` (V4L2) açmaya çalışmakta, `rtsp_publisher.py` Windows `wsl ffmpeg` çağırmakta ve `raw_frame=None` nedeniyle [yolo_engine.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/vision/yolo_engine.py) hiç çalışmamaktadır. Issue `#11` ise V4L2/OpenCV ve BOM'da olmayan **FLIR Lepton** istemektedir. Ayrıca [PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx) ve [ee info.txt](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/ee%20info.txt) **Sony IMX708 (Camera Module 3)** ve RPi 4 3.5 mm TRRS çıkışından beslenen **Rush Tank Solo 1.6 W 5.8 GHz analog VTX** belirtmektedir.

### Karar
1. **Tek Kamera Sahipliği (`libcamerasrc + tee`):**
   - IMX708 yalnızca tek bir süreç (`gokay_camd` / Core 0) tarafından `libcamerasrc` üzerinden açılır; V4L2 `VideoCapture(0)` ve `wsl` kaldırılır.
   - Odak kilidi: `af-mode=manual lens-position=0.0` (hedef RPi OS Bookworm üzerinde `gst-inspect-1.0 libcamerasrc` ile özellik adları doğrulanır; desteklenmiyorsa `libcamera` C++ API `controls::AfModeManual` + `controls::LensPosition = 0.0f` fallback uygulanır).
   - `tee` sonrası her iki kolda **`queue max-size-buffers=1..2 leaky=downstream`** + `sync=false` kullanılır:
     - **Kol 1 (Core 0 — RTSP):** `v4l2convert -> v4l2h264enc -> h264parse -> rtspclientsink` (MediaMTX `8554`, `720p/1080p @ 30 FPS` hedefi).
     - **Kol 2 (Core 1–2 — Vision):** `videoconvert/v4l2convert -> videoscale -> shmsink socket-path=/run/gokay/cam_shm.sock` (`wait-for-connection=false`, `shm-size=16777216`).
2. **Sıfır-Kopya Dürüstlüğü:** `shmsink/shmsrc` DMA-buf olmadan otomatik zero-copy değildir (`416x416` karelerde ~519 KB CPU kopyası ve IPC framing içerir).
3. **Analog VTX ve Eksik Termal:**
   - `enable_tvout=1` (3.5 mm TRRS analog VTX) BCM2711 core/RAM saatini düşürebildiği için RPi 4 üzerinde **açık vs kapalı benchmark** zorunludur; bütçe bozulursa harici HDMI-AV dönüştürücü veya bağımsız analog FPV kamera değerlendirilir.
   - **FLIR Lepton BOM'da olmadığı için** zorunlu sağlık/senkron kapısından çıkarılır (`GOKAY_HAS_THERMAL=OFF` opsiyonel bayrak). [settings.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/config/settings.py#L70-L73) içindeki IMX219 FOV değerleri (`62.2° x 48.8°`) IMX708 değerlerine (`66.0° x 41.0°` + kalibre `K, D` + `rot_rpy_deg`) düzeltilir.

### Gerekçe
RPi OS Bookworm `libcamera` yığınında ham V4L2 açılışı ve çoklu süreçten kamera açma başarısız olur. `leaky=downstream` kuyrukları sayesinde RTSP ağ tıkanması Vision kolunu, Vision gecikmesi de RTSP kolunu durdurmaz.

### Reddedilen Alternatifler
- *İki ayrı süreçte `cv::VideoCapture(0)`:* `Device or resource busy` hatasına ve V4L2/ISP uyumsuzluğuna yol açar.
- *Zorunlu FLIR Lepton kapısı:* Donanım BOM'unda olmayan parça yüzünden sistem sahada açılışta hata verir.

### Teknik Riskler
- `gstreamer1.0-libcamera` sürümüne göre `af-mode` property desteğinin bulunmaması (C++ libcamera API fallback ile azaltılır).
- `enable_tvout=1` açıkken bellek yoğun NCNN çıkarımında hız kaybı.

### Gelecekte Değiştirilebilir Noktalar
- İleri fazda sıfır-kopya gerekirse `shmsink` yerine aynı süreç içinde `libcamera` DMA-buf + V4L2 M2M veya `appsink` triple-buffer'a geçilebilir (Core 0/1-2 süreç yalıtımı ödünleşimiyle).

---

## ADR-005: Raspberry Pi 4 Core 0–3 RT Tasarım, `SCHED_FIFO` Hiyerarşisi ve UART Tek-Yazıcı Tahkimi

### Durum
Kabul Edildi (Mimari Kilit).

### Bağlam
[NATIVE_GECIS_REHBERI_origin.md](file:///C:/Users/Arda/.gemini/antigravity/brain/0d4f12f0-ff5b-48b1-a13e-7b1132b82966/scratch/NATIVE_GECIS_REHBERI_origin.md) Core 0/1-2/3 çekirdek dağılımı önermekte, [SAFETY_C_DAEMON_DESIGN.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/SAFETY_C_DAEMON_DESIGN.md) ise `gokay_safetyd`'nin TELEM2 UART'ına doğrudan yazmasını belirtmektedir. Aynı anda [GOREV_OTONOMISI_VE_GUVENLIK_MIMARISI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/GOREV_OTONOMISI_VE_GUVENLIK_MIMARISI.md) ve Issue `#7` TELEM2 tek yazıcısını `mavlink_proc` (`pixhawk_mavlink`) olarak tanımlar. Ayrıca `gokay_safetyd`, `SafetySupervisor`, `MissionFSM` ve `CommandArbiter` sınırları ile `/dev/watchdog` sahipliği netleştirilmemiştir.

### Karar
1. **Çekirdek Dağılımı ve `SCHED_FIFO` Öncelik Hiyerarşisi:**
   - **Core 0:** Linux OS, `irqaffinity=0`, ağ (UDP `14550`/`14555`, MediaMTX), GStreamer kamera + RTSP, `blackbox_sqlite`, `gcs_gateway`, `rf_bridge`, `module_mgr`, `gokay_launcher`.
   - **Core 1–2:** `vision_proc` (`ncnn_yolo` + asenkron takipçi + `target_verifier`, `num_threads=2`).
   - **Core 3 (`isolcpus=domain,managed_irq,3 nohz_full=3 rcu_nocbs=3`):**
     - `gokay_safetyd` (Saf C11, `200 Hz` hedef): **`SCHED_FIFO priority = 80`**, `mlockall`, `/dev/watchdog` tek sahibi, faydalı yük röle GPIO.
     - `pixhawk_mavlink` + kritik UART sensör I/O (C++20): **`SCHED_FIFO priority = 65`**, bounded non-blocking poll (`< 0.5 ms` hedef).
     - `flight_core` (C++20, `50–100 Hz` hedef): **`SCHED_FIFO priority = 60`**, `mlockall`, `MissionFSM` + `CommandArbiter` + `SafetySupervisor`.
   - *Öncelik Gerekçesi:* `pixhawk_mavlink` (`65`) > `flight_core` (`60`) olması, `flight_core` hatalı döngüyle Core 3'ü meşgul etse bile `gokay_safetyd`'nin (`80`) SHM override komutunun `pixhawk_mavlink` tarafından UART'a iletilmesini starvation'a karşı korur.
2. **RT Gerçeklik ve Bellek Kuralları:**
   - CPU affinity (`isolcpus`, `CPUAffinity`, `pthread_setaffinity_np`) **tek başına hard RT determinizm garanti etmez**: RPi OS Bookworm standart `PREEMPT` çekirdektir (`PREEMPT_RT` değildir) ve 4 çekirdek **1 MB ortak L2 önbellek** + SDRAM denetleyicisini paylaşır.
   - `kernel.sched_rt_runtime_us = 950000` korunur (kaçak RT döngüsünün sistemi tamamen kilitlemesini önlemek için); başlangıçta `mlockall(MCL_CURRENT | MCL_FUTURE)` + 64 KB stack pre-faulting yapılır; `scaling_governor = performance` hedeflenir.
   - **Non-Blocking Kural:** Core 3 hiçbir koşulda Core 1–2 Vision karesi bekleyerek veya ağ/SQLite I/O ile bloklanmaz.
3. **Bileşen Sorumluluk Ayrımı & `/dev/watchdog`:**
   - `CommandArbiter` (öncelik harmanlama) → `SafetySupervisor` (süreç-içi zarf, geofence `120 m`, tavan `45 m`, eğim `<= 35°`, audit) → `MissionFSM` (görev fazları) aynı `flight_core` PID'sindeyken; `gokay_safetyd` **bağımsız C11 PID**'dir.
   - `/dev/watchdog` (BCM2835 HW WDT) tek sahibi `gokay_safetyd`'dir. `flight_core` çökerse `gokay_safetyd` `/dev/watchdog`'u beslemeyi **sürdürür** ve sistemi `LOITER` + `v=0` + röle `LOW` konumunda tutar (gereksiz 15s RPi reboot'u önler). `/dev/watchdog` yalnızca `gokay_safetyd` veya Linux çekirdeği donarsa sistemi sıfırlar.
4. **UART (`/dev/ttyAMA0`) Tek-Yazıcı Tahkim Protokolü:**
   - Normal çalışmada `/dev/ttyAMA0` (`921600`) üzerinde `flock(LOCK_EX | LOCK_NB)` + `ioctl(TIOCEXCL)` ile **yalnızca `pixhawk_mavlink`** yazar.
   - `gokay_safetyd` SHM üzerinden hem `SHM_SAFETY_STATE` (`flight_core`) hem `SHM_MAVLINK_HEARTBEAT` (`0x0C`, `pixhawk_mavlink`) izler:
     - **Durum A (`flight_core` dondu, `pixhawk_mavlink` canlı):** `gokay_safetyd` röle GPIO'yu `LOW` yapar ve `SHM_EMERGENCY_OVERRIDE` (`0x04`) ile `pixhawk_mavlink` üzerinden `MAV_CMD_NAV_LOITER_UNLIM` + `v=0` gönderir (UART tek-yazıcı korunur).
     - **Durum B (`pixhawk_mavlink` dondu/çöktü — `hb > 200 ms` veya PID ölü):** `gokay_safetyd` önce röle GPIO'yu `LOW` yapar, sonra `mavlink_pid` sürecine `SIGKILL` gönderip `kill(pid, 0) == -1 && errno == ESRCH` doğruladıktan **sonra** `/dev/ttyAMA0`'ı devralıp statik bayt `LOITER` çerçevesini gönderir.
   - Katman 3 donanım koruması ([ARDUPILOT_FAILSAFE_PARAMETRELERI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/ARDUPILOT_FAILSAFE_PARAMETRELERI.md)): Pixhawk 6C üzerinde `GUID_TIMEOUT`, `FS_GCS_ENABLE`, `FS_THR_ENABLE`, `BATT_FS_*`, `FENCE_*`.

### Gerekçe
İki sürecin aynı seri porta eşzamanlı `write()` yapması MAVLink bayt çerçevelerini bölerek CRC16 hatalarına ve tam acil durumda komut kaybına yol açar. `SIGKILL + ESRCH` sonrası devralma ise sıfır ek donanımla tek-yazıcı değişmezini mutlak korur.

### Reddedilen Alternatifler
- *`gokay_safetyd` ve `pixhawk_mavlink`'in aynı anda `/dev/ttyAMA0`'a yazması:* TX frame interleaving / CRC bozulması tehlikesi nedeniyle reddedildi.
- *`gokay_safetyd`'nin ikinci bir UART (TELEM3) kullanması:* Ek kablolama gerektirir ve ArduPilot tarafında iki `GUIDED` kaynağının çakışma riski doğurur (ancak yedek opsiyon olarak değerlendirilebilir).

### Teknik Riskler
- `irqaffinity=0` nedeniyle UART0 IRQ'su Core 0 üzerinden yönlendirilirken Core 0 ağır yük altındaysa ~10–100 µs ek wakeup gecikmesi oluşabilir; donanımda ölçülmelidir.

### Gelecekte Değiştirilebilir Noktalar
- İleri donanım revizyonunda donanımsal fail-safe rölesi doğrudan Pixhawk/ESC veya ayrı bir STM32 güvenlik MCU'suna taşınabilir; `PREEMPT_RT` çekirdek yaması test edilip geçilebilir.

---

## ADR-006: Raspberry Pi 4 (BCM2711) Görüntü İşleme Bütçesi ve Seyrek Plaka Politikası

### Durum
Kabul Edildi (Mimari Kilit).

### Bağlam
[yolo_engine.py](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/vision/yolo_engine.py) masaüstü `640x640` ONNX FP32 çalıştırmakta, `PlakaTespitMotoru.cs` ise Windows `RTX 4070 DirectML` + `Tesseract` kullanmaktadır. Issue `#12` RPi 4 Core 1–2 üzerinde `NCNN INT8 416x416 YOLOv8n + Plaka + MOSSE` ve `<= 100 ms` hedeflemektedir.

### Karar
1. **Ayrık Zamanlama Ölçütleri:**
   - **Takipçi çıkış temposu hedefi (`25–30 FPS`):** Core 1–2 üzerinde her gelen kamera karesinde çalışan asenkron **Kalman + IoU** birincil takipçi (`opencv_contrib` varsa opsiyonel `MOSSE` fallback) `TargetVerifier` ve Core 3'ü besler.
   - **YOLO anahtar-kare çıkarımı hedefi (`<= 100 ms`):** Her `4–5` karede bir veya asenkron arka plan iş parçacığında çalışır; çıkarım sırasında takipçi bloklanmaz.
2. **BCM2711 Cortex-A72 (ARMv8.0-A) Gerçeği:**
   - BCM2711 `SDOT`/`UDOT` ve yerel `FP16` NEON komutlarına sahip değildir; bu nedenle `INT8` hızlanması garanti değildir. Gerçek RPi 4 üzerinde `taskset -c 1,2` (`num_threads=2`) altında `YOLOv8n` vs `YOLO11n`, `320x320` vs `416x416` ve `NCNN FP32` vs `INT8` benchmark matrisi zorunludur; `<= 100 ms` hedefini tutturup en iyi doğruluğu veren profil seçilir.
3. **Seyrek Plaka / YKİ Offload Politikası:**
   - RPi 4'te tam karede ikinci model + OCR **koşturulmaz**. Plaka tespiti varsayılan kapalıdır; yalnızca görev profili gerektiriyorsa `TargetVerifier` onaylı büyük araç ROI'sinde (`<= 1–2 Hz`) çalışır veya RTSP üzerinden YKİ (`apps/aikamera` DirectML GPU) tarafına offload edilir.

### Gerekçe
Cortex-A72 üzerinde iki çekirdekle sürekli `416x416` çift YOLO + OCR çalıştırmak L2 önbelleğini doyurur ve SoC sıcaklığını `>= 75 °C` termal kısılma sınırına taşır.

### Reddedilen Alternatifler
- *Her karede senkron `640x640` veya çift YOLO (araç + plaka) + Tesseract:* RPi 4 CPU/termal bütçesini aşar.
- *`opencv_contrib` `TrackerMOSSE` tek zorunlu bağımlılık:* RPi OS Bookworm `apt` paketlerinde sürüm/derleme kırılganlığı yaratır.

### Teknik Riskler
- `320x320` girişe düşülmesi gerektiğinde yüksek irtifada küçük hedef tespit menzilinin azalması.

### Gelecekte Değiştirilebilir Noktalar
- İleri donanımda RPi 5 veya AI HAT+ (Hailo-8L) NPU eklenirse aynı `VisionTarget` SHM arayüzü korunarak çıkarım motoru güncellenebilir.

---

## ADR-007: AArch64 Çapraz Derleme ve Ayrıştırılmış 4-Hatlı CI Stratejisi

### Durum
Kabul Edildi (Mimari Kilit).

### Bağlam
Mevcut [.github/workflows/tests.yml](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/.github/workflows/tests.yml) yalnızca Python 3.12 (`ubuntu-latest` + `windows-latest`) koşmaktadır. Issue `#1` ve `#18` masaüstü Linux/Windows derlemesini yeterli görmekte, RPi 4 (`aarch64` / ARM64) çapraz derlemesini ve sanitizer kapılarını eksik bırakmaktadır.

### Karar
1. **ARM64 Toolchain:** `cmake/toolchains/aarch64-rpi4.cmake` (`aarch64-linux-gnu-gcc`/`g++`, `-mcpu=cortex-a72 -mtune=cortex-a72`) ve RPi OS Bookworm `arm64` sysroot konteyneri tanımlanır.
2. **Ayrıştırılmış 4-Hatlı CI Mimarisi:**
   - **Hat 1 — Masaüstü C++20/C11 Unit & SITL:** `-DGOKAY_BUILD_RPI_HW=OFF`, `ctest` altında **ASan + UBSan** ve ayrıca **TSan** (`0 data race`, `0 UB`).
   - **Hat 2 — ARM64 Cross-Compile Kapısı (`ubuntu-latest`):** Tüm RPi 4 ELF ikilileri `aarch64` için derlenir/linklenir; `gokay_safetyd` üzerinde `nm`/`ldd` ile `malloc`/`free`/`libstdc++`/`libzmq` yokluk denetimi yapılır.
   - **Hat 3 — Python Simülasyon & Regresyon:** `simulation/`, `tests/`, `scripts/` testleri.
   - **Hat 4 — .NET YKİ Build (`windows-latest`):** `apps/aikamera` ve `apps/GokayNavControl` için `dotnet build`.
3. **Donanım Kapısı Ayrımı:** Gerçek RPi 4 benchmark ve `libcamerasrc`/UART testleri (Issue `#19`) masaüstü CI'dan kesin olarak ayrılır.

### Gerekçe
x86_64/Windows derlemesinin geçmesi ARM64 `unsigned char` farklarını, `libcamera`/`v4l2h264enc`/`mlockall` link hatalarını ve Cortex-A72 ikili uyumluluğunu doğrulamaz; RPi 4 üzerinde doğrudan derleme ise yavaş ve SD kart/RAM açısından risklidir.

### Reddedilen Alternatifler
- *Yalnızca x86_64/Windows CI:* ARM64 ABI/link hatalarını gizler.
- *RPi 4 üzerinde yerinde (native) CI derlemesi:* 4 GB RAM ile OOM/yavaşlık riski taşır.

### Teknik Riskler
- Sysroot konteynerindeki kütüphane sürümlerinin gerçek RPi 4 sahadaki RPi OS Bookworm `apt` paketlerinden geri kalması (sürümlerin `scripts/` ile senkron tutulması gerekir).

### Gelecekte Değiştirilebilir Noktalar
- Fiziksel bir RPi 4 laboratuvar cihazı kalıcı hale geldiğinde Hat 2'ye ek olarak `self-hosted` ARM64 HIL runner eklenebilir.

---

## ADR-008: İKA Kaldırma, Modüler Faydalı Yük Soyutlaması ve Python Dev Araçlarının Korunması

### Durum
Kabul Edildi (Mimari Kilit).

### Bağlam
Mevcut `control/*.py`, [SAFETY_C_DAEMON_DESIGN.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/SAFETY_C_DAEMON_DESIGN.md) ve [IKA_GEREKSINIMLERI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IKA_GEREKSINIMLERI.md) 8 kg İKA ve `WGM46-A` kepçe kilidine göre yazılmıştır. Issue `#3` ve `#4` İKA'yı kaldırıp NFC `mode1/mode2/mode3` modüler sistemini getirmekte; Issue `#15` ise 10 Python klasörünün (`runtime/`, `core/`, `control/`, `algorithms/`, `vision/`, `sensors/`, `mavlink/`, `rf/`, `video/`, `storage/`) silinmesini istemektedir. Ancak AST analizi `simulation/`, `tests/`, `scripts/` ve CI'ın bu 10 klasöre %100 bağımlı olduğunu göstermiştir.

### Karar
1. **İKA Temizliği & Genel Modüler Faydalı Yük Kilidi:**
   - C/C++ kodundan tüm `IKA` / `RELEASE_IKA` / `WGM46-A` referansları çıkarılır; [IKA_GEREKSINIMLERI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IKA_GEREKSINIMLERI.md) arşivlenir.
   - Issue `#3` `IModuleProfile` (`NONE`, `MODE1`, `MODE2`, `MODE3`) ve `IModuleIdentityProvider` donanımdan bağımsız soyutlama olarak uygulanır; NFC donanım belirsizliği Issue `#9`'u bloklamaz.
   - `gokay_safetyd` (`0x01` `SHM_SAFETY_STATE`) genel modüler faydalı yük kilidine geçirilir: `active_module_mode == NONE` (`SAFE_IDLE`), `ARMED` iken mod değişim girişimi veya herhangi bir watchdog/sensör arızasında donanım röle/MOSFET çıkışı `LOW` kilitli kalır.
2. **İki Aşamalı Python Emekliliği (Issue `#15`):**
   - **Aşama 1:** RPi 4 üzerinde Python çalıştırılmaz; ancak geliştirme PC'sindeki Python paketleri `simulation/`, `tests/`, `scripts/` bağımlılıkları C++ ikililerine ve saf SQLite `.db` okumaya ayrıştırılmadan **silinmez**.
   - **Aşama 2:** Tüm testlerin `ctest` eşleniği geçip Python araçları bağımsızlaştırıldıktan sonra eski Python uçuş kodları arşivlenir/kaldırılır.

### Gerekçe
`gokay_safetyd`'nin WGM46-A sabitleriyle yazılması yeni modüler faydalı yüklerle (gaz pompası, ilaçlama MOSFET/pompası) çakışır; Python klasörlerinin erken silinmesi ise tüm simülasyon, test ve raporlama araçlarını anında kırar.

### Reddedilen Alternatifler
- *Issue `#15` klasörlerini anında `git rm` ile silmek:* `tests/`, `simulation/`, `scripts/` ve `.github/workflows/tests.yml` anında çöker.
- *Issue `#9`'u doğrulanmamış NFC donanımına (`#4`) kilitlemek:* Erken MVP uçuş çekirdeğini gereksiz bloke eder.

### Teknik Riskler
- İki aşamalı geçiş süresince eski Python koduna yanlışlıkla yeni uçuş özelliği eklenmesi ("yeni özellik yok" kuralı ile engellenir).

### Gelecekte Değiştirilebilir Noktalar
- Yeni modüller (`MODE4`, gaz vs. ilaçlama alt parametreleri) `IModuleProfile` ve `config/modules/modes.json` üzerinden eklenebilir.

---

## ADR-009: Donanım BOM Mutabakatı ve Sensör Gerçekliği

### Durum
Kabul Edildi (Açık Donanım Mutabakat Kapısı ile).

### Bağlam
[ee info.txt](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/ee%20info.txt), [PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx), [sema1.png](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/sema1.png) ve [sema2.png](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/sema2.png) incelendiğinde önceki taslak belgelerle donanım gerçekliği arasında kritik farklar tespit edilmiş ve BOM restorasyonu yapılmıştır.

### Karar
Yazılım mimarisi aşağıdaki doğrulanmış fiziksel donanım gerçekliğine göre hizalanır ve güvenlik/mutabakat noktaları kayıt altına alınır:
1. **Motor / Gövde (4× Aktif Quadcopter + 2× Yedek):** `PARÇA.docx` **Hobbywing X8 G2: 6 (2'si yedek)** belirterek `sema2.png` ile uyumlu **4 aktif motorlu Quadcopter** mimarisini doğrular (eski 6× Hexacopter varsayımı geri alınmıştır). `kDefaultMotorCount = 4` kullanılır; `SHM_SENSOR_MOTORS_IMU` (`0x07`) gelecek çok-rotor genişlemeleri için `MAX_ESC_CHANNELS = 8` rezervi tutar ve `.param` (`FRAME_CLASS`/`FRAME_TYPE`) quadcopter doğrulaması zorunludur.
2. **Güç, Batarya (`XR 6S 30A` BMS Kritik Uyarısı) ve BEC:**
   - **Batarya:** **Aspilsan INR18650A28** (`3.7 V`, `2800 mAh` Li-Ion) — `144` hücre (**96 aktif [12S8P]**, 48 yedek) → nominal `44.4 V`, tam şarj `50.4 V`, `22400 mAh` (`~994.6 Wh`).
   - **PDB & BEC:** **Matek FCHUB-12S V2** PDB, **Matek MikroBEC (5V/12V)** (`1 aktif + 1 yedek` — eski 5V BEC eksiği giderilmiştir; RPi 4 + Pixhawk birleşik 5V akım bütçesi sahada doğrulanacaktır), `12S->9V-12V 2A` VTX BEC ve `FPV LC Power Filter (12S)`.
   - **KRİTİK GÜVENLİK UYARISI (`XR 6S 30A` BMS, 2 adet):** `30 A` sürekli akım limiti, 28 kg MTOW `4× Hobbywing X8 G2` quadcopter'in hover/tırmanış akımının (`~70–140+ A`) çok altındadır ve iki 6S BMS'in 12S seride kullanılması uçuş ortası ani güç kesintisi + MOSFET aşırı gerilim riski doğurur. `XR 6S 30A` yalnızca şarj/dengeleme için kullanılmalı ya da ana itki deşarj hattından bypass edilmeli/yüksek akımlı çözümle değiştirilmelidir.
3. **İrtifa / Engel Sensörleri:** BOM'da `24 GHz mmWave Radar` ve `360° 3B LiDAR` **yoktur**; bunun yerine **Benewake TFmini-S / TF02-Pro** (tek noktalı LiDAR, `0x59 0x59` / `DISTANCE_SENSOR`) ve **HereFlow / PMW3901** optik akış vardır. Issue `#8` sürücüsü ve `SystemFaultMonitor` gerçek TFmini-S/HereFlow akışında sahte `LIDAR_BLINDED` üretmeyecek şekilde güncellenir.
4. **GNSS, Pusula & RC Kumanda:** BOM **Holybro U-blox ZED-F9P + Harici Pusula** (`DAHİLİ PUSULA` yazım hatası düzeltildi) ve **RadioMaster Boxer CC2500 (+ İHA tarafı RC Alıcı)** belirtir (`ee info.txt` satır 20 güncellendi; kesin RX protokolü/modeli kalibrasyonda yazılacak, `FS_THR_VALUE` gerçek RX failsafe ile doğrulanacaktır).
5. **Faydalı Yükler & BOM'da Olmayan Donanımlar:** **Mode1** (Gaz Tespiti), **Mode2** (Zirai İlaçlama) ve **Mode3** (**Arazi Tohumlama**: `EMAX ES08MD II` servo, `Vishay TCST2103`/`ITR9606` optokuplör, `GX12-4`, `MCP1700-3302E`, `470pF+2x100nF`, metal film direnç, `12S->5V 3A` UBEC) BOM'da mevcuttur. **YG Hattı Korozyon Uzaklaştırma** (`profile_id >= 4`), **FLIR Lepton** ve **NFC okuyucu/etiket (PN532/RC522 vb.)** halen BOM'da yoktur (`UNVERIFIED`); FLIR Lepton opsiyonel (`OFF`), NFC sürücüsü ise çip+bus+pinout BOM'a işlenene kadar mock/`SAFE_IDLE` korumasında tutulur.

### Gerekçe
Gerçek sahada takılı olmayan sensörleri zorunlu kılmak, eski Hexacopter varsayımıyla quadcopter'i yapılandırmak veya `30 A` BMS sınırını göz ardı etmek doğrudan uçuş emniyeti ihlalidir.

### Reddedilen Alternatifler
- *Yazılımı eski 4 motorlu + 24 GHz radar + Lepton varsayımıyla sürdürmek:* Fiziksel donanımda `EMERGENCY_HOLD` kilitlemesine ve hatalı akım/telemetri okumasına yol açar.

### Teknik Riskler
- Donanım ekibinin NFC okuyucu çip/bus kararını geciktirmesi (yazılım soyutlaması `IModuleIdentityProvider` ile etkisi sınırlandırılmıştır).

### Gelecekte Değiştirilebilir Noktalar
- Sahada ileride 360° LiDAR veya 24 GHz radar eklenirse `MAX_ESC_CHANNELS` ve opsiyonel sensör bayrakları konfigürasyonla yeniden etkinleştirilebilir.

---

## ADR-010: Erken MVP Sınırı, Issue Öncelikleri ve SITL vs Uçuşa Elverişlilik Ayrımı

### Durum
Kabul Edildi (Mimari Kilit).

### Bağlam
Issue `#1` ve `#2` `P1-onemli` iken onlara bağımlı `#5`, `#6`, `#12` `P0-kritik` kalmıştır; ayrıca `#9` donanımı belirsiz `#4`'e bağlanmış ve SITL/masaüstü doğrulaması ile gerçek RPi 4 / uçuş testleri tek potada eritilmiştir.

### Karar
1. **Öncelik Düzenlemesi:** `#1`, `#2`, `#7`, `#9` → **`P0-kritik`** yapılır; `#12` → **`P1-onemli` (`M3`)** seviyesine çekilir; temel CMake/CTest/CI kurulumu `#1`'e alınır.
2. **Bağımlılık Zincirleri:**
   - Zincir A: `#1 → #2 → #6 → #9 → #15 → #19` (ve `#1 → #2 → #7 → #8 → #9 → #15 → #19`)
   - Zincir B: `#1 → #3 → #5 → #6`
   - `#9` ve `#14`'ün `#4` bağımlılığı `#3`'e (`IModuleProfile`) yönlendirilir; `#16` ve `#17` (YKİ .NET) paralel yürütülür.
3. **Erken MVP vs Donanım / Saha Ayrımı:**
   - **Erken MVP (Görüntüsüz Güvenli Native Uçuş Çekirdeği):** `#1, #2, #3, #5, #6, #7, #8, #9`. Yalnızca **masaüstü CTest (ASan/UBSan/TSan) + ArduPilot SITL / HIL loopback** üzerinde doğrulanır.
   - **Donanım & Saha Kapısı (`#19` Kademe a–d):** RPi 4 (`isolcpus`, `SCHED_FIFO`, `mlockall`, `cyclictest`, `SoC < 75 °C`, `throttled == 0x0`), pervanesiz kablo çekme (`<= 200 ms` `gokay_safetyd` + Katman 3 Pixhawk failsafe), ipli hover ve serbest uçuş.
   - **Kesin Kural:** Masaüstü/SITL başarısı gerçek donanım uçuşa elverişliliği **olarak raporlanamaz**.

### Gerekçe
Görüntü işleme ve NFC donanım belirsizliklerinin güvenli uçuş çekirdeğini geciktirmesini önler ve ekip içinde sahte "uçuşa hazır" algısını engeller.

### Reddedilen Alternatifler
- *Görüntü işleme (`#12`) ve donanım NFC (`#4`) bitmeden uçuş çekirdeği MVP'sini kapatmamak:* Kritik güvenlik ve otopilot testlerini aylar boyunca bloke eder.

### Teknik Riskler
- SITL'de mükemmel çalışan zamanlama ve EKF davranışının gerçek 28 kg şasi titreşimi ve RPi 4 termal yükü altında bozulması (Kademe a–d aşamalı saha kapılarıyla kontrol edilir).

### Gelecekte Değiştirilebilir Noktalar
- Her milestone sonunda `docs/ISSUE_SYNC_PROPOSALS.md` ve saha `.db`/`.bin` loglarıyla bağımlılıklar yeniden gözden geçirilebilir.
