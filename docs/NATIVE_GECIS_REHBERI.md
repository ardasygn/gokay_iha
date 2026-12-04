# GÖKAY İHA — Native (C / C++) Geçiş ve Mimari Rehberi

> [!IMPORTANT]
> Bu belge, GÖKAY İHA uçuş bilgisayarı (**Raspberry Pi 4**) yazılımının Python tabanından **C ve C++** tabanlı gerçek zamanlı (native) mimariye geçiş sürecindeki teknik kuralları, çekirdek dağılımını ve modül sorumluluklarını tanımlar. Yeni geliştirme veya Pull Request (PR) açmadan önce tüm takım üyelerinin bu rehbere uyması zorunludur.

---

## 1. Neden Native (C / C++) Mimariye Geçiyoruz?

* **Gerçek Zamanlı Kararlılık (Determinizm):** Python'ın GIL (Global Interpreter Lock) kısıtı ve Garbage Collector (GC) duraksamaları ortadan kaldırılarak uçuş kontrol ve güvenlik döngülerinde milisaniye altı sapma (jitter) hedeflenmektedir.
* **RAM ve Isı Yönetimi:** Çoklu Python süreçlerinin oluşturduğu yüksek bellek tüketimi ve işlemci yükü azaltılarak, saha uçuşlarında Raspberry Pi 4'ün ısıl kısılmaya (thermal throttling) girmesi önlenecektir.
* **Doğrudan Donanım Erişimi:** Sensörler, seri portlar (MAVLink), kamera (CSI/libcamera) ve donanımsal video kodlayıcı (`v4l2h264enc`) ile aracı katman olmadan doğrudan haberleşilecektir.

---

## 2. Raspberry Pi 4 Çekirdek (CPU) Dağılımı

Sistem yükünü izole etmek ve görüntü işlemenin uçuş güvenliğini etkilemesini önlemek için 4 çekirdek (`isolcpus` ve `taskset` / `CPUAffinity` ile) şu şekilde ayrılmıştır:

| Çekirdek | Görev | Dil / Araç | Öncelik / Not |
| :--- | :--- | :--- | :--- |
| **Core 0** | Linux OS, Donanım Kesmeleri (IRQ), Ağ, RTSP Yayın, SQLite Loglama | **C** (GStreamer, SQLite3) | Sistem ve I/O çekirdeği (`irqaffinity=0`). SD kart yazma gecikmeleri uçuşu etkilemez. |
| **Core 1 & 2** | Görüntü İşleme (`/vision` — YOLO + Takipçi) | **C++** (NCNN INT8 + OpenCV) | `num_threads=2`. Yüksek yükte çalışsa bile Core 3'ü kilitlemez. |
| **Core 3** | Uçuş Çekirdeği, Otonom Algoritmalar, Güvenlik, MAVLink, Sensörler | **C++ & C** | `SCHED_FIFO` gerçek zamanlı öncelik. 50–100 Hz kararlı kontrol döngüsü. |

---

## 3. Haberleşme Mimarisi: ZeroMQ ve Modüler Yapı

Sistem, ROS 2 gibi ağır bir ara katman/sunucu çalıştırmadan **ZeroMQ (Pub/Sub)** ve çoklu süreç izolasyonu mantığıyla çalışır:

* **Veri Akışı:** Sensör modülleri verilerini ZeroMQ üzerinden yayınlar (`PUB`). İlgili algoritmalar, güvenlik katmanı ve loglayıcı bu verilere abone olur (`SUB`). Üretilen çıktılar `/core` ve `/algorithms` katmanında birleşerek **tek bir ortak uçuş kararına** bağlanır.
* **Sensör Tutarlılığı:** Farklı kaynaklardan gelen veriler merkezi olarak filtrelenip zaman senkronizasyonundan geçirilerek sensör sapmaları (halüsinasyon/gürültü) engellenir.
* **Arıza İzolasyonu:** Her bileşen bağımsız modüllere bölündüğü için örneğin görüntü işleme süreci çökse dahi Core 3'teki uçuş çekirdeği ve failsafe mekanizması kesintisiz çalışmaya devam eder.
* **Dil ve Çekirdek Bağımsızlığı:** C ile yazılmış bir sensör modülü, farklı bir çekirdekte çalışan C++ algoritmasıyla doğrudan haberleşebilir.
* **Bloklanmayan (Non-blocking) Kural:** Core 3'teki uçuş algoritması, Core 1–2'deki görüntü işlemeden yeni kare gelmesini **asla beklemez**; her zaman son geçerli veriyi (latest-store) kullanır.

---

## 4. Dosya Bazlı Dönüşüm Listesi

### A. C Diline Çevrilecek Dosyalar (10 Dosya)
Donanım erişimi, seri/I2C/SPI sensör okuma, RF telemetri, SQLite disk yazımı ve GStreamer RTSP yayını için:

* **Sensörler (`sensors/`):** `base.py`, `battery_sensor.py`, `camera_sensor.py`, `gps_sensor.py`, `lidar_sensor.py`, `motor_sensor.py`, `radar_sensor.py`
* **RF, Loglama ve Video:** `rf/spectrum_telemetry.py`, `storage/sql_logger.py`, `video/rtsp_publisher.py`

### B. C++ Diline Çevrilecek Dosyalar (35 Dosya)
Çekirdek altyapı, MAVLink, güvenlik/FSM, otonom algoritmalar ve görüntü işleme için:

* **Ana Orkestrasyon:** `main.py`, `run_multiprocess.py` *(thread/process yöneticisi olarak)*, `aikamera_bridge.py`
* **Görüntü İşleme (`vision/`):** `yolo_engine.py`, `target_verifier.py`, `vision_worker.py`
* **Kontrol ve Güvenlik (`control/`):** `arbiter.py`, `density_filter.py`, `fault_monitor.py`, `mission_fsm.py`, `pixhawk_bridge.py`, `safety_interlock.py`, `safety_supervisor.py`, `sensor_health.py`, `watchdog.py`
* **Çekirdek Altyapı (`core/`):** `centroid_tf.py`, `clock.py`, `latest_store.py`, `messages.py`, `profiler.py`, `pubsub.py`, `rate_controller.py`, `terminal.py`, `time_synchronizer.py`, `zmq_bus.py`
* **Otonom Algoritmalar (`algorithms/`):** `autonomous_nav.py`, `base.py`, `collision_avoidance.py`, `pilot_override.py`, `precision_landing.py`
* **Haberleşme, Ayar ve Sürücüler:** `mavlink/gcs_gateway.py`, `config/endpoints.py`, `config/settings.py`, `drivers/aikamera_bridge.py`, `drivers/pixhawk_bridge.py`

### C. Python Olarak Kalacak Dosyalar (Geliştirme PC'si)
Bu klasörler Raspberry Pi 4 üzerinde **çalışmayacaktır**; simülasyon, doğrulama ve raporlama için Python olarak korunur:
* `simulation/` ve kök dizindeki `gazebo_*.py`, `gokay_random_item.py`
* `tests/` (Birim, HIL ve SITL testleri)
* `scripts/` (Raporlama, benchmark ve karar açıklayıcı betikler)

---

## 5. Kamera ve Görüntü İşleme (Vision) Standartları

### Kamera: Raspberry Pi Camera Module 3 (Sony IMX708)
* **Arayüz:** Eski V4L2/`cv::VideoCapture(0)` yerine **`libcamerasrc` (GStreamer)** kullanılacaktır.
* **Tek Kamera / Çift Akış (`tee`):** Kamera tek bir GStreamer hattıyla açılıp ikiye bölünür:
  * **Kol 1 (Core 0 — RTSP):** Donanımsal H.264 (`v4l2h264enc`) ile 720p/1080p @ 30 FPS canlı yayın.
  * **Kol 2 (Core 1-2 — YOLO):** Paylaşımlı bellek (`shmsink` / `/dev/shm`) üzerinden sıfır kopyalamayla `416x416` boyutunda C++ NCNN motoruna aktarım.
* **Titreşim ve Otofokus Önlemi:** Uçuş sırasında mekanik lensin titreşimle jöle efekti (jello) üretmemesi için otofokus kapatılacak ve yazılım üzerinden **manuel sonsuz odağa** (`AfMode=Manual`, `LensPosition=0.0`) kilitlenecektir.
* **Donanım Koruması:** 200 mm CSI şerit kablo, ESC/motor güç hatlarından uzak tutulacak ve EMI koruması (ekranlama) uygulanacaktır.

### YOLO Modeli ve Performans Hedefi
* **Model:** **YOLO11n** (veya **YOLOv8n**), yalnızca 3 sınıf (`0: insan`, `1: arac`, `2: drone`) olacak şekilde VisDrone + Anti-UAV veri setleriyle ince ayar (fine-tuning) yapılacaktır.
* **Çıkarım Motoru:** C++ üzerinde **NCNN (INT8)** formatı kullanılacaktır. INT8 kalibrasyonu mutlaka kendi havadan çekilmiş veri setimizle yapılacaktır.
* **Hibrit Takip:** 416x416 çözünürlükte her 4–5 karede bir YOLO, aradaki karelerde hafif takipçi (**MOSSE / KCF**) çalıştırılarak Core 3'e **25–30 FPS** kararlı hedef verisi beslenecektir.

---

## 6. Geçiş Fazları ve Takım Kuralları

1. **Faz 1 (Temel Altyapı):** `core/messages`, `core/zmq_bus`, `control/pixhawk_bridge` ve `control/safety_supervisor` modüllerinin C++'a taşınması ve Pixhawk MAVLink bağlantısının doğrulanması.
2. **Faz 2 (Sensör, Loglama & RTSP):** C tabanlı sensör sürücülerinin, SQLite loglayıcının ve `libcamerasrc` GStreamer RTSP hattının Core 0 ve Core 3 üzerinde çalıştırılması.
3. **Faz 3 (Algoritma & FSM):** `mission_fsm`, `arbiter`, `autonomous_nav`, `collision_avoidance` ve `precision_landing` modüllerinin C++'a geçirilmesi.
4. **Faz 4 (Görüntü İşleme):** `vision/` katmanının C++ + NCNN (INT8) + MOSSE hibrit yapısına taşınması ve Core 1–2 izolasyon testi.

### Geliştirme Kuralları
* Mevcut Python kodlarına **yeni uçuş özelliği eklenmeyecektir**; Python dosyaları yalnızca referans ve simülasyon/test karşılaştırması için kullanılır.
* Her C/C++ modülü kendi dalında (`feature/cpp-core`, `feature/c-sensors`, `feature/cpp-vision` vb.) geliştirilip test edildikten sonra `main` dalına birleştirilecektir.
* ZeroMQ mesaj şemalarında (`core/messages`) değişiklik yapılacaksa, C ve C++ başlık dosyaları (`.h` / `.hpp`) eşzamanlı güncellenmelidir.
