# GÖKAY İHA TAKIMI - YAZILIM MİMARİSİ VE DİZİN YAPISI

**28 kg MTOW Ana Taşıyıcı İHA (Mothership) + 8 kg 4x4 İKA (İnsansız Kara Aracı)**

Bu doküman, Gökay İHA yazılım mimarisini, kategorize edilmiş modül yapısını, donanım sürücülerini ve uçuş algoritmalarını detaylandırır.

---

## 📁 1. Proje Dizin Mimarisi

```
gökay/
├── algorithms/               # [ALGORİTMALAR] Karar verici otonom uçuş yazılımları
│   ├── autonomous_nav.py     # 50 Öncelik - Otonom Rota Planlama ve Hedefe Sürüş
│   ├── precision_landing.py  # 60 Öncelik - Kamera Destekli Hassas İniş ve İKA Bırakma
│   ├── collision_avoidance.py# 80->100 Öncelik - LiDAR Destekli Dinamik Engel Kaçınma & Fren
│   ├── pilot_override.py     # 100 Öncelik - Pilot Manuel Kumanda Önceliği (Herelink)
│   ├── base.py               # Algoritma temel abone arayüzü (ISubscriber)
│   └── __init__.py           # Algoritma modüllerini dışa aktarır
│
├── drivers/                  # [SÜRÜCÜLER] Donanım, sensör, haberleşme ve otopilot sürücüleri
│   ├── pixhawk_bridge.py     # Pixhawk 6C MAVLink 2.0 Otopilot Donanım Sürücüsü
│   ├── aikamera_bridge.py    # AI Kamera, MediaMTX RTSP, RF Spektrum & MAVLink Köprüsü
│   ├── sensors/              # Uçuş Sensör Sürücüleri
│   │   ├── gps_sensor.py     # Here4 RTK GPS Donanım/Simülasyon Sürücüsü
│   │   ├── lidar_sensor.py   # 360° Engel Tespit LiDAR Sürücüsü
│   │   ├── radar_sensor.py   # 24 GHz Hassas Radar Altimetre Sürücüsü
│   │   ├── camera_sensor.py  # Canlı FPV ve Hedef Tespit Kamera Sürücüsü
│   │   ├── motor_sensor.py   # 4x Hobbywing X8 Motor ve ESC Telemetri Sürücüsü
│   │   ├── battery_sensor.py # 150A PDB Batarya Güç Sürücüsü
│   │   ├── base.py           # Sensör taban sınıfı (ISensor)
│   │   └── __init__.py
│   └── __init__.py           # Tüm sürücüleri tek çatı altında toplar
│
├── simulation/               # [SİMÜLASYON] 3B Fizik ve Görev Simülasyon Yazılımları
│   ├── gazebo_mission.py     # Gazebo Harmonic + SITL Tam Otonom Devriye ve Eve Dönüş
│   ├── gazebo_multiprocess.py # 5 Süreçli ZeroMQ Gazebo Simülasyon Başlatıcısı
│   ├── gokay_random_item.py  # Birleşik 3B Orman & Şehir Haritası, Dinamik Öğe Üretici (eski gazebo_forest)
│   └── __init__.py
│
├── control/                  # [KONTROL & GÜVENLİK] Hakem, güvenlik kilitleri ve filtreler
│   ├── arbiter.py            # Öncelik & Çarpan Tabanlı Komut Hakemi (CommandArbiter)
│   ├── safety_interlock.py   # WGM46-A Çift Kilitli Kepçe Güvenlik Kilidi
│   ├── watchdog.py           # 200 ms Bekçi Köpeği (Ayrı Thread, Acil Durum Asılı Kalma)
│   ├── density_filter.py     # 100 ms Yoğunluk ve Gürültü Eleme Konsensüs Filtresi
│   ├── safety_supervisor.py  # En yüksek öncelikli fiziksel uçuş zarfı ve geofence amiri
│   ├── pixhawk_bridge.py     # Pixhawk 6C MAVLink 2.0 köprüsü
│   └── __init__.py
│
├── core/                     # [ÇEKİRDEK MİMARİ] Haberleşme veriyolu ve matematik motorları
│   ├── pubsub.py             # Süreç içi Pub/Sub Haberleşme Veriyolu (Bus)
│   ├── zmq_bus.py            # ZeroMQ + MsgPack (ZMQ_CONFLATE=1 / kayıpsız HWM) Veriyolu
│   ├── latest_store.py       # O(1) kilitlemeli en güncel sensör deposu (bayat veri reddi)
│   ├── time_synchronizer.py  # 40 ms Zaman Damgalı Sensör Eşleştirici
│   ├── centroid_tf.py        # Hacimsel Merkez ve Eğim Düzeltme Motoru (Centroid TF)
│   ├── rate_controller.py    # 5 Hz Nöbet ⇄ 30/50 Hz Alarm Adaptif Frekans Yöneticisi
│   ├── messages.py           # Tip güvenli mesaj sınıfları (`schema_v=1` MsgPack to_dict/from_dict)
│   ├── clock.py              # Yüksek hassasiyetli zamanlayıcı fonksiyonları
│   └── __init__.py
│
├── config/                   # [KONFİGÜRASYON] Ayarlar ve sistem parametreleri
│   ├── settings.py           # Frekanslar, öncelikler (`BASE_PRIORITIES`), max_age_ms, sınırlar
│   ├── endpoints.py          # Windows TCP / Linux IPC ZeroMQ port ve soket tablosu
│   └── __init__.py
│
├── storage/                  # [VERİ DEPOLAMA] Kara kutu ve telemetri logları
│   ├── sql_logger.py         # SQLite / Pandas asenkron kara kutu kaydedici & Replay motoru
│   ├── logs/                 # Uçuş kayıt veritabanları (.db)
│   └── __init__.py
│
├── apps/                     # [YER KONTROL İSTASYONU & UYGULAMALAR]
│   ├── aikamera/             # AI Kamera Yer Kontrol İstasyonu (WPF C#)
│   │   ├── 0_source/         # C# WPF kaynak kodları
│   │   └── README.md         # Derleme ve Release indirme rehberi
│   └── GokayNavControl/      # .NET MAUI Çapraz Platform Yer Kontrol İstasyonu
│
├── docs/                     # [DOKÜMANTASYON] Kılavuzlar ve teknik belgeler
│   ├── GOKAY_IHA_Yazilim_ve_Algoritma_Rehberi.pdf
│   ├── SAFETY_C_DAEMON_DESIGN.md
│   └── MIMARI_VE_DIZIN_YAPISI.md
│
├── .github/                  # [GITHUB & GIT] CI iş akışları, README, LICENSE, .gitignore ve .gitattributes
│
├── runtime/                  # [ÇALIŞMA ZAMANI GİRİŞ NOKTALARI]
│   ├── main.py               # Tek süreçli deterministik FlightCore
│   └── run_multiprocess.py   # `--mode inproc|multiprocess` 5 süreçli başlatıcı
│
├── scripts/                  # [BAŞLATMA VE KURULUM BETİKLERİ]
│   ├── SISTEMI_BASLAT.bat    # Tek tıkla tüm sistemi başlatan batch dosyası
│   └── install_sim.sh        # WSL2 Gazebo Harmonic ve ArduPilot SITL kurulum betiği
│
└── tests/                    # [TESTLER] Otomatik doğrulama ve senaryo testleri
    ├── test_preflight_scenarios.py # Uçuş öncesi güvenlik ve senaryo testleri
    ├── test_unit_components.py     # Birim bileşen doğrulama testleri
    └── __init__.py
```

---

## ⚡ 2. 5 Süreçli ZeroMQ Mimarisi ve Neden ROS 2 Yerine ZeroMQ?

```mermaid
flowchart LR
    V["vision_proc\n(Kamera + YOLO + TargetVerifier + RTSP)"]
    M["mavlink_proc\n(PixhawkBridge - Tek Yazma Yetkisi + 200ms Oz-Failsafe)"]
    F["flight_core_proc\n(Sync + CentroidTF + Algo + Arbiter + Supervisor)"]
    W["watchdog_proc\n(200ms Heartbeat Izleyici -> LOITER + 1100 PWM)"]
    G["gcs_logger_proc\n(SQLite Kara Kutu + UDP 14550/14555)"]

    V -- "ZMQ_CONFLATE=1 (MsgPack)" --> F
    M -- "ZMQ_CONFLATE=1 (Telemetri)" --> F
    F -- "Kayipsiz HWM (FINAL_PIXHAWK_CMD)" --> M
    F -- "Heartbeat" --> W
    W -- "Kayipsiz HWM (EMERGENCY_OVERRIDE)" --> M
    F -. "Kayipsiz SAFETY_EVENTS" .-> G
    M -. "Kayipsiz SAFETY_EVENTS" .-> G
```

**Neden ROS 2 yerine ZeroMQ?**
1. **Windows + Raspberry Pi 4 + C# WPF + C Daemon Uyumluluğu:** `pyzmq` ve `msgpack` iki işletim sisteminde de ek derleme/DDS kurulumu gerektirmeden çalışır; C# (`NetMQ`) ve C (`libzmq`) ile doğrudan haberleşir.
2. **Belirlenimci Kuyruk ve Olay Semantiği:** Sensör hatlarında `ZMQ_CONFLATE=1` ile bayat veri birikimi engellenirken `SAFETY_EVENTS`, `FINAL_PIXHAWK_CMD` ve `EMERGENCY_OVERRIDE` başlıklarında `CONFLATE=0` ve sınırlı HWM ile kayıpsız teslim sağlanır.
3. **Ölçülen Gerçek Yük (Aşama 4 Masaüstü):** 5 süreçli ZeroMQ koşusunda `30.00 Hz` aktif kontrolde P95 tik titreşimi `0.130 ms`, ortalama E2E gecikme `25.046 ms`, toplam CPU `%2.89` ve toplam tepe RAM `339.1 MB` ölçülmüştür (`TODO(takım): RPi üzerinde çalıştır`).

---

## ▶️ 3. Nasıl Çalıştırılır?

### A) Tek Tıkla Tam Sistem Başlatma (Gazebo + SITL + AIKamera + Otonomi)
**`scripts\SISTEMI_BASLAT.bat`** dosyasına çift tıklayın veya terminalden çalıştırın:
```cmd
scripts\SISTEMI_BASLAT.bat
```

### B) Canlı Uçuş Simülasyonu ve Testleri (Terminal)
```bash
python runtime/main.py --sim-duration-sec 5
```

### C) Otomatik Birim ve Uçuş Öncesi Testleri
```bash
python -m unittest discover -s tests
```

---

## 📦 4. Bağımlılıkların Kurulumu
```bash
pip install -r config/requirements.txt
```
