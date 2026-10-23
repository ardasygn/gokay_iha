# GÖKAY İHA TAKIMI - YAZILIM MİMARİSİ VE DİZİN YAPISI

**28 kg MTOW Ana Taşıyıcı İHA (Mothership) + 8 kg 4x4 İKA (İnsansız Kara Aracı)**

Bu doküman, Gökay İHA yazılım mimarisini, kategorize edilmiş modül yapısını, donanım sürücülerini ve uçuş algoritmalarını detaylandırır.

---

## 📁 1. Proje Dizin Mimarisi

```
gökay/
├── algorithms/               # [ALGORİTMALAR] Karar verici otonom uçuş yazılımları
│   ├── autonomous_nav.py     # 50 Puan - Otonom Rota Planlama ve Hedefe Sürüş
│   ├── precision_landing.py  # 60 Puan - Kamera Destekli Hassas İniş ve İKA Bırakma
│   ├── collision_avoidance.py# 80->100 Puan - LiDAR Destekli Dinamik Engel Kaçınma & Fren
│   ├── pilot_override.py     # 100 Puan - Pilot Manuel Kumanda Önceliği (Herelink)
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
│   ├── gokay_random_item.py  # 3B Şehir Haritası, Dinamik Ağaç, İnsan, İKA & Drone Üretici
│   ├── gazebo_forest.py      # Geriye dönük uyumluluk sarmalayıcısı
│   └── __init__.py
│
├── control/                  # [KONTROL & GÜVENLİK] Hakem, güvenlik kilitleri ve filtreler
│   ├── arbiter.py            # Puan & Çarpan Tabanlı Komut Hakemi (CommandArbiter)
│   ├── safety_interlock.py   # WGM46-A Çift Kilitli Kepçe Güvenlik Kilidi
│   ├── watchdog.py           # 200 ms Bekçi Köpeği (Acil Durum Havada Asılı Kalma)
│   ├── density_filter.py     # 100 ms Yoğunluk ve Gürültü Eleme Konsensüs Filtresi
│   ├── pixhawk_bridge.py     # MAVLink köprü entegrasyonu
│   └── __init__.py
│
├── core/                     # [ÇEKİRDEK MİMARİ] Haberleşme veriyolu ve matematik motorları
│   ├── pubsub.py             # Asenkron Pub/Sub Haberleşme Veriyolu (Bus)
│   ├── time_synchronizer.py  # 40 ms Zaman Damgalı Sensör Eşleştirici
│   ├── centroid_tf.py        # Hacimsel Merkez ve Eğim Düzeltme Motoru (Centroid TF)
│   ├── rate_controller.py    # 5 Hz Nöbet ⇄ 30/50 Hz Alarm Adaptif Frekans Yöneticisi
│   ├── messages.py           # Tip güvenli mesaj sınıfları ve durum veri yapıları
│   ├── clock.py              # Yüksek hassasiyetli zamanlayıcı fonksiyonları
│   └── __init__.py
│
├── config/                   # [KONFİGÜRASYON] Ayarlar ve sistem parametreleri
│   ├── settings.py           # Frekanslar, puanlar, sensör konumları ve güvenlik sınırları
│   └── __init__.py
│
├── storage/                  # [VERİ DEPOLAMA] Kara kutu ve telemetri logları
│   ├── sql_logger.py         # SQLite / Pandas asenkron kara kutu kaydedici & Replay motoru
│   ├── logs/                 # Uçuş kayıt veritabanları (.db)
│   └── __init__.py
│
├── apps/                     # [YER KONTROL İSTASYONU & UYGULAMALAR]
│   ├── aikamera/             # Tek dosya bağımsız AI Kamera Yer Kontrol İstasyonu (aikamera.exe)
│   │   └── aikamera.exe
│   └── GokayNavControl/      # .NET MAUI Çapraz Platform Yer Kontrol İstasyonu
│
├── docs/                     # [DOKÜMANTASYON] Kılavuzlar ve teknik belgeler
│   ├── GOKAY_IHA_Yazilim_ve_Algoritma_Rehberi.pdf
│   ├── SAFETY_C_DAEMON_DESIGN.md
│   └── MIMARI_VE_DIZIN_YAPISI.md
│
├── scripts/                  # [BAŞLATMA VE KURULUM BETİKLERİ]
│   ├── SISTEMI_BASLAT.bat    # Tek tıkla tüm sistemi başlatan batch dosyası
│   └── install_sim.sh        # WSL2 Gazebo Harmonic ve ArduPilot SITL kurulum betiği
│
├── tests/                    # [TESTLER] Otomatik doğrulama ve senaryo testleri
│   ├── test_preflight_scenarios.py # Uçuş öncesi güvenlik ve senaryo testleri
│   ├── test_unit_components.py     # Birim bileşen doğrulama testleri
│   └── __init__.py
│
├── requirements.txt          # [GEREKSİNİMLER] Python paket bağımlılıkları listesi
├── main.py                   # [ANA GİRİŞ NOKTASI] Otonomi sistemi canlı simülasyonu
└── SISTEMI_BASLAT.bat        # [HIZLI BAŞLATICI] Kök dizin başlatıcısı
```

---

## ⚡ 2. Nasıl Çalıştırılır?

### A) Tek Tıkla Tam Sistem Başlatma (Gazebo + SITL + AIKamera + Otonomi)
Kök dizindeki **`SISTEMI_BASLAT.bat`** dosyasına çift tıklayın veya terminalden çalıştırın:
```cmd
SISTEMI_BASLAT.bat
```

### B) Canlı Uçuş Simülasyonu ve Testleri (Terminal)
```bash
python main.py --sim-duration-sec 5
```

### C) Otomatik Birim ve Uçuş Öncesi Testleri
```bash
python -m unittest discover -s tests
```

---

## 📦 3. Bağımlılıkların Kurulumu
```bash
pip install -r requirements.txt
```
