# 🛸 GÖKAY İHA Takımı - Otonom Uçuş ve Görev Sistemi

**28 kg MTOW Ana Taşıyıcı İHA (Mothership) + 8 kg 4x4 İKA (İnsansız Kara Aracı) Taşıma ve Hassas Bırakma Sistemi**

[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-blue.svg)](https://www.python.org/)
[![.NET 11.0](https://img.shields.io/badge/.NET-11.0%20%7C%20MAUI-purple.svg)](https://dotnet.microsoft.com/)
[![MAVLink 2.0](https://img.shields.io/badge/MAVLink-2.0%20%7C%20Pixhawk%206C-orange.svg)](https://mavlink.io/)
[![Gazebo](https://img.shields.io/badge/Simulation-Gazebo%20Harmonic-green.svg)](https://gazebosim.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

---

## 📌 Genel Bakış

**Gökay İHA**, 28 kg azami kalkış ağırlığına (MTOW) sahip ana taşıyıcı bir İHA ve gövdesine entegre 8 kg ağırlığında 4x4 bir İnsansız Kara Aracı'ndan (İKA) oluşan çift platformlu otonom bir görev sistemidir. 

Sistem; karmaşık şehir ve ormanlık ortamlarda LiDAR destekli dinamik engel kaçınma, kamera güdümlü hassas iniş, mekanik kilitli yük bırakma mekanizması (WGM46-A) ve anlık pilot müdahalesi önceliği gibi ileri seviye güvenlik ve otonomi katmanlarını barındırır.

```mermaid
graph TD
    A[Here4 RTK GPS / LiDAR / 24GHz Radar / FPV Kamera] --> B[Zaman Eşleyici - 40ms Skew Toleransı]
    B --> C[Tek Nokta Centroid TF Motoru]
    C --> D[Otonom Karar Algoritmaları]
    
    subgraph Algoritmalar & Öncelik Hakemi
        D1["Autonomous Nav (50 Öncelik)"]
        D2["Precision Landing (60 Öncelik)"]
        D3["Collision Avoidance (80->100 Öncelik)"]
        D4["Pilot Override (100 Öncelik)"]
    end
    
    D --> D1 & D2 & D3 & D4
    D1 & D2 & D3 & D4 --> E[Command Arbiter - Komut Hakemi]
    E --> F[100ms Yoğunluk Filtresi]
    F --> G[Safety Interlock & Watchdog]
    G --> H[Pixhawk 6C / MAVLink 2.0]
    H --> I[4x Hobbywing X8 Motor & ESC]
```

### Çok Süreçli ZeroMQ Mimarisi (5 Süreç)

```mermaid
flowchart LR
    subgraph Vision["1. vision_proc"]
        V1["Kamera + YOLOv8 + TargetVerifier + RTSP"]
    end
    subgraph Mavlink["2. mavlink_proc"]
        M1["PixhawkBridge (Tek Yazma Yetkisi + 200ms Oz-Failsafe)"]
    end
    subgraph FlightCore["3. flight_core_proc"]
        F1["LatestStore -> Sync -> CentroidTF -> Algo -> Arbiter -> Supervisor -> Interlock"]
    end
    subgraph Watchdog["4. watchdog_proc"]
        W1["Heartbeat <= 200ms Izleyici"]
    end
    subgraph Logger["5. gcs_logger_proc"]
        L1["SQLite Kara Kutu + GCS UDP 14550 + RF UDP 14555"]
    end

    Vision -- "ZMQ_CONFLATE=1 (MsgPack)" --> FlightCore
    Mavlink -- "Telemetri: ZMQ_CONFLATE=1" --> FlightCore
    FlightCore -- "FINAL_PIXHAWK_CMD (Kayipsiz HWM)" --> Mavlink
    FlightCore -- "Heartbeat (80ms / tick)" --> Watchdog
    Watchdog -- "EMERGENCY_OVERRIDE (Kayipsiz HWM)" --> Mavlink
    FlightCore -. "SAFETY_EVENTS / DECISION_AUDIT (Kayipsiz)" .-> Logger
    Mavlink -. "SAFETY_EVENTS (Kayipsiz)" .-> Logger
```

### Neden ROS 2 Yerine ZeroMQ?

GÖKAY İHA yazılım yığını hem **Windows** geliştirme/simülasyon istasyonunda hem **Raspberry Pi 4** görev bilgisayarında çalışmakta, ayrıca C# WPF (`apps/aikamera/`) ve C daemon (`docs/SAFETY_C_DAEMON_DESIGN.md`) bileşenleriyle etkileşmektedir:
- **Çapraz Platform ve Sıfır Derleme Bağımlılığı:** `pyzmq` + `msgpack` Windows ve Linux'ta tek `pip install` ile çalışır; ROS 2'nin Windows'ta Visual Studio/colcon/DDS kurulum yükü yoktur. C# tarafında `NetMQ`, C tarafında `libzmq` ile doğrudan uyumludur.
- **DDS Discovery Yükü Yok:** Çoklu yayın discovery/multicast trafiği yerine `config/endpoints.py` üzerinden Linux'ta `ipc:///tmp/gokay_*.sock`, Windows'ta `tcp://127.0.0.1:<port>` uç noktaları deterministik olarak bağlanır.
- **Bayat Veri Atma + Kayıpsız Olay Ayrımı:** Sensör başlıklarında `ZMQ_CONFLATE=1` ile kuyruk birikmesi sıfırlanır (her zaman en güncel kare); `SAFETY_EVENTS`, `FINAL_PIXHAWK_CMD` ve `EMERGENCY_OVERRIDE` başlıklarında ise `CONFLATE` kapatılıp sınırlı HWM ile kayıpsız iletim sağlanır.
- **Ölçülen Performans (Aşama 4, Masaüstü Windows — RPi 4 ölçümü `TODO(takım): RPi üzerinde çalıştır`):** `30.00 Hz` aktif kontrolde `0.130 ms` P95 tik titreşimi, `25.046 ms` ortalama uçtan uca gecikme, 5 süreç toplam `%2.89` CPU ve `339.1 MB` tepe RAM kullanımı ölçülmüştür.

---

## 📁 Proje Dizin Yapısı

```
gökay/
├── .github/              # GitHub CI iş akışları, README, LICENSE, .gitignore ve .gitattributes
├── algorithms/           # Otonom uçuş algoritmaları (Rota sürüşü, engel kaçınma, hassas iniş, pilot müdahalesi)
├── apps/                 # Yer Kontrol İstasyonu (GCS) uygulamaları
│   ├── aikamera/         # C# WPF AI Kamera İstasyonu (YOLOv8 ONNX, Upscayl AI, MediaMTX RTSP, OCR)
│   └── GokayNavControl/  # .NET MAUI Çapraz Platform (Android & Windows) Yer Kontrol İstasyonu
├── config/               # Güvenlik eşikleri, sensör ofsetleri, ZeroMQ portları ve Python requirements.txt
├── control/              # Görev FSM, Sensör Sağlık Puanı, Bağımsız Güvenlik Amiri, Hakem ve Watchdog
├── core/                 # PubSubBus, ZmqBus (CONFLATE/HWM), LatestStore, Centroid TF, MsgPack (schema_v)
├── docs/                 # Mimari kılavuzları, ArduPilot failsafe, saha testi, İKA ve şartname uyumu
├── drivers/              # Pixhawk 6C MAVLink köprüsü ve AIKamera orkestrasyon cephesi
├── mavlink/              # UDP 14550 Yer Kontrol İstasyonu (GCS) ve VDS MAVLink ağ geçidi
├── rf/                   # UDP 14555 4-bant RF spektrum ve GNSS jammer telemetrisi
├── runtime/              # Çalışma zamanı giriş noktaları (main.py, run_multiprocess.py)
├── scripts/              # Başlatıcılar (SISTEMI_BASLAT.bat), kıyaslama, HIL kabul ve karar açıklama araçları
├── sensors/              # Sensör arayüzleri ve yayıncı sınıfları
├── simulation/           # Gazebo Harmonic 3D fizik simülasyonu, şehir/orman öğeleri ve FPV kamera çizicisi
├── storage/              # SQLite tabanlı kara kutu telemetri, karar denetim ve replay motoru
├── tests/                # Otomatik uçuş öncesi, HIL donanım, füzyon ve görev otonomisi testleri
├── video/                # MediaMTX canlı H.264 RTSP yayıncısı
└── vision/               # YOLOv8 ONNX araç/plaka motoru ve çok kareli hedef doğrulama (TargetVerifier)
```

---

## 🚀 Başlıca Özellikler

### 1. Karar ve Güvenlik Mimarisi
* **Hacimsel Merkez (Centroid TF):** Sensör konumları ve açısal sapmalarını İHA'nın dinamik ağırlık merkezine göre anlık olarak dengeler.
* **Adaptif Frekans Kontrolü:** Tehdit yokken CPU tasarrufu için **5 Hz Nöbet Modu**, hedef veya engel yaklaştığında **30 Hz (Sensörler) / 50 Hz (Motorlar)** alarm frekansı.
* **WGM46-A Çift Kilitli Kepçe Güvenliği:** İKA bırakma mekanizması, sadece `irtifa <= 0.35m`, `düşey hız <= 0.20m/s`, `eğim <= 8.0°` ve `faz == RELEASE_IKA` şartlarının tamamı sağlandığında tetiklenir.
* **200 ms Bekçi Köpeği (Watchdog):** Kontrol sinyali 200 ms kesilirse otonom havada asılı kalma (`EMERGENCY_HOLD`) devreye girer.

### 2. Yer Kontrol İstasyonları (GCS)
* **GÖKAY NavControl (.NET MAUI):** Android ve Windows üzerinde çalışan, dokunmatik uyumlu, HUD telemetrili ve Google Maps destekli hafif mobil/masaüstü GCS.
* **AI Kamera İstasyonu (WPF):** DirectML hızlandırmalı YOLOv8 ONNX ile araç ve plaka tespiti, Tesseract OCR ve 4x Upscayl süper çözünürlük motoru barındıran gelişmiş masaüstü istasyonu.

---

## ⚡ Hızlı Başlangıç

### 1. Kurulum

```bash
# Depoyu klonlayın
git clone https://github.com/ardasygn/gokay_iha.git
cd gokay

# Git yoksayma ve satır sonu kurallarını etkinleştirin
git config core.excludesFile .github/.gitignore
git config core.attributesFile .github/.gitattributes

# Python bağımlılıklarını yükleyin
pip install -r config/requirements.txt
```

### 2. Canlı Otonomi Simülasyonunu Çalıştırma

Tüm sensör akışlarını, Centroid TF motorunu ve güvenlik kilitlerini terminal üzerinde canlı test etmek için:

```bash
python runtime/main.py --sim-duration-sec 5
```

### 3. Gazebo Harmonic & ArduPilot SITL Görevi

Gazebo 3B dünyasında rastgele engelli şehir ve devriye görevini başlatmak için:

```bash
python simulation/gazebo_mission.py
```

### 4. Otomatik Testleri, Hata Matrisini ve Performans Kıyaslamasını Çalıştırma

```bash
python -m unittest discover -s tests -v
python -m tests.test_preflight_scenarios --matrix
python scripts/benchmark_performance.py --mode-duration-sec 1.5 --realistic-vision
python scripts/hardware_bench_verify.py --hil-loopback
python scripts/verify_sensor_fusion.py
python scripts/explain_flight_decisions.py --db storage/logs/gokay_demo_run.db --replay-verify
```

Raspberry Pi 4 / 5 üzerinde donanım sıcaklığı, `vcgencmd get_throttled` ve 5/30/50 Hz kaynak ölçümü için:

```bash
bash scripts/run_rpi_benchmark.sh
```

Fiziksel Pixhawk 6C / sensör düzeneği bağlandığında masaüstü kabul raporu üretmek için:

```bash
python scripts/hardware_bench_verify.py --port auto --duration-sec 5.0 --test-cable-pull --report-out storage/logs/physical_bench_report.md
```

---

## 📚 Dokümantasyon

Detaylı teknik belgeler `docs/` dizininde yer almaktadır:
- 📖 [Mimari ve Dizin Yapısı](../docs/MIMARI_VE_DIZIN_YAPISI.md)
- 🧠 [Görev Otonomisi, Modüler Mimari ve Bağımsız Güvenlik Amiri](../docs/GOREV_OTONOMISI_VE_GUVENLIK_MIMARISI.md)
- 📊 [Performans, Frekans (5/30/50 Hz) ve Kaynak Kullanımı Ölçümü](../docs/PERFORMANS_VE_KAYNAK_OLCUMU.md)
- 🔌 [Gerçek Donanım Doğrulama ve Masaüstü Kabul Rehberi](../docs/GERCEK_DONANIM_DOGRULAMA_REHBERI.md)
- 🧭 [Çoklu Sensör Füzyonu, Saat Kayması ve Kalibrasyon Doğrulama Raporu](../docs/SENSOR_FUZYONU_DOGRULAMA_RAPORU.md)
- 🛡️ [Hata Enjeksiyonu Doğrulama Matrisi (FI-01..FI-10)](../docs/HATA_ENJEKSIYONU_MATRISI.md)
- ⚙️ [ArduPilot Son Güvenlik Katmanı (Failsafe) Parametreleri](../docs/ARDUPILOT_FAILSAFE_PARAMETRELERI.md)
- 🛫 [5 Aşamalı Gerçek Saha Test Planı](../docs/SAHA_TEST_PLANI.md)
- 🚙 [İKA Alt Sistemi Gereksinimleri ve Mimari İskelet](../docs/IKA_GEREKSINIMLERI.md)
- 📋 [TEKNOFEST Şartname Uyum Tablosu](../docs/SARTNAME_UYUM_TABLOSU.md)
- 🔒 [Safety C Daemon ve Güvenlik Tasarımı](../docs/SAFETY_C_DAEMON_DESIGN.md)
- 📄 [GÖKAY İHA Yazılım ve Algoritma Rehberi (PDF)](../docs/GOKAY_IHA_Yazilim_ve_Algoritma_Rehberi.pdf)

---

## 📄 Lisans

Bu proje [MIT Lisansı](LICENSE) kapsamında açık kaynak olarak lisanslanmıştır.
