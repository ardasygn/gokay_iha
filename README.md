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
    
    subgraph Algoritmalar & Puan Hakemi
        D1[Autonomous Nav - 50 Puan]
        D2[Precision Landing - 60 Puan]
        D3[Collision Avoidance - 80-100 Puan]
        D4[Pilot Override - 100 Puan]
    end
    
    D --> D1 & D2 & D3 & D4
    D1 & D2 & D3 & D4 --> E[Command Arbiter - Komut Hakemi]
    E --> F[100ms Yoğunluk Filtresi]
    F --> G[Safety Interlock & Watchdog]
    G --> H[Pixhawk 6C / MAVLink 2.0]
    H --> I[4x Hobbywing X8 Motor & ESC]
```

---

## 📁 Proje Dizin Yapısı

```
gökay/
├── algorithms/           # Otonom uçuş algoritmaları (Rota sürüşü, engel kaçınma, hassas iniş, pilot müdahalesi)
├── apps/                 # Yer Kontrol İstasyonu (GCS) uygulamaları
│   ├── aikamera/         # C# WPF AI Kamera İstasyonu (YOLOv8 ONNX, Upscayl AI, MediaMTX RTSP, OCR)
│   └── GokayNavControl/  # .NET MAUI Çapraz Platform (Android & Windows) Yer Kontrol İstasyonu
├── config/               # Güvenlik eşikleri, sensör ofsetleri ve sistem frekans konfigürasyonu
├── control/              # Komut hakemi (Arbiter), güvenlik kilidi (Interlock) ve bekçi köpeği (Watchdog)
├── core/                 # Asenkron Pub/Sub veriyolu, Centroid TF ve adaptif frekans yöneticisi
├── docs/                 # Mimari kılavuzları, güvenlik tasarımları ve teknik PDF dokümanları
├── drivers/              # Pixhawk 6C MAVLink köprüsü ve donanım sensör sürücüleri (GPS, LiDAR, Radar, Batarya)
├── requirements/         # Çekirdek ve simülasyon Python paket listeleri
├── scripts/              # Tek tıkla başlatma ve WSL2 simülasyon kurulum betikleri
├── sensors/              # Sensör arayüzleri ve yayıncı sınıfları
├── simulation/           # Gazebo Harmonic 3D fizik simülasyonu ve ArduPilot SITL görevleri
├── storage/              # SQLite tabanlı kara kutu telemetri ve kaza kayıt motoru
├── tests/                # Otomatik uçuş öncesi doğrulama ve birim testleri
├── main.py               # Canlı otonomi simülasyonu ana giriş noktası
├── requirements.txt      # Birincil Python bağımlılıkları
├── SISTEMI_BASLAT.bat    # Windows hızlı başlatma betiği
└── LICENSE               # MIT Açık Kaynak Lisansı
```

---

## 🚀 Başlıca Özellikler

### 1. Karar ve Güvenlik Mimarisi
* **Hacimsel Merkez (Centroid TF):** Sensör konumları ve açısal sapmalarını İHA'nın dinamik ağırlık merkezine göre anlık olarak dengeler.
* **Adaptif Frekans Kontrolü:** Tehdit yokken CPU tasarrufu için **5 Hz Nöbet Modu**, hedef veya engel yaklaştığında **30 Hz (Sensörler) / 50 Hz (Motorlar)** alarm frekansı.
* **WGM46-A Çift Kilitli Kepçe Güvenliği:** İKA bırakma mekanizması, sadece `irtifa <= 0.35m`, `düşey hız <= 0.20m/s` ve `faz == PAYLOAD_DEPLOY` şartlarının üçü birden sağlandığında tetiklenir.
* **200 ms Bekçi Köpeği (Watchdog):** Kontrol sinyali 200 ms kesilirse otonom havada asılı kalma (`EMERGENCY_HOLD`) devreye girer.

### 2. Yer Kontrol İstasyonları (GCS)
* **GÖKAY NavControl (.NET MAUI):** Android ve Windows üzerinde çalışan, dokunmatik uyumlu, HUD telemetrili ve Google Maps destekli hafif mobil/masaüstü GCS.
* **AI Kamera İstasyonu (WPF):** DirectML hızlandırmalı YOLOv8 ONNX ile araç ve plaka tespiti, Tesseract OCR ve 4x Upscayl süper çözünürlük motoru barındıran gelişmiş masaüstü istasyonu.

---

## ⚡ Hızlı Başlangıç

### 1. Kurulum

```bash
# Depoyu klonlayın
git clone https://github.com/kullaniciadi/gokay.git
cd gokay

# Python bağımlılıklarını yükleyin
pip install -r requirements.txt
```

### 2. Canlı Otonomi Simülasyonunu Çalıştırma

Tüm sensör akışlarını, Centroid TF motorunu ve güvenlik kilitlerini terminal üzerinde canlı test etmek için:

```bash
python main.py --sim-duration-sec 5
```

### 3. Gazebo Harmonic & ArduPilot SITL Görevi

Gazebo 3B dünyasında rastgele engelli şehir ve devriye görevini başlatmak için:

```bash
python simulation/gazebo_mission.py
```

### 4. Otomatik Testleri Çalıştırma

```bash
python -m unittest discover -s tests
```

---

## 📚 Dokümantasyon

Detaylı teknik belgeler `docs/` dizininde yer almaktadır:
- 📖 [Mimari ve Dizin Yapısı](docs/MIMARI_VE_DIZIN_YAPISI.md)
- 🔒 [Safety C Daemon ve Güvenlik Tasarımı](docs/SAFETY_C_DAEMON_DESIGN.md)
- 📄 [GÖKAY İHA Yazılım ve Algoritma Rehberi (PDF)](docs/GOKAY_IHA_Yazilim_ve_Algoritma_Rehberi.pdf)

---

## 📄 Lisans

Bu proje [MIT Lisansı](LICENSE) kapsamında açık kaynak olarak lisanslanmıştır.
