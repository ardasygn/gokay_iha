# 🛸 GÖKAY İHA — Native C11 / C++20 Otonom Uçuş ve Görev Sistemi

**28 kg MTOW Ana Taşıyıcı İHA (Mothership) + 8 kg 4x4 İKA / Modüler Görev Sistemi**

[![Release v2.0.0](https://img.shields.io/badge/Release-v2.0.0%20(Native%20C11%2FC%2B%2B20)-blue.svg)](https://github.com/ardasygn/gokay_iha/releases/tag/v2.0.0)
[![Legacy Branch](https://img.shields.io/badge/Branch-eski--python--ilk--mimari-lightgrey.svg)](https://github.com/ardasygn/gokay_iha/tree/eski-python-ilk-mimari)
[![C11 / C++20](https://img.shields.io/badge/Core-C11%20%7C%20C%2B%2B20-00599C.svg)](../CMakeLists.txt)
[![MAVLink 2.0](https://img.shields.io/badge/MAVLink-2.0%20%7C%20Pixhawk%206C-orange.svg)](https://mavlink.io/)
[![.NET](https://img.shields.io/badge/.NET-WPF%20%26%20MAUI-purple.svg)](https://dotnet.microsoft.com/)
[![Gazebo](https://img.shields.io/badge/Simulation-Gazebo%20Harmonic-green.svg)](https://gazebosim.org/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

> **Depo Dalları (Temiz Ayrım):**
> - **`main` / [`native-c-cpp-v2`](https://github.com/ardasygn/gokay_iha/tree/native-c-cpp-v2) (Güncel Native Dal):** Sadece **Native C11 / C++20 + CMake** uçuş çekirdeği, Gazebo Harmonic / ArduCopter SITL köprüsü, `.NET` YKİ uygulamaları ve zorunlu ArduPilot `.param` doğrulama (`scripts/verify_ardupilot_params.py`, `tests/test_ardupilot_params.py`) dosyalarını içerir; eski Python uçuş çalışma zamanı modülleri çıkarılmıştır.
> - **[`eski-python-ilk-mimari`](https://github.com/ardasygn/gokay_iha/tree/eski-python-ilk-mimari):** Saf Python v1 mimarisi (C/C++ veya CMake dosyası içermez).

---

## 📌 Genel Bakış

**GÖKAY İHA**, 28 kg azami kalkış ağırlığına (MTOW) sahip ana taşıyıcı bir İHA ve gövdesine entegre 8 kg ağırlığında 4x4 bir İnsansız Kara Aracı (İKA) / modüler görev faydalı yükünden (`MODE1` / `MODE2` / `MODE3`) oluşan otonom görev sistemidir.

`v2.0.0` sürümüyle birlikte uçuş çekirdeği, güvenlik katmanı, haberleşme ve telemetri kayıt altyapısı **Raspberry Pi 4 (ARM64)** hedef donanımı için **Saf C11 + C++20 native mimariye** geçirilmiştir. Sistem; `gokay_safetyd` bağımsız güvenlik daemon'u, POSIX Shared Memory + ZeroMQ hibrit IPC omurgası, 3B engel kaçınma + öncelik hakemi, Gazebo Harmonic + ArduCopter SITL köprüsü ve .NET tabanlı Yer Kontrol İstasyonlarını (`aikamera` ve `GokayNavControl`) bir araya getirir.

---

## 🏷️ Sürümler: `v2.0.0` vs `v1.0.0`

| Özellik | **`v2.0.0` (Güncel — `main`)** | **`v1.0.0` (`release` etiketi)** |
|---|---|---|
| **Çalışma Zamanı Dili** | **Saf C11** (`gokay_safetyd`, SHM ABI, MAVLink v2 wire) + **C++20** (`FlightCore`, Vision, Comms, Storage) | Python (5 süreçli mimari; günümüzde simülasyon, test ve araç scriptleri için korunmaktadır) |
| **IPC Omurgası** | **Hibrit IPC:** Gerçek zamanlı akışlarda POSIX SHM (`_Atomic` Triple-Buffer / SPSC Ring + CRC32), kontrol/olay düzleminde ZeroMQ | Tamamen ZeroMQ + MsgPack (`ZMQ_CONFLATE=1` / HWM) |
| **Güvenlik & Watchdog** | Sıfır heap (`malloc`/`free` yok), sıfır `libzmq`/`libstdc++` bağımlı **200 Hz `gokay_safetyd`** + `/dev/watchdog` + UART devralma | Python içi yazılım watchdog (`200 ms`) |
| **Hedef Donanım Planı** | Raspberry Pi 4 üzerinde 4 çekirdekli RT izolasyonu (Core 0 / Core 1–2 / Core 3, `SCHED_FIFO`, `mlockall`) | Çapraz platform Python süreçleri |
| **Sürüm Bağlantısı** | [v2.0.0 Native C11 / C++20](https://github.com/ardasygn/gokay_iha/releases/tag/v2.0.0) | [v1.0.0 Python](https://github.com/ardasygn/gokay_iha/releases/tag/release) |

---

## 🧠 Mimari Genel Bakış & Raspberry Pi 4 Çekirdek Dağılımı

Hedef Raspberry Pi 4 (4 çekirdek, ARM64) görev bilgisayarında gerçek zamanlı uçuş ve güvenlik döngüsü, görüntü işleme ve ağ/kayıt iş yüklerinden çekirdek ve bellek bazında izole edilmiştir:

```mermaid
flowchart LR
    subgraph C3["Core 3 (RT Izole, SCHED_FIFO, mlockall)"]
        SD["gokay_safetyd (Saf C11, 200 Hz, Sifir Heap, /dev/watchdog, UART Takeover)"]
        FC["FlightCore (C++20, 50-100 Hz: Centroid TF, FSM, Engel Kacinma, Hakem, Supervisor)"]
        MV["Tek-Yazici MAVLink v2 Koprusu -> Pixhawk 6C"]
        FC --> MV
        SD --> MV
    end

    subgraph C12["Core 1-2 (Goruntu Isleme Hatti)"]
        CAM["libcamerasrc + tee -> SHM"]
        YOLO["OpenCV + NCNN (YOLOv8n / YOLO11n Seyrek Cikarim + Kalman/IoU + ROI Plaka + ArUco)"]
        CAM --> YOLO
    end

    subgraph C0["Core 0 (OS, Ag, Kayit ve YKI)"]
        RTSP["RTSP / HLS Yayini"]
        BB["Asenkron WAL SQLite3 Kara Kutu (SPSC Ring)"]
        GCS["GCS UDP 14550 + VDS Bulut Rolesi + 4-Bant RF UDP 14555"]
        ZMQ["ZeroMQ Kontrol / Olay Duzlemi"]
    end

    CAM -- "tee (Video Kolu)" --> RTSP
    YOLO -- "POSIX SHM Triple-Buffer (Bloklamaz)" --> FC
    FC -- "POSIX SHM Heartbeat (200 Hz Kontrol)" --> SD
    FC -- "POSIX SHM SPSC Ring" --> BB
    FC <-- "MAVLink v2 / Telemetri" --> GCS
    FC -. "Kontrol & Olay Mesajlari" .-> ZMQ
```

---

## 🔄 Hibrit IPC Mimarisi (POSIX SHM + ZeroMQ)

Zaman kritik uçuş ve güvenlik döngüleri `libzmq` veya dinamik bellek tahsisine bağımlı değildir. Her veri kanalının tek ve açık bir taşıma mekanizması vardır (ayrıntılar için bkz. [`docs/IPC_CONTRACT.md`](../docs/IPC_CONTRACT.md)):

| Katman | Taşıma Mekanizması | Veri Doğrulama & Kural | Kullanım Alanları |
|---|---|---|---|
| **Gerçek Zamanlı / Kritik Veri Yolu** | **POSIX Shared Memory (SHM)** | `_Atomic` `acquire`/`release`, **Triple-Buffer** (en güncel durum) ve **Lock-Free SPSC Ring** (kayıpsız akış), CRC32, sequence counter, monotonik zaman damgası, bayat veri (stale) zaman aşımı | Kamera karesi/algılama, IMU/LiDAR/RTK/Radar sensör füzyonu, `gokay_safetyd` heartbeat & override komutları, kara kutu olay halkası |
| **Kontrol & Bildirim Düzlemi** | **ZeroMQ** | Kritik güvenlik döngüsünden izole, asenkron mesajlaşma | Modüller arası kritik olmayan kontrol komutları, konfigürasyon, durum bildirimleri, harici olay ve telemetri yayınları |

---

## 🚀 Başlıca Özellikler

### 1. Karar, Güvenlik ve Modüler Görev
* **Çoklu Görev Modları (`MODE1` / `MODE2` / `MODE3`):** Ana taşıyıcı İHA ile İKA taşıma/bırakma ve modüler faydalı yük senaryolarını tek FSM çekirdeğinde yönetir ([`docs/MODULER_SISTEM_MIMARISI.md`](../docs/MODULER_SISTEM_MIMARISI.md)).
* **WGM46-A Çift Kilitli Yük Bırakma Güvenliği:** İKA bırakma mekanizması yalnızca `irtifa <= 0.35 m`, `düşey hız <= 0.20 m/s`, `eğim <= 8.0°` ve `faz == RELEASE_IKA` şartlarının tamamı eşzamanlı doğrulandığında tetiklenir.
* **Manuel Uçuşta da Aktif 3B Engel Kaçınma & Öncelik Hakemi:** Komut Hakemi (`Command Arbiter`), `PILOT_OVERRIDE` sırasında dahi kritik engel eşiğinde `COLLISION_AVOIDANCE` korumasını devreye alabilir; `gokay_safetyd` ise `FlightCore` donduğunda Pixhawk UART yazma yetkisini devralır.
* **Centroid TF & Sensör Sağlık Puanı:** Sensör ofsetlerini dinamik ağırlık merkezine göre hizalar, geçici bağlantı/GPS dalgalanmalarını yönetir.

### 2. Yer Kontrol İstasyonları (YKİ / GCS)
* **AI Kamera İstasyonu (`apps/aikamera/`):** C# WPF tabanlı, DirectML hızlandırmalı YOLOv8 ONNX araç/plaka tespiti, RTSP/HLS canlı akış, manuel klavye/gaz kontrol penceresi ve MAVLink telemetri arayüzü.
* **GÖKAY NavControl (`apps/GokayNavControl/`):** .NET MAUI (Android & Windows) dokunmatik uyumlu mobil/masaüstü YKİ, HUD telemetrisi ve VDS bulut MAVLink rölesi desteği.

---

## 📁 Proje Dizin Yapısı

```text
gokay_iha/
├── .github/                  # GitHub CI iş akışları, README.md, LICENSE
├── c/                        # Saf C11 çekirdek katmanı (sıfır heap, ZERO libstdc++/libzmq)
│   ├── include/              # SHM ABI yapıları, atomik yardımcılar, MAVLink v2 wire başlıkları
│   ├── src/                  # shm_atomic_ops.c, mavlink_v2_wire.c
│   └── safety_daemon/        # 200 Hz bağımsız gokay_safetyd ve /dev/watchdog sürücüsü
├── cpp/                      # C++20 uçuş, haberleşme, algılama ve kayıt modülleri
│   ├── include/              # FlightCore, Arbiter, FSM, CentroidTF, Vision, Comms, Storage başlıkları
│   ├── src/                  # Native C++20 kaynak kodları ve SITL çalıştırıcısı
│   └── tests/                # C11 / C++20 birim ve entegrasyon testleri (CTest)
├── cmake/
│   └── toolchains/           # ARM64 Raspberry Pi 4 çapraz derleme (aarch64-rpi4.cmake)
├── deploy/systemd/           # RPi 4 Core izolasyonu (cmdline-rpi4-rt.txt) ve systemd birimleri
├── gazebo/                   # Gazebo Harmonic 3B orman/pist dünyası (gokay_mission_world.sdf) ve SITL param
├── apps/
│   ├── aikamera/             # C# WPF AI Kamera & Manuel Kontrol Yer Kontrol İstasyonu
│   └── GokayNavControl/      # .NET MAUI (Android / Windows) Yer Kontrol İstasyonu
├── config/
│   ├── ardupilot/            # Pixhawk 6C failsafe parametre seti (gokay_failsafe.param)
│   └── modules/              # Modüler görev tanımları (modes.json)
├── docs/                     # Mimari kararlar (ADR), IPC sözleşmesi, C daemon tasarımı ve test planları
├── "elektronik devre bilgi"/ # Donanım BOM (PARCA.docx), devre şemaları ve elektronik dokümanlar
├── scripts/                  # WSL2/Linux derleme, Gazebo SITL, RPi benchmark ve .param doğrulama
├── storage/logs/.gitkeep     # Kara kutu veritabanı çıktı dizini
├── tests/                    # ArduPilot failsafe .param doğrulama testi (test_ardupilot_params.py)
├── CMakeLists.txt            # Native C11 / C++20 CMake yapılandırması
└── BASLAT_GAZEBO_YENI_SISTEM.bat  # Tek tık Gazebo + ArduCopter SITL + AIKamera + C++20 başlatıcı
```

---

## ⚡ Hızlı Başlangıç (Derleme, Test ve Simülasyon)

### 1. Native C11 / C++20 Derleme ve CTest (Linux / WSL2)

```bash
git clone https://github.com/ardasygn/gokay_iha.git
cd gokay_iha

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DGOKAY_BUILD_TESTS=ON
cmake --build build -j
ctest --test-dir build --output-on-failure
```

> **Doğrulanan Masaüstü/WSL2 Test Sonuçları:** Tüm hedefler `-Wall -Wextra -Werror` ile derlenir (`20/20` CTest geçti). `libgokay_c_abi.a` ve `gokay_safetyd` ikililerinde `malloc`/`free`, `libstdc++` veya `libzmq` sembolü bulunmadığı doğrulanmıştır. İsteğe bağlı olarak `-DGOKAY_ENABLE_SANITIZERS=ON` (ASan+UBSan) veya `-DGOKAY_ENABLE_TSAN=ON` etkinleştirilebilir.

### 2. Raspberry Pi 4 (ARM64) Çapraz Derleme

```bash
cmake -S . -B build-arm64 \
  -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/aarch64-rpi4.cmake \
  -DCMAKE_BUILD_TYPE=Release \
  -DGOKAY_BUILD_RPI_HW=ON \
  -DGOKAY_BUILD_TESTS=OFF
cmake --build build-arm64 -j
```

### 3. Gazebo Harmonic + ArduCopter SITL + AIKamera (Windows + WSL2)

[`gazebo/gokay_mission_world.sdf`](../gazebo/gokay_mission_world.sdf) sahnesi üzerinde **Waypoint+Hedef**, **Lawnmower Tarama** ve **Spiral Tarama** algoritmalarıyla Manuel veya Otonom (`MODE1` / `MODE2` / `MODE3`) uçuş simülasyonunu başlatmak için:

```cmd
BASLAT_GAZEBO_YENI_SISTEM.bat
```

### 4. ArduPilot Pixhawk 6C Failsafe `.param` Doğrulaması

```bash
python -B -m unittest tests/test_ardupilot_params.py -v
```

---

## 📊 Performans Hedefleri & Yol Haritası (Issue Durumu)

Aşağıdaki Raspberry Pi 4 metrikleri mimari **kabul hedefleridir**; gerçek RPi 4 donanımı üzerindeki saha/tezgah doğrulamaları açık olan **#19** numaralı Issue kapsamında ölçülecektir:

| Bileşen / Ölçüt | Mimari Hedef | Doğrulama Durumu |
|---|---|---|
| **Uçuş Kontrol Döngüsü (`FlightCore`)** | 50–100 Hz | SITL ve masaüstü CTest (`20/20`) doğrulandı; RPi 4 ölçümü **#19** (Açık) |
| **Güvenlik Daemon'u (`gokay_safetyd`)** | 200 Hz, sıfır heap, `/dev/watchdog` | Masaüstü CTest ve ELF sembol denetimi doğrulandı; RPi 4 ölçümü **#19** (Açık) |
| **Görüntü İşleme / Çıkarım** | 25–30 FPS kamera hattı / YOLO çıkarım hedefi `<= 100 ms` | RPi 4 + IMX708 + NCNN benchmark'ı **#19** (Açık) |
| **Isı ve Kısıtlama (Throttling)** | Sistem sıcaklığı `< 75 °C`, benchmark sırasında `0x0` | RPi 4 benchmark'ı **#19** (Açık) |

### Geliştirme & Denetim Issue Özeti

- **Tamamlananlar (`#1–#18`):** Native C11/C++20 geçişi, Hibrit SHM/ZeroMQ sözleşmesi, `gokay_safetyd`, `FlightCore`, `GcsGateway`, `aikamera`/`GokayNavControl` senkronizasyonu ve Gazebo SITL entegrasyonu tamamlanıp **PR #28** ile `main` dalına birleştirilmiştir (`v2.0.0`).
- **Donanım & Dokümantasyon (`#19–#20`):** RPi 4 gerçek donanım benchmark'ı (`#19`) ve dokümantasyon/bağlantı uyumu (`#20`) açıktır.
- **`v2.1` Sertleştirme İşleri (`#21–#27`):** `systemd` için 5 bağımsız native ikili (`#21`), MAVLink `typemask` düzeltmesi (`#22`), geçici arızalarda `EmergencyHold` kurtarma (`#23`), `GOKAY_BUILD_RPI_HW` CMake kapısı (`#24`), QEMU ARM64 CI hattı (`#25`), repo hijyeni ve `.pyc`/`.db` temizliği (`#26`), YKİ/VDS/RF haberleşme güvenliği (`#27`).

---

## 📚 Dokümantasyon

Tüm mimari belgeler, sözleşmeler ve test raporları `docs/` dizinindedir:

### v2.0.0 Native Mimari & Tasarım Belgeleri
- 🏗️ [Native C/C++ Geçiş Rehberi](../docs/NATIVE_GECIS_REHBERI.md)
- 🔌 [Hibrit IPC Sözleşmesi (POSIX SHM + ZeroMQ)](../docs/IPC_CONTRACT.md)
- 🧭 [Mimari Karar Kayıtları (ADR)](../docs/ARCHITECTURE_DECISIONS.md)
- 🔒 [Saf C11 Safety Daemon Tasarımı (`gokay_safetyd`)](../docs/SAFETY_C_DAEMON_DESIGN.md)
- 🔍 [Swarm Mimari İnceleme Raporu](../docs/SWARM_REVIEW_REPORT.md)
- 📋 [Issue Senkronizasyon Önerileri](../docs/ISSUE_SYNC_PROPOSALS.md)

### Sistem, Güvenlik, Donanım & Test Rehberleri
- 📖 [Mimari ve Dizin Yapısı](../docs/MIMARI_VE_DIZIN_YAPISI.md)
- 🧠 [Görev Otonomisi ve Güvenlik Mimarisi](../docs/GOREV_OTONOMISI_VE_GUVENLIK_MIMARISI.md)
- 🧩 [Modüler Sistem Mimarisi (`MODE1`/`MODE2`/`MODE3`)](../docs/MODULER_SISTEM_MIMARISI.md)
- 📊 [Performans ve Kaynak Kullanımı Ölçümü](../docs/PERFORMANS_VE_KAYNAK_OLCUMU.md)
- 🛠️ [Gerçek Donanım Doğrulama Rehberi](../docs/GERCEK_DONANIM_DOGRULAMA_REHBERI.md)
- 🛰️ [Çoklu Sensör Füzyonu Doğrulama Raporu](../docs/SENSOR_FUZYONU_DOGRULAMA_RAPORU.md)
- 🛡️ [Hata Enjeksiyonu Doğrulama Matrisi (FI-01..FI-10)](../docs/HATA_ENJEKSIYONU_MATRISI.md)
- ⚙️ [ArduPilot Failsafe Parametreleri](../docs/ARDUPILOT_FAILSAFE_PARAMETRELERI.md)
- 🛫 [5 Aşamalı Gerçek Saha Test Planı](../docs/SAHA_TEST_PLANI.md)
- 🚙 [İKA Alt Sistemi Gereksinimleri](../docs/IKA_GEREKSINIMLERI.md)
- ✅ [TEKNOFEST Şartname Uyum Tablosu](../docs/SARTNAME_UYUM_TABLOSU.md)
- 📄 [GÖKAY İHA Yazılım ve Algoritma Rehberi (PDF)](../docs/GOKAY_IHA_Yazilim_ve_Algoritma_Rehberi.pdf)

---

## 📄 Lisans

Bu proje [MIT Lisansı](LICENSE) kapsamında açık kaynak olarak lisanslanmıştır.
