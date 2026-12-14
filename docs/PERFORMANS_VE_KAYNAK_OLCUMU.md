# GÖKAY İHA TAKIMI — Performans, Tick Jitter, E2E Gecikme ve Kaynak Kullanımı Ölçümü

Bu doküman; Gökay İHA'nın **geliştirme PC'si eski (legacy) Python referans tabanını**, **doğrulanmış Native C11/C++20 WSL x64 doğrulama tabanını** ve **Raspberry Pi 4 (Issue #19) donanım kabul kriterleri ile ölçüm bekleyen native RPi 4 benchmark tablosunu** belgeler.

> [!IMPORTANT]
> **Donanım Gerçekliği ve Sıfır Python Uçuş Kuralı:** Raspberry Pi 4 uçuş hedefinde **hiçbir Python uçuş süreci çalıştırılmaz** (`gokay_launcher --verify-plan` = `0` Python). Aşağıdaki Bölüm 2.1 ölçümleri yalnızca geliştirme PC'sindeki eski Python (`inproc` / `multiprocess`) referans tabanıdır; Bölüm 2.2 x64 WSL C11/C++20 birim/sanitizer doğrulama tabanıdır. Fiziksel Raspberry Pi 4 donanım metriklerinin tamamı Issue #19 saha/tezgah koşusu yapılana kadar **`BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)`** durumundadır.

---

## 1. Ölçüm Mimarisi ve Metrik Tanımları

- **Kontrol Döngüsü Jitter'ı (`jitter_p50_ms`, `jitter_p95_ms`, `jitter_p99_ms`):** `gokay_flight_core` (`Core 3`, `SCHED_FIFO` 60) ve `gokay_safetyd` (`Core 3`, `SCHED_FIFO` 80, `200 Hz`) sabit periyotlu döngülerinde ardışık tick aralıklarının hedeflenen periyottan mutlak sapması (`|dt_ms - expected_period_ms|`); RPi 4 çekirdek RT gecikmesi ayrıca `cyclictest` (`Core 3`, `SCHED_FIFO` 80, `BENCH_DURATION_SEC=600`) ile ölçülür.
- **Uçtan Uca Komut Gecikmesi (`e2e_cmd_ms`):** Kamera yakalama / SHM `0x09 SHM_VISION_TARGET` (`capture_ts_ns`) anından `0x03 SHM_FINAL_FLIGHT_CMD` çıkışına kadar geçen `CLOCK_MONOTONIC_RAW` süresi.
  > **Not:** Core 1–2 üzerindeki `gokay_vision_proc` ile Core 3 üzerindeki `gokay_flight_core` birbirinden bağımsız ve **non-blocking** çalıştığı için (`Wait-Free Triple Buffer`) uçuş çekirdeği asla kamera/NCNN karesi beklemez.
- **NCNN Çıkarım ve Takipçi Bütçesi:** Core 1–2 üzerinde `taskset -c 1,2` (`num_threads=2`) ile `YOLOv8n` / `YOLO11n` `INT8` vs `FP32` ve `320x320` vs `416x416` anahtar-kare çıkarımı (`<= 100 ms`) + ara karelerde Kalman/IoU takipçi çıkış hızı (`25–30 FPS`).
- **Ölçüm Betikleri:**
  - **RPi 4 Native Benchmark (Issue #19 — Gerçek Donanım Bekleniyor):** `bash scripts/run_rpi_benchmark.sh` -> `storage/logs/rpi_native_benchmark_report.md` & `storage/logs/rpi_native_benchmark_report.json`
  - **Arşivlenen Legacy PC Python Referans Benchmark (`eski-python-ilk-mimari` dalı):** `scripts/benchmark_performance.py` *(aktif native daldan kaldırılmıştır; aşağıdaki Bölüm 2.1 yalnızca tarihsel kıyas kaydıdır)*

---

## 2. Doğrulama Tabanları (Legacy PC Python & WSL x64 Native C11/C++20)

### 2.1 Legacy PC Python Referans Tabanı (`inproc` vs `multiprocess`)

> **Arşiv Kapsam Notu:** Aşağıdaki ölçümler **`eski-python-ilk-mimari` dalında arşivlenmiş** eski v1 Python (`runtime/main.py`, `runtime/run_multiprocess.py`, `scripts/benchmark_performance.py`) geliştirme PC'si referans tabanıdır. Bu dosyalar aktif native C11/C++20 dalından kaldırılmıştır ve RPi 4 uçuş sisteminde kullanılmaz.  
> **Ölçüm Platformu:** `Windows AMD64 (Intel64 Family 6 Model 186 Stepping 2, GenuineIntel)` | **Python:** `3.12.9` | **Taşıma:** `inproc` (`LatestStore` + `PubSubBus`) / `multiprocess` (ZeroMQ `tcp://127.0.0.1:<port>` + `MsgPack`) | **Kamera İş Yükü:** `640x480 OpenCV Gray+Blur+MinMaxLoc` (`--realistic-vision`, `--mode-duration-sec 2.5`)

#### A) Legacy Tek Süreçli Python (`python scripts/benchmark_performance.py --mode inproc --mode-duration-sec 2.5 --realistic-vision`)

- **Toplam Ortalama CPU:** `%2.23` | **Toplam Tepe RAM:** `75.4 MB` | **SQLite Satır:** `1062`
- **PC Bütçe Kontrolü (`Aktif Hz >= 27.0`, `Jitter P95 < 5.0 ms`):** **`PASS`** (Legacy PC Referans)

| Metrik | Nöbet Modu (Hedef 5 Hz) | Aktif Mod (Hedef 30 Hz) |
| :--- | :---: | :---: |
| Gerçekleşen Tick Frekansı | `5.00 Hz` | `30.00 Hz` |
| Tick Jitter P50 / P95 / P99 (ms) | `0.000 / 0.003 / 0.003` | `0.001 / 0.021 / 0.244` |
| Uçtan Uca Gecikme Ort / P95 / P99 / Max (ms) | `0.243 / 0.254 / 0.254 / 0.812` | `38.053 / 62.346 / 62.690 / 63.116` |

| Süreç (Legacy Python) | Ort CPU (%) | Tepe CPU (%) | Ort RAM (MB) | Tepe RAM (MB) |
| :--- | :---: | :---: | :---: | :---: |
| `gokay_inproc` | `%2.23` | `%14.34` | `73.8 MB` | `75.4 MB` |

#### B) Legacy Çok Süreçli Python ZeroMQ (`python scripts/benchmark_performance.py --mode multiprocess --mode-duration-sec 2.5 --realistic-vision`)

- **Toplam Ortalama CPU:** `%2.89` | **Toplam Tepe RAM:** `339.1 MB` | **SQLite Satır:** `459`
- **PC Bütçe Kontrolü (`Aktif Hz >= 27.0`, `Jitter P95 < 5.0 ms`):** **`PASS`** (Legacy PC Referans)

| Metrik | Nöbet Modu (Hedef 5 Hz) | Aktif Mod (Hedef 30 Hz) |
| :--- | :---: | :---: |
| Gerçekleşen Tick Frekansı | `5.00 Hz` | `30.00 Hz` |
| Tick Jitter P50 / P95 / P99 (ms) | `0.044 / 0.077 / 0.077` | `0.043 / 0.130 / 0.193` |
| Uçtan Uca Gecikme Ort / P95 / P99 / Max (ms) | `59.965 / 89.511 / 89.511 / 90.283` | `25.046 / 45.924 / 48.582 / 48.724` |

| Süreç (Legacy Python) | Ort CPU (%) | Tepe CPU (%) | Ort RAM (MB) | Tepe RAM (MB) |
| :--- | :---: | :---: | :---: | :---: |
| `gcs_logger_proc` | `%0.21` | `%5.01` | `67.1 MB` | `67.5 MB` |
| `mavlink_proc` | `%0.13` | `%2.51` | `65.9 MB` | `66.0 MB` |
| `vision_proc` | `%0.96` | `%28.79` | `70.3 MB` | `70.4 MB` |
| `watchdog_proc` | `%0.04` | `%1.25` | `65.7 MB` | `65.7 MB` |
| `flight_core_proc` | `%1.55` | `%3.76` | `69.4 MB` | `69.6 MB` |

---

### 2.2 Doğrulanmış Native C11/C++20 WSL x64 Doğrulama Tabanı

> **Doğrulama Kapsamı:** Aşağıdaki sonuçlar **x86_64 WSL (Ubuntu 22.04) ve Windows PC** üzerinde doğrulanan **SITL / Birim Testi** (ABI, bellek güvenliği, veri yarışı yokluğu, güvenlik mekanizmaları ve ArduPilot `.param` paritesi) tabanıdır; **gerçek Raspberry Pi 4 (ARM64 BCM2711) donanım zamanlama ölçümü henüz yapılmamıştır ve yerine geçmez.**

| Doğrulama Hattı | Kapsam & Profil | Doğrulanan Sonuç |
| :--- | :--- | :---: |
| **Native x64 CTest (Release / Debug)** | `CMakeLists.txt` 20 test hedefi (`test_shm_abi_c` + 19 GoogleTest C++20 paketi) | **`x64 CTest: 20/20 Passed` (SITL/Unit Verified)** |
| **ASan + UBSan (`-DGOKAY_ENABLE_SANITIZERS=ON`)** | Bellek taşması, use-after-free ve tanımsız davranış denetimi | **`ASan+UBSan: 20/20 Passed` (Unit Verified)** |
| **TSan (`-DGOKAY_ENABLE_TSAN=ON`)** | Wait-Free Triple Buffer & Lock-Free SPSC Ring atomik race denetimi (`libzmq` dahili arka plan thread'i hariç) | **`TSan: 19/19 Passed [-E '^test_zmq_control_bus$']` (Unit Verified)** |
| **ArduPilot `.param` & Uyumluluk Paritesi (`tests/test_ardupilot_params.py`)** | `config/ardupilot/gokay_failsafe.param` ↔ doküman bire bir eşleşme testi *(eski v1 Python `52/52` test seti `eski-python-ilk-mimari` dalında arşivlenmiştir)* | **`unittest: 2/2 OK` (Unit Verified)** |

---

## 3. Raspberry Pi 4 Native C11/C++20 Saha Ölçümleri (Issue #19)

Raspberry Pi 4 (4 GB, ARM64) üzerinde gerçek donanım ölçümlerini almak için:

```bash
bash scripts/run_rpi_benchmark.sh
```

Betik; donanım bilgilerini (`/proc/device-tree/model`, `uname -a`, CPU governor, `cmdline.txt` RT bayrakları, `config.txt` `enable_tvout`, `vcgencmd measure_temp`, `get_throttled`, `get_mem gpu`), `gokay_launcher --verify-plan`, native CTest alt kümesini, `cyclictest` (`Core 3`, `SCHED_FIFO` 80, varsayılan `600 s`), NCNN `INT8` vs `FP32` (`320x320` vs `416x416`, Core 1–2) slotlarını ve `gst-inspect-1.0` (`libcamerasrc`, `v4l2h264enc`, `shmsink`/`shmsrc`) kontrollerini çalıştırarak `storage/logs/rpi_native_benchmark_report.md` ve `storage/logs/rpi_native_benchmark_report.json` dosyalarına yazar.

### 3.1 RPi 4 Ölçüm Tablosu (Donanım Üzerinde Doldurulacak)

| Ölçüm Kalemi | Hedef / Kabul Kriteri | Ölçülen Değer (RPi 4) | Durum |
| :--- | :--- | :---: | :---: |
| **Termal & Güç Kararlılığı** | `vcgencmd get_throttled == 0x0`, `SoC < 75.0 °C` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **Core 3 Uçuş Çekirdeği (`gokay_flight_core`)** | `>= 27.0 Hz` (hedef `50–100 Hz`), `jitter P95 < 5.0 ms`, `SCHED_FIFO 60` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **Core 3 RT Gecikmesi (`cyclictest`, 600 s)** | `SCHED_FIFO 80` (`isolcpus=3`), max/P95 jitter `< 5.0 ms` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **Saf C11 Güvenlik Daemon'ı (`gokay_safetyd`)** | `200 Hz` (`5 ms` periyot), `SIGSTOP` / HB kaybı `<= 200 ms`, `0 malloc` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **NCNN `FP32` `320x320` (Core 1–2, `threads=2`)** | Anahtar-kare çıkarımı `<= 100 ms` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **NCNN `INT8` `320x320` (Core 1–2, `threads=2`)** | Anahtar-kare çıkarımı `<= 100 ms` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **NCNN `FP32` `416x416` (Core 1–2, `threads=2`)** | Anahtar-kare çıkarımı `<= 100 ms` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **NCNN `INT8` `416x416` (Core 1–2, `threads=2`)** | Anahtar-kare çıkarımı `<= 100 ms` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **Kalman + IoU Takipçi (`gokay_vision_proc`)** | Ara kare çıkış temposu `25–30 FPS` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **Kamera & VTX (`libcamerasrc` + `enable_tvout`)** | `af-mode=manual`, `lens-position=0.0`, `enable_tvout=1` açık/kapalı farkı | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |
| **Aktif Python Uçuş Süreci Sayısı** | `0` (`gokay_launcher --verify-plan` ile doğrulanır) | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` | `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` |

### 3.2 Raspberry Pi 4 Uçuş Öncesi Kabul Kriterleri (Issue #19)

1. **Güç ve Termal Kararlılık:** 10 dakikalık (`600 s`) tam yük koşusunda `vcgencmd get_throttled == 0x0` (düşük voltaj veya ısıl kısılma bayrağı yok) ve SoC sıcaklığı `< 75.0 °C`.
2. **Core 3 Gerçek Zamanlılık:** `gokay_flight_core` aktif döngüsü `>= 27.0 Hz` (hedef `50–100 Hz`), `jitter P95 < 5.0 ms`; `gokay_safetyd` `200 Hz` (`<= 200 ms` müdahale).
3. **Core 1–2 Görüntü İşleme:** NCNN anahtar-kare çıkarımı `<= 100 ms` (`INT8` vs `FP32` ve `320` vs `416` kıyasından seçilen profille) ve Kalman/IoU takipçi `25–30 FPS`.
4. **Sıfır Python & Bellek Bütçesi:** RPi 4 üzerinde Python uçuş süreci `0`; toplam RSS bellek tüketimi 4 GB RPi 4 RAM kapasitesinin `< %50` sınırında kalmalıdır.
