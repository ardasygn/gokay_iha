# GÖKAY İHA TAKIMI — Performans, Tick Jitter, E2E Gecikme ve Kaynak Kullanımı Ölçümü

Bu doküman; Gökay İHA'nın **tek süreçli (`inproc`)** ve **5 süreçli ZeroMQ (`multiprocess`)** mimarilerinde **5 Hz Nöbet Modu** ile **30 Hz Aktif Kontrol Modu** performansını, tick jitter (P50/P95/P99), uçtan uca komut gecikmesini ve süreç başına CPU/RAM tüketimini belgeler.

---

## 1. Ölçüm Mimarisi ve Metrik Tanımları

- **Kontrol Döngüsü Jitter'ı (`jitter_p50_ms`, `jitter_p95_ms`, `jitter_p99_ms`):** `FlightCore` / `flight_core_proc` sabit periyotlu döngüsünde ardışık tick aralıklarının hedeflenen periyottan (`200.0 ms` @ 5 Hz, `33.33 ms` @ 30 Hz) mutlak sapması (`|dt_ms - expected_period_ms|`).
- **Uçtan Uca Komut Gecikmesi (`e2e_cmd_ms`):** `CameraFrameMsg` yakalama anından (`capture_perf_ns`) `FinalFlightCommandMsg` çıkışına kadar geçen toplam süre.
  > **Not:** `VisionWorker` / `vision_proc` ile `FlightCore` / `flight_core_proc` birbirinden bağımsız çalıştığı için aktif modda bu süreye iki 30 Hz döngü arasındaki asenkron örnekleme faz farkı (`0..33.3 ms`) da dahildir; `FlightCore` tick içi kontrol işleme süresi `< 15 ms` bütçesi içinde kalır.
- **Süreç Başına CPU / RAM:** `psutil` üzerinden her işletim sistemi sürecinin ortalama/tepe CPU yüzdesi ve RSS bellek kullanımı (`MB`).
- **Ölçüm Betiği:** `scripts/benchmark_performance.py` (`--mode inproc|multiprocess|both`).

---

## 2. Geliştirme Makinesi Gerçek Ölçümleri (`inproc` vs `multiprocess`)

> **Ölçüm Platformu:** `Windows AMD64 (Intel64 Family 6 Model 186 Stepping 2, GenuineIntel)` | **Python:** `3.12.9` | **Taşıma:** `inproc` (`LatestStore` + `PubSubBus`) / `multiprocess` (ZeroMQ `tcp://127.0.0.1:<port>` + `MsgPack`) | **Kamera İş Yükü:** `640x480 OpenCV Gray+Blur+MinMaxLoc` (`--realistic-vision`, `--mode-duration-sec 2.5`)

### 2.1 Tek Süreçli Mod (`python scripts/benchmark_performance.py --mode inproc --mode-duration-sec 2.5 --realistic-vision`)

- **Toplam Ortalama CPU:** `%2.23` | **Toplam Tepe RAM:** `75.4 MB` | **SQLite Satır:** `1062`
- **Bütçe Kontrolü (`Aktif Hz >= 27.0`, `Jitter P95 < 5.0 ms`):** **`PASS`**

| Metrik | Nöbet Modu (Hedef 5 Hz) | Aktif Mod (Hedef 30 Hz) |
| :--- | :---: | :---: |
| Gerçekleşen Tick Frekansı | `5.00 Hz` | `30.00 Hz` |
| Tick Jitter P50 / P95 / P99 (ms) | `0.000 / 0.003 / 0.003` | `0.001 / 0.021 / 0.244` |
| Uçtan Uca Gecikme Ort / P95 / P99 / Max (ms) | `0.243 / 0.254 / 0.254 / 0.812` | `38.053 / 62.346 / 62.690 / 63.116` |

| Süreç | Ort CPU (%) | Tepe CPU (%) | Ort RAM (MB) | Tepe RAM (MB) |
| :--- | :---: | :---: | :---: | :---: |
| `gokay_inproc` | `%2.23` | `%14.34` | `73.8 MB` | `75.4 MB` |

### 2.2 Çok Süreçli ZeroMQ Modu (`python scripts/benchmark_performance.py --mode multiprocess --mode-duration-sec 2.5 --realistic-vision`)

- **Toplam Ortalama CPU:** `%2.89` | **Toplam Tepe RAM:** `339.1 MB` | **SQLite Satır:** `459`
- **Bütçe Kontrolü (`Aktif Hz >= 27.0`, `Jitter P95 < 5.0 ms`):** **`PASS`**

| Metrik | Nöbet Modu (Hedef 5 Hz) | Aktif Mod (Hedef 30 Hz) |
| :--- | :---: | :---: |
| Gerçekleşen Tick Frekansı | `5.00 Hz` | `30.00 Hz` |
| Tick Jitter P50 / P95 / P99 (ms) | `0.044 / 0.077 / 0.077` | `0.043 / 0.130 / 0.193` |
| Uçtan Uca Gecikme Ort / P95 / P99 / Max (ms) | `59.965 / 89.511 / 89.511 / 90.283` | `25.046 / 45.924 / 48.582 / 48.724` |

| Süreç | Ort CPU (%) | Tepe CPU (%) | Ort RAM (MB) | Tepe RAM (MB) |
| :--- | :---: | :---: | :---: | :---: |
| `gcs_logger_proc` | `%0.21` | `%5.01` | `67.1 MB` | `67.5 MB` |
| `mavlink_proc` | `%0.13` | `%2.51` | `65.9 MB` | `66.0 MB` |
| `vision_proc` | `%0.96` | `%28.79` | `70.3 MB` | `70.4 MB` |
| `watchdog_proc` | `%0.04` | `%1.25` | `65.7 MB` | `65.7 MB` |
| `flight_core_proc` | `%1.55` | `%3.76` | `69.4 MB` | `69.6 MB` |

---

## 3. Raspberry Pi 4 Saha Ölçümleri

`TODO(takım): RPi üzerinde çalıştır` — Aşağıdaki tablo Raspberry Pi 4 (görev bilgisayarı) üzerinde henüz çalıştırılmamıştır; Linux üzerinde `ipc:///tmp/gokay_*.sock` aktarımıyla ölçüm almak için:

```bash
bash scripts/run_rpi_benchmark.sh
```

Çıktılar `storage/logs/rpi_hardware_info.txt`, `storage/logs/rpi_benchmark_inproc.{json,md}` ve `storage/logs/rpi_benchmark_multiprocess.{json,md}` dosyalarına kaydedilecektir.

| Mod | Hedef / Ölçülen Aktif Hz | Tick Jitter P50 / P95 / P99 (ms) | E2E Ort / P95 / Max (ms) | Toplam CPU (%) | Toplam Tepe RAM (MB) | SoC Temp / `get_throttled` | Durum |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `inproc` | `TODO(takım): RPi üzerinde çalıştır` | `—` | `—` | `—` | `—` | `—` | `BEKLENİYOR` |
| `multiprocess` | `TODO(takım): RPi üzerinde çalıştır` | `—` | `—` | `—` | `—` | `—` | `BEKLENİYOR` |

### Raspberry Pi 4 Uçuş Öncesi Kabul Kriterleri
- **Kontrol Frekansı:** Aktif modda `achieved_hz >= 27.0 Hz` (`30 Hz ±%10`) ve `jitter_p95_ms < 5.0 ms`.
- **Termal & Güç Kararlılığı:** `vcgencmd get_throttled == 0x0` ve SoC sıcaklığı `< 75.0 °C`.
- **Bellek Bütçesi:** Çok süreçli modda toplam RSS bellek kullanımı Raspberry Pi 4 RAM kapasitesi içinde güvenli payla (`< 50%` sistem RAM) kalmalıdır.
