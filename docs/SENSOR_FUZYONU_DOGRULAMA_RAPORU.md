# Çoklu Sensör Füzyonu, Saat Kayması ve Kalibrasyon Doğrulama Raporu

## 1. Doğrulama Kapsamı ve Veri Kaynağı (Dürüst Beyan)

Bu çalışma; **GÖKAY İHA** zaman eşleyici (`core/time_synchronizer.py`) ve hacimsel merkez geometrik dönüşüm motorunun (`core/centroid_tf.py`) farklı sensör saat kaymaları (`clock drift/offset`), fiziksel montaj kolu (`lever-arm`), statik kalibrasyon ofsetleri (`SensorCalibrationBiases`) ve paket kaybı altındaki davranışını **nicel verilerle** doğrular.

> [!IMPORTANT]
> **Veri Kaynağı Beyanı:** Bu rapordaki doğrulama ölçümleri **fiziksel bir açık-hava saha uçuşundan değil**, kaydedilmiş **Gazebo Harmonic + ArduPilot SITL** 3B fizik uçuş veritabanından (`storage/logs/gokay_gazebo_flight.db`) çıkarılan ve Git üzerinde izlenen **200 manevra karesi** (`tests/fixtures/gazebo_sitl_fusion_trace.jsonl`) üzerine deterministik (`seed=42`) olarak enjekte edilen asenkron saat kayması, kalibrasyon sapması ve paket kaybı senaryolarından elde edilmiştir. Fiziksel uçuş veya masaüstü donanım kayıtları (`.db`) alındıktan sonra aynı boru hattı `BlackBoxSqlLogger.replay()` üzerinden birebir yeniden oynatılabilir.

### Kullanılan Gazebo + SITL Manevra İzi Özellikleri
- **Kaynak Aralığı:** `storage/logs/gokay_gazebo_flight.db` (`bundle_id` `850..1950` arasından `200` örnek kare, `49000.69 ms .. 146373.906 ms`, toplam `~97.4 s` manevra süresi).
- **Açısal Manevra Aralığı:** Roll `[-22.073°, +18.802°]`, Pitch `[-20.241°, +21.493°]`.
- **İrtifa Aralığı:** `2.108 m .. 33.7272 m` AGL (tırmanış, alçalma ve engelden kaçınma manevraları).
- **Centroid Referans Noktası:** `(0.054, 0.0, -0.008) m` (FRD).

---

## 2. Mimari İyileştirmeler

1. **`TimeSynchronizer` (`core/time_synchronizer.py`):**
   - Sensör bazlı saat ofseti hizalama desteği: `__init__(..., clock_offsets_ms=...)` ve çalışma zamanı `set_sensor_clock_offset_ms(sensor, offset_ms)` (`adjusted_ts = raw_ts + offset_ms`).
   - **Gecikmeli / Tarihsel Replay Düzeltmesi:** `_try_synchronize()` içindeki bayat veri temizliği gerçek zamanlı `now_ms()` yerine akış içi en güncel zaman damgasına (`latest_stream_ts`) göre çalışacak şekilde düzeltildi; ayrıca bayatlıktan düşen eşleşmemiş kamera karelerinin `dropped_due_to_time_skew` sayacına yansıması sağlandı.
   - Zenginleştirilmiş `stats` telemetrisi: `per_sensor_rx_counts`, `partial_bundles_without_lidar`, `skew_avg_ms`, `skew_p95_ms`, `skew_max_ms`.
2. **`CentroidTransformEngine` (`core/centroid_tf.py`):**
   - Statik kalibrasyon ofsetlerini yöneten `SensorCalibrationBiases` (`radar_range_bias_m`, `imu_roll_bias_deg`, `imu_pitch_bias_deg`, `camera_u_bias_px`, `camera_v_bias_px`) eklendi.
   - `compute_centroid_altitude_agl()`, `compute_centroid_ned_from_gps()` ve `compute_target_offset_from_centroid()` metodlarına IMU roll/pitch bias düzeltmesi, 3B döndürülmüş `lever-arm` (`rotate_body_to_ned`) telafisi ve kamera piksel merkez sapması düzeltmesi eklendi.

---

## 3. Enjekte Edilen Hata Modeli ve Doğrulama Sonuçları

`scripts/verify_sensor_fusion.py` (`clock_drift_ppm=150.0`, `seed=42`) ile ölçülen koşullar:

- **Başlangıç Saat Ofsetleri (Hardware Clock Skew):**
  - `gps`: `+110.0 ms` önde (`clock_offsets_ms["gps"] = -110.0 ms` ile hizalandı)
  - `radar`: `-85.0 ms` geride (`clock_offsets_ms["radar"] = +85.0 ms` ile hizalandı)
  - `motors`: `+65.0 ms` önde (`clock_offsets_ms["motors"] = -65.0 ms` ile hizalandı)
  - `lidar`: `-140.0 ms` geride (`set_sensor_clock_offset_ms("lidar", +140.0)` ile hizalandı)
  - **Doğrusal Sürüklenme + Sıçrama:** `150.0 ppm` saat sürüklenmesi + rastgele jitter + `8` karede `>55 ms` (`+65 ms`) kasıtlı skew sıçraması.
- **Enjekte Edilen Paket Kayıpları:** `6` GPS paketi, `8` Radar paketi, `27` LiDAR paketi.
- **Statik Kalibrasyon Sapmaları (`SensorCalibrationBiases`):**
  - `radar_range_bias_m = 0.35 m`, `imu_roll_bias_deg = 2.2°`, `imu_pitch_bias_deg = -1.8°`, `camera_u_bias_px = 14.0 px`, `camera_v_bias_px = -11.0 px`.

### 3.1 Zaman Senkronizasyonu ve Paket Kaybı Dayanıklılığı

| Ölçüm | Saat Hizalaması Yok (`clock_offsets_ms=None`) | Saat Hizalamalı `TimeSynchronizer` |
|---|---:|---:|
| Senkronize Edilen Bundle Sayısı | `0` | `178` |
| Reddedilen (`dropped_due_to_time_skew`) | — | `22` (`6` GPS kaybı + `8` Radar kaybı + `8` >55 ms skew sıçraması) |
| LiDAR'sız Kısmi Bundle (`partial_bundles_without_lidar`) | `0` | `26` |
| Zaman Kayması — Ortalama / p95 / Maks (`<= 40 ms`) | — | `12.122 ms` / `19.165 ms` / `22.681 ms` |
| Sensör Alım Sayaçları (`rx_counts`) | — | `camera=200`, `gps=194`, `radar=192`, `motors=400`, `lidar=173` |

### 3.2 Ham Sensör vs Centroid TF + Kalibrasyon Bias Doğruluk Tablosu

| Eksen / Metrik | Ham Sensör RMSE | Füzyon Sonrası RMSE | Hata Azaltımı | Örnek Sayısı |
|---|---:|---:|---:|---:|
| Yükseklik AGL (m) | `0.4491` | `0.0113` | **`%97.48`** | `178` |
| GPS 3B NED Konumu (m) | `0.1725` | `0.0070` | **`%95.91`** | `178` |
| Kamera Hedef Lokalizasyonu XY (m) | `2.0474` | `0.0294` | **`%98.56`** | `178` |
| LiDAR 3B Engel Vektörü (m) | `0.1297` | `0.0069` | **`%94.69`** | `152` |

### 3.3 SQLite Kara Kutu Tekrar Oynatma (Historical Replay)

`storage/logs/gokay_gazebo_flight.db` dosyası salt-okunur (`?mode=ro` + geçici SQLite `.backup()` kopyası) olarak `BlackBoxSqlLogger.replay()` ile yeniden oynatıldığında:

- **Oynatılan Ham Sensör Olayı:** `11247` (`camera=1961`, `gps=1961`, `radar=1961`, `motors=3126`, `lidar=1961` + batarya kayıtları)
- **Yeniden Senkronize Edilen Bundle:** `1961` (orijinal canlı DB kaydında `1960` bundle kaydedilmişti)
- **Replay Zaman Kayması (Skew):** avg=`2.451 ms`, p95=`18.508 ms`, max=`19.997 ms` (`<= 40.0 ms`)

---

## 4. Tekrar Üretilebilirlik ve Saha Kaydı Replay Komutları

Sentetik hata enjeksiyonlu Gazebo+SITL sensör füzyonu doğrulamasını çalıştırmak için:

```bash
python scripts/verify_sensor_fusion.py
```

Mevcut Gazebo veritabanını veya **gerçek saha uçuşundan alınan herhangi bir SQLite `.db` kaydını** yeniden oynatarak saat kayması / paket eşleme istatistiklerini doğrulamak için:

```bash
python scripts/verify_sensor_fusion.py --replay-db storage/logs/gokay_gazebo_flight.db
```

Birim test doğrulamasını çalıştırmak için (`test_07` ve `test_08` dahil):

```bash
python -B -m unittest discover -s tests -v
```
