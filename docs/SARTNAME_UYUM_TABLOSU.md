# GÖKAY İHA — Şartname Uyum Tablosu

- **Kategori:** `TEKNOFEST Uluslararası İHA — Serbest Görev`
- **Şartname Sürümü / Tarih:** `TODO(takım): Geçerli TEKNOFEST Uluslararası İHA Serbest Görev şartname sürüm ve revizyon tarihini buraya ekle`
- **Görev Bilgisayarı:** Raspberry Pi 4
- **İKA Alt Görevi:** `TODO(takım): Askıda / iptal ihtimali nedeniyle yalnızca dokümante edildi (bkz. docs/IKA_GEREKSINIMLERI.md)`

> **Doğruluk Notu:** Şartname madde numaraları takım tarafından henüz girilmediği için uydurulmamış, her satırda `TODO(takım):` ile boş bırakılmıştır. Sağdaki sütunlar mevcut kod tabanında **gerçekten uygulanmış** modülleri ve **çalıştırılmış** doğrulamaları gösterir.

---

## 1. Şartname — Modül — Test Eşleme Tablosu

| # | Şartname Maddesi | Sistem Gereksinimi / Yeteneği | İlgili Modül / Dosya | Doğrulayan Test / Betik | Durum |
|---|---|---|---|---|---|
| 1 | `TODO(takım): Şartname madde no ekle` | Deterministik kontrol döngüsü (`5 Hz` nöbet / `30 Hz` aktif / `50 Hz` motor telemetri) ve `LatestStore` bayat veri reddi | `core/latest_store.py`, `main.py` (`FlightCore`), `core/rate_controller.py`, `config/settings.py` | `tests/test_realtime_and_multiprocess.py`, `scripts/benchmark_performance.py` | Hazır (Desktop doğrulandı; RPi 4 `TODO(takım):`) |
| 2 | `TODO(takım): Şartname madde no ekle` | Çok süreçli yalıtılmış mimari (`vision_proc`, `mavlink_proc`, `flight_core_proc`, `watchdog_proc`, `gcs_logger_proc`), ZeroMQ + MsgPack (`schema_v=1`) | `run_multiprocess.py`, `core/zmq_bus.py`, `config/endpoints.py`, `core/messages.py` | `tests/test_realtime_and_multiprocess.py`, `scripts/benchmark_performance.py --mode multiprocess` | Hazır |
| 3 | `TODO(takım): Şartname madde no ekle` | Çift katmanlı `200 ms` Watchdog ve otopilot yazma izolasyonu (yalnız `mavlink_proc` Pixhawk'a yazar; `EMERGENCY_HOLD` / `LOITER` + `1100 PWM`) | `control/watchdog.py`, `run_multiprocess.py` (`watchdog_proc`, `mavlink_proc`), `control/pixhawk_bridge.py` | `tests/test_preflight_scenarios.py`, `tests/test_realtime_and_multiprocess.py`, `scripts/hardware_bench_verify.py --hil-loopback --mode multiprocess` | Hazır (HIL doğrulandı; fiziksel uçuş `TODO(takım):`) |
| 4 | `TODO(takım): Şartname madde no ekle` | Otopilot donanım seviyesi son güvenlik katmanı (ArduCopter `FS_GCS_ENABLE`, `FS_THR_ENABLE`, `BATT_FS_*`, `FENCE_*`, `GUIDED` zaman aşımı) | `docs/ARDUPILOT_FAILSAFE_PARAMETRELERI.md` | Fiziksel Pixhawk 6C parametre doğrulaması (`TODO(takım): sahada doğrula`) | Belgelendi (Saha onayı `TODO(takım):`) |
| 5 | `TODO(takım): Şartname madde no ekle` | Çok sensörlü zaman eşleme (`40 ms` skew toleransı) ve Hacimsel Merkez (`Centroid TF`) + sensör sağlık degradasyonu | `core/time_synchronizer.py`, `core/centroid_tf.py`, `control/sensor_health.py` | `tests/test_unit_components.py`, `tests/test_mission_autonomy.py`, `scripts/verify_sensor_fusion.py` | Hazır |
| 6 | `TODO(takım): Şartname madde no ekle` | Öncelik ve çarpan tabanlı komut tahkimi + dinamik engel kaçınma (`AUTONOMOUS_NAV` 50, `PRECISION_LANDING` 60, `COLLISION_AVOIDANCE` 80→100, `PILOT` 100) ve `100 ms` yoğunluk filtresi | `control/arbiter.py`, `control/density_filter.py`, `algorithms/*.py`, `config/settings.py` (`BASE_PRIORITIES`) | `tests/test_preflight_scenarios.py`, `tests/test_realtime_and_multiprocess.py` | Hazır |
| 7 | `TODO(takım): Şartname madde no ekle` | Bağımsız Güvenlik Amiri (Geofence `120 m`, irtifa tavanı `45 m`, eğim `<= 35°`, hız zarfları, batarya uyarı/kritik RTL) | `control/safety_supervisor.py`, `control/fault_monitor.py` | `tests/test_mission_autonomy.py`, `tests/test_preflight_scenarios.py` (`FI-01..FI-10`) | Hazır |
| 8 | `TODO(takım): Şartname madde no ekle` | Çok kareli hedef doğrulama (`TargetVerifier`: 3 ardışık tutarlı kare, mekansal sıçrama reddi) ve yapay zeka görüş hattı (YOLOv8) | `vision/yolo_engine.py`, `vision/target_verifier.py`, `vision/vision_worker.py` | `tests/test_preflight_scenarios.py`, `tests/test_mission_autonomy.py` | Hazır (Simülasyon; gerçek saha kamera/target `TODO(takım):`) |
| 9 | `TODO(takım): Şartname madde no ekle` | Tek-denemelik 5 kriterli yük bırakma kilidi (`alt <= 0.35m`, `tilt <= 8°`, `|vz| <= 0.20 m/s`, `PWM >= 1800`, ayrılma sensörü `<= 600ms`) | `control/safety_interlock.py`, `control/mission_fsm.py` | `tests/test_mission_autonomy.py` (`test_01`, `test_06`), `tests/test_preflight_scenarios.py` (`test_03`) | Hazır (Masaüstü servo/sensör doğrulaması `TODO(takım):`) |
| 10 | `TODO(takım): Şartname madde no ekle` | YKİ (GCS) çift yönlü MAVLink UDP `14550`, 4-bant RF spektrum UDP `14555` ve canlı RTSP akışı | `mavlink/gcs_gateway.py`, `rf/spectrum_telemetry.py`, `video/rtsp_publisher.py`, `apps/aikamera/`, `apps/GokayNavControl/` | `tests/test_gazebo_sitl_mode.py`, `tests/test_mission_autonomy.py` | Hazır (Uçuş alanı menzil testi `TODO(takım):`) |
| 11 | `TODO(takım): Şartname madde no ekle` | SQLite kara kutu kaydı, deterministik Replay, "Bu karar neden verildi?" denetim raporu ve uçuş sonu Özet CLI | `storage/sql_logger.py`, `scripts/explain_flight_decisions.py`, `scripts/flight_report.py` | `tests/test_unit_components.py`, `tests/test_mission_autonomy.py` (`test_09`), `scripts/flight_report.py` | Hazır |
| 12 | `TODO(takım): Şartname madde no ekle` | Aşamalı donanım ve saha test planı (Masaüstü HIL -> İpli hover -> Serbest hover/RTL -> Yüksüz bırakma -> İKA bırakma) | `docs/SAHA_TEST_PLANI.md`, `scripts/hardware_bench_verify.py` | `scripts/hardware_bench_verify.py --hil-loopback --mode inproc|multiprocess` | HIL doğrulandı; Saha aşamaları `TODO(takım):` |
| 13 | `TODO(takım): Şartname madde no ekle` | İKA bırakma sonrası kara görevi (şu an askıda / iptal ihtimali) | `docs/IKA_GEREKSINIMLERI.md` | — | Askıda (`TODO(takım):` karar bekleniyor) |

---

## 2. Şartname Maddelerini Doldurma Yönergesi (`TODO(takım):`)

1. Geçerli TEKNOFEST `Uluslararası İHA Serbest Görev` şartnamesindeki her teknik ister ve puanlama başlığını yukarıdaki tabloda `#` satırlarına eşleştirin.
2. Kodun karşılamadığı veya yeni eklenen bir ister varsa tabloya yeni satır ekleyip `Durum` sütununu `Açık (Geliştirilecek)` olarak işaretleyin.
3. Saha ve fiziksel donanım doğrulamalarını tamamladıkça `docs/SAHA_TEST_PLANI.md` ve `docs/PERFORMANS_VE_KAYNAK_OLCUMU.md` kayıtlarını bu tablo ile çapraz bağlayın.
