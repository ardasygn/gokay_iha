# GÖKAY İHA TAKIMI — Hata Enjeksiyonu Doğrulama Matrisi (`FI-01`..`FI-10`)

Bu doküman; **28 kg MTOW Ana Taşıyıcı İHA** ve **8 kg İKA** otonomi yığınının sensör bozulmaları, sahte hedef/konum enjeksiyonları, haberleşme kesintileri ve güç/batarya kritik durumlarına karşı uçuş öncesi doğrulama matrisini tanımlar.

---

## 1. Hata Enjeksiyonu Doğrulama Matrisi

| ID | Kategori | Enjekte Edilen Hata / Senaryo | Güvenlik Eşiği | Beklenen Olay (`Topics.SAFETY_EVENTS`) | Doğrulanan Sistem Tepkisi | Test Referansı |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `FI-01` | Engel Kaçınma | Pilot (`100` öncelik) ileri tam gaz verirken LiDAR engeli `2.2m -> 0.55m` yaklaşır | `COLLISION_WARN_DIST_M = 5.0m`, `COLLISION_STOP_DIST_M = 1.0m` | — (Dinamik Frenleme) | Çarpışma önceliği `80 -> 100` yükselir, fren çarpanı `0.0` olur, `vx = 0.0 m/s` tam duruş sağlanır | `test_02_obstacle_approach_under_pilot` |
| `FI-02` | Kepçe Güvenliği (`SafetyInterlock`) | `2.0m` irtifada kepçe açma isteği ve `0.20m` + `0.05 m/s` + `0.7°` eğimde izin | `alt <= 0.35m`, `|vz| <= 0.20 m/s`, `tilt <= 8.0°`, `RELEASE_IKA` | `INTERLOCK_CLAW_DENIED` → `INTERLOCK_CLAW_APPROVED` | Yüksek irtifada kepçe `1100 PWM` kilitli kalır; tüm şartlar sağlanınca `1900 PWM` açılır | `test_03_interlock_rejection_and_approval` |
| `FI-03` | Watchdog Zaman Aşımı | Sensör/komut veri akışı `250 ms` kesilir | `WATCHDOG_TIMEOUT_MS = 200.0 ms` | `WATCHDOG_TIMEOUT` (`CRITICAL`) | `EMERGENCY_HOLD` fazına geçer, tüm hızlar `0.0` yapılır, kepçe `1100 PWM` kilitlenir | `test_04_watchdog_timeout_emergency_hold` |
| `FI-04` | Ana Demo Watchdog Kanıtı | `main.py` kısa (`1.0 sn`) demo koşusunda kesinti enjeksiyonu | `WATCHDOG_TIMEOUT_MS = 200.0 ms` | `WATCHDOG_TIMEOUT` + `WATCHDOG_FAILSAFE` | Terminalde `KESINTI BASLADI -> WATCHDOG_TIMEOUT -> EMERGENCY_HOLD` ve SQLite kaydı üretilir | `test_05_main_demo_short_run_watchdog_proof` |
| `FI-05` | GPS Spoofing | `30 ms` içinde `+308m` sahte konum sıçraması ve gerçek konuma dönüş | `GPS_SPOOF_JUMP_DIST_M = 75.0m`, `GPS_SPOOF_IMPLIED_SPEED_MPS = 120.0 m/s` | `GPS_SPOOF_DETECTED` → `GPS_RECOVERED` | Sahte konum reddedilir, `FAULT_GUARD_GPS` ile `EMERGENCY_HOLD` aktif olur, gerçek konumla kurtarılır | `test_06_gps_spoofing_and_fix_loss` |
| `FI-06` | GPS Fix / HDOP Kaybı | `rtk_fix_type = 0`, `hdop = 6.8` bozulması ve RTK Fix geri dönüşü | `MIN_GPS_FIX_TYPE = 3`, `MAX_GPS_HDOP = 2.5` | `GPS_FIX_LOST` → `GPS_RECOVERED` | `FAULT_GUARD_GPS` hızları sıfırlar (`EMERGENCY_HOLD`), RTK fix gelince uçuş sürer | `test_06_gps_spoofing_and_fix_loss` |
| `FI-07` | LiDAR Körleşmesi | `points_count = 0` / `NaN` vektör ve uçuş içi `bundle.lidar = None` kopması | `MIN_LIDAR_POINTS = 5`, `math.isfinite()` | `LIDAR_BLINDED` → `LIDAR_RECOVERED` | `CentroidTF` `NaN` sızıntısını önler, `FAULT_GUARD_LIDAR` `EMERGENCY_HOLD` uygular | `test_07_lidar_blinding_and_recovery` |
| `FI-08` | Kamera False-Positive | Düşük güven (`0.28`), seyir irtifasında (`12m`) sahte hedef, `100ms` tek kare parlama | `CAMERA_MIN_TARGET_CONFIDENCE = 0.65`, `PRECISION_LANDING_MAX_ALT_M = 8.0m` | `CAMERA_FALSE_POSITIVE_REJECTED` (`WARNING`) | Sahte hedefler ve tek karelik hız/kepçe sıçraması elenir; kepçe `1100 PWM` kilitli kalır | `test_08_camera_false_positive_rejection` |
| `FI-09` | MAVLink Kopma & Yeniden Bağlanma | `PixhawkBridge.simulate_link_loss()` ardından `simulate_heartbeat_received()` | `heartbeat_timeout_ms = 1000.0 ms` | `PIXHAWK_LINK_LOST` → `PIXHAWK_LINK_RESTORED` | Kopuk hatta hız `0.0` / kepçe `1100 PWM` zorlanır; heartbeat dönünce iletim kurtarılır | `test_09_mavlink_link_loss_and_reconnection` |
| `FI-10` | Batarya Uyarı (RTL) & Kritik Acil İniş | `42.8V` (`%18`) uyarı ve `40.6V` (`%8`, `84°C` PDB) kritik eşik | Uyarı: `<= 43.2V` / `<= %20` / `>= 165A`; Kritik: `<= 41.4V` / `<= %10` / `>= 80°C` | `BATTERY_LOW_WARNING` + `RTL_COMMAND_ACTIVATED` → `BATTERY_CRITICAL_EMERGENCY` | Uyarıda otomatik `RETURN_TO_HOME` + kepçe kilidi; kritikte yatay duruş + `0.35 m/s` acil alçalma | `test_10_battery_warning_rtl_and_critical_emergency` |

---

## 2. Doğrulama Komutları

Tüm birim ve uçuş öncesi hata enjeksiyonu senaryolarını çalıştırmak için:

```bash
python -B -m unittest discover -s tests -v
```

`FI-01`..`FI-10` hata enjeksiyonu doğrulama matrisini canlı olarak çalıştırıp Markdown tablosu üretmek için:

```bash
python -m tests.test_preflight_scenarios --matrix
```
