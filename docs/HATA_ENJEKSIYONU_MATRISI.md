# GÖKAY İHA TAKIMI — Hata Enjeksiyonu Doğrulama Matrisi (`FI-01`..`FI-14`)

Bu doküman; **4 aktif + 2 yedek Hobbywing X8 G2 Quadcopter** (`12S8P` Aspilsan, `Matek FCHUB-12S V2` PDB) ve modüler faydalı yük (`Mode1` Gaz Algılama, `Mode2` Tarımsal İlaçlama, `Mode3` Arazi Tohumlama) mimarisi için C11/C++20 uçuş yazılımı hata enjeksiyonu doğrulama matrisini tanımlar.

> **Önemli Kapı Notu:** Masaüstü / WSL GoogleTest ve SITL/HIL doğrulamaları yazılım mantığını, bellek güvenliğini (`ASan`/`UBSan`) ve eşzamanlılık doğruluğunu (`TSan`) kanıtlar; **gerçek RPi 4 donanımı ve saha uçuşa elverişlilik doğrulaması Issue `#19` ile sahada yapılır.**

---

## 1. Hata Enjeksiyonu Doğrulama Matrisi (`FI-01`..`FI-14`)

| ID | Kategori | Enjekte Edilen Hata / Senaryo | Güvenlik Eşiği | Beklenen Olay / Bayrak | Doğrulanan Sistem Tepkisi | Native Test Referansı |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `FI-01` | Engel Kaçınma | Pilot (`100` öncelik) ileri tam gaz verirken LiDAR engeli `2.2m -> 0.55m` yaklaşır | `kCollisionWarnDistM = 4.0m`, `kCollisionStopDistM = 1.0m` | `CollisionAvoidance` `effective_score` `80 -> 100` | Fren çarpanı `braking_factor` `1.0 -> 0.0` düşer; `1.0 m` sınırında tam duruş / geri kaçış uygulanır | `test_fault_injection.cpp::FI01_*` |
| `FI-02` | Modüler Yük Kilidi | `2.0m` irtifada veya `ModuleMode::None` iken eyleyici isteği vs aktif profil zarfında onay | Aktif `IModuleProfile` zarfı + `is_armed` + `watchdog_ok` | `kPayloadLockoutDenied` / `kProfileGateDenied` | Güvenli profil dışı/yüksek irtifada `payload_act_approved = 0`; tüm şartlar sağlanınca onaylanır | `test_fault_injection.cpp::FI02_*` |
| `FI-03` | C11 Watchdog (`gokay_safetyd`) | Core 3 `SHM_SAFETY_STATE (0x01)` beslemesi `205 ms` kesilir (`200 Hz` saf C11 döngü) | `GOKAY_SAFETYD_TIMEOUT_NS = 200 ms` | `watchdog_tripped = 1`, `GOKAY_TRIP_STATE_TIMEOUT` | `interlock_state = LOCKED`, `relay_gpio_state = 0`, `0x04` `LOITER` override ve MAVLink `LOITER` üretilir | `test_fault_injection.cpp::FI03_*` |
| `FI-04` | Kara Kutu & `FlightCore` Donması | `FlightCore` güvenlik bağı kaybında `EMERGENCY_HOLD` geçişi ve SQLite WAL loglama | `kSafetyStatusTimeoutUs = 200 ms` | `WATCHDOG_TIMEOUT` + `decision_audit` | `FlightCore` tüm hızları `0.0` yapar, yükü kilitler ve kritik olayları WAL `.db` dosyasına yazar | `test_fault_injection.cpp::FI04_*` |
| `FI-05` | GPS Spoofing | `30 ms` içinde `+308m` sahte konum sıçraması ve gerçek konuma dönüş | `gps_spoof_jump_m = 8.0m`, `gps_spoof_speed_mps = 25.0 m/s` | `gps_spoof_active = true` | Sahte GPS reddedilir, `EMERGENCY_HOLD` tetiklenir, tutarlı GPS gelince kurtarılır | `test_fault_injection.cpp::FI05_*` |
| `FI-06` | GPS Fix / HDOP Kaybı | `fix_type = 0`, `hdop = 6.8` bozulması ardından RTK `fix_type = 6` geri dönüşü | `min_gps_fix_type = 3`, `max_gps_hdop = 2.5` | `gps_fix_lost_active = true` | `FaultGuardGps` hızları sıfırlar (`EMERGENCY_HOLD`), RTK fix gelince normal akış sürer | `test_fault_injection.cpp::FI06_*` |
| `FI-07` | Opsiyonel LiDAR Körleşmesi | Kurulu LiDAR akışında `points_count = 0`, `valid = 0` bozulması ve kurtarma | `min_lidar_points = 10` | `lidar_fault_active = true` | `FaultGuardLidar` `EMERGENCY_HOLD` uygular; sağlıklı tarama dönünce kurtarılır | `test_fault_injection.cpp::FI07_*` |
| `FI-08` | Kamera Sahte Hedef & Sıçrama | Düşük güven (`0.28`), seyir irtifası (`25m`), `> 1.2m` sıçrama ve tek karelik hız iğnesi | `min_confidence = 0.45`, `max_jump_m = 1.2m`, `100ms` yoğunluk filtresi | `TargetRejectReason::*` | Sahte hedefler elenir, `DensityConsensusFilter` tek kare sıçramasını bastırır, yük kilitli kalır | `test_fault_injection.cpp::FI08_*` |
| `FI-09` | MAVLink Kopma & Yeniden Bağlanma | Pixhawk heartbeat `> 1000 ms` / `>= 1500 ms` kesilir ve ardından geri gelir | `mavlink_hb_timeout_ns = 1000 ms`, `mavlink_loss_rtl_timeout_ns = 1500 ms` | `kMavlinkLossHold` / `kMavlinkLossRtl` | Kopuk hatta yük kilitlenir ve `RTL` mandallanır; heartbeat dönünce kontrol kurtarılır | `test_fault_injection.cpp::FI09_*` |
| `FI-10` | `12S8P` Batarya Uyarı & Kritik Acil İniş | `42.8V` (`%18`) düşük voltaj uyarısı ve `40.6V` (`%8`, `84°C` PDB) kritik eşik | Uyarı `<= 43.2V`/`%20`; Kritik `<= 41.4V`/`%10`/`80°C` | `Warning` (`RTL`) -> `Critical` (`PrecisionLanding` acil iniş) | Uyarıda `RETURN_TO_HOME` + yük kilidi; kritikte yatay `0.0 m/s` ve `0.35 m/s` acil alçalma | `test_fault_injection.cpp::FI10_*` |
| `FI-11` | Modüler Etiket Kaybı & ARMED Mod Kilidi | NFC etiket kaybı / bilinmeyen etiket ve ARMED uçuş sırasında mod değiştirme girişimi | Debounce `>= 3` okuma + `is_armed` kilidi | `ModuleMode::None`, `ModeChangeResult::RejectedArmed` | Eksik/bozuk etikette fail-closed `NONE` korunur; ARMED iken mod değişimi reddedilir | `test_fault_injection.cpp::FI11_*` |
| `FI-12` | Eyleyici Bitmask Uyumsuzluğu & Röle Kilidi | `Mode1` (Gaz) aktifken `kSprayPumpMosfet` (`Mode2`) talebi ve röle güvenlik kilidi | Profil `allowed_actuator_mask` + `safetyd` interlock | `kProfileGateDenied`, `relay_gpio_state = 0` | Yanlış eyleyici bitmask talebi reddedilir; güvenlik hatasında donanım rölesi `LOW (0)` kalır | `test_fault_injection.cpp::FI12_*` |
| `FI-13` | Altimetre Donması & UART Checksum Hatası | Bozuk TFmini UART checksum paketi ve `> 200 ms` bayat/geçersiz altimetre verisi | Checksum doğrulaması + `kRadarUnreliable` | `checksum_error_count > 0`, `DegradationMode::EmergencyHold` | Bozuk UART kareleri reddedilir, donmuş altimetrede `0.5m` üstü güvensiz eylem engellenir | `test_fault_injection.cpp::FI13_*` |
| `FI-14` | Quadcopter ESC Sıfır-RPM İtki Kaybı | Uçuş gazında (`throttle >= 25%`) 4 aktif Quadcopter motorundan birinin `0 RPM` düşmesi | Asimetrik `0 RPM` (`motor_count = 4`, aktif uçuş gazı) | `kPropulsionLoss`, `DegradationMode::EmergencyHold` | İtki kaybı tespitinde hızlar sıfırlanır, görev `EMERGENCY_HOLD` fazına çekilir ve yük kilitlenir | `test_fault_injection.cpp::FI14_*` |

---

## 2. Doğrulama Komutları

Masaüstü C11/C++20 hata enjeksiyonu (`FI-01`..`FI-14`) ve SITL/HIL testlerini çalıştırmak için (**SITL/Unit Doğrulaması**):

```bash
ctest --test-dir build -R '^(test_fault_injection|test_sitl_hil)$' --output-on-failure
```

ArduPilot `.param` & uyumluluk parite doğrulamasını çalıştırmak için (`2/2 OK`):

```bash
python -B -m unittest tests/test_ardupilot_params.py -v
```

*(Not: Eski v1 Python simülasyon ve hata enjeksiyonu testleri `eski-python-ilk-mimari` dalında arşivlenmiştir. Gerçek Raspberry Pi 4 + Pixhawk 6C pervanesiz masaüstü doğrulaması henüz beklenmektedir.)*
