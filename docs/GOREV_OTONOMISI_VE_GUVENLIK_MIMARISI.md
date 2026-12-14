# GÖKAY İHA — Görev Otonomisi, Modüler Faydalı Yük ve Çok Katmanlı Güvenlik Mimarisi

Bu doküman; Gökay İHA'nın (**4 aktif + 2 yedek Hobbywing X8 G2 Quadcopter**, **Raspberry Pi 4 4 GB**, **Pixhawk 6C**) native C11/C++20 görev otonomisi zincirini, `IModuleProfile` tabanlı modüler faydalı yük yönetimini, `ModuleIdentityManager` NFC/etiket debounce ve `ARMED` kilidini, `SafetySupervisor` fiziksel uçuş zarfını ve bağımsız Saf C11 `gokay_safetyd` güvenlik katmanlarını belgeler.

---

## 1. Çok Katmanlı Güvenlik ve Otonomi Zinciri (`Core 3` + `Core 1–2` + `Core 0`)

### 1.1 Deterministik Görev Durum Makinesi (`MissionStateMachine`)
Tanımlar [mission_fsm.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/mission_fsm.hpp) ve [mission_fsm.cpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/src/control/mission_fsm.cpp) içindedir. Eski tek amaçlı bırakma mantığı kaldırılmıştır; `MissionPhase::ReleasePayload` enum değeri `fsm_phase_name()` üzerinden **`PAYLOAD_EXECUTE`** olarak raporlanır ve `ModuleProfileManager` kurallarıyla çalışır:

| Faz (`MissionPhase`) | Giriş Koşulu | Çıkış Koşulu | Zaman Aşımı (`rule_for`) | Aşım / Hata Davranışı |
| :--- | :--- | :--- | :---: | :--- |
| `Idle` | Sistem başlatıldı | `(is_armed && throttle > %25) \|\| alt >= 0.40 m` -> `Takeoff` | Yok | `EmergencyHold` |
| `Takeoff` | `Idle` çıkışı | `alt >= 2.0 m` (`takeoff_min_alt_m`) -> `CruiseToTarget` | `25.0 s` | `EmergencyHold` |
| `CruiseToTarget` | Kalkış tamamlandı | Hedef (`conf >= 0.65`, `alt <= 8.0 m`) -> `TargetVerify` / `DescendAndAlign`; rota sonu -> `ReturnToHome` | `120.0 s` | `Rtl` |
| `TargetVerify` | İlk hedef adayı görüldü | `target_verified \|\| target_locked_3f != 0` -> `DescendAndAlign` | `2.5 s` | `CruiseToTarget` |
| `DescendAndAlign` | Hedef doğrulandı | `alt <= min(15.0 m, prof.max_alt_m())` & yatay hata `<= 0.35 m` -> `PAYLOAD_EXECUTE` | `20.0 s` | `Rtl` / `CruiseToTarget` |
| `ReleasePayload` (`PAYLOAD_EXECUTE`) | Zarf içi hizalı (`!execution_lockout_`) | `all_passed` (`profile_allowed && actuation_commanded && execution_confirmed`) -> `ReturnToHome` | `4.0 s` (onay `1.5 s`) | `Rtl` (`execution_lockout_ = true`) |
| `ReturnToHome` | Görev tamam / rota bitti | HOME (`<= 2.0 m`) + `alt <= 1.2 m` -> `PrecisionLanding` (veya `alt <= 0.25 m` -> `Completed`) | `90.0 s` | `Rtl` / `EmergencyHold` |
| `Rtl` | Batarya / MAVLink kaybı / lockout | HOME üzerinde `PrecisionLanding` veya `Completed` | `90.0 s` | `EmergencyHold` |
| `PrecisionLanding` | HOME üzeri son alçalma | `alt <= 0.25 m` ve `|vz| <= 0.20 m/s` -> `Completed` | `30.0 s` | `EmergencyHold` |
| `EmergencyHold` | Watchdog / kritik sensör hatası | Kontrollü duruş | Yok | `EmergencyHold` |
| `Completed` | Güvenli teker koyma doğrulandı | Terminal durum | Yok | — |

> **Tek-Deneme / Kilit Garantisi:** `execution_confirmed_` veya `execution_lockout_` set edildiğinde `MissionStateMachine::transition_to(ReleasePayload)` otomatik olarak `MissionPhase::Rtl` yönlendirmesi yapar; ikinci kez `PAYLOAD_EXECUTE` fazına girilemez.

---

### 1.2 Modüler Faydalı Yük Profilleri ve NFC Debounce / `ARMED` Kilidi (`0x0A`)
Tanımlar [module_interface.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/module_interface.hpp), [module_profiles.cpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/src/control/module_profiles.cpp), [module_identity_provider.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/module_identity_provider.hpp), [module_manager.cpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/src/control/module_manager.cpp) ve [nfc_scanner.cpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/src/sensors/nfc_scanner.cpp) içindedir:

| `ModuleMode` | `profile_id` | Sınıf | `PayloadActuatorMask` | Zarf (`min–max alt / max tilt / max |vz|`) |
| :--- | :---: | :--- | :--- | :--- |
| `ModuleMode::None` | `0` | `SafeIdleProfile` | `kActuatorNone` (`0`) | Tüm aktivasyon talepleri `%100` reddedilir (`SAFE_IDLE_LOCKED`) |
| `ModuleMode::Mode1` | `1` | `GasDetectionProfile` | `kGasPump` (`1 << 0`) | `0.50–30.0 m` / `<= 20.0°` / `<= 1.50 m/s` |
| `ModuleMode::Mode2` | `2` | `AgriculturalSprayProfile` | `kSprayPumpMosfet` (`1 << 1`) | `1.00–10.0 m` / `<= 15.0°` / `<= 1.00 m/s` |
| `ModuleMode::Mode3` | `3` | `SeedingPayloadProfile` | `kSeederRelease` (`1 << 3`) | `0.50–15.0 m` / `<= 12.0°` / `<= 0.80 m/s` |
| `ModuleMode::Mode3` (Genişletilebilir) | `4+` | `CorrosionPayloadProfile` / `UtilityPayloadProfile` | `kCorrosionTool` (`1 << 2`) / `custom_actuator_bit()` | `0.20–20.0 m` / `<= 10.0°` / `<= 0.50 m/s` *(YG Korozyon BOM-boş / UNVERIFIED)* |

- **NFC / Kimlik Debounce & Fail-Closed Sağlayıcı:** `ModuleIdentityManager`, [modes.json](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/config/modules/modes.json) ayarıyla (`debounce_reads = 3`, `poll_interval_ms = 500`, `stale_timeout_ms = 2000`) ardışık 3 tutarlı okuma görmeden mod değiştirmez ve sonucu `0x0A SHM_MODULE_IDENTITY` (`/dev/shm/gokay_module_id`) kanalına yazar. Fiziksel NFC okuyucu çip/bus/pinout BOM'da tanımlı olmadığından `UnconfiguredHwNfcProvider` fail-closed `UNCONFIGURED_SAFE_NONE` (`ModuleMode::None`) döner; yapılandırma/test için `SimFileModuleIdentityProvider` kullanılır.
- **`ARMED` Mod Kilidi:** `is_armed == true` iken gelen her mod değiştirme girişimi `ModuleProfileManager::select_mode()` / `select_profile()` tarafından `ModeChangeResult::RejectedArmed` ile reddedilir (`armed_lock_rejected = 1`, `rejected_armed_switches` sayacı artar) ve `gokay_safetyd` tarafında `GOKAY_FAULT_MODE_SWITCH_ARMED` tetiklenir.

---

### 1.3 Algoritma Hakemi, Konsensüs Filtresi ve Uçuş Algoritmaları (`Core 3`)
- **`DensityConsensusFilter` ([density_filter.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/density_filter.hpp)):** Her kaynak için `100 ms` kayan histogram penceresi (`kRingCapacity = 64`, sıfır hot-path heap tahsisi) ile anlık gürültü sıçramalarını bastırır ve aktüatör taleplerinde çoğunluk oylaması uygular.
- **`CommandArbiter` ([arbiter.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/arbiter.hpp)):** Aktif kaynakları `base_score * dynamic_multiplier` ağırlığıyla birleştirir ve aktif tüm kaynakların en sıkı (minimum) `braking_damping_factor` değerini uygular:
  - `AutonomousNavigator` ([autonomous_nav.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/autonomous_nav.hpp)): `base_score = 50.0` (Lawnmower ve Spiral poligon tarama, HOME kilitleme, RTL bacağı).
  - `PrecisionLandingController` ([precision_landing.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/precision_landing.hpp)): `base_score = 90.0` (PD hizalama + alçak geçiren türev sönümleme + anti-windup rüzgar integratörü).
  - `CollisionAvoidanceController` ([collision_avoidance.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/collision_avoidance.hpp)): `base_score = 80.0 -> 100.0` (`1.0 m` sert duruş, `4.0 m` ikaz, kilitli yanal kaçış yönü, `0.50 m` yer baskısı).
  - `PilotOverrideController` ([pilot_override.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/pilot_override.hpp)): `base_score = 100.0` (Boxer CC2500 RC PWM / YKİ çubuk girdisi, `%5` deadzone, `500 ms` timeout).

---

### 1.4 Sensör Sağlığı, Arıza İzleyici ve Bağımsız `SafetySupervisor`
- **`SensorHealthEvaluator` ([sensor_health.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/sensor_health.hpp)):** `Nominal`, `DegradedVisionOnly`, `DegradedCautious`, `RtlRequired`, `EmergencyHold` durumlarını üretir. BOM'da zorunlu 360° LiDAR, 24 GHz radar ve FLIR Lepton bulunmadığı için `lidar_installed = false` varsayılandır (eksik opsiyonel LiDAR sahte `LIDAR_BLINDED` üretmez).
- **`SystemFaultMonitor` ([fault_monitor.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/fault_monitor.hpp)):** GPS fix kaybı / spoofing (`> 8.0 m` sıçrama veya `> 25.0 m/s`), `12S8P` Aspilsan + `Matek FCHUB-12S V2` PDB sınırları (`43.2 V` uyarı, `41.4 V` kritik, `165.0 A` tavan, `80.0 °C` PDB sıcaklığı ve `XR 6S 30A` BMS `bms_30a_overcurrent_risk` uyarısı) izlenir.
- **`SafetySupervisor` ([safety_supervisor.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/safety_supervisor.hpp)):** `PilotOverrideController` dahil **tüm kaynakların üzerinde** son bariyerdir:
  - Geofence yarıçapı `120.0 m`, irtifa tavanı `45.0 m` AGL, maksimum eğim `35.0°`.
  - Hız sınırları: `6.0 m/s` yatay (`1.2 m/s` degrade), `2.5 m/s` tırmanış, `1.5 m/s` alçalma, `±60.0°/s` yaw.
  - MAVLink kesintisi `>= 1500 ms` sürerse `MissionPhase::Rtl` kilitlenir (`kMavlinkLossRtl`).
  - `0x02 SHM_SAFETY_STATUS` watchdog hatasında hızlar sıfırlanır ve faydalı yük kilidi kapatılır.
  - Her karar `DecisionAuditRecord` olarak `BlackboxSqliteLogger` (`decision_audit` tablosu) üzerinden diske yazılır.

---

### 1.5 Görüntü Doğrulama (`Core 1–2`) & Bağımsız C11 Daemon (`Core 3`)
- **Non-Blocking Vision (`Core 1–2`):** `gokay_camd` (`libcamerasrc af-mode=manual lens-position=0.0 -> tee -> leaky=downstream`) üzerinden `/run/gokay/cam_shm.sock` (`0x0B`) ile beslenen `VisionPipelineRunner` (`NcnnYoloEngine` + `KalmanIouTracker` + `TargetVerifier`), piksel sınır/güven (`min_confidence = 0.45`), engagement irtifa kapısı (`<= 20.0 m`), **3 ardışık kare kilidi** (`min_consecutive_frames = 3`), `1.2 m` mekansal sıçrama reddi ve `max_coast_frames = 2` süzülme kontrolünden geçirerek `0x09 SHM_VISION_TARGET` (`Wait-Free Triple Buffer`) üzerinden Core 3'e yayınlar. Core 3 asla görüntü işçisini beklemez.
- **Bağımsız Saf C11 `gokay_safetyd` (`Core 3`, `SCHED_FIFO 80`, `200 Hz`):** Ayrıntıları [SAFETY_C_DAEMON_DESIGN.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/SAFETY_C_DAEMON_DESIGN.md) belgesinde tanımlanan sıfır-heap C11 süreci; `flight_core` durursa (`> 200 ms`) röleyi `LOW` yapar ve `0x04` ile `LOITER` basar (**Durum A**), `pixhawk_mavlink` durursa (`0x0C > 200 ms`) röle `LOW` + `SIGKILL` + `ESRCH` doğrulaması sonrası `/dev/ttyAMA0` portunu devralır (**Durum B**).

---

## 2. Doğrulama Test Paketleri ve Karar Denetimi

### 2.1 Native C11 / C++20 CTest Doğrulaması (`cpp/tests/`)
- `test_module_interface` & `test_nfc_modes`: `IModuleProfile` zarfları, `SafeIdleProfile` kilidi, `ModeChangeResult::RejectedArmed`, 3-okumalı debounce, `0x0A` SHM yayını.
- `test_flight_core` & `test_autonomy_algorithms`: `DensityConsensusFilter`, `CommandArbiter`, `MissionStateMachine` (`PAYLOAD_EXECUTE` tek-deneme lockout), `SafetySupervisor` (120 m geofence, 45 m tavan, 35° eğim, 1500 ms MAVLink loss -> RTL), `AutonomousNavigator`, `CollisionAvoidanceController`, `PrecisionLandingController`, `PilotOverrideController`.
- `test_safety_daemon` & `test_fault_injection`: `200 Hz` watchdog `<= 200 ms` müdahale, Durum A override, Durum B `SIGKILL+ESRCH` UART devralma, `10` tiklik kurtarma eşiği (`50 ms`).
- `test_vision_tracker_ncnn` & `test_camera_aruco`: `TargetVerifier` 3-kare kilidi & `1.2 m` sıçrama reddi, Kalman+IoU takipçi, `leaky=downstream` tee yalıtımı.
- `test_sitl_hil`: Uçtan uca ArduPilot SITL/HIL hata enjeksiyonu ve zaman senkronizasyonu.

### 2.2 PC-Only Python Simülasyon & Karar Açıklama (`tests/` & `scripts/`)
```bash
python -B -m unittest discover -s tests -v    # 52/52 OK (PC simülasyon & regresyon)
python runtime/main.py --sim-duration-sec 5
python scripts/explain_flight_decisions.py --db storage/logs/gokay_demo_run.db --replay-verify
```
