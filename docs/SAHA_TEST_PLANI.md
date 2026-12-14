# GÖKAY İHA TAKIMI — Kademeli Saha Test ve Doğrulama Planı

Bu doküman; **28 kg MTOW Quadcopter İHA** (**4 aktif + 2 yedek Hobbywing X8 G2**, **Raspberry Pi 4 4 GB**, **Pixhawk 6C**) donanımının masaüstü doğrulamasından modüler faydalı yük görev uçuşuna kadar izlenecek **4 kademeli** saha test prosedürünü tanımlar.

> [!IMPORTANT]
> **Doğrulama Sınırı (`ADR-010`) & Sıfır Python Uçuş Kuralı:** Masaüstü `ctest` (ASan/UBSan/TSan) ve ArduPilot SITL/HIL testleri yalnızca mantıksal/protokol doğruluğunu kanıtlar; **gerçek donanım uçuşa elverişliliği yerine geçmez**. Raspberry Pi 4 üzerinde **0 Python uçuş süreci** çalışır; Python `simulation/`, `tests/` ve `scripts/` yalnızca geliştirme PC'sinde kalır. Bir kademedeki tüm geçme kriterleri ve kara kutu SQLite + ArduPilot `.bin` logları onaylanmadan bir sonraki kademeye geçilmez. Donanım/saha ölçümlerine bağlı açık kalemler `TODO(takım):` veya `BEKLENİYOR (RPi 4 Donanım Ölçümü - Issue #19)` ile işaretlenmiştir.

---

## Ortak Ön Koşullar ve Donanım BOM Kontrolü (Her Kademe Öncesi)

1. **Native C11/C++20 Test Kapısı (x64 WSL / Linux Doğrulama Tabanı):**
   - `x64 CTest`: `20/20 Passed` (`test_shm_abi_c` + 19 GoogleTest C++20 hedefi)
   - `ASan + UBSan`: `20/20 Passed` (`-DGOKAY_ENABLE_SANITIZERS=ON`)
   - `TSan`: `19/19 Passed` (`-DGOKAY_ENABLE_TSAN=ON`, `-E '^test_zmq_control_bus$'`)
   - `gokay_safetyd` (`c/safety_daemon/gokay_safetyd.c`): `0 malloc/free`, `0 libstdc++`, `0 libzmq` (`nm -u` kapısı) ve `gokay_launcher --verify-plan` ile `0` Python süreci doğrulanmış olmalıdır.
2. **ArduPilot `.param` & Uyumluluk Regresyonu (PC-Only):** `python -B -m unittest tests/test_ardupilot_params.py -v` (`2/2 OK`) hatasız geçmelidir. *(Not: Eski v1 Python simülasyon/test paketi `eski-python-ilk-mimari` dalında arşivlenmiştir; aktif native yığının fonksiyonel, hata enjeksiyonu ve SITL/HIL doğrulaması yukarıdaki 20 CTest hedefiyle yapılır.)*
3. **Raspberry Pi 4 Hedef Ölçümleri (Issue #19 — Gerçek Donanım Bekleniyor):** [cmdline-rpi4-rt.txt](../deploy/systemd/cmdline-rpi4-rt.txt) (`isolcpus=3 nohz_full=3 rcu_nocbs=3 irqaffinity=0`) ve [gokay.target](../deploy/systemd/gokay.target) servisleri altında `SCHED_FIFO` hiyerarşisi (`gokay_safetyd 80 > gokay_pixhawk_mavlink 65 > gokay_flight_core 60`), [run_rpi_benchmark.sh](../scripts/run_rpi_benchmark.sh) (`storage/logs/rpi_native_benchmark_report.{md,json}`) ile `achieved_hz >= 27.0 Hz` (hedef `50–100 Hz`), `jitter_p95_ms < 5.0 ms`, `gokay_safetyd 200 Hz`, `vcgencmd get_throttled == 0x0` ve `SoC < 75.0 °C` ölçülmüş olmalıdır (`BEKLENİYOR — Gerçek RPi 4 Donanım Ölçümü Henüz Yapılmadı`).
4. **Quadcopter, Güç & Sensör BOM Mutabakatı (`ADR-009`, [PARÇA.docx](../elektronik%20devre%20bilgi/PAR%C3%87A.docx), [ee info.txt](../elektronik%20devre%20bilgi/ee%20info.txt)):**
   - **İtki Sistemi:** **4 aktif + 2 yedek Hobbywing X8 G2** entegre motor/ESC/pervane ünitesi (Quadcopter — [sema2.png](../elektronik%20devre%20bilgi/sema2.png) ile uyumlu); [gokay_failsafe.param](../config/ardupilot/gokay_failsafe.param) içinde `FRAME_CLASS = 1`, `FRAME_TYPE = 1` ve [config.hpp](../cpp/include/gokay/config.hpp) içinde `kDefaultMotorCount = 4U` (`GOKAY_MAX_ESC_CHANNELS = 8U` ABI rezervi) doğrulanmış olmalıdır.
   - **Batarya & Güç Sistemi:** **Aspilsan INR18650A28** (`3.7 V`, `2800 mAh` Li-Ion) — `96` aktif `[12S8P]` + `48` yedek (`144` toplam hücre; `44.4 V` nominal, `50.4 V` tam şarj, `22400 mAh` / `~994.6 Wh`); **Matek FCHUB-12S V2** PDB; **Matek MikroBEC (`5V/12V`)** (`1` aktif + `1` yedek — RPi 4 + Pixhawk birleşik 5V akım bütçesi sahada doğrulanacaktır); **12S→9V–12V 2A BEC + 12S LC Filter** (Rush Tank Solo 1.6W VTX).
   - **AÇIK DONANIM BLOKERİ (OPEN HARDWARE BLOCKER) — `2× XR 6S 30A` BMS Güç Hattı Doğrulaması:** [PARÇA.docx](../elektronik%20devre%20bilgi/PAR%C3%87A.docx) tablosu `BMS | BATARYA VE GÜÇ SİSTEMİ | XR 6S 30A | 2` kaydını ([ee info.txt](../elektronik%20devre%20bilgi/ee%20info.txt) satır 16) listelemektedir; buna karşın `~28 kg` MTOW `4× Hobbywing X8 G2` quadcopter'in hover/tırmanış akımı **`~70–140+ A`** düzeyindedir. Üstelik [sema1.png](../elektronik%20devre%20bilgi/sema1.png) ve [sema2.png](../elektronik%20devre%20bilgi/sema2.png) şemaları **BMS bağlantı topolojisini göstermemektedir**. Bu nedenle BMS'in yalnız şarj veya deşarj hattında olduğu **varsayılmamalıdır**; elektrik ekibi güncel güç bağlantı şemasını ve fiziksel masaüstü doğrulamasını teslim etmeden **hiçbir enerjili motor testi (Kademe (a) motor beslemesi dahil) ve Kademe (b) bağlı hover başlatılamaz** (`TODO(takım): elektrik ekibi şema + fiziksel bench yazılı onayı`).
   - **Navigasyon Sensörleri:** **Holybro U-blox ZED-F9P** + harici pusula, **Benewake TFmini-S / TF02-Pro** *(tek nokta lazer mesafe ölçer — 360°/3B LiDAR DEĞİLDİR; `0x59 0x59` UART / `DISTANCE_SENSOR`, `RangefinderUartDriver`)* ve **HereFlow / PMW3901** (`OpticalFlowSensorDriver`). *(Not: BOM'da 24 GHz mmWave radar, 360°/3B LiDAR ve FLIR Lepton yoktur; `SensorHealthConfig::lidar_installed = false` ve `GOKAY_HAS_THERMAL = 0` varsayılandır.)*
   - **Kumanda & RC Alıcı:** Yer kumandası **RadioMaster Boxer CC2500** (`ee info.txt`: `+ İHA tarafı RC Alıcı`); kesin alıcı modeli/protokolü ve `FS_THR_VALUE` (`975` varsayılan) kalibrasyonda kaydedilmelidir (`TODO(takım):`). Güvenlik pilotu acil müdahale anahtarını (`LOITER` / `ALT_HOLD` / `RTL`) el altında hazır tutmalıdır.

---

## Kademe (a) — Pervanesiz Bench (`Props-Off`, C11 `gokay_safetyd` + UART Tahkim)

### Amaç
Tüm motor pervaneleri sökülü haldeyken RPi 4, Pixhawk 6C, sensörler, modüler faydalı yük röle/MOSFET/servo çıkışı, `gokay_preinit` / `gokay_launcher` planı ve Saf C11 `gokay_safetyd` (`200 Hz`, `<= 200 ms`) + `gokay_pixhawk_mavlink` UART tek-yazıcı tahkiminin fiziksel kablolama üzerinde doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] Aktif **4× Hobbywing X8 G2** ünitesindeki pervaneler fiziksel olarak sökülmüş ve şaft/vida güvenliği kontrol edilmiş.
- [ ] 12S güç kaynağı akım sınırlaması, `Matek FCHUB-12S V2` PDB + `Matek MikroBEC` 5V rayı ölçümü (`>= 4.95 V` yük altında, `vcgencmd get_throttled == 0x0`) ve acil güç kesici (kill switch) hazır.
- [ ] Modüler faydalı yük güç hattı (röle / MOSFET / servo UBEC) fiziksel olarak güvenli/kilitli (`LOW`) konumda (`PAYLOAD_ARM_INTERLOCK`).
- [ ] `TODO(takım):` Pixhawk 6C TELEM2 <-> RPi 4 UART (`/dev/ttyAMA0`, baud `921600`) bağlantısı ve `flock(LOCK_EX | LOCK_NB)` + `ioctl(TIOCEXCL)` tek-yazıcı kilidi doğrulandı.

### Uygulanacak Testler ve Geçme Kriterleri
1. **RPi 4 Bench Testi (`gokay_safetyd` `<= 200 ms` & Çekirdek İzolasyonu):**
   - `scripts/start_gokay_cpp.sh --check` ve `gokay_launcher --verify-plan` ile `0` Python uçuş süreci ve Core `0` / `1-2` / `3` (`SCHED_FIFO 80 > 65 > 60`) hiyerarşisi doğrulanır.
   - **Durum A (`gokay_flight_core` `SIGSTOP` / `SIGKILL`):** `0x01 /dev/shm/gokay_safety_state` akışı durduğunda `gokay_safetyd` **`<= 200 ms`** içinde `relay_gpio_state = 0` (`LOW`) yapar ve `0x04 /dev/shm/gokay_emg_override` üzerinden `gokay_pixhawk_mavlink`'e `MAV_CMD_NAV_LOITER_UNLIM` + `v=0` bastırır.
   - **Durum B (`gokay_pixhawk_mavlink` `SIGSTOP` / `SIGKILL`):** `0x0C /dev/shm/gokay_mavlink_hb` `> 200 ms` kesildiğinde `gokay_safetyd` önce röle GPIO'sunu `LOW` yapar, ardından `mavlink_pid`'ye `SIGKILL` gönderip `kill(pid, 0) == -1 && errno == ESRCH` doğruladıktan sonra `/dev/ttyAMA0` portunu devralarak statik bayt `MAV_CMD_NAV_LOITER_UNLIM` gönderir.
   - **Kurtarma Kararlılığı:** `gokay_flight_core` yeniden başlatıldığında `gokay_safetyd` ilk karede kilidi açmaz; ardışık **10 geçerli döngü (`GOKAY_SAFETYD_RECOVERY_TICKS = 10`, `50 ms` @ `200 Hz`)** CRC32 + artan `seq` + taze `CLOCK_MONOTONIC_RAW` doğrulaması sonrası normale döner.
2. **Sensör, `IModuleProfile` ve NFC Debounce/ARMED Kilidi (`0x0A`) Doğrulaması:**
   - ZED-F9P (`0x05`), TFmini-S/TF02-Pro (`0x06`), `4×` ESC/IMU (`0x07`) ve `SYS_STATUS` akışları POSIX SHM üzerinde taze ve IEEE 802.3 CRC32 hatasız alınır.
   - `ModuleIdentityManager` (`0x0A /dev/shm/gokay_module_id`): `debounce_reads = 3` ([modes.json](../config/modules/modes.json)) geçmeden mod değişmez; `ModuleMode::None` (`SafeIdleProfile`) iken faydalı yük çıkışı `%100 LOW` kalır; `is_armed == true` iken mod değişimi talepleri `ModeChangeResult::RejectedArmed` (`armed_lock_rejected = 1`) ile reddedilir.
3. `TODO(takım):` RadioMaster Boxer CC2500 + İHA tarafı RC alıcı kapatma (`FS_THR_ENABLE=1`) ve RPi UART kablo çekme (`FS_GCS_ENABLE=2`, `GUID_TIMEOUT=2.0`) testlerinde Pixhawk Katman 3 donanım failsafe'i YKİ/QGC'de doğrulanır.

### Kaydedilecek Log ve Video
- `BlackboxSqliteLogger` SQLite kara kutu `.db` + `scripts/run_rpi_benchmark.sh` çıktıları (`rpi_native_benchmark_report.{md,json}`) + `gokay_safetyd` zamanlama ölçüm çıktısı (`<= 200 ms` kanıtı).
- Röle/MOSFET/servo LED'i ve Pixhawk YKİ ekranını gösteren bench videosu.

---

## Kademe (b) — Bağlı (`Tethered`) Hover

> [!CAUTION]
> **AÇIK DONANIM BLOKERİ (OPEN HARDWARE BLOCKER — Enerjili Motor Testi / Kademe (b) Giriş Engeli):** `PARÇA.docx` içindeki `2× XR 6S 30A` BMS modüllerinin bağlantı topolojisi `sema1.png` ve `sema2.png` çizimlerinde yer almamaktadır. Şarj-only veya deşarj bağlantısı **varsayılmaz**; elektrik ekibi güncel güç şemasını teslim edip fiziksel masaüstü doğrulamasıyla ana itki deşarj hattının `~70–140+ A` (`>= 165 A` tepe) uçuş akımına uygun olduğunu ve `30 A` BMS MOSFET'lerinden geçmediğini yazılı olarak onaylamadan **hiçbir enerjili motor testine veya pervane takılı hover testine başlanmaz**.

### Amaç
4× pervane takılı halde, İHA emniyet halatı (tether) ile sınırlı alanda yerden kesilip quadcopter ağırlık merkezi, titreşim, PID tepkisi, `12S8P` Aspilsan voltaj düşümü ve RPi 4 termal/RT kararlılığının doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] **AÇIK DONANIM BLOKERİ:** Elektrik ekibinin güncel güç şeması + fiziksel masaüstü testi ile `2× XR 6S 30A` BMS topolojisi doğrulandı ve ana propulsion deşarj yolunun `30 A` BMS üzerinden geçmediği (`Matek FCHUB-12S V2` hattının `>= 165 A` tepe yüke uygun olduğu) yazılı onaylandı.
- [ ] **4× Hobbywing X8 G2** dönüş yönleri, pervane yönleri (`CW/CCW`) ve motor sıralaması (`1..4`, `FRAME_CLASS=1`, `FRAME_TYPE=1`) kontrol edildi (`TODO(takım):` motor sırası 1–4 doğrulandı).
- [ ] Emniyet halatı (tether) maksimum yükselme (`~2.0 m`) ve yatay hareketi sınırlayacak biçimde şasiye bağlandı; pervanelere dolanma riski yok.
- [ ] Test sahası en az `15 m` yarıçapında insansız ve engelsiz güvenlik şeridiyle çevrili; güvenlik pilotu Boxer CC2500 üzerinde `ALT_HOLD` / `LOITER` devralma modunda hazır.

### İptal (Abort) Kriterleri
- Aşırı titreşim (ArduPilot EKF/IMU clipping veya kontrolsüz salınım).
- `12S8P` voltajın hover'da `43.2 V` (`3.60 V/hücre`) altına ani çökmesi veya 4× ESC toplam akımında/`Matek FCHUB-12S V2` PDB sıcaklığında (`> 80 °C`) aşırı yükselme.
- Halat gerilmesi, `vcgencmd get_throttled != 0x0`, `SoC >= 75.0 °C` veya komut gecikmesi.

### Geçme Kriterleri
- [ ] En az `60 s` kararlı `LOITER` hover; konum sapması `< 1.0 m`, pitch/roll `< 8°`.
- [ ] `GUIDED` modunda küçük adım komutlarına (`0.5 m/s`) kararlı tepki ve sıfır hız komutunda durma.
- [ ] RPi 4 SoC sıcaklığı `< 75.0 °C`, `vcgencmd get_throttled == 0x0`, `gokay_flight_core` aktif `>= 27.0 Hz` (hedef `50–100 Hz`), `jitter_p95_ms < 5.0 ms`, `enable_tvout=1` (Rush Tank Solo VTX) açık/kapalı benchmarkı kaydedildi.
- [ ] `TODO(takım):` 4× quadcopter hover gaz yüzdesi (`%`) ve `12S8P` akım çekişi (`A`) kaydedildi.

### Kaydedilecek Log ve Video
- `BlackboxSqliteLogger` SQLite kara kutu (`*.db`) + ArduPilot DataFlash `.bin` logu (`EKF`, `VIBE`, `BAT`, `RCOU` ch 1–4).
- Geniş açı yer kamerası videosu + YKİ ekran kaydı.

---

## Kademe (c) — Serbest Hover ve RTL

### Amaç
Bağsız açık alanda kalkış, kısa rota (`CruiseToTarget`), **ZED-F9P RTK GPS + TFmini-S/TF02-Pro + HereFlow + IMU** sensör füzyonu (`TimeSynchronizer`), `TargetVerifier` (3-kare kilit) ve `ReturnToHome` / `Rtl` / `PrecisionLanding` -> `Completed` zincirinin doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] Kademe (b) loglarında IMU clipping, batarya voltaj çökmesi veya `WATCHDOG` anomalisi bulunmadığı onaylandı.
- [ ] Geofence (`FENCE_RADIUS = 120 m`, `FENCE_ALT_MAX = 45 m` — veya yarışma sahası limiti `TODO(takım): sahada doğrula`) aktif.
- [ ] ZED-F9P 3D Fix (`fix_type >= 3`) / `HDOP <= 1.5` doğrulandı.
- [ ] Gözlemci (spotter) + yangın tüpü + ilk yardım çantası sahada hazır.

### İptal (Abort) Kriterleri
- Pilot kumandasında beklenmeyen gecikme, GPS glitch/EKF variance yükselmesi veya `MAVLINK` bağlantı kaybı (`1500 ms` eşiği -> `Rtl`).
- Rüzgar hızının İHA güvenli zarfını aşması (`TODO(takım):` azami rüzgar limiti).

### Geçme Kriterleri
- [ ] `Takeoff -> CruiseToTarget -> ReturnToHome -> PrecisionLanding -> Completed` geçişleri hatasız tamamlanır.
- [ ] `Rtl` komutundan sonra HOME noktasına yatay sapma `< 2.0 m` (`home_arrival_radius_m = 2.0 m`) içinde otonom dönüş ve `PrecisionLanding` (`touchdown_alt_m <= 0.25 m`, `|vz| <= 0.20 m/s`) güvenli teker koyma.
- [ ] Pilot müdahale (`PilotOverrideController`, `base_score = 100.0`) testi: Boxer CC2500 çubuğuna dokunulduğu anda anlık devralma.
- [ ] Uçuş sonunda SQLite kara kutuda (`safety_events`) istenmeyen `CRITICAL` güvenlik olayı `0`.

### Kaydedilecek Log ve Video
- SQLite kara kutu `.db` + ArduPilot `.bin` + FPV RTSP (`8554`) kaydı + saha videosu.

---

## Kademe (d) — Modüler Faydalı Yük Saha Doğrulaması (`IModuleProfile`)

### Amaç
[MODULER_SISTEM_MIMARISI.md](./MODULER_SISTEM_MIMARISI.md) ve [module_interface.hpp](../cpp/include/gokay/module_interface.hpp) kapsamındaki modüler faydalı yük profillerinin (`ModuleMode::None`, `Mode1`, `Mode2`, `Mode3` ve genişletilebilir `profile_id >= 4`), `MissionPhase::ReleasePayload` (`PAYLOAD_EXECUTE`) fazının ve C11 `PAYLOAD_ARM_INTERLOCK` kilidinin sahada doğrulanması. *(Fiziksel NFC okuyucu çip/bus/pinout donanım ekibi tarafından BOM'a işlenene kadar `UnconfiguredHwNfcProvider` fail-closed `NONE` kalır ve modül seçimi `SimFileModuleIdentityProvider` ile yapılır; `ARMED` iken mod değişimi `0x0A` üzerinde kilitlidir.)*

### Güvenlik Kontrol Listesi
- [ ] Aktif modül mekanik/elektriksel bağlantısı (4-pin konnektör / `GX12-4` + `12S→5V 3A` UBEC / `12S→12V 5A` Buck + koruma sigortaları ve TVS/diyot) kontrol edildi.
- [ ] Uçuş öncesi `DISARMED` konumunda seçilen profil (`MODE1` / `MODE2` / `MODE3`) `ModuleIdentityManager` 3-okumalı debounce (`0x0A`) ile doğrulandı; `ARMED` sonrası mod kilidi (`ModeChangeResult::RejectedArmed`) teyit edildi.
- [ ] Test alanı çevresinde en az `10–15 m` güvenlik çemberi boş (ilaçlama testinde **yalnızca temiz su** kullanılır).

### İptal (Abort) Kriterleri
- Profil zarf ihlali (`altitude_agl_m`, `tilt_deg`, `|vz|`) veya sensör/watchdog hatasında aktüatörün anında kesilmemesi.
- Sıvı/yük salınımı kaynaklı kontrolsüz salınım veya beklenmeyen akım çekişi.

### Geçme Kriterleri
- [ ] **`SAFE_IDLE` (`ModuleMode::None`, `profile_id = 0`):** Tüm uçuş boyunca aktüatör/röle/MOSFET/servo çıkışı `%100 LOW` kalır.
- [ ] **`MODE1` (`GasDetectionProfile`, `profile_id = 1`, `kGasPump`):** `0.50–30.0 m`, `tilt <= 20.0°`, `|vz| <= 1.50 m/s` zarfında 5V mikro vakum pompası çalışır; MQ-4 + BME680 (ADS1115 I2C) okumaları kara kutuya kaydedilir; zarf dışına çıkıldığında pompa anında durur.
- [ ] **`MODE2` (`AgriculturalSprayProfile`, `profile_id = 2`, `kSprayPumpMosfet` — Temiz Su ile):** `1.00–10.0 m`, `tilt <= 15.0°`, `|vz| <= 1.00 m/s` zarfında `AOD4184/IRF520` MOSFET üzerinden `FL-2203` pompa ve `YF-S401` debimetre akışı doğrulanır; zarf dışı veya watchdog ihlalinde MOSFET anında `LOW` kesilir.
- [ ] **`MODE3` (`SeedingPayloadProfile`, `profile_id = 3`, `kSeederRelease`):** `0.50–15.0 m`, `tilt <= 12.0°`, `|vz| <= 0.80 m/s` zarfında `EMAX ES08MD II` dijital servo tahriki ve `Vishay TCST2103`/`ITR9606` yarık optokuplör geri bildirimi doğrulanır; zarf dışı veya watchdog ihlalinde bırakma anında kilitlenir (`execution_lockout_ -> Rtl`).
- [ ] **`profile_id >= 4` (`CorrosionPayloadProfile` / YG Hattı Korozyon Uzaklaştırma):** `TODO(takım):` `PARÇA.docx` içindeki boş YG Korozyon alt BOM'u doldurulduğunda ilgili aktüatör (`kCorrosionTool`) ve zarf (`0.20–20.0 m`, `<= 10.0°`, `<= 0.50 m/s`) sahada doğrulanır.
- [ ] `TODO(takım):` Fiziksel NFC okuyucu çipi (`PN532`/`RC522` vb.), bus ve pinout BOM'a işlendiğinde `GOKAY_MODULE_PROVIDER_HW_NFC` okuma/kopma testi eklenir.

### Kaydedilecek Log ve Video
- SQLite kara kutu `.db` (`decision_audit`, `final_commands`, `safety_events`) + aşağıdaki kamera/FPV kaydı + yerden yakın çekim doğrulama videosu.
