# GÖKAY İHA TAKIMI — Kademeli Saha Test ve Doğrulama Planı

Bu doküman; **28 kg MTOW Quadcopter İHA** (**4 aktif + 2 yedek Hobbywing X8 G2**, **Raspberry Pi 4 4 GB**, **Pixhawk 6C**) donanımının masaüstü doğrulamasından modüler faydalı yük görev uçuşuna kadar izlenecek **4 kademeli** saha test prosedürünü tanımlar.

> [!IMPORTANT]
> **Doğrulama Sınırı (`ADR-010`):** Masaüstü `ctest` (ASan/UBSan/TSan) ve ArduPilot SITL/HIL testleri yalnızca mantıksal/protokol doğruluğunu kanıtlar; **gerçek donanım uçuşa elverişliliği yerine geçmez**. Bir kademedeki tüm geçme kriterleri ve kara kutu + ArduPilot `.bin` logları onaylanmadan bir sonraki kademeye geçilmez. Donanım/saha ölçümlerine bağlı açık kalemler `TODO(takım):` ile işaretlenmiştir.

---

## Ortak Ön Koşullar ve Donanım BOM Kontrolü (Her Kademe Öncesi)

1. **Native C11/C++20 Test Kapısı:** Linux/WSL üzerinde `ctest` (`ASan+UBSan` ve `TSan` dahil tüm birim testleri, `test_module_interface` ve `gokay_safetyd` sembol/ABI kontrolleri) `%100` geçmelidir.
2. **Python Simülasyon Regresyonu (PC-Only):** `python -B -m unittest discover -s tests -v` hatasız (`OK`) geçmelidir.
3. **Raspberry Pi 4 Hedef Ölçümleri:** RPi 4 üzerinde `isolcpus=domain,managed_irq,3 nohz_full=3 rcu_nocbs=3 irqaffinity=0` aktifken `SCHED_FIFO` hiyerarşisi (`gokay_safetyd 80 > pixhawk_mavlink 65 > flight_core 60`), `achieved_hz >= 30 Hz` (hedef `50–100 Hz`), `jitter_p95_ms < 5.0 ms`, `vcgencmd get_throttled == 0x0` ve `SoC < 75.0 °C` ölçülmüş olmalıdır (`TODO(takım): RPi 4 üzerinde ölç`).
4. **Quadcopter, Güç & Sensör BOM Mutabakatı (`ADR-009`, [PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx), [ee info.txt](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/ee%20info.txt)):**
   - **İtki Sistemi:** **4 aktif + 2 yedek Hobbywing X8 G2** entegre motor/ESC/pervane ünitesi (Quadcopter — `sema2.png` ile uyumlu); Pixhawk 6C `.param` dosyasında `FRAME_CLASS = 1` / `FRAME_TYPE` (Quad X/+) ve `kDefaultMotorCount = 4U` (`MAX_ESC_CHANNELS = 8` ABI rezervi) doğrulanmış olmalıdır.
   - **Batarya & Güç Sistemi:** **Aspilsan INR18650A28** (`3.7 V`, `2800 mAh` Li-Ion) — `96` aktif `[12S8P]` + `48` yedek (`144` toplam hücre; `44.4 V` nominal, `50.4 V` tam şarj, `22.4 Ah` / `~994.6 Wh`); **Matek FCHUB-12S V2** PDB; **Matek MikroBEC (`5V/12V`)** (`1` aktif + `1` yedek — RPi 4 + Pixhawk birleşik 5V akım bütçesi sahada doğrulanacaktır); **12S→9V–12V 2A BEC + 12S LC Filter** (VTX).
   - **KRİTİK BMS UYARISI (`XR 6S 30A`, 2 adet):** `30 A` sürekli deşarj limiti, 28 kg `4× Hobbywing X8 G2` quadcopter'in hover/tırmanış akımının (`~70–140+ A`) **çok altındadır** ve iki 6S BMS'in 12S seride uçuşta kullanılması ani güç kesintisi riski taşır! Saha uçuşu öncesi `XR 6S 30A` yalnız şarj/dengeleme devresine alınmalı veya yüksek akımlı / BMS-bypass deşarj hattı doğrulanmalıdır (`TODO(takım): donanım ekibi onayı`).
   - **Navigasyon Sensörleri:** **Holybro U-blox ZED-F9P** + harici pusula, **Benewake TFmini-S / TF02-Pro** (tek noktalı LiDAR, `0x59 0x59` / `DISTANCE_SENSOR`) ve **HereFlow / PMW3901** (DroneCAN). *(Not: BOM'da 24 GHz radar, 360° LiDAR ve FLIR Lepton yoktur.)*
   - **Kumanda & RC Alıcı:** Yer kumandası **RadioMaster Boxer CC2500** (`ee info.txt` satır 20: `+ İHA tarafı RC Alıcı`); kesin alıcı modeli/protokolü (FrSky D8/D16 veya Futaba S-FHSS SBUS) ve `FS_THR_VALUE` eşiği kalibrasyonda/sahada kaydedilmelidir (`TODO(takım):`). Güvenlik pilotu acil müdahale anahtarını (`LOITER` / `ALT_HOLD` / `RTL`) el altında hazır tutmalıdır.

---

## Kademe (a) — Pervanesiz Bench (`Props-Off`, C11 `gokay_safetyd` + UART Tahkim)

### Amaç
Tüm motor pervaneleri sökülü haldeyken RPi 4, Pixhawk 6C, sensörler, modüler faydalı yük röle/MOSFET/servo çıkışı ve C11 `gokay_safetyd` (`<= 200 ms`) + `pixhawk_mavlink` UART tek-yazıcı tahkiminin fiziksel kablolama üzerinde doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] Aktif **4× Hobbywing X8 G2** ünitesindeki pervaneler fiziksel olarak sökülmüş ve şaft/vida güvenliği kontrol edilmiş.
- [ ] 12S güç kaynağı akım sınırlaması, `Matek FCHUB-12S V2` PDB + `Matek MikroBEC` 5V rayı ölçümü (`>= 4.95 V` yük altında, `vcgencmd get_throttled == 0x0`) ve acil güç kesici (kill switch) hazır.
- [ ] Modüler faydalı yük güç hattı (röle / MOSFET / servo UBEC) fiziksel olarak güvenli/kilitli (`LOW`) konumda.
- [ ] `TODO(takım):` Pixhawk 6C TELEM2 <-> RPi 4 UART (`/dev/ttyAMA0`, baud `921600`) bağlantısı ve `flock(LOCK_EX | LOCK_NB)` + `ioctl(TIOCEXCL)` tek-yazıcı kilidi doğrulandı.

### Uygulanacak Testler ve Geçme Kriterleri
1. **RPi 4 Bench Testi (`gokay_safetyd` `<= 200 ms`):**
   - **Durum A (`flight_core` `SIGSTOP` / `SIGKILL`):** `flight_core` durdurulduğunda `gokay_safetyd` **`<= 200 ms`** içinde faydalı yük röle GPIO'sunu `LOW` yapar ve `0x04 SHM_EMERGENCY_OVERRIDE` üzerinden `pixhawk_mavlink`'e `MAV_CMD_NAV_LOITER_UNLIM` + `v=0` bastırır.
   - **Durum B (`pixhawk_mavlink` `SIGSTOP` / `SIGKILL`):** `0x0C SHM_MAVLINK_HEARTBEAT` `> 200 ms` kesildiğinde `gokay_safetyd` önce röle GPIO'sunu `LOW` yapar, ardından `mavlink_pid`'ye `SIGKILL` gönderip `ESRCH` doğruladıktan sonra `/dev/ttyAMA0` portunu devralarak statik bayt `LOITER` gönderir.
   - **Kurtarma Kararlılığı:** `flight_core` yeniden başlatıldığında `gokay_safetyd` ilk karede kilidi açmaz; ardışık **10 geçerli döngü (`50 ms`)** CRC32 + `seq` + `CLOCK_MONOTONIC_RAW` doğrulaması sonrası normale döner.
2. **Sensör & `IModuleProfile` Bench Doğrulaması:**
   - ZED-F9P, TFmini-S/TF02-Pro, HereFlow, `4×` ESC telemetri ve `SYS_STATUS` akışları `SHM` üzerinde taze ve CRC32 hatasız alınır.
   - `ModuleMode::None` (`SafeIdleProfile`) iken faydalı yük çıkışı `%100 LOW` kalır; `ARMED` durumunda mod değiştirme talepleri `ModeChangeResult::RejectedArmed` ile reddedilir.
3. `TODO(takım):` RadioMaster Boxer CC2500 + İHA tarafı RC alıcı kapatma (`FS_THR_ENABLE`) ve RPi UART kablo çekme (`FS_GCS_ENABLE`, `GUID_TIMEOUT`) testlerinde Pixhawk Katman 3 donanım failsafe'i QGC/Mission Planner'da doğrulanır.

### Kaydedilecek Log ve Video
- SQLite kara kutu `.db` + bench doğrulama raporu + `gokay_safetyd` zamanlama ölçüm çıktısı (`<= 200 ms` kanıtı).
- Röle/MOSFET/servo LED'i ve Pixhawk QGC ekranını gösteren bench videosu.

---

## Kademe (b) — Bağlı (`Tethered`) Hover

### Amaç
4× pervane takılı halde, İHA emniyet halatı (tether) ile sınırlı alanda yerden kesilip quadcopter ağırlık merkezi, titreşim, PID tepkisi, `12S8P` Aspilsan voltaj düşümü ve RPi 4 termal/RT kararlılığının doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] **4× Hobbywing X8 G2** dönüş yönleri, pervane yönleri (`CW/CCW`) ve motor sıralaması (`1..4`) kontrol edildi (`TODO(takım):` motor sırası 1–4 doğrulandı).
- [ ] `XR 6S 30A` BMS'in ana itki deşarj hattında akım darboğazı/kesinti oluşturmadığı donanım ekibince teyit edildi.
- [ ] Emniyet halatı (tether) maksimum yükselme (`~2.0 m`) ve yatay hareketi sınırlayacak biçimde şasiye bağlandı; pervanelere dolanma riski yok.
- [ ] Test sahası en az `15 m` yarıçapında insansız ve engelsiz güvenlik şeridiyle çevrili; güvenlik pilotu Boxer CC2500 üzerinde `ALT_HOLD` / `LOITER` devralma modunda hazır.

### İptal (Abort) Kriterleri
- Aşırı titreşim (ArduPilot EKF/IMU clipping veya kontrolsüz salınım).
- 12S voltajın hover'da `43.2 V` (`3.60 V/hücre`) altına ani çökmesi veya 4× ESC toplam akımında/PDB sıcaklığında aşırı yükselme.
- Halat gerilmesi, `vcgencmd get_throttled != 0x0` veya komut gecikmesi.

### Geçme Kriterleri
- [ ] En az `60 s` kararlı `LOITER` hover; konum sapması `< 1.0 m`, pitch/roll `< 8°`.
- [ ] `GUIDED` modunda küçük adım komutlarına (`0.5 m/s`) kararlı tepki ve sıfır hız komutunda durma.
- [ ] RPi 4 SoC sıcaklığı `< 75.0 °C`, `vcgencmd get_throttled == 0x0`, `flight_core` aktif `>= 30 Hz` (hedef `50–100 Hz`), `enable_tvout=1` (Rush Tank Solo VTX) açık/kapalı benchmarkı kaydedildi.
- [ ] `TODO(takım):` 4× quadcopter hover gaz yüzdesi (`%`) ve `12S8P` akım çekişi (`A`) kaydedildi.

### Kaydedilecek Log ve Video
- SQLite kara kutu (`*.db`) + ArduPilot DataFlash `.bin` logu (`EKF`, `VIBE`, `BAT`, `RCOU` ch 1–4).
- Geniş açı yer kamerası videosu + GCS ekran kaydı.

---

## Kademe (c) — Serbest Hover ve RTL

### Amaç
Bağsız açık alanda kalkış, kısa rota (`CRUISE_TO_TARGET`), **ZED-F9P RTK GPS + TFmini-S/TF02-Pro + HereFlow + IMU** sensör füzyonu ve `RTL` / otomatik iniş (`PRECISION_LANDING` -> `COMPLETED`) zincirinin doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] Kademe (b) loglarında IMU clipping, batarya voltaj çökmesi veya `WATCHDOG_TIMEOUT` anomalisi bulunmadığı onaylandı.
- [ ] Geofence (`FENCE_RADIUS = 120 m`, `FENCE_ALT_MAX = 45 m` — veya yarışma sahası limiti `TODO(takım): sahada doğrula`) aktif.
- [ ] ZED-F9P 3D Fix / `HDOP <= 1.5` doğrulandı.
- [ ] Gözlemci (spotter) + yangın tüpü + ilk yardım çantası sahada hazır.

### İptal (Abort) Kriterleri
- Pilot kumandasında beklenmeyen gecikme, GPS glitch/EKF variance yükselmesi veya `MAVLINK_LINK_LOST`.
- Rüzgar hızının İHA güvenli zarfını aşması (`TODO(takım):` azami rüzgar limiti).

### Geçme Kriterleri
- [ ] `TAKEOFF -> CRUISE_TO_TARGET -> RETURN_TO_HOME -> PRECISION_LANDING -> COMPLETED` geçişleri hatasız tamamlanır.
- [ ] `RTL` komutundan sonra HOME noktasına yatay sapma `< 1.5 m` içinde otonom dönüş ve güvenli teker koyma.
- [ ] Pilot müdahale (`PILOT` öncelik 100) testi: Boxer CC2500 çubuğuna dokunulduğu anda anlık devralma.
- [ ] Uçuş sonunda SQLite kara kutuda istenmeyen `CRITICAL` güvenlik olayı `0`.

### Kaydedilecek Log ve Video
- SQLite kara kutu `.db` + ArduPilot `.bin` + FPV RTSP (`8554`) kaydı + saha videosu.

---

## Kademe (d) — Modüler Faydalı Yük Saha Doğrulaması (`IModuleProfile`)

### Amaç
Eski İKA/WGM46-A bırakma aşaması yerine, [MODULER_SISTEM_MIMARISI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/MODULER_SISTEM_MIMARISI.md) kapsamındaki modüler faydalı yük profillerinin (`ModuleMode::None`, `Mode1`, `Mode2`, `Mode3` ve genişletilebilir `profile_id >= 4`) ve `PAYLOAD_ARM_INTERLOCK` kilidinin sahada doğrulanması. *(Fiziksel NFC okuyucu çip/bus/pinout donanım ekibi tarafından BOM'a işlenene kadar modül seçimi `SIM_FILE`/konfigürasyon sağlayıcısı ile yapılır; `ARMED` iken mod değişimi kapalıdır.)*

### Güvenlik Kontrol Listesi
- [ ] Aktif modül mekanik/elektriksel bağlantısı (4-pin konnektör / `GX12-4` + `12S→5V 3A` UBEC / `12S→12V 5A` Buck + koruma sigortaları ve TVS/diyot) kontrol edildi.
- [ ] Uçuş öncesi `DISARMED` konumunda seçilen profil (`MODE1` / `MODE2` / `MODE3`) doğrulandı; `ARMED` sonrası mod kilidi teyit edildi.
- [ ] Test alanı çevresinde en az `10–15 m` güvenlik çemberi boş (ilaçlama testinde **yalnızca temiz su** kullanılır).

### İptal (Abort) Kriterleri
- Zarf ihlali (`altitude_agl_m`, `tilt_deg`, `|vz|`) veya sensör/watchdog hatasında aktüatörün anında kesilmemesi.
- Sıvı/yük salınımı kaynaklı kontrolsüz salınım veya beklenmeyen akım çekişi.

### Geçme Kriterleri
- [ ] **`SAFE_IDLE` (`ModuleMode::None`):** Tüm uçuş boyunca aktüatör/röle/MOSFET/servo çıkışı `%100 LOW` kalır.
- [ ] **`MODE1` (Gaz Tespiti):** `0.5–30 m`, `tilt <= 20°`, `|vz| <= 1.5 m/s` zarfında 5V mikro vakum pompası çalışır; MQ-4 + BME680 (ADS1115 I2C) okumaları kara kutuya kaydedilir; zarf dışına çıkıldığında pompa anında durur.
- [ ] **`MODE2` (Zirai İlaçlama — Temiz Su ile):** `1.0–10 m`, `tilt <= 15°`, `|vz| <= 1.0 m/s` zarfında `AOD4184/IRF520` MOSFET üzerinden `FL-2203` pompa ve `YF-S401` debimetre akışı doğrulanır; `> 10 m` veya eğim/watchdog ihlalinde MOSFET anında `LOW` kesilir.
- [ ] **`MODE3` (Arazi Tohumlama — `SeedingPayloadProfile`):** `0.2–15 m`, `tilt <= 12°`, `|vz| <= 0.8 m/s` zarfında `EMAX ES08MD II` dijital servo tahriki ve `Vishay TCST2103`/`ITR9606` yarık optokuplör geri bildirimi doğrulanır; zarf dışı veya watchdog ihlalinde bırakma anında kilitlenir.
- [ ] **`profile_id >= 4` (YG Hattı Korozyon Uzaklaştırma):** `TODO(takım):` `PARÇA.docx` içindeki boş YG Korozyon alt BOM'u doldurulduğunda ilgili aktüatör (`kCorrosionTool`) ve güvenlik zarfı sahada doğrulanır.
- [ ] `TODO(takım):` Fiziksel NFC okuyucu çipi (`PN532`/`RC522` vb.), bus ve pinout BOM'a işlendiğinde `GOKAY_MODULE_PROVIDER_HW_NFC` okuma/kopma testi eklenir.

### Kaydedilecek Log ve Video
- SQLite kara kutu `.db` (`active_module_mode`, `interlock_state`, `payload_act_approved` ve sensör/debimetre/optokuplör kayıtları).
- Aşağı bakan kamera/FPV kaydı + yerden yakın çekim doğrulama videosu.
