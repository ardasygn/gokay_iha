# GÖKAY İHA — Modüler Faydalı Yük Sistem Mimarisi (`MODULER_SISTEM_MIMARISI.md`)

> **Durum:** Güncellenmiş Mimari Belge — `PARÇA.docx` Restorasyonu (Issue `#3`, [ADR-008](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/ARCHITECTURE_DECISIONS.md#L278-L307), [ADR-009](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/ARCHITECTURE_DECISIONS.md#L310-L336))  
> **Dayanak Kaynaklar:** [PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx), [ee info.txt](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/ee%20info.txt), [IPC_CONTRACT.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IPC_CONTRACT.md), [module_interface.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/module_interface.hpp), [module_profiles.cpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/src/control/module_profiles.cpp)

> [!WARNING]
> **DOĞRULANMAMIŞ DONANIM (UNVERIFIED BOM) UYARILARI:**  
> 1. **Fiziksel NFC Okuyucu Yoktur:** [PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx) içinde yalnızca 1 adet `MODÜL BAĞLANTI KONNEKTÖRÜ` yer almaktadır; **fiziksel NFC okuyucu çipi (PN532 / RC522 vb.), haberleşme veriyolu (I2C / SPI / UART) ve GPIO pinout bilgisi BOM'da tanımlı değildir**. Donanım ekibi fiziksel NFC donanımını BOM'a işleyene kadar `GOKAY_MODULE_PROVIDER_HW_NFC` (Issue `#4`) devre dışı tutulur; sistem donanımdan bağımsız `IModuleProfile` ve `NONE (SAFE_IDLE)` / `SIM_FILE` konfigürasyon sağlayıcısı ile çalışır.  
> 2. **YG Hattı Korozyon Uzaklaştırma BOM-Boştur:** `PARÇA.docx` içinde `FAYDALI YÜK AVİYONİĞİ (GÖREV: YÜKSEK GERİLİM HATTI KOROZYON UZAKLAŞTIRMA)` başlığı altında alt parça listesi boş bırakılmıştır (`UNVERIFIED`).  
> 3. **Güç Hattı Kritik Uyarısı (`XR 6S 30A` BMS):** BOM'daki `2× XR 6S 30A` BMS'in `30 A` sürekli deşarj limiti, 28 kg MTOW `4× Hobbywing X8 G2` quadcopter'in hover/tırmanış akımının (`~70–140+ A`) çok altındadır ve seri 12S uçuşta ani güç kesintisi riski taşır; BMS yalnızca şarj/dengeleme için kullanılmalı veya ana deşarj hattından bypass edilmelidir.

---

## 1. İKA Sisteminden Modüler Faydalı Yük Mimarisine Geçiş

Önceki tasarımdaki tek amaçlı 8 kg İKA ve `WGM46-A` kepçe kilidi kaldırılmıştır ([IKA_GEREKSINIMLERI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IKA_GEREKSINIMLERI.md) arşivlenmiştir). Native C11 (`c/`) ve C++20 (`cpp/`) kod tabanında **`IKA`**, **`RELEASE_IKA`** ve **`WGM46`** sembolleri/yorumları sıfır (`0`) adettir.

Bunun yerine 28 kg MTOW **4 aktif + 2 yedek Hobbywing X8 G2** quadcopter platformu (`12S8P` Aspilsan INR18650A28 `44.4V / 22.4Ah`, `Matek FCHUB-12S V2` PDB, `Matek MikroBEC 5V/12V`), gövde altındaki modüler bağlantı arayüzü üzerinden farklı görev faydalı yüklerini ortak bir C++20 `IModuleProfile` sözleşmesi ve ortak C11 güvenlik kilidi (`PAYLOAD_ARM_INTERLOCK`) ile yönetir.

---

## 2. BOM (`PARÇA.docx`) Profilleri ve `ModuleMode` Eşlemesi

| `ModuleMode` (ABI) | `profile_id` | C++20 Profil Sınıfı | `PARÇA.docx` Görev Adı | Donanım BOM Özeti (`PARÇA.docx`) | `PayloadActuatorMask` | Uçuş Zarfı (`alt / tilt / |vz|`) |
| :--- | :---: | :--- | :--- | :--- | :--- | :--- |
| **`None` (`0`)** | `0` | `SafeIdleProfile` | Güvenli Boşta (`SAFE_IDLE`) | Modül takılı değil veya tanınmadı | `kActuatorNone` (`0`) — **%100 kilitli** | Tüm aktivasyon talepleri reddedilir |
| **`Mode1` (`1`)** | `1` | `GasDetectionProfile` | Gaz Tespiti | Winsen MQ-4 gaz sensörü, Bosch BME680, ADS1115 16-bit I2C ADC, 10K/20K bölücü, 5V mikro vakum/hava pompası, silikon hortum + toz/nem/3D ölçüm filtresi, 4-pin geçmeli konnektör seti | `kGasPump` (`1 << 0`) | `0.50 – 30.0 m` / `<= 20.0°` / `<= 1.50 m/s` |
| **`Mode2` (`2`)** | `2` | `AgriculturalSprayProfile` | Zirai İlaçlama | Flopump FL-2203 12V diyaframlı pompa, 4× T-Jet stoperli nozul + 110 01 meme, 100 mesh hat filtresi, SEA YF-S401 Hall-Effect debimetre, 5 L HDPE bidon, Daygreen 36–60V→12V 5A Buck, AOD4184/IRF520 MOSFET anahtarlama, Panasonic FR + 1.5KE68CA + 1N5408 diyot, Protube3K karbon boru, Altınkaya DT-210 IP65 kutu | `kSprayPumpMosfet` (`1 << 1`) | `1.00 – 10.0 m` / `<= 15.0°` / `<= 1.00 m/s` |
| **`Mode3` (`3`)** | `3` | `SeedingPayloadProfile` *(Arazi Tohumlama)* | Belli Nitelikteki Arazilerin Tohumlanması | `EMAX ES08MD II` mikro metal dişli dijital servo, `Vishay TCST2103` (veya `ITR9606`) yarık tip kızılötesi optokuplör, `GX12-4` 4-pin metal panel konnektörü, `MCP1700-3302E` 3.3V LDO, `Panasonic RF 470pF + 2× 100nF` kondansatör, metal film direnç, `36V–60V (12S)→5V 3A` mini step-down UBEC | `kSeederRelease` (`1 << 3`) | `0.20 – 15.0 m` / `<= 12.0°` / `<= 0.80 m/s` |
| **`Mode3` (Genişletilebilir)** | `>= 4` (`4`) | `CorrosionPayloadProfile` / `UtilityPayloadProfile` / Özel `IModuleProfile` | Yüksek Gerilim Hattı Korozyon Uzaklaştırma | `PARÇA.docx` içinde sarı başlık mevcut; alt BOM parçaları henüz doldurulmamış (**`UNVERIFIED`**) | `kCorrosionTool` (`1 << 2`) ve/veya `custom_actuator_bit(0..23)` | Donanım BOM'u netleşince profil zarfı kilitlenir |

> [!NOTE]
> `PARÇA.docx` güncellemesiyle birlikte **Arazi Tohumlama** görevinin tam elektronik/mekanik BOM'u (EMAX ES08MD II servo, TCST2103/ITR9606 optokuplör, GX12-4 konnektör, MCP1700-3302E LDO, 12S→5V 3A UBEC) tanımlanmış ve `Mode3` (`profile_id = 3`) bu göreve atanmıştır. Alt parçaları henüz boş olan **YG Hattı Korozyon Uzaklaştırma** görevi ise `profile_id >= 4` üzerinden genişletilebilir `IModuleProfile` olarak ayrılmıştır.

---

## 3. C++20 `IModuleProfile` ve `ModuleProfileManager` Sözleşmesi

Tanımlar [module_interface.hpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/include/gokay/module_interface.hpp) ve [module_profiles.cpp](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/cpp/src/control/module_profiles.cpp) içindedir:

1. **Veri Yapıları:**
   - `PayloadSafetyContext`: `altitude_agl_m`, `tilt_deg`, `abs_vz_mps`, `is_armed`, `watchdog_ok`, `sensors_healthy`, `geofence_ok` (tüm bool bayraklar varsayılan `false` — fail-closed).
   - `ActuationDecision`: `bool allowed`, `std::string_view reject_reason`.
   - `PayloadActuatorMask` (`uint32_t`): `kActuatorNone`, `kGasPump`, `kSprayPumpMosfet`, `kCorrosionTool`, `kSeederRelease`, `custom_actuator_bit(uint8_t)`.
2. **Kesin Güvenlik Değişmezleri (Invariants):**
   - **Varsayılan `SAFE_IDLE` Kilidi:** `ModuleProfileManager` her zaman `SafeIdleProfile` (`ModuleMode::None`, `profile_id = 0`) ile başlar. `SafeIdleProfile::allowed_actuator_mask() == 0` olup tüm uçuş bayrakları sağlıklı olsa bile her türlü aktüatör talebini (`kActuatorNone` dahil) `%100` reddeder.
   - **`ARMED` Mod Kilidi:** `select_mode(mode, is_armed)` ve `select_profile(profile_id, is_armed)` çağrıları `is_armed == true` iken **kesinlikle reddedilir** (`ModeChangeResult::RejectedArmed`), aktif profil değiştirilmez ve `rejected_armed_switches` sayacı artırılır.
   - **Çok Katmanlı Önkoşul Denetimi (`can_actuate`):** `NONE` kilidi, `std::isfinite` / negatif olmayan büyüklük kontrolü, boş olmayan ve aktif profile uyan `requested_mask`, `is_armed`, `watchdog_ok`, `sensors_healthy`, `geofence_ok`, yükseklik/eğim/dikey hız zarfı ve özel profil `evaluate_actuation()` kuralının **tamamı** geçmeden aktivasyon izni verilmez.

---

## 4. IPC Veri Akışı (`0x0A`, `0x01`, `0x02`)

Modüler faydalı yük kimliği ve güvenlik kilidi, [IPC_CONTRACT.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IPC_CONTRACT.md) ile uyumlu **Wait-Free Triple Buffer** POSIX SHM kanalları üzerinden akar (`SeqLock` yasaktır, zaman damgası `CLOCK_MONOTONIC_RAW`, bütünlük IEEE 802.3 CRC32):

```text
[ module_mgr (Core 0) ]
   │  0x0A SHM_MODULE_IDENTITY (/dev/shm/gokay_module_id, 2 Hz / değişimde, 2000 ms timeout -> NONE)
   │  alanlar: uid[16], mode_enum (0..3), tag_present, provider_kind (NONE/SIM_FILE/HW_NFC), armed_lock_rejected
   ▼
[ flight_core (Core 3, SCHED_FIFO 60) ]  <-- ModuleProfileManager (ARMED mode-lock + IModuleProfile zarfı)
   │  0x01 SHM_SAFETY_STATE (/dev/shm/gokay_safety_state, 50-200 Hz, 200 ms sabit watchdog)
   │  alanlar: active_module_mode, is_armed, request_payload_actuate, payload_safety_ok_mask, alt_mm, tilt_cdeg, vertical_vel_mmps
   ▼
[ gokay_safetyd (Core 3, Saf C11, SCHED_FIFO 80) ]  <-- PAYLOAD_ARM_INTERLOCK
   ├──► 0x02 SHM_SAFETY_STATUS -> flight_core (interlock_state: LOCKED / ARMED_READY / ACTUATING, relay_gpio_state)
   └──► Röle / MOSFET / Servo Kesme GPIO (NONE, hata, ARMED ihlali veya 200 ms aşımında derhal LOW)
```

---

## 5. Açık Donanım Mutabakatı (`TODO(takım):`)

1. **NFC Okuyucu Donanımı:** PN532 / RC522 veya 1-Wire/EEPROM ID çözümü, veriyolu (I2C/SPI/UART) ve konnektör pinout'u [PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx) içine işlenmelidir.
2. **YG Korozyon Alt Donanım BOM'u:** YG Hattı Korozyon Uzaklaştırma görevinin gerçek aktüatör, yalıtım, güç çekişi ve ağırlık bilgileri `PARÇA.docx` içine doldurulmalıdır.
3. **Güvenlik Rölesi & 5V BEC Akım Bütçesi:** `gokay_safetyd` kesme GPIO pin numarası ve `Matek MikroBEC (5V/12V)` üzerindeki RPi 4 + Pixhawk 6C birleşik 5V akım bütçesi sahada doğrulanmalıdır.
4. **BMS Deşarj Güvenliği:** `XR 6S 30A` BMS modüllerinin ana itki hattından çıkarılıp yalnız şarj/dengelemeye alınması veya yüksek akımlı çözümle değiştirilmesi donanım ekibince onaylanmalıdır.
