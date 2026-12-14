# GÖKAY İHA TAKIMI — ArduPilot (Pixhawk 6C) Son Güvenlik Katmanı Failsafe Parametreleri ve Karar Matrisi

Bu doküman, görev bilgisayarı (Raspberry Pi 4) üzerinde çalışan Saf C11 güvenlik süreci (`gokay_safetyd`) veya C++20 MAVLink köprüsü (`pixhawk_mavlink`) tamamen çökse bile **Pixhawk 6C (ArduCopter)** otopilotunun kendi donanımı üzerinde devreye alacağı **3. ve son güvenlik katmanı** parametrelerini ve birleşik **Failsafe Karar Matrisi**ni tanımlar.

> **Donanım Dayanağı ([PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx) & [ee info.txt](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/ee%20info.txt)):**
> - **Gövde & İtki:** **4 aktif + 2 yedek Hobbywing X8 G2** Quadcopter X (`FRAME_CLASS=1`, `FRAME_TYPE=1`, 28 kg MTOW)
> - **Batarya & Güç:** `12S8P` Aspilsan INR18650A28 (`96 aktif + 48 yedek` hücre, `44.4 V` nominal, `22400 mAh` = `22.4 Ah`), `Matek FCHUB-12S V2` PDB, `Matek MikroBEC 5V/12V`
> - **Kumanda & Telemetri:** `Radiomaster Boxer CC2500` + İHA tarafı RC alıcı, `Holybro SiK Telemetry Radio V3`, Pixhawk `TELEM2` ↔ RPi 4 `/dev/ttyAMA0` (`921600`)
> - **Modüler Faydalı Yük:** Ortak `PAYLOAD_ACTUATOR_SAFE` güvenli aktüatör kilidi (`SERVO9` varsayılan `1100 PWM`)
> - **Doğruluk Notu:** Değerler C11/C++20 mimari hedefleri ve BOM teknik verilerine göre [gokay_failsafe.param](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/config/ardupilot/gokay_failsafe.param) ile `%100` eşlenmiştir; uçuş öncesi pervanesiz bench doğrulaması (`TODO(takım): sahada doğrula`) gereklidir.

> [!WARNING]
> **KRİTİK GÜÇ HATTı UYARISI (`2× XR 6S 30A` BMS):**  
> BOM içinde yer alan `2× XR 6S 30A` BMS modülünün **`30 A` sürekli deşarj akımı sınırı**, 28 kg MTOW `4× Hobbywing X8 G2` quadcopter'in gerçek hover/tırmanış akımının (`~70–140+ A`) çok altındadır. Ana propulsion deşarj hattında `30 A` BMS kullanımı **uçuş ortası ani güç kesintisi ve kırım riski** taşır. `XR 6S 30A` BMS **yalnızca şarj ve hücre dengeleme** için kullanılmalı ya da ana deşarj hattında yüksek akımlı PDB/sigorta üzerinden bypass edilmelidir/değiştirilmelidir.

---

## 1. Savunma Derinliği ve Birleşik Failsafe Karar Matrisi (`RTL` vs `LAND` Çelişki Çözümü)

Önceki dokümanlarda dağınık duran `LAND` / `RTL` / `LOITER` kararları aşağıdaki tek matrisle kesinleştirilmiştir:

| Arıza / Tetikleyici | Tespit Katmanı | Zaman Eşiği | Modüler Faydalı Yük (`PAYLOAD_ACTUATOR_SAFE`) | Nihai Uçuş Aksiyonu |
| :--- | :--- | :---: | :--- | :--- |
| **`flight_core` donması / çökmesi (Durum A)** | Katman 1: `gokay_safetyd` (`c/safety_daemon/gokay_safetyd.c`) | `<= 200 ms` | Donanım kesme rölesi derhal `LOW` + `payload_lock_cmd=1` | `0x04 SHM_EMERGENCY_OVERRIDE` → `pixhawk_mavlink` `MAV_CMD_NAV_LOITER_UNLIM` + `v=0` |
| **`pixhawk_mavlink` donması / çökmesi (Durum B)** | Katman 1: `gokay_safetyd` (`0x0C` timeout / `ESRCH`) | `<= 200 ms` | Donanım kesme rölesi derhal `LOW` | `SIGKILL + ESRCH` sonrası `/dev/ttyAMA0` devralınır → statik `MAV_CMD_NAV_LOITER_UNLIM` |
| **`0x03` komut akışı kesilmesi** | Katman 2: `pixhawk_mavlink` (`cpp/src/comms/pixhawk_mavlink.cpp`) | `> 200 ms` | Aktüatör güvenli kilitli konum | Öz-failsafe: `MAV_CMD_NAV_LOITER_UNLIM` + sıfır hız (`v=0`) |
| **RC Kumanda Kaybı (`Radiomaster Boxer CC2500`)** | Katman 3: Pixhawk 6C (`FS_THR_ENABLE=1`) | `< 975 PWM` | `SERVO9_TRIM=1100` güvenli kilit | **`RTL`** (Kalkış noktasına otomatik eve dönüş) |
| **GCS / Companion Bağlantı Kaybı** | Katman 3: Pixhawk 6C (`FS_GCS_ENABLE=2`) | `5 s` (`GUID_TIMEOUT=2.0 s`) | `SERVO9_TRIM=1100` güvenli kilit | **`GUIDED` modda `RTL`** (Auto görev varsa devam) |
| **Düşük Batarya (`12S8P` Uyarı)** | Katman 3: Pixhawk 6C (`BATT_LOW_VOLT=43.2`) | `5 s` (`<= 43.2 V` / `4480 mAh` kalan `%20`) | Aktüatör kilitlenir | **`RTL`** (Emniyetli eve dönüş) |
| **Kritik Batarya (`12S8P` Kritik)** | Katman 3: Pixhawk 6C (`BATT_CRT_VOLT=41.4`) | Anlık / timer sonrası (`<= 41.4 V` / `2240 mAh` kalan `%10`) | Aktüatör kilitlenir | **Kontrollü dikey `LAND`** (İtki kesilmeden en yakın dikey iniş) |
| **Geofence İhlali (`120 m` yarıçap / `45 m` tavan)** | Katman 3: Pixhawk 6C (`FENCE_ENABLE=1`) | Sınır ihlali | Aktüatör izni kesilir | **`RTL` / `Land`** (`FENCE_ACTION=1`) |
| **Hakem / Acil Motor Kesme Anahtarı** | Katman 3: Pixhawk 6C (`RC8_OPTION=31`) | RC8 anahtar aktif | Tüm faydalı yük kesilir | **Acil Motor Durdurma** (Yalnız hakem/acil yer müdahalesi) |

---

## 2. ArduCopter Parametre Tablosu (`config/ardupilot/gokay_failsafe.param` %100 Eşlenik)

> Aşağıdaki tablodaki **her parametre adı ve sayısal değeri**, [gokay_failsafe.param](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/config/ardupilot/gokay_failsafe.param) dosyası ile `scripts/verify_ardupilot_params.py` tarafından otomatik olarak bire bir doğrulanır.

### 2.1 Gövde, TELEM2 Seri Hat ve Acil Durdurma

| Parametre | Değer | Açıklama | Durum |
| :--- | :---: | :--- | :--- |
| `FRAME_CLASS` | `1` | Multicopter Quad sınıfı (`4 aktif + 2 yedek Hobbywing X8 G2`, `sema2.png`) | `TODO(takım): sahada doğrula` |
| `FRAME_TYPE` | `1` | Quadcopter `X` motor dizilimi | `TODO(takım): sahada doğrula` |
| `SERIAL2_PROTOCOL` | `2` | `TELEM2` portunda MAVLink 2 protokolü (RPi 4 `/dev/ttyAMA0`) | `TODO(takım): sahada doğrula` |
| `SERIAL2_BAUD` | `921` | `TELEM2` baud hızı `921600` (`gokay_safetyd` ve `pixhawk_mavlink` ile eşli) | `TODO(takım): sahada doğrula` |
| `RC8_OPTION` | `31` | Hakem / pilot acil motor durdurma (`Motor Emergency Stop`) | `TODO(takım): sahada doğrula` (Boxer CC2500 kanal eşlemesi teyit edilmeli) |

### 2.2 RC (`Radiomaster Boxer CC2500`), GCS ve `GUIDED` Zaman Aşımı

| Parametre | Değer | Açıklama | Durum |
| :--- | :---: | :--- | :--- |
| `FS_THR_ENABLE` | `1` | RC kumanda kaybında her zaman `RTL` (`Radiomaster Boxer CC2500` + İHA RC Alıcı) | `TODO(takım): sahada doğrula` |
| `FS_THR_VALUE` | `975` | RC alıcı failsafe PWM eşiği (alıcı failsafe çıkışı `<= 950 us` ayarlanmalı) | `TODO(takım): sahada doğrula` |
| `FS_GCS_ENABLE` | `2` | GCS MAVLink heartbeat kaybında `Auto` görevde devam, `Guided`/diğer modlarda `RTL` | `TODO(takım): sahada doğrula` |
| `FS_GCS_TIMEOUT` | `5` | GCS/companion heartbeat zaman aşımı (`5` saniye) | `TODO(takım): sahada doğrula` |
| `FS_OPTIONS` | `0` | Standart ArduCopter failsafe bayrakları | `TODO(takım): sahada doğrula` |
| `GUID_TIMEOUT` | `2.0` | `SET_POSITION_TARGET_LOCAL_NED` hız set-point akışı kesilirse `2.0 s` sonra hover/duruş | `TODO(takım): sahada doğrula` |
| `GUID_OPTIONS` | `0` | Standart `GUIDED` mod seçenekleri | `TODO(takım): sahada doğrula` |

### 2.3 `12S8P` Aspilsan Batarya Failsafe (`Matek FCHUB-12S V2` PDB)

| Parametre | Değer | Açıklama | Durum |
| :--- | :---: | :--- | :--- |
| `BATT_MONITOR` | `4` | Analog Voltaj + Akım güç modülü (`Matek FCHUB-12S V2` sensör kalibrasyonu ile) | `TODO(takım): sahada doğrula` |
| `BATT_CAPACITY` | `22400` | `12S8P` Aspilsan INR18650A28 toplam kapasite (`8 × 2800 mAh = 22400 mAh`) | `TODO(takım): sahada doğrula` |
| `BATT_LOW_VOLT` | `43.2` | Düşük batarya uyarı eşiği (`12 × 3.60 V = 43.2 V`) | `TODO(takım): sahada doğrula` |
| `BATT_CRT_VOLT` | `41.4` | Kritik batarya eşiği (`12 × 3.45 V = 41.4 V`) | `TODO(takım): sahada doğrula` |
| `BATT_LOW_MAH` | `4480` | Düşük batarya kalan kapasite eşiği (`%20 × 22400 mAh = 4480 mAh`) | `TODO(takım): sahada doğrula` |
| `BATT_CRT_MAH` | `2240` | Kritik batarya kalan kapasite eşiği (`%10 × 22400 mAh = 2240 mAh`) | `TODO(takım): sahada doğrula` |
| `BATT_LOW_TIMER` | `5` | Anlık gaz yükü sarkmalarında yanlış tetiklemeyi önleyen `5 s` filtre süresi | `TODO(takım): sahada doğrula` |
| `BATT_FS_LOW_ACT` | `2` | Düşük batarya aksiyonu: `RTL` | `TODO(takım): sahada doğrula` |
| `BATT_FS_CRT_ACT` | `1` | Kritik batarya aksiyonu: Kontrollü dikey `LAND` | `TODO(takım): sahada doğrula` |

### 2.4 Geofence (Sanal Çit)

| Parametre | Değer | Açıklama | Durum |
| :--- | :---: | :--- | :--- |
| `FENCE_ENABLE` | `1` | Fiziksel Geofence aktif | `TODO(takım): sahada doğrula` |
| `FENCE_TYPE` | `3` | Maksimum İrtifa (`1`) + Silindir (`2`) bileşimi (`3`) | `TODO(takım): sahada doğrula` |
| `FENCE_ACTION` | `1` | Sınır ihlalinde otomatik `RTL or Land` | `TODO(takım): sahada doğrula` |
| `FENCE_ALT_MAX` | `45.0` | Maksimum irtifa tavanı (`45.0 m` AGL) | `TODO(takım): sahada doğrula` |
| `FENCE_RADIUS` | `120.0` | Kalkış noktası merkezli maksimum yarıçap (`120.0 m`) | `TODO(takım): sahada doğrula` |
| `FENCE_MARGIN` | `3.0` | Sınır öncesi frenleme/yavaşlama payı (`3.0 m`) | `TODO(takım): sahada doğrula` |

### 2.5 Modüler Faydalı Yük Güvenli Aktüatör Varsayılanı (`PAYLOAD_ACTUATOR_SAFE`)

| Parametre | Değer | Açıklama | Durum |
| :--- | :---: | :--- | :--- |
| `SERVO9_FUNCTION` | `0` | MAVLink `MAV_CMD_DO_SET_SERVO` passthrough (varsayılan pasif) | `TODO(takım): sahada doğrula` |
| `SERVO9_MIN` | `1100` | Modüler faydalı yük (`PAYLOAD_ACTUATOR_SAFE`) kilitli alt PWM sınırı | `TODO(takım): sahada doğrula` |
| `SERVO9_MAX` | `1900` | Modüler faydalı yük aktüatör üst PWM sınırı (`EMAX ES08MD II` vb.) | `TODO(takım): sahada doğrula` |
| `SERVO9_TRIM` | `1100` | Açılış ve donanım failsafe anında kilitli varsayılan PWM | `TODO(takım): sahada doğrula` |

---

## 3. Saha Doğrulama Prosedürü (Pervanesiz)

1. `TODO(takım): sahada doğrula` — [gokay_failsafe.param](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/config/ardupilot/gokay_failsafe.param) Pixhawk 6C'ye yüklendikten sonra pervanesiz bench ortamında `gokay_safetyd` ve `pixhawk_mavlink` ile `TELEM2` (`921600`) iletişimi, `SIGSTOP` (`<= 200 ms`) sonrası `LOITER` geçişi doğrulanmalıdır.
2. `TODO(takım): sahada doğrula` — `Radiomaster Boxer CC2500` kapatılarak `FS_THR_ENABLE=1` (`<= 975`) tetiklenmesi, `RC8_OPTION=31` motor kesme anahtarı ve `SERVO9` çıkışının `1100 PWM`'de kilitli kaldığı servo-tester/osilaskop ile ölçülmelidir.
3. `TODO(takım): sahada doğrula` — `XR 6S 30A` BMS modüllerinin ana propulsion deşarj hattından izole edildiği veya yüksek akımlı çözümle değiştirildiği güç testinde doğrulanmalıdır.
