# GÖKAY İHA TAKIMI — ArduPilot (Pixhawk 6C) Son Güvenlik Katmanı Failsafe Parametreleri

Bu doküman, görev bilgisayarı (Raspberry Pi 4) veya `watchdog_proc` / `mavlink_proc` tamamen çökse bile **Pixhawk 6C (ArduCopter)** otopilotunun kendi donanımı üzerinde devreye alacağı **3. ve son güvenlik katmanı** parametrelerini tanımlar.

> **Önemli Not:** Aşağıdaki değerler Gökay İHA'nın **12S LiPo / 28 kg MTOW** profili ve ArduCopter dokümantasyonu esas alınarak önerilmiştir. Sahada kart/ESC/pil/kumanda donanımı üzerinde test edilip doğrulanması gereken tüm değerler `TODO(takım): sahada doğrula` olarak işaretlenmiştir.

---

## 1. Savunma Derinliği (3 Katmanlı Güvenlik Zinciri)

| Katman | Sorumlu Bileşen | Tetikleyici / Süre | Aksiyon |
| :--- | :--- | :--- | :--- |
| **Katman 1 (Görev Bilgisayarı)** | `watchdog_proc` (`run_multiprocess.py`) | `flight_core_proc` heartbeat `> 200 ms` kesilirse | `mavlink_proc`'a `EMERGENCY_OVERRIDE` (`LOITER`, hız `0`, kepçe `1100 PWM`) |
| **Katman 2 (MAVLink Köprüsü)** | `mavlink_proc` (`control/pixhawk_bridge.py`) | `FINAL_PIXHAWK_CMD` akışı `> 200 ms` kesilirse | Kendi içinde `MAV_CMD_NAV_LOITER_UNLIM`, hız `0`, kepçe `1100 PWM` |
| **Katman 3 (Otopilot Donanımı)** | Pixhawk 6C (ArduCopter) | RPi UART/USB tamamen kesilir, RC kopar, pil düşer veya geofence aşılır | ArduCopter donanım failsafe (`RTL` / `LAND` / `LOITER`) |

---

## 2. Önerilen ArduCopter Failsafe Parametreleri

### 2.1 GCS / Görev Bilgisayarı & RC Failsafe

| Parametre | Önerilen Değer | Açıklama | Durum |
| :--- | :---: | :--- | :--- |
| `FS_GCS_ENABLE` | `2` | GCS MAVLink heartbeat kaybında failsafe aktif (`1=RTL`, `2=Continue Mission in Auto, RTL in Guided/other` veya `5=SmartRTL/RTL` — ArduCopter sürümüne göre) | `TODO(takım): sahada doğrula` (ArduCopter sürümünüzdeki `FS_GCS_ENABLE` enum tablosunu Mission Planner/QGC'den teyit edin) |
| `FS_GCS_TIMEOUT` | `5` (veya `3`) | GCS heartbeat zaman aşımı (saniye). Çok hassas yapılırsa geçici telemetri düşüşünde erken RTL yapabilir | `TODO(takım): sahada doğrula` |
| `FS_THR_ENABLE` | `1` (veya `3`) | Herelink RC kumanda sinyali / düşük gaz failsafe: `1=Always RTL`, `3=Continue in Auto / RTL otherwise` | `TODO(takım): sahada doğrula` |
| `FS_THR_VALUE` | `975` | RC alıcı failsafe PWM eşiği (Herelink SBUS/CRSF failsafe çıkışı `<= 950 us` ayarlanmalıdır) | `TODO(takım): sahada doğrula` (Herelink alıcı failsafe çıkışını sahada ölçün) |
| `FS_OPTIONS` | `0` | GCS/RC failsafe ek bayrakları (ör. pilot müdahalesiz kurtarma vb.) | `TODO(takım): sahada doğrula` |

### 2.2 GUIDED Mod Hız Komutu Zaman Aşımı (`SET_POSITION_TARGET_LOCAL_NED`)

Gökay İHA `GUIDED` modunda Pixhawk 6C'ye `SET_POSITION_TARGET_LOCAL_NED` hız vektörü (`vx, vy, vz, yaw_rate`) gönderir.
- **ArduCopter yerleşik davranışı:** ArduCopter dokümantasyonuna göre `GUIDED` modunda harici hız/ivme set-point akışı yaklaşık **3 saniye** kesilirse otopilot hızı sıfırlayıp konum tutma (hover/loiter) durumuna düşer (`GUID_TIMEOUT` bazı sürümlerde yapılandırılabilir, varsayılan ~`3.0 s`).
- `GUID_OPTIONS` ve `GUID_TIMEOUT` parametrelerinin kurulu ArduCopter firmware sürümündeki varlığı ve değeri sahada kontrol edilmelidir:
  - `GUID_TIMEOUT`: `1.0` – `3.0` s (`mavlink_proc` 200 ms katmanının arkasında son donanım yedeklemesi olarak) — `TODO(takım): sahada doğrula`
  - `GUID_OPTIONS`: `0` (standart GUIDED davranışı) — `TODO(takım): sahada doğrula`

### 2.3 12S LiPo Batarya Failsafe (`150A PDB` / Güç Modülü)

Gökay kodundaki (`config/settings.py`) yazılım eşikleri:
- `BATTERY_WARN_VOLTAGE_V = 43.2 V` (12S × 3.60 V/hücre)
- `BATTERY_CRITICAL_VOLTAGE_V = 41.4 V` (12S × 3.45 V/hücre)

ArduCopter tarafında paralel donanım koruması:

| Parametre | Önerilen Değer | Açıklama | Durum |
| :--- | :---: | :--- | :--- |
| `BATT_MONITOR` | `4` (Analog V+I) veya DroneCAN | 150A Hall Effect / CAN güç modülü tipine göre | `TODO(takım): sahada doğrula` (Kullanılan güç modülü protokolünü ve `BATT_VOLT_MULT` / `BATT_AMP_PERVLT` kalibrasyonunu doğrulayın) |
| `BATT_LOW_VOLT` | `43.2` | Düşük batarya uyarı voltajı (V) | `TODO(takım): sahada doğrula` (28 kg kalkış yükü altında voltaj çökmesi test edilmeli) |
| `BATT_CRT_VOLT` | `41.4` | Kritik batarya voltajı (V) | `TODO(takım): sahada doğrula` |
| `BATT_FS_LOW_ACT` | `2` (`RTL`) | Düşük bataryada otomatik eve dönüş | `TODO(takım): sahada doğrula` |
| `BATT_FS_CRT_ACT` | `1` (`Land`) | Kritik bataryada derhal iniş | `TODO(takım): sahada doğrula` |
| `BATT_LOW_TIMER` | `5`–`10` s | Anlık gaz piklerinde yanlış tetiklenmeyi önleyen süzme süresi | `TODO(takım): sahada doğrula` |
| `BATT_LOW_MAH` / `BATT_CRT_MAH` | Kapasitenin `%20` / `%10` kalanı | Kullanılan 12S pilin gerçek mAh kapasitesine göre | `TODO(takım): sahada doğrula` (Takımın kullanacağı 12S batarya mAh değeri kesinleşince hesaplanacak) |

### 2.4 Geofence (Sanal Çit) Parametreleri

Gökay yazılımındaki (`config/settings.py`) zarf sınırları:
- `GEOFENCE_MAX_RADIUS_M = 120.0 m`
- `GEOFENCE_MAX_ALT_AGL_M = 45.0 m`

ArduCopter donanım Geofence eşleşmesi:

| Parametre | Önerilen Değer | Açıklama | Durum |
| :--- | :---: | :--- | :--- |
| `FENCE_ENABLE` | `1` | Geofence aktif | `TODO(takım): sahada doğrula` |
| `FENCE_TYPE` | `3` (veya `7` = AltMax + Circle + Polygon) | En az Silindir + Maksimum İrtifa (`1 + 2 = 3`) | `TODO(takım): sahada doğrula` (Yarışma sahası çokgen sınırı gerekiyorsa `7` yapın) |
| `FENCE_ACTION` | `1` (`RTL or Land`) | Sınır ihlalinde otomatik RTL / iniş | `TODO(takım): sahada doğrula` |
| `FENCE_ALT_MAX` | `45.0` | Maksimum irtifa sınırı (m); yarışma alanı kuralına göre ayarlanır | `TODO(takım): sahada doğrula` |
| `FENCE_RADIUS` | `120.0` | Kalkış noktası merkezli yarıçap (m) | `TODO(takım): sahada doğrula` |
| `FENCE_MARGIN` | `3.0`–`5.0` | Sınır öncesi yavaşlama payı (m) | `TODO(takım): sahada doğrula` |

### 2.5 WGM46-A Kepçe Servo Güvenli Varsayılanı (`AUX / SERVO9`)

| Parametre | Önerilen Değer | Açıklama | Durum |
| :--- | :---: | :--- | :--- |
| `SERVO9_FUNCTION` | `0` (Disabled / MAVLink passthrough) | `MAV_CMD_DO_SET_SERVO` ile kontrol için | `TODO(takım): sahada doğrula` (Gerçek kepçe sinyal kablosunun takılı olduğu çıkış kanalını teyit edin) |
| `SERVO9_MIN` | `1100` | Kepçe kilitli PWM | `TODO(takım): sahada doğrula` |
| `SERVO9_MAX` | `1900` | Kepçe açık PWM | `TODO(takım): sahada doğrula` |
| `SERVO9_TRIM` | `1100` | Güç açılışında ve failsafe anında kilitli varsayılan PWM | `TODO(takım): sahada doğrula` |

---

## 3. Saha Doğrulama Prosedürü (Pervanesiz)

1. `TODO(takım): sahada doğrula` — Parametreler Pixhawk 6C'ye yüklendikten sonra pervanesiz bench ortamında `mavlink_proc` kapatılarak `FS_GCS_*` ve `GUIDED` timeout tepkisi Mission Planner/QGC HUD üzerinden gözlenmelidir.
2. `TODO(takım): sahada doğrula` — Herelink kumandası kapatılarak `FS_THR_ENABLE` tetiklenmesi ve `SERVO9` çıkışının `1100 PWM`'de kilitli kaldığı multimetre/servo-tester ile doğrulanmalıdır.
