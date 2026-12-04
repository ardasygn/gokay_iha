# GÖKAY İHA — İKA Alt Sistemi Gereksinimleri ve Mimari İskelet

> **Durum Notu:** Takım girdisi doğrultusunda (`<<şuanlık ika iptal olabilir. yapı dosyalarını boş bırak birşey yazma>>`), İKA alt görevi **geçici olarak askıya alınmıştır / iptal edilme ihtimali vardır**. Bu nedenle depoda **`ika/` paketi veya herhangi bir İKA kontrol kodu oluşturulmamıştır**. Bu belge yalnızca takımın görev kapsamını netleştirmesi ve ileride İKA alt sisteminin devreye alınması durumunda başvurulacak tasarım iskeletini kayıt altına almak amacıyla hazırlanmıştır.

---

## 1. Mevcut Sistemde İKA ile İlgili Bilinenler ve Sınırlar

Mevcut İHA otonomi yazılımında yer alan tek İKA teması **taşıma ve ayrılma** tarafındadır:
- Taşıyıcı İHA (`config/settings.py`): `28 kg MTOW` ana taşıyıcı + `8 kg 4x4 İKA` hedef konfigürasyonu not edilmiştir (fiziksel doğrulama gereklidir).
- Yük Bırakma Fazı (`control/mission_fsm.py` — `MissionPhase.RELEASE_IKA`): `WGM46-A` servo mekanizması (`1100 PWM` kilitli, `1900 PWM` açık), 5 fiziksel kriter (`centroid_altitude_agl_m <= 0.35 m`, `hypot(roll, pitch) <= 8.0°`, `|vz| <= 0.20 m/s`, `servo_readback_pwm >= 1800`, `payload_separated == True`) ve `600 ms` tek-denemelik kilit mekanizması halihazırda mevcuttur.
- İHA yerden ayrılma kontrolünü doğruladıktan sonra `RETURN_TO_HOME` fazına geçer; İKA'nın bırakılma **sonrası** kara görevi tanımlı değildir.

---

## 2. Takımın Yanıtlaması Gereken Açık Sorular (`TODO(takım):`)

İKA alt görevi yeniden aktif edilirse aşağıdaki kararların kod yazılmadan önce kesinleştirilmesi gerekir:

1. **`TODO(takım):` Görev Durumu ve Şartname Kapsamı** — İKA alt görevi TEKNOFEST `Uluslararası İHA Serbest Görev` sunumunda yer alacak mı, yoksa tamamen çıkarılacak mı?
2. **`TODO(takım):` Görev Hedefi, Mesafe ve Süre** — İKA İHA'dan ayrıldıktan sonra ne yapacak (belirli koordinata otonom sürüş, görsel hedefe yönelim, alan taraması, bekleme)? Hedef mesafe (m) ve görev süresi (sn) nedir?
3. **`TODO(takım):` Şasi Kinematiği ve Kütle Doğrulaması** — Mevcut nottaki `8 kg 4x4` mimarisi geçerli mi? Sürüş tipi 4x4 diferansiyel (skid-steer) mi, Ackermann mı? Dingil açıklığı ve maksimum hız (`m/s`) nedir?
4. **`TODO(takım):` Görev Bilgisayarı / Mikrodenetleyici** — İKA üzerinde ayrı bir Raspberry Pi / Jetson / STM32 / Pixhawk mı bulunacak? Mevcut sürücü kartları (ESC/H-köprü PWM, CAN, UART, SBUS) nelerdir?
5. **`TODO(takım):` Ayrılma Algılama ve Uyanma Tetiği** — İKA İHA'dan ayrıldığını nasıl anlayacak (mekanik limit switch, foto-kesici, IR/ToF taban mesafesi, yoksa İHA'dan gelen kablosuz `RELEASE_CONFIRMED` mesajı)? Bırakma anında motorların erken dönmesini önleyen fiziksel/yazılımsal kilit (interlock) nasıl sağlanacak?
6. **`TODO(takım):` Haberleşme Kanalı ve Protokolü** — İKA–İHA veya İKA–YKI (GCS) arasında hangi radyo/frekans bandı kullanılacak (Wi-Fi/ZeroMQ, MAVLink telemetri radyo, LoRa, ELRS/SBUS)? Menzil ve paket kaybı gereksinimleri nelerdir?
7. **`TODO(takım):` İKA Acil Durdurma (E-Stop) ve Güvenlik** — YKI'den tek tuşla donanımsal/yazılımsal E-Stop gerekecek mi? Bağlantı koptuğunda kaç milisaniyede duracak (İHA tarafındaki `200 ms` watchdog benzeri eşik)?
8. **`TODO(takım):` İKA Güç Bütçesi ve Batarya Failsafe** — Hücre sayısı (ör. 3S/4S/6S LiPo), minimum kesme voltajı ve düşük voltaj davranışı nedir?

---

## 3. Önerilen İleriki Mimari İskelet (Yalnızca Tasarım Referansı)

> **Not:** Aşağıdaki modüller şu an depoda **mevcut değildir** ve yalnızca İKA görevi onaylandığında referans alınması için önerilmiştir.

### 3.1 Önerilen Modül Yerleşimi
| Önerilen Dosya | Sorumluluk | Durum |
|---|---|---|
| `ika/state_machine.py` | Bırakma sonrası İKA görev durum makinesi ve zaman aşımları | Oluşturulmadı (`TODO(takım):`) |
| `ika/drive_interface.py` | Kinematik soyutlama (`DriveCommand` -> skid-steer / PWM / MAVLink çıkışı) | Oluşturulmadı (`TODO(takım):`) |
| `ika/comms_bridge.py` | İHA / YKI telemetri köprüsü ve E-Stop dinleyicisi | Oluşturulmadı (`TODO(takım):`) |
| `ika/safety.py` | İKA yerel `200 ms` watchdog, eğim devrilme koruması ve ayrılma kilidi | Oluşturulmadı (`TODO(takım):`) |

### 3.2 Bırakma Sonrası Önerilen Durum Makinesi

```mermaid
stateDiagram-v2
    [*] --> DOCKED: "İHA altında kilitli (motorlar devre dışı)"
    DOCKED --> RELEASE_DETECTED: "Ayrılma doğrulandı (switch + İHA RELEASE_IKA tamam)"
    RELEASE_DETECTED --> SELF_CHECK: "İniş sarsıntısı sönümlendi / eğim güvenli"
    SELF_CHECK --> DRIVE_MISSION: "Görev onayı ve sensör sağlığı OK"
    SELF_CHECK --> ESTOP_HOLD: "Donanım/eğim hatası"
    DRIVE_MISSION --> GOAL_REACHED: "Hedef mesafe/koordinat tamamlandı"
    DRIVE_MISSION --> ESTOP_HOLD: "Watchdog 200ms / Engel / E-Stop"
    ESTOP_HOLD --> [*]
    GOAL_REACHED --> [*]
```

### 3.3 Önerilen Sürüş Arayüzü Sözleşmesi
İleride `ika/drive_interface.py` yazıldığında İHA tarafındaki `FinalFlightCommandMsg` yapısına paralel, MsgPack serileştirmeli (`schema_v = 1`, `pickle` yok) bir komut sözleşmesi önerilir:
- `v_linear_ms` (`float`): İleri doğrusal hız (`m/s`), `ESTOP_HOLD` durumunda zorunlu `0.0`.
- `w_angular_rads` (`float`): Açısal dönüş hızı (`rad/s`), `ESTOP_HOLD` durumunda zorunlu `0.0`.
- `estop` (`bool`): Donanımsal/yazılımsal acil durdurma bayrağı; `True` iken motor PWM nötr/fren pozisyonuna zorlanır.
- `timestamp_ms` (`float`): Bayat veri reddi (`LatestStore` / `max_age_ms`) için kaynak zaman damgası.

### 3.4 İHA–İKA Haberleşmesinde `ZmqBus` vs `MAVLink` Karşılaştırması

| Kriter | `ZmqBus` (MsgPack + TCP/Radio IP) | MAVLink 2.0 (Rover/Companion Telemetri) |
|---|---|---|
| **Mevcut KOD ile Uyum** | İHA'nın `core/zmq_bus.py` ve `core/messages.py` (`schema_v`, `CONFLATE=1`) yapısıyla birebir aynı modeldir. | YKI (`mavlink/gcs_gateway.py`) ve Pixhawk/ArduRover ekosistemiyle doğrudan çalışır. |
| **Ağ Gereksinimi** | IP ağı (Wi-Fi / mesh modem / Ethernet) ister; yüksek bant genişliği sunar. | Seri/RFD900/SiK/ELRS telemetri hatlarında çok düşük bant genişliğiyle çalışır. |
| **Gecikme & Kuyruk Yönetimi** | `ZMQ_CONFLATE=1` ile bayat hız komutunu düşürür, olayları kayıpsız taşır. | `HEARTBEAT` ve `STATUSTEXT` hazır protokol sunar; özel mesajlar için ek dialect gerekir. |
| **Öneri (`TODO(takım):`)** | İKA üzerinde Linux görev bilgisayarı + IP radyo varsa birincil veri yolu. | İKA doğrudan Pixhawk/ArduRover veya dar bant seri radyo ile yönetilecekse birincil kontrol yolu. |
