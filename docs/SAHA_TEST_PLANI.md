# GÖKAY İHA TAKIMI — Kademeli Saha Test ve Doğrulama Planı

Bu doküman; **28 kg MTOW Ana Taşıyıcı İHA** ve **Raspberry Pi 4 + Pixhawk 6C** donanımının masaüstü doğrulamasından tam görev uçuşuna kadar izlenecek **5 kademeli** saha test prosedürünü tanımlar.

> **Önemli Kural:** Bir kademedeki TÜM geçme kriterleri sağlanmadan ve kara kutu (`scripts/flight_report.py`) + otopilot logları incelenmeden bir sonraki kademeye geçilmez. Donanım ve saha ölçümlerine bağlı boşluklar `TODO(takım):` ile işaretlenmiştir.

---

## Ortak Ön Koşullar (Her Kademe Öncesi)

1. `python -B -m unittest discover -s tests -v` komutu hatasız (`OK`) geçmelidir.
2. Raspberry Pi 4 üzerinde `bash scripts/run_rpi_benchmark.sh` çalıştırılmış, `achieved_hz >= 27.0 Hz`, `jitter_p95_ms < 5.0 ms`, `vcgencmd get_throttled == 0x0` ve SoC `< 75.0 °C` doğrulanmış olmalıdır (`TODO(takım): RPi üzerinde çalıştır`).
3. [ARDUPILOT_FAILSAFE_PARAMETRELERI.md](ARDUPILOT_FAILSAFE_PARAMETRELERI.md) içindeki parametreler Pixhawk 6C'ye yüklenmiş ve `TODO(takım):` alanları sahada doğrulanmış olmalıdır.
4. Güvenlik pilotu Herelink kumandasında acil müdahale anahtarını (`LOITER` / `ALT_HOLD` / `RTL`) el altında hazır tutmalıdır.

---

## Kademe (a) — Pervanesiz Bench (Props-Off)

### Amaç
Motor pervaneleri tamamen sökülü haldeyken görev bilgisayarı (RPi 4), Pixhawk 6C, sensörler, WGM46-A kepçe servosu ve çift katmanlı Watchdog / `mavlink_proc` güvenlik zincirinin fiziksel kablolama üzerinde doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] Tüm 4x Hobbywing X8 motorundaki pervaneler fiziksel olarak sökülmüş ve vidalar kontrol edilmiş.
- [ ] 12S batarya / güç kaynağı akım sınırlaması ve acil güç kesici (kill switch) hazır.
- [ ] WGM46-A kepçe mekanizması boşta, servo kolu `1100 PWM` kilit konumunda.
- [ ] `TODO(takım):` Pixhawk 6C <-> RPi 4 UART/USB portu (`/dev/ttyAMA0` veya `/dev/ttyACM0`, baud `921600`) bağlandı ve `discover_pixhawk_ports()` ile doğrulandı.

### Uygulanacak Testler ve Geçme Kriterleri
1. `python scripts/hardware_bench_verify.py --port <PORT> --mode multiprocess --test-cable-pull --report-out storage/logs/bench_verify.md` çalıştırılır.
2. **Geçme Kriterleri:**
   - MAVLink `TIMESYNC` RTT `count >= 10` ve `P95 < 15 ms` (`TODO(takım):` fiziksel UART RTT değerini kaydet).
   - Tüm sensör akışları (`HEARTBEAT`, GPS, 24 GHz Radar, LiDAR, ESC, `SYS_STATUS`) alınıyor.
   - RPi `flight_core_proc` durdurulduğunda / kablo çekildiğinde **≤ 250 ms** içinde `watchdog_proc` + `mavlink_proc` `LOITER` + `1100 PWM` güvenli moda geçer.
   - `SERVO9` geri bildirimi varsayılan ve acil durumda `1100 PWM` (±20 PWM) kalır; `RELEASE_IKA` şartları sağlanmadan asla `1900 PWM`'e geçmez.
   - `TODO(takım):` Herelink RC kapatma (`FS_THR_ENABLE`) ve RPi güç kesme (`FS_GCS_ENABLE`) testlerinde Pixhawk donanım failsafe'i QGC/Mission Planner'da doğrulanır.

### Kaydedilecek Log ve Video
- `storage/logs/bench_verify.md` + `gokay_multiprocess.db` + `scripts/flight_report.py` çıktısı.
- WGM46-A servo kolu ve Pixhawk LED/QGC ekranını gösteren bench videosu.

---

## Kademe (b) — Bağlı (Tethered) Hover

### Amaç
Pervaneler takılı halde, İHA emniyet halatı (tether) ile sınırlı bir alanda ilk kez yerden kesilip ağırlık merkezi, titreşim, PID tepkisi, 12S voltaj düşümü ve manuel/otonom mod geçişinin doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] Pervane yönleri, somun torkları ve motor dönüş yönleri kontrol edildi (`TODO(takım):` motor sırası 1-4 doğrulandı).
- [ ] Emniyet halatı (tether) maksimum yükselme (`~2.0 m`) ve yatay hareketi sınırlayacak biçimde şasiye güvenli bağlandı; halatın pervanelere dolanma riski yok.
- [ ] Test sahası en az `15 m` yarıçapında insansız ve engelsiz güvenlik şeridiyle çevrili.
- [ ] Güvenlik pilotu göz temasında ve `ALT_HOLD` / `LOITER` devralma modunda hazır.

### İptal (Abort) Kriterleri
- Aşırı titreşim (ArduPilot EKF/IMU clipping veya kontrolsüz salınım).
- 12S voltajın hover'da `43.2 V` altına ani çökmesi veya ESC aşırı akım/ısınma uyarısı.
- Halat gerilmesi veya herhangi bir komut gecikmesi/sapması.

### Geçme Kriterleri
- [ ] En az `60 s` kararlı `LOITER` hover; konum sapması `< 1.0 m`, pitch/roll `< 8°`.
- [ ] `GUIDED` modunda küçük adım komutlarına (`0.5 m/s`) kararlı tepki ve sıfır hız komutunda durma.
- [ ] RPi 4 SoC sıcaklığı `< 75.0 °C`, `vcgencmd get_throttled == 0x0`, `FlightCore` aktif `achieved_hz >= 27.0 Hz`.
- [ ] `TODO(takım):` Hover gaz yüzdesi (`%`) ve akım çekişi (A) kaydedildi (`TODO(takım):` 28 kg konfigürasyonunda ölç).

### Kaydedilecek Log ve Video
- SQLite kara kutu (`storage/logs/*.db`) + `scripts/flight_report.py` raporu.
- ArduPilot DataFlash `.bin` logu (EKF, VIBE, BAT, RCOU).
- Geniş açı yer kamerası videosu + GCS ekran kaydı.

---

## Kademe (c) — Serbest Hover ve RTL

### Amaç
Bağsız açık alanda kalkış, kısa rota (`CRUISE_TO_TARGET`), 24 GHz Radar + LiDAR + RTK GPS füzyonu ve `RTL` / otomatik iniş (`PRECISION_LANDING` -> `COMPLETED`) zincirinin doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] Kademe (b) loglarında IMU clipping, batarya voltaj çökmesi veya `WATCHDOG_TIMEOUT` anomalisi bulunmadığı onaylandı.
- [ ] Geofence (`FENCE_RADIUS = 120 m`, `FENCE_ALT_MAX = 45 m` — veya yarışma sahası limiti `TODO(takım): sahada doğrula`) aktif.
- [ ] RTK GPS 3D Fix / `HDOP <= 1.5` doğrulandı.
- [ ] Gözlemci (spotter) + yangın tüpü + ilk yardım çantası sahada hazır.

### İptal (Abort) Kriterleri
- Pilot kumandasında beklenmeyen gecikme, GPS glitch/EKF variance yükselmesi, veya `MAVLINK_LINK_LOST`.
- Rüzgar hızının İHA güvenli zarfını aşması (`TODO(takım):` İHA azami rüzgar limiti).

### Geçme Kriterleri
- [ ] `TAKEOFF -> CRUISE_TO_TARGET -> RETURN_TO_HOME -> PRECISION_LANDING -> COMPLETED` geçişleri hatasız tamamlanır.
- [ ] `RTL` komutundan sonra HOME noktasına yatay sapma `< 1.5 m` içinde otonom dönüş ve güvenli teker koyma.
- [ ] Pilot müdahale (`PILOT` öncelik 100) testi: pilot çubuğa dokunduğu anda anlık devralma.
- [ ] Uçuş sonunda `scripts/flight_report.py` içinde istenmeyen `CRITICAL` güvenlik olayı `0`.

### Kaydedilecek Log ve Video
- SQLite kara kutu `.db` + `scripts/flight_report.py` + `scripts/explain_flight_decisions.py` çıktısı.
- ArduPilot `.bin` + FPV RTSP kaydı + saha videosu.

---

## Kademe (d) — Yüksüz Bırakma (WGM46-A Mekanizma Doğrulama)

### Amaç
İKA takılı değilken (veya eşit boyutlu/yumuşak dummy yükle) `TARGET_VERIFY -> DESCEND_AND_ALIGN -> RELEASE_IKA` akışının, 5 şartlı bırakma onayının (`alt <= 0.35 m`, `|vz| <= 0.20 m/s`, `tilt <= 8°`, `servo == 1900 PWM`, ayrılma onayı) ve tek-denemelik kilidin sahada doğrulanması.

### Güvenlik Kontrol Listesi
- [ ] İniş/bırakma noktası görsel hedefi (ArUco / pist / termal işaretçi) yere sabitlendi.
- [ ] Yüksek irtifa (`> 0.35 m`) sahte bırakma kilidi Kademe (a)'da doğrulanmış durumda.
- [ ] İniş alanı çevresinde en az `10 m` güvenlik çemberi boş.

### İptal (Abort) Kriterleri
- Hedef üzerinde yatay salınım (`> 0.5 m`) veya sert alçalma (`|vz| > 0.5 m/s` yere `1 m` kala).
- `SafetyInterlock` beklenmeyen ret/açma davranışı.

### Geçme Kriterleri
- [ ] `TargetVerifier` 3 ardışık karede hedefi doğrular (`TARGET_VERIFIED`).
- [ ] Drone `0.35 m` altına kontrollü inip yatay hata `<= 0.18 m` içine oturduğunda kepçe `1900 PWM`'e açılır.
- [ ] Açılma sonrası `RETURN_TO_HOME` fazında kepçe tekrar `1100 PWM` kilitlenir ve ikinci deneme engellenir.

### Kaydedilecek Log ve Video
- SQLite kara kutu `.db` (`decision_audit` ve `final_commands` tablolarında `claw_open_approved=1` ve `claw_pwm=1900` kanıtı).
- Aşağı bakan FPV kamera kaydı + yakın çekim kepçe videosu.

---

## Kademe (e) — İKA ile Bırakma (Tam Entegre Görev)

> **Durum:** `TODO(takım): İKA görevi askıda / iptal olabilir.` İKA alt projesi kesinleştirildiğinde aşağıdaki maddeler doldurulup uygulanacaktır:

- [ ] `TODO(takım):` 8 kg İKA mekanik bağlama ve ağırlık merkezi (CoG) ölçümü (İKA takılıyken ve ayrıldıktan sonra trim dengesi).
- [ ] `TODO(takım):` İKA bırakma sonrası yük ayrılma switch / gerilim sensörü (`PixhawkBridge.confirm_payload_separated()`) saha doğrulaması.
- [ ] `TODO(takım):` İKA otonom sürüş başlangıç el sıkışması (`docs/IKA_GEREKSINIMLERI.md`) ve acil durdurma testi.
- [ ] `TODO(takım):` Uçtan uca tam görev (kalkış -> hedef tespiti -> alçalma -> İKA bırakma -> İKA görevi -> İHA RTL & iniş) kaydı.
