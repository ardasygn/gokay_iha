# GÖKAY İHA — GitHub Issue (#1–#20) Senkronizasyon ve Güncelleme Planı

> **Dayanak ve Kapsam:** Bu doküman, Faz 1 uzman denetimleri ve Faz 2 kesinleştirilmiş mimari karar kilidi (`ARCH_LOCK.md`) doğrultusunda `ardasygn/gokay_iha` deposundaki **20 açık GitHub Issue'sunun (`#1`–`#20`)** başlık, etiket, öncelik, milestone, bağımlılık ve ölçülebilir kabul kriterlerinin tekil güncellenme planını sunar.
>
> **Doğruluk ve Güvenlik İlkeleri:**
> - Tüm donanım hız, frekans, gecikme, sıcaklık ve throttling değerleri birer **garanti değil, Raspberry Pi 4 donanımı üzerinde ölçülerek doğrulanacak hedef (hardware-verifiable target)** olarak ifade edilmiştir.
> - Masaüstü `ctest` ve SITL/HIL doğrulamaları, gerçek donanım uçuşa elverişlilik (flight-worthiness) kapısından (`#19`) kesin olarak ayrılmıştır.
> - Faz 5 senkronizasyonunda hiçbir mevcut GitHub Issue kapatılmayacak; tüm düzeltmeler `gh issue edit` ile uygulanacaktır.

---

## 0. Faz 5 Gerçek GitHub Senkronizasyon Sonuç Tablosu (`ardasygn/gokay_iha`)

- **Uygulama Yöntemi:** UTF-8 (BOM'suz) gövde dosyaları (`issue_1.md`..`issue_20.md`) üzerinden `gh issue edit <N> --repo ardasygn/gokay_iha --title ... --body-file ... [--add-label ... --remove-label ...]`
- **Genel Sonuç:** **20 / 20 Güncellendi (`BAŞARILI`)** + **`PARÇA.docx` BOM Restorasyonu (`#1, #3, #4, #5, #8, #11, #12, #19, #20` yeniden senkronize edildi)** | **0 Başarısız** | **0 Kapatılan Issue** (tümü `OPEN`)

| Issue | Durum | Sonuç | Güncellenmiş GitHub Başlığı | Güncel GitHub Etiketleri | Milestone | Not / Hata Nedeni |
|---|---|---|---|---|---|---|
| **#1** | `OPEN` | **BAŞARILI** | `[P0] CMake Proje Iskeleti, C11/C++20 ABI, Saat Katmani ve Temel CI` | `P0-kritik`, `area:altyapi` | M1 | Başlık, gövde, `P1->P0` terfisi ve `PARÇA.docx` (`4× Quadcopter + 12S8P` config) işlendi |
| **#2** | `OPEN` | **BAŞARILI** | `[P0] Hibrit IPC (Triple Buffer/SPSC SHM + ZeroMQ), Zaman Senkronu ve 3D TF` | `P0-kritik`, `area:altyapi` | M1 | Başlık, gövde ve `P1->P0` terfisi işlendi |
| **#3** | `OPEN` | **BAŞARILI** | `[P1] IKA Referanslarinin Arsivlenmesi ve Moduler Faydali Yuk Arayuzu (IModuleProfile)` | `P1-onemli`, `area:nfc-moduler` | M1 | Başlık, gövde ve `PARÇA.docx` (`Mode3` Arazi Tohumlama BOM + `profile_id >= 4` YG Korozyon) işlendi |
| **#4** | `OPEN` | **BAŞARILI** | `[P1] Moduler Yuk Tanima (NFC / Konnektor ID) Soyutlamasi ve Mod Yoneticisi` | `P1-onemli`, `area:nfc-moduler`, `area:donanim` | M1 | Başlık, gövde, `+area:donanim` ve `PARÇA.docx` BOM kapısı işlendi |
| **#5** | `OPEN` | **BAŞARILI** | `[P0] Sartname Madde Esleme, Failsafe Kural Matrisi ve Pixhawk 6C .param Seti` | `P0-kritik`, `area:guvenlik` | M2 | Başlık, gövde ve `PARÇA.docx` (`4× Quad + 12S8P + XR 6S 30A BMS` uyarısı) işlendi |
| **#6** | `OPEN` | **BAŞARILI** | `[P0] Saf C11 Guvenlik Servisi (gokay_safetyd), HW Watchdog ve UART Tek-Yazici Tahkimi` | `P0-kritik`, `area:guvenlik` | M2 | Başlık ve gövde güncellendi (`0x04`/`0x0C`) |
| **#7** | `OPEN` | **BAŞARILI** | `[P0] C++20 Pixhawk 6C MAVLink v2 Koprusu ve Tek-Yazici Komut Iletimi` | `P0-kritik`, `area:donanim` | M2 | Başlık, gövde ve `P1->P0` terfisi işlendi |
| **#8** | `OPEN` | **BAŞARILI** | `[P1] C++20 Sensor Suruculari: Seri Altimetre/LiDAR, GPS, Optik Akis, Batarya ve ESC` | `P1-onemli`, `area:donanim` | M2 | Başlık, gövde (`0x05..0x08`) ve `4× Quad + 12S8P + FCHUB-12S V2` işlendi |
| **#9** | `OPEN` | **BAŞARILI** | `[P0] C++20 MissionFSM, SafetySupervisor, SensorHealth ve CommandArbiter` | `P0-kritik`, `area:otonomi` | M2 | Başlık, gövde ve `P1->P0` terfisi işlendi |
| **#10** | `OPEN` | **BAŞARILI** | `[P2] C++20 Arama Rotasi, Yanal Engel Kacinma, Pilot Override ve PD Hassas Inis` | `P2-iyilestirme`, `area:otonomi` | M2 | Başlık ve gövde güncellendi |
| **#11** | `OPEN` | **BAŞARILI** | `[P1] C++20 libcamerasrc + tee Kamera Yakalama, SHM Akisi ve ArUco Tespiti` | `P1-onemli`, `area:goruntu` | M3 | Başlık, gövde ve `PARÇA.docx` (`IMX708 + Rush Tank Solo`) işlendi |
| **#12** | `OPEN` | **BAŞARILI** | `[P1] C++20 NCNN (YOLO + Seyrek ROI Plaka) ve Kalman/IoU(MOSSE) Takip` | `P1-onemli`, `area:goruntu` | M3 | Başlık, gövde (`0x09`), `P0->P1` ve `PARÇA.docx` tutarlılığı işlendi |
| **#13** | `OPEN` | **BAŞARILI** | `[P1] Core 0 C++20 GStreamer (v4l2h264enc) Canli RTSP/HLS Yayin Kontrolcusu` | `P1-onemli`, `area:goruntu` | M3 | Başlık ve gövde güncellendi |
| **#14** | `OPEN` | **BAŞARILI** | `[P1] C++20 Core 0 SQLite3 Kara Kutu, YKI MAVLink ve RF UDP Koprusu` | `P1-onemli`, `area:donanim`, `area:gcs` | M3 | Başlık, gövde ve `+area:gcs` işlendi |
| **#15** | `OPEN` | **BAŞARILI** | `[P1] Core 0/1-2/3 Cekirdek Atamali Launcher, Systemd ve RPi Python Emekliligi` | `P1-onemli`, `area:altyapi` | M3 | Başlık ve gövde güncellendi |
| **#16** | `OPEN` | **BAŞARILI** | `[P1] YKI (.NET) Gercek Telemetri, Modul Gostergesi, HLS/LibVLC Video ve RF Duzeltmesi` | `P1-onemli`, `area:gcs` | M4 | Başlık ve gövde güncellendi |
| **#17** | `OPEN` | **BAŞARILI** | `[P1] YKI Ag Profilleri, DPAPI/SecureStorage ve Cevrimdisi Yarisma Haritasi` | `P1-onemli`, `area:gcs` | M4 | Gövde güncellendi |
| **#18** | `OPEN` | **BAŞARILI** | `[P1] GoogleTest FI-01..FI-14, SITL/HIL ve ARM64 Cross-Compile CI` | `P1-onemli`, `area:altyapi`, `area:guvenlik` | M4 | Başlık, gövde ve `+area:guvenlik` işlendi |
| **#19** | `OPEN` | **BAŞARILI** | `[P1] RPi 4 Donanim Benchmarki ve 4 Kademeli Saha Dogrulamasi` | `P1-onemli`, `area:guvenlik`, `area:donanim` | M4 | Başlık, gövde, `+area:guvenlik` ve `4× Quad + XR 6S 30A BMS + Matek MikroBEC` işlendi |
| **#20** | `OPEN` | **BAŞARILI** | `[P2] Dokumanlar, PDF Rehber ve Raporun Native Mimariyle Senkronu` | `P2-iyilestirme`, `area:dokuman` | M4 | Başlık, gövde ve `PARÇA.docx` restorasyon referansları işlendi |

---

## 1. Öncelik Yeniden Düzenlemesi, Bağımlılık Zincirleri ve Erken MVP Sınırı

### 1.1 Öncelik ve Etiket Düzenlemeleri (Çelişki #5 Çözümü)

Mevcut durumda kök bloklayıcılar (`#1`, `#2`) ve uçuş çekirdeği (`#7`, `#9`) `P1-onemli` iken, onlara bağımlı olan `#5`, `#6` ve M3 görüntü işleme `#12` `P0-kritik` etiketlidir. Bu **öncelik tersliğini** gidermek ve Erken MVP'yi korumak için:

| Issue | Mevcut Öncelik | Önerilen Öncelik | Gerekçe |
|---|---|---|---|
| **#1** | `P1-onemli` | **`P0-kritik`** | Tüm C11/C++20 hedeflerinin, `shm_abi.h` ABI sınırının, `CLOCK_MONOTONIC_RAW` saat katmanının ve erken CI'ın kök bloklayıcısıdır. |
| **#2** | `P1-onemli` | **`P0-kritik`** | `#6 [P0]` (`gokay_safetyd`), `#7` (`pixhawk_mavlink`), `#8`, `#11`, `#14`'ün doğrudan bağımlı olduğu Hibrit IPC (`POSIX SHM` + `ZeroMQ`) omurgasıdır. |
| **#7** | `P1-onemli` | **`P0-kritik`** | Erken MVP uçuş çekirdeğinin tek-yazıcı Pixhawk 6C MAVLink v2 köprüsüdür; `#6` ile TELEM2 UART tahkimine doğrudan bağlıdır. |
| **#9** | `P1-onemli` | **`P0-kritik`** | Core 3 üzerinde `MissionFSM`, `SafetySupervisor` ve `CommandArbiter` karar çekirdeğidir; Erken MVP'nin zorunlu parçasıdır. |
| **#12** | `P0-kritik` | **`P1-onemli`** | M3 yarışma görüntü/takip çekirdeği için kritik olmakla birlikte, görüntüsüz Erken MVP uçuş çekirdeğini bloklamaması için M3 `P1-onemli` seviyesine hizalanır. |

### 1.2 Doğrulanmış Kritik Bağımlılık Zincirleri ve Paralel Hatlar

1. **Zincir A (Ana Güvenlik & Uçuş Yolu):** `#1 -> #2 -> #6 -> #9 -> #15 -> #19` *(ve paralel sensör/MAVLink kolu `#1 -> #2 -> #7 -> #8 -> #9 -> #15 -> #19`)*
2. **Zincir B (İKA Temizliği & Failsafe -> Güvenlik Servisi):** `#1 -> #3 -> #5 -> #6`
3. **Kaldırılan Kırılgan Blokajlar:**
   - `#9` (`MissionFSM` + `SafetySupervisor`) üzerindeki `#4` (donanım çipi BOM'da doğrulanmamış NFC okuyucu) blokajı kaldırılır; `#9` yalnızca `#3` (`IModuleProfile` soyutlaması) üzerinden ilerler.
   - `#14` (`SQLite/GCS/RF`) üzerindeki `#4` blokajı kaldırılıp `#3` ile değiştirilir.
   - Temel CMake/CTest + `.NET` build CI kurulumu `#18`'den `#1` (ve paralel `#17`) kapsamına çekilir; `#18` tam hata enjeksiyonu (`FI-01..FI-14`) ve ARM64 cross-compile CI olarak `#9`'a bağlanır (`#16` blokajı kaldırılır).
4. **Paralel YKİ (.NET) Hattı:**
   - `#17` (bağımsız) ve `#16` UI/protokol temizliği (sahte `14` uydu / `99.0` m LiDAR varsayılanlarının kaldırılması, `YawDeg` `65535` koruması, RF port/watchdog düzeltmesi, HLS/LibVLC oynatıcı kabuğu) M1–M3 ile **paralel** geliştirilir; `#16` yalnızca uçtan uca canlı video/kara kutu entegrasyon doğrulamasında `#13 + #14`'e bağlanır.

```mermaid
flowchart LR
    subgraph MVP["Erken MVP (Goruntusuz Guvenli Native Ucus Cekirdegi: CTest + SITL/HIL)"]
        I1["#1 [P0] CMake + shm_abi.h + Clock + Temel CI"]
        I2["#2 [P0] Hibrit IPC (TripleBuf/SPSC SHM + ZMQ) + Sync + 3D TF"]
        I3["#3 [P1] IKA Arsivleme + IModuleProfile"]
        I5["#5 [P0] Sartname + Failsafe Matrisi + .param"]
        I6["#6 [P0] Saf C11 gokay_safetyd + HW WDT + UART Tahkim"]
        I7["#7 [P0] C++20 Pixhawk MAVLink v2 + Tek-Yazici UART"]
        I8["#8 [P1] C++20 Sensor Suruculari (TFmini/GPS/Bat/ESC)"]
        I9["#9 [P0] C++20 MissionFSM + SafetySupervisor + Arbiter"]
        I1 --> I2
        I1 --> I3
        I3 --> I5
        I2 --> I6
        I5 --> I6
        I2 --> I7
        I2 --> I8
        I7 --> I8
        I3 --> I9
        I6 --> I9
        I7 --> I9
        I8 --> I9
    end

    subgraph M2EXT["M2 Ileri Otonomi & Donanim Mod"]
        I4["#4 [P1] Moduler Yuk Tanima (Mock + BOM Onayli NFC)"]
        I10["#10 [P2] Lawnmower + Yanal Kacinma + PD Inis"]
        I2 --> I4
        I3 --> I4
        I9 --> I10
    end

    subgraph M3["M3 Goruntu, Video, Kara Kutu & Launcher"]
        I11["#11 [P1] libcamerasrc + tee + shmsink + ArUco"]
        I12["#12 [P1] C++20 NCNN + Kalman/IoU(MOSSE) + Seyrek ROI"]
        I13["#13 [P1] Core 0 GStreamer v4l2h264enc RTSP"]
        I14["#14 [P1] Core 0 SQLite3 + GCS + RF Koprusu"]
        I15["#15 [P1] Core 0/1-2/3 Launcher + RPi Python Emekliligi"]
        I2 --> I11
        I11 --> I12
        I2 --> I12
        I11 --> I13
        I2 --> I14
        I3 --> I14
        I7 --> I14
        I6 --> I15
        I9 --> I15
        I12 --> I15
        I13 --> I15
        I14 --> I15
    end

    subgraph YKI["Paralel YKI (.NET)"]
        I17["#17 [P1] YKI Profiller + DPAPI + Cevrimdisi Harita"]
        I16["#16 [P1] YKI Telemetri + Modul UI + Video + RF"]
        I13 -. "E2E Video" .-> I16
        I14 -. "E2E Telemetri" .-> I16
    end

    subgraph M4["M4 Test/CI, RPi 4 Saha Dogrulama & Dokuman"]
        I18["#18 [P1] GTest FI-01..14 + ARM64 Cross-Compile CI"]
        I19["#19 [P1] RPi 4 Benchmark + Kademe a-d Saha Ucuslari"]
        I20["#20 [P2] Dokumanlar, PDF Rehber & Rapor Senkronu"]
        I9 --> I18
        I5 --> I19
        I15 --> I19
        I18 --> I19
        I19 --> I20
    end
```

### 1.3 Erken MVP Milestone Sınırı (Aşama A vs Aşama B)

- **Aşama A — Erken MVP (Görüntüsüz Güvenli Native Uçuş Çekirdeği, M1 + M2 Çekirdeği):**
  - **Kapsam:** `#1`, `#2`, `#3`, `#5`, `#6`, `#7`, `#8`, `#9`.
  - **Doğrulama Sınırı:** Kamera (`#11`), YOLO (`#12`), RTSP (`#13`) ve fiziksel NFC donanımı (`#4`) olmadan çalışır; `IModuleProfile` simüle/`NONE` profiliyle test edilir. Doğrulama yalnızca **masaüstü `ctest` (ASan/UBSan/TSan) + ArduPilot SITL / HIL loopback** üzerinde yapılır.
  - **Açık Sınır İlkesi:** Erken MVP testlerinin geçmesi yalnızca yazılım mantığı ve IPC/failsafe zamanlaması için masaüstü/SITL kanıtıdır; **gerçek donanım üzerinde uçuşa elverişliliği (flight-worthiness) kanıtlamaz**.
- **Aşama B — Donanım Bench + Görüntü/Video + YKİ + Saha Doğrulaması (M3 + M4):**
  - **Kapsam:** `#4` (BOM donanım onayı ile), `#10`, `#11`, `#12`, `#13`, `#14`, `#15`, `#16`, `#17`, `#18`, `#19`, `#20`.
  - **Gerçek Uçuş Kapısı:** `#19` kapsamında RPi 4 benchmark ölçümleri + Kademe (a) pervanesiz bench -> (b) ipli hover -> (c) serbest hover/RTL -> (d) modüler faydalı yük doğrulamaları tamamlanmadan saha uçuşu onayı verilmez.

---

## 2. Faz 5 `gh` Senkronizasyon Hazırlık Özeti Tablosu (`#1`–`#20`)

| # | Mevcut Başlık (Özet) | Önerilen Başlık (Özet) | Etiket Değişikliği | Milestone | Önerilen Bağımlılık | Erken MVP / Hat |
|---|---|---|---|---|---|---|
| **#1** | `[P1] CMake Proje Iskeleti, C++20/C11...` | `[P0] CMake Proje Iskeleti, C11/C++20 ABI, Saat ve Temel CI` | **`P1->P0`**, `area:altyapi` | M1 | Yok | **Erken MVP (Kök)** |
| **#2** | `[P1] POSIX SHM Haberlesme Katmani...` | `[P0] Hibrit IPC (TripleBuf/SPSC SHM + ZMQ), Sync ve 3D TF` | **`P1->P0`**, `area:altyapi` | M1 | `#1` | **Erken MVP** |
| **#3** | `[P1] IKA Sisteminin Kaldirilmasi...` | `[P1] IKA Arsivleme ve Moduler Faydali Yuk Arayuzu (IModuleProfile)` | `P1`, `area:nfc-moduler` | M1 | `#1` | **Erken MVP** |
| **#4** | `[P1] Drone Ustu NFC Modul Tarayici...` | `[P1] Moduler Yuk Tanima (NFC/ID) Soyutlamasi ve Mod Yoneticisi` | `P1`, `area:nfc-moduler`, `+area:donanim` | M1 | `#2, #3` | Donanım BOM kapılı |
| **#5** | `[P0] Sartname Madde Esleme, Failsafe...` | `[P0] Sartname Esleme, Failsafe Matrisi ve Pixhawk 6C .param Seti` | `P0`, `area:guvenlik` | M2 | `#3` | **Erken MVP** |
| **#6** | `[P0] Saf C Guvenlik Servisi...` | `[P0] Saf C11 gokay_safetyd, HW Watchdog ve UART Tek-Yazici` | `P0`, `area:guvenlik` | M2 | `#2, #5` | **Erken MVP** |
| **#7** | `[P1] C++ Pixhawk 6C MAVLink v2...` | `[P0] C++20 Pixhawk 6C MAVLink v2 ve Tek-Yazici Komut Koprusu` | **`P1->P0`**, `area:donanim` | M2 | `#2` *(+#6 UART)* | **Erken MVP** |
| **#8** | `[P1] Gercek Donanim Sensor Suruculari...` | `[P1] C++20 Sensor Suruculari: Seri Altimetre/LiDAR, GPS, Bat, ESC` | `P1`, `area:donanim` | M2 | **`#2`**, `#7` | **Erken MVP** |
| **#9** | `[P1] C++ Ucus Gorev Makinesi (FSM)...` | `[P0] C++20 MissionFSM, SafetySupervisor ve CommandArbiter` | **`P1->P0`**, `area:otonomi` | M2 | **`#3`**, `#6`, **`#7`**, `#8` *(-#4)* | **Erken MVP** |
| **#10** | `[P2] C++ Otonom Arama Rotasi...` | `[P2] C++20 Arama Rotasi, Yanal Kacinma, Pilot Override ve PD Inis` | `P2`, `area:otonomi` | M2 | `#9` | M2 Geliştirme |
| **#11** | `[P1] C++ Kamera, FLIR Lepton...` | `[P1] C++20 libcamerasrc + tee Kamera, SHM Akisi ve ArUco` | `P1`, `area:goruntu` | M3 | `#2` | M3 Kamera Kökü |
| **#12** | `[P0] C++ NCNN INT8 YOLOv8n + Plaka...` | `[P1] C++20 NCNN (YOLO + Seyrek ROI Plaka) ve Kalman/IoU(MOSSE)` | **`P0->P1`**, `area:goruntu` | M3 | **`#2`**, `#11` | M3 Görüntü |
| **#13** | `[P1] Linux Yerel Canli Video Yayini...` | `[P1] Core 0 GStreamer (v4l2h264enc) Canli RTSP Yayin Kontrolcusu` | `P1`, `area:goruntu` | M3 | `#11` | M3 Video |
| **#14** | `[P1] C++ SQLite3 Sinirli Kara Kutu...` | `[P1] C++20 Core 0 SQLite3 Kara Kutu, YKI MAVLink ve RF Koprusu` | `P1`, `area:donanim`, `+area:gcs` | M3 | `#2`, **`#3`**, `#7` *(-#4)* | M3 Core 0 |
| **#15** | `[P1] Core 0/1-2/3 Cekirdek Atamali...` | `[P1] Core 0/1-2/3 Launcher, Systemd ve RPi Python Emekliligi` | `P1`, `area:altyapi` | M3 | **`#6`**, `#9, #12, #13, #14` | M3 Entegrasyon |
| **#16** | `[P1] YKI (.NET) Gercek Telemetri...` | `[P1] YKI (.NET) Telemetri, Modul UI, HLS/LibVLC Video ve RF` | `P1`, `area:gcs` | M4 | Paralel *(E2E: `#13, #14`)* | **Paralel YKİ** |
| **#17** | `[P1] YKI Ag Profilleri, Yerel...` | `[P1] YKI Ag Profilleri, DPAPI/SecureStorage ve Cevrimdisi Harita` | `P1`, `area:gcs` | M4 | Yok *(Paralel)* | **Paralel YKİ** |
| **#18** | `[P1] GoogleTest Hata Enjeksiyonu...` | `[P1] GoogleTest FI-01..14, SITL/HIL ve ARM64 Cross-Compile CI` | `P1`, `area:altyapi`, `+area:guvenlik` | M4 | `#9` *(-#16)* | M4 Test & CI |
| **#19** | `[P1] Raspberry Pi 4 Benchmark...` | `[P1] RPi 4 Donanim Benchmarki ve 4 Kademeli Saha Dogrulamasi` | `P1`, `area:donanim`, `+area:guvenlik` | M4 | **`#5`**, `#15, #18` | M4 Saha Kapısı |
| **#20** | `[P2] Mimari Dokumanlar, PDF Rehber...` | `[P2] Dokumanlar, PDF Rehber ve Raporun Native Mimariyle Senkronu` | `P2`, `area:dokuman` | M4 | `#19` | M4 Doküman |

---

## 3. Issue Bazlı Detaylı Güncelleme Planı (`#1`–`#20`)

---

### Issue #1

- **Mevcut Durum:**
  - **Başlık:** `[P1] CMake Proje Iskeleti, C++20/C11 Ortak Veri Tipleri ve Saat Katmani`
  - **Etiketler:** `P1-onemli`, `area:altyapi` | **Milestone:** `M1: C/C++ Altyapi ve NFC Moduler Sistem` | **Branch:** `feat/cpp-cmake-types-clock`
  - **Bağımlılıklar:** `Yok (ilk adim olarak baslanabilir)`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. Kök bloklayıcı olmasına rağmen `P1-onemli` etiketli (öncelik tersliği).
  2. `cpp/include/gokay/types.hpp` tek başına Saf C11 `gokay_safetyd` (`#6`) için ABI-güvenli C11 başlığı sağlamaz (`c/include/gokay/shm_abi.h` + `shm_atomic_ops.h/.c` gerekir).
  3. Gövde `CLOCK_MONOTONIC` belirtiyor; `SAFETY_C_DAEMON_DESIGN.md` ve `ARCH_LOCK.md` Linux'ta `CLOCK_MONOTONIC_RAW` zorunlu kılar.
  4. C++/CTest + ARM64 toolchain temeli M4'e (`#18`) bırakıldığı için M1–M3 boyunca otomatik derleme koruması yoktur.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P0] CMake Proje Iskeleti, C11/C++20 ABI, Saat Katmani ve Temel CI`
  - **Yeni Etiketler:** `P0-kritik`, `area:altyapi`
  - **Milestone:** `M1: C/C++ Altyapi ve NFC Moduler Sistem` *(Erken MVP)*
  - **Yeni Bağımlılıklar:** `Yok (ilk adim olarak baslanabilir)`
  - **Branch:** `feat/cpp-cmake-types-clock`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - C11 (`-std=c11`) ve C++20 (`-std=c++20`) hedeflerini `-Wall -Wextra -Werror` ile kuran kök `CMakeLists.txt`, RPi 4 ARM64 cross-compile dosyası (`cmake/toolchains/aarch64-rpi4.cmake`, `-mcpu=cortex-a72 -mtune=cortex-a72`) ve GoogleTest entegrasyonu kurulacaktır.
  - Ortak ABI sınırı `c/include/gokay/shm_abi.h` (`<stdint.h>`, açık `_pad`, `#pragma pack(1)` yok, `alignas(8)`/`alignas(64)`) ve C11 atomik yardımcıları (`c/include/gokay/shm_atomic_ops.h`, `c/src/shm_atomic_ops.c`) tanımlanacaktır (`C11 _Atomic` C++ başlıklarına açılmaz).
  - Sabit boyutlu ortak tipler (`TelemetryFrame`, `DetectionFrame`, `ModuleIdentity`, `SafetyCommandFrame`, `GOKAY_MAX_ESC_CHANNELS = 8`, `kDefaultMotorCount = 4U` Quadcopter + `12S8P` Aspilsan `44.4V / 22.4Ah` sabitleri) ve Linux `CLOCK_MONOTONIC_RAW` (masaüstü Windows build için `steady_clock` soyutlamalı) saat katmanı yazılacaktır.
  - `.github/workflows/tests.yml` içine masaüstü CMake/CTest + temel ARM64 cross-compile kontrolü eklenecektir (mevcut Python test işleri korunarak).
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] `cmake -B build && cmake --build build` Linux (x86_64) ve ARM64 cross-compile (`aarch64-linux-gnu`) profillerinde 0 uyarı ve 0 hatayla derlenir.
  - [ ] Tüm `shm_abi.h` yapıları `sizeof`, `offsetof` ve `alignof` için `_Static_assert` (C11) ve `static_assert` (C++20) testlerinden `ctest` ile %100 geçer.
  - [ ] Zamanlayıcı testi 100 Hz / 200 Hz hedef periyotta `CLOCK_MONOTONIC_RAW` üzerinden geriye gitmeyen monotonik zaman damgası üretir ve temel CI iş akışı yeşil (`PASS`) geçer.

---

### Issue #2

- **Mevcut Durum:**
  - **Başlık:** `[P1] POSIX SHM Haberlesme Katmani, Zaman Senkronu ve 3D Koordinat Donusumu`
  - **Etiketler:** `P1-onemli`, `area:altyapi` | **Milestone:** `M1: C/C++ Altyapi ve NFC Moduler Sistem` | **Branch:** `feat/cpp-shm-bus-and-tf`
  - **Bağımlılıklar:** `Blocked by #1`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. `#6 [P0]`'ın doğrudan bağımlılığı iken `P1-onemli` etiketli.
  2. Gövde `SeqLock + CRC32` istiyor; ancak geleneksel non-atomic payload okuyan `SeqLock` C11/C++20 bellek modelinde **Data Race / Undefined Behavior (UB)** oluşturduğu için `ARCH_LOCK.md` ile yasaklanmıştır.
  3. `NATIVE_GECIS_REHBERI_origin.md` yalnızca ZeroMQ, `#2` yalnızca SHM anlatıyor; hibrit split (`docs/IPC_CONTRACT.md`) ve ZeroMQ kontrol/olay katmanı eksik.
  4. `STANDBY_5HZ` (`200 ms`) modunda 100–150 ms `SENSOR_MAX_AGE_MS` eşiklerinin sahte `stale` üretmesi hatası ve IMX219 FOV (`62.2° x 48.8°`) yerine IMX708 FOV (`66.0° x 41.0°`) güncellemesi eksik.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P0] Hibrit IPC (Triple Buffer/SPSC SHM + ZeroMQ), Zaman Senkronu ve 3D TF`
  - **Yeni Etiketler:** `P0-kritik`, `area:altyapi`
  - **Milestone:** `M1: C/C++ Altyapi ve NFC Moduler Sistem` *(Erken MVP)*
  - **Yeni Bağımlılıklar:** `Blocked by #1`
  - **Branch:** `feat/cpp-shm-bus-and-tf`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `docs/IPC_CONTRACT.md` sözleşmesine göre tekil taşıma sahipliği kurulacaktır:
    - **POSIX SHM (`/dev/shm/gokay_*`, 0 ZeroMQ):** Son-durum SPSC kanalları için **Wait-Free Triple Buffering** (3 slot + atomik `ctrl_state`), sıralı komut/override kanalları için **Lock-Free SPSC Ring Buffer** (`alignas(64)`, güç-of-2 kapasite), IEEE 802.3 CRC32, `schema_version = 1U`, `magic = 0x474B5931U`, `CLOCK_MONOTONIC_RAW`, `mlockall` + sayfa pre-faulting ve `gokay-preinit` açılış temizliği uygulanacaktır. `0x0C` `SHM_MAVLINK_HEARTBEAT` kanalı dahil edilecektir.
    - **ZeroMQ (`ipc:///run/gokay/*.sock`, Non-RT):** Kontrol düzlemi, `telemetry/safety_events` (`PUSH connect -> PULL bind`), `decision_audit`, kara kutu ve durum yayınları için ince C++20 sarmalayıcı (`ZMQ_DONTWAIT`) eklenecektir.
  - `time_sync.cpp` (`40 ms` skew penceresi, `STANDBY_5HZ` modunda `max(active_max_age_ms, 350 ms)` ölçeklemesi) ve `centroid_tf.cpp` (IMX708 `66.0° x 41.0°`, kalibre `K, D` Brown-Conrady distorsiyon düzeltmesi, `rot_rpy_deg`, `NaN`/`Inf` reddi) yazılacaktır.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] ThreadSanitizer (`TSan`) ile yürütülen eşzamanlı okuyucu/yazıcı stres testinde **0 data race**, **0 UB** ve **0 veri yırtılması** ile `ctest` geçer.
  - [ ] Bozuk CRC32, yanlış `magic`/`schema_version`, `NaN/Inf` koordinat veya zaman aşımına uğramış (`max_age_ms`) paketlerin %100 reddedildiği birim testlerle doğrulanır.
  - [ ] Linux hedefinde 10.000 paketlik SHM okuma/yazma testinde P95 gecikme `< 1.0 ms` hedeflenir ve çökme simülasyonu sonrası `/dev/shm` yeniden bağlanma testi geçer.

---

### Issue #3

- **Mevcut Durum:**
  - **Başlık:** `[P1] IKA Sisteminin Kaldirilmasi ve Moduler Gorev Arayuzu (IModuleProfile)`
  - **Etiketler:** `P1-onemli`, `area:nfc-moduler` | **Milestone:** `M1: C/C++ Altyapi ve NFC Moduler Sistem` | **Branch:** `refactor/remove-ika-module-interface`
  - **Bağımlılıklar:** `Blocked by #1`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. `PARÇA.docx` gerçekte 4 faydalı yük modülü tanımlamaktadır: Gaz Tespiti (`Mode1`), Zirai İlaçlama (`Mode2`), Belli Nitelikteki Arazilerin Tohumlanması (`Mode3` — `EMAX ES08MD II` servo, `Vishay TCST2103`/`ITR9606` optokuplör, `GX12-4` konnektör, `MCP1700-3302E` LDO, `12S->5V 3A` UBEC ile tam BOM'lu) ve Yüksek Gerilim Hattı Korozyon Uzaklaştırma (`profile_id >= 4`, halen BOM-boş / `UNVERIFIED`).
  2. İKA/WGM46-A kalıntıları yalnız `IKA_GEREKSINIMLERI.md` ve `SAHA_TEST_PLANI.md`'de değil; `SARTNAME_UYUM_TABLOSU.md`, `SAFETY_C_DAEMON_DESIGN.md` (`PHASE_RELEASE_IKA`), `MIMARI_VE_DIZIN_YAPISI.md` içinde de mevcuttur.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] IKA Referanslarinin Arsivlenmesi ve Moduler Faydali Yuk Arayuzu (IModuleProfile)`
  - **Yeni Etiketler:** `P1-onemli`, `area:nfc-moduler`
  - **Milestone:** `M1: C/C++ Altyapi ve NFC Moduler Sistem` *(Erken MVP)*
  - **Yeni Bağımlılıklar:** `Blocked by #1`
  - **Branch:** `refactor/remove-ika-module-interface`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `cpp/include/gokay/module_interface.hpp` içinde `ModuleMode` (`NONE`, `MODE1`, `MODE2`, `MODE3`, genişletilebilir `profile_id >= 4`) ve `IModuleProfile` (`SafeIdleProfile`, `GasDetectionProfile`, `AgriculturalSprayProfile`, `SeedingPayloadProfile` [Mode3], `CorrosionPayloadProfile` / `UtilityPayloadProfile` [profile_id >= 4]; izinli aktüatör maskesi, güvenli irtifa/eğim önkoşulları, `NONE` durumunda tam aktüatör kilidi) tanımlanacaktır.
  - `docs/IKA_GEREKSINIMLERI.md` arşivlenecek, `docs/MODULER_SISTEM_MIMARISI.md` oluşturulacak ve `PARÇA.docx` içindeki faydalı yük modülleriyle `mode1/2/3` + `profile_id >= 4` eşleme tablosu belgelenecektir.
  - Yeni `c/` ve `cpp/` kod tabanına `IKA` / `RELEASE_IKA` / `WGM46-A` sabitleri taşınmayacaktır.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] `c/` ve `cpp/` dizinlerinde `IKA`, `RELEASE_IKA` ve `WGM46` sembol sayısı `0` olur.
  - [ ] `ModuleMode::NONE` iken tüm faydalı yük aktüatör isteklerinin reddedildiği ve `ARMED` iken mod değişiminin yasaklandığı `ctest` ile doğrulanır.

---

### Issue #4

- **Mevcut Durum:**
  - **Başlık:** `[P1] Drone Ustu NFC Modul Tarayici ve Yazilim Modu Aktarimi (mode1/mode2/mode3)`
  - **Etiketler:** `P1-onemli`, `area:nfc-moduler` | **Milestone:** `M1: C/C++ Altyapi ve NFC Moduler Sistem` | **Branch:** `feat/cpp-nfc-module-scanner`
  - **Bağımlılıklar:** `Blocked by #3, Blocked by #2`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. `elektronik devre bilgi/PARÇA.docx`, `ee info.txt`, `sema1.png`, `sema2.png`, `gokay-uav yazılım rapor.docx` ve mevcut kodda **hiçbir NFC okuyucu çipi, veriyolu (I2C/SPI/UART) veya RPi 4 pinout'u bulunmamaktadır** (`create_issues.ps1` dışında `NFC` geçmiyor).
  2. `#9` ve `#14`'ü bloklaması nedeniyle donanım gecikmesi tüm M2–M3'ü durdurmaktadır.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] Moduler Yuk Tanima (NFC / Konnektor ID) Soyutlamasi ve Mod Yoneticisi`
  - **Yeni Etiketler:** `P1-onemli`, `area:nfc-moduler`, `area:donanim`
  - **Milestone:** `M1: C/C++ Altyapi ve NFC Moduler Sistem`
  - **Yeni Bağımlılıklar:** `Blocked by #2, Blocked by #3`
  - **Branch:** `feat/cpp-nfc-module-scanner`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `IModuleIdentityProvider` arayüzü ve `module_manager.cpp` yazılacak; masaüstü/SITL testleri için simülasyon/dosya/mock okuyucu ve donanım sürücü eklenti noktası ayrıştırılacaktır.
  - Ardışık okuma (`debounce`), boş/bozuk/tanımsız etikette `SAFE_IDLE` (`ModuleMode::NONE`) zorlaması, `ARMED` iken mod değişimi reddi ve sonucun `ModuleIdentity` (`0x0A`) SHM kanalıyla yayınlanması sağlanacaktır.
  - **Açık Donanım Kapısı:** Gerçek NFC okuyucu sürücüsü (ör. PN532 I2C/SPI veya `MODÜL BAĞLANTI KONNEKTÖRÜ` ID pinleri), donanım ekibi parça/bus/pinout bilgisini BOM'a ekleyene kadar `UNCONFIGURED_SAFE_NONE` döndürür; `#9` ve `#14`'ü bloklamaz.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] `test_nfc_modes` (`ctest`): `mode1`, `mode2`, `mode3`, boş etiket, bozuk NDEF verisi, hızlı kart çekme debounce'u ve `ARMED` sırasında profil değişimi reddi senaryolarının tamamından geçer.
  - [ ] Donanım sürücüsü etkinleştirilmeden önce `docs/MODULER_SISTEM_MIMARISI.md` içine seçilen NFC okuyucu modeli, bus adresi ve RPi 4 GPIO pinout'u işlenir.

---

### Issue #5

- **Mevcut Durum:**
  - **Başlık:** `[P0] Sartname Madde Esleme, Failsafe Kural Matrisi ve Pixhawk .param Seti`
  - **Etiketler:** `P0-kritik`, `area:guvenlik` | **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` | **Branch:** `hardening/sartname-failsafe-params`
  - **Bağımlılıklar:** `Blocked by #3`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. `PARÇA.docx` ve `ee info.txt` **4 aktif + 2 yedek Hobbywing X8 G2** (**Quadcopter**, `sema2.png` ile uyumlu), **12S8P Aspilsan INR18650A28** (`44.4 V nominal`, `50.4 V tam`, `22.4 Ah`), **Matek FCHUB-12S V2** PDB, **Matek MikroBEC (5V/12V)** (`1+1`) ve **`2× XR 6S 30A` BMS** (kritik `30 A` deşarj sınırı uyarısı) tanımlar; eski dokümanlar ile motor/güç uyumu düzeltilmelidir.
  2. `ARDUPILOT_FAILSAFE_PARAMETRELERI.md` bölüm 2.5'te WGM46-A İKA kepçesi (`SERVO9`) sabitlenmiştir; `#3` modüler faydalı yük kilidi ile güncellenmelidir.
  3. `SARTNAME_UYUM_TABLOSU.md` içindeki 13 `TODO(takım)` madde numarası takım onayı olmadan uydurulmamalı, resmi şartname PDF'inden alınmalıdır.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P0] Sartname Madde Esleme, Failsafe Kural Matrisi ve Pixhawk 6C .param Seti`
  - **Yeni Etiketler:** `P0-kritik`, `area:guvenlik`
  - **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` *(Erken MVP)*
  - **Yeni Bağımlılıklar:** `Blocked by #3`
  - **Branch:** `hardening/sartname-failsafe-params`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `docs/SARTNAME_UYUM_TABLOSU.md` içindeki `TODO(takım)` şartname numaraları doldurulacak, İKA satırı (`#13`) modüler faydalı yük tanıma/güvenlik maddesiyle değiştirilecektir.
  - Tek failsafe karar matrisi (RC kaybı — Boxer CC2500 + İHA RC alıcı, GCS kaybı, kritik batarya `<= 41.4V` dikey `LAND` vs düşük batarya `<= 43.2V` `RTL`, hakem motor kesme ve `XR 6S 30A` BMS deşarj bypass/güvenlik uyarısı) kesinleştirilecektir.
  - `config/ardupilot/gokay_failsafe.param` dosyası `FRAME_CLASS`/`FRAME_TYPE` (**4 aktif motorlu Quadcopter** BOM mutabakatına göre, `MAX_ESC_CHANNELS = 8` ABI rezervi korunarak), `12S8P` (`22400 mAh` / `44.4 V`–`50.4 V`) batarya sınırları, `FS_*`, `BATT_*`, `FENCE_*`, `GUID_TIMEOUT` ve modüler faydalı yük güvenli aktüatör varsayılanlarıyla (`PAYLOAD_ACTUATOR_SAFE`) versiyonlanacaktır.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] `docs/SARTNAME_UYUM_TABLOSU.md` içinde boş `TODO(takım)` madde numarası kalmaz ve tüm dosya referansları `c/` / `cpp/` yapısıyla uyumludur.
  - [ ] Otomatik doğrulama betiği/testi `config/ardupilot/gokay_failsafe.param` ile `docs/ARDUPILOT_FAILSAFE_PARAMETRELERI.md` arasındaki parametre adlarını ve değerlerini %100 eşleştirir (`ctest`/CI kontrolü).

---

### Issue #6

- **Mevcut Durum:**
  - **Başlık:** `[P0] Saf C Guvenlik Servisi (gokay_safetyd), Watchdog ve Donanim Kilidi`
  - **Etiketler:** `P0-kritik`, `area:guvenlik` | **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` | **Branch:** `feat/c-safety-daemon`
  - **Bağımlılıklar:** `Blocked by #2, Blocked by #5`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. **UART Tek-Yazıcı Tehlikesi:** `SAFETY_C_DAEMON_DESIGN.md` `gokay_safetyd`'nin TELEM2'ye doğrudan yazmasını isterken `#7` de aynı hatta yazar; eşzamanlı TX MAVLink paketlerini bozar.
  2. `SAFETY_C_DAEMON_DESIGN.md` içindeki `SeqLock` (UB riski) ve `WGM46-A` / `PHASE_RELEASE_IKA` sabitleri `ARCH_LOCK.md` ile çelişmektedir.
  3. ZeroMQ yasağı, `SCHED_FIFO priority = 80`, `mlockall` + stack prefaulting ve `SHM_MAVLINK_HEARTBEAT` (`0x0C`) izlemesi açıkça belirtilmelidir.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P0] Saf C11 Guvenlik Servisi (gokay_safetyd), HW Watchdog ve UART Tek-Yazici Tahkimi`
  - **Yeni Etiketler:** `P0-kritik`, `area:guvenlik`
  - **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` *(Erken MVP)*
  - **Yeni Bağımlılıklar:** `Blocked by #2, Blocked by #5`
  - **Branch:** `feat/c-safety-daemon`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `c/safety_daemon/gokay_safetyd.c` sistemdeki **tek Saf C11** hedefi (`-std=c11 -Wall -Wextra -Werror`) olarak yazılır: 0 dinamik bellek (`malloc`/`calloc`/`realloc`/`free` yok), 0 `libstdc++`, 0 `libzmq`, özyineleme/`goto` yok, `mlockall(MCL_CURRENT | MCL_FUTURE)` + stack prefaulting, Core 3 `SCHED_FIFO priority = 80`, `200 Hz` (`5 ms`) bounded döngü, `/dev/watchdog` tek sahipliği.
  - `#2`'deki `shm_abi.h` (`SHM_SAFETY_STATE` `0x01` + `SHM_MAVLINK_HEARTBEAT` `0x0C` + `SHM_EMERGENCY_OVERRIDE` `0x04`) üzerinden hem `flight_core` hem `pixhawk_mavlink` canlılığını izler; `PHASE_RELEASE_IKA` yerine modüler `payload_safety_ok_mask` / röle GPIO `LOW` kilidi uygular.
  - **UART Tahkim Protokolü (`/dev/ttyAMA0`):**
    - *Durum A (`flight_core` dondu, `pixhawk_mavlink` canlı):* Röle GPIO `LOW` + `SHM_EMERGENCY_OVERRIDE` ile `pixhawk_mavlink` üzerinden `LOITER + v=0` bastırılır.
    - *Durum B (`pixhawk_mavlink` dondu/çöktü):* Röle GPIO `LOW` + `mavlink_pid`'e `SIGKILL` + `kill(pid, 0) == -1 && errno == ESRCH` doğrulaması sonrası UART devralınıp statik `MAV_CMD_NAV_LOITER_UNLIM` paketi gönderilir.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Derlenmiş `gokay_safetyd` ELF üzerinde `nm` / `ldd` kontrolünde `malloc`, `calloc`, `realloc`, `free`, `libstdc++` ve `libzmq` sembolleri **0** adet bulunur (CI'da otomatik kontrol edilir).
  - [ ] `test_safety_daemon` (`ctest`): normal akış, SHM CRC32/magic bozulması, `flight_core` `SIGSTOP` (Durum A) ve `pixhawk_mavlink` `SIGSTOP`/`SIGKILL` (Durum B) testlerinde `<= 200 ms` hedef süre içinde faydalı yük kilidi (`LOW`) + `LOITER` tetiklenir.
  - [ ] Durum A ve Durum B geçiş testlerinde sanal PTY/UART hattında bozuk/yarım MAVLink v2 çerçevesi `0` olur.

---

### Issue #7

- **Mevcut Durum:**
  - **Başlık:** `[P1] C++ Pixhawk 6C MAVLink v2 Koprusu ve Guvenli Komut Iletimi`
  - **Etiketler:** `P1-onemli`, `area:donanim` | **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` | **Branch:** `feat/cpp-pixhawk-mavlink`
  - **Bağımlılıklar:** `Blocked by #2`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. Erken MVP uçuş çekirdeğinin zorunlu otopilot köprüsü iken `P1-onemli` kalmıştır.
  2. `#6` (`gokay_safetyd`) ile `/dev/ttyAMA0` tek-yazıcı sahipliği (`flock` + `TIOCEXCL` + `SHM_MAVLINK_HEARTBEAT`) sözleşmesi eksiktir.
  3. `drivers/pixhawk_bridge.py` sadece 8 satırlık re-export olduğu için gövde `control/pixhawk_bridge.py` tek referansını göstermelidir.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P0] C++20 Pixhawk 6C MAVLink v2 Koprusu ve Tek-Yazici Komut Iletimi`
  - **Yeni Etiketler:** `P0-kritik`, `area:donanim`
  - **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` *(Erken MVP)*
  - **Yeni Bağımlılıklar:** `Blocked by #2` *(UART tek-yazıcı protokolünde `#6` ile uyumlu)*
  - **Branch:** `feat/cpp-pixhawk-mavlink`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `cpp/src/comms/pixhawk_mavlink.cpp` C++20 ve resmi MAVLink `c_library_v2` (`ardupilotmega`) ile Core 3 üzerinde **`SCHED_FIFO priority = 65`** (`flight_core` `60`'tan yüksek) öncelikle çalışacaktır.
  - Seri (`/dev/ttyAMA0`, `921600`) üzerinde `flock(LOCK_EX | LOCK_NB)` + `ioctl(TIOCEXCL)` alır; `SHM_MAVLINK_HEARTBEAT` (`0x0C`) ile canlılığını `#6`'ya bildirir ve `SHM_EMERGENCY_OVERRIDE` (`0x04`) geldiğinde normal hız komutlarını ezerek `LOITER + v=0` basar.
  - `200 ms` öz-failsafe (SHM komut akışı kesilirse sıfır hız), `OBSTACLE_DISTANCE` sektör açılarının korunması, PDB sıcaklığı, güvenli `ARM` (varsayılan zorla-arm `21196` yok) ve yalnızca değişimde aktüatör komutu uygulanır.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] SITL/HIL UDP loopback testinde `HEARTBEAT`, `TIMESYNC` (`P95 RTT < 15 ms` hedefi), `RC_CHANNELS`, `GPS_RAW_INT` ve mod geçişleri 0 parse hatasıyla geçer.
  - [ ] `OBSTACLE_DISTANCE` birim testinde yan sektör mesafeleri sıfırlanmadan doğru dizinlere yazılır.
  - [ ] SHM komut akışı `> 200 ms` kesildiğinde köprünün kendi içinde sıfır hız + güvenli `LOITER` ürettiği `ctest` ile doğrulanır.

---

### Issue #8

- **Mevcut Durum:**
  - **Başlık:** `[P1] Gercek Donanim Sensor Suruculari: Radar UART, LiDAR, GPS, Batarya ve ESC`
  - **Etiketler:** `P1-onemli`, `area:donanim` | **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` | **Branch:** `feat/cpp-hardware-sensors`
  - **Bağımlılıklar:** `Blocked by #7`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. `NATIVE_GECIS_REHBERI_origin.md` Bölüm 4A sensörleri C isterken hedef mimari **C++20** olarak kilitlenmiştir.
  2. **BOM Uyuşmazlığı:** `PARÇA.docx` ve `ee info.txt` içinde 24 GHz radar ve 360° LiDAR yoktur; yerine `Benewake TFmini-S / TF02-Pro` (ki seri başlığı aynı `0x59 0x59`'dir) ve `HereFlow / PMW3901` optik akış vardır.
  3. `#2` SHM veri kanallarına (`0x05..0x08`) yazıldığı halde `#2` bağımlılıklarda eksiktir; `SHM_SENSOR_MOTORS_IMU` (`0x07`) BOM'daki **4 aktif + 2 yedek Hobbywing X8 G2 Quadcopter** (`kDefaultMotorCount = 4U`, `MAX_ESC_CHANNELS = 8` ABI rezervi) ve `12S8P` Aspilsan + `Matek FCHUB-12S V2` PDB telemetrisini desteklemelidir.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] C++20 Sensor Suruculari: Seri Altimetre/LiDAR, GPS, Optik Akis, Batarya ve ESC`
  - **Yeni Etiketler:** `P1-onemli`, `area:donanim`
  - **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` *(Erken MVP)*
  - **Yeni Bağımlılıklar:** `Blocked by #2, Blocked by #7`
  - **Branch:** `feat/cpp-hardware-sensors`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `cpp/src/sensors/rangefinder_uart.cpp` (`0x59 0x59` başlık senkronizasyonu, halka tampon kaydirma, checksum doğrulaması — TFmini-S/TF02-Pro birincil, opsiyonel 24 GHz radar uyumlu) ve `telemetry_sensors.cpp` (ZED-F9P / MAVLink `GPS_RAW_INT` GPS, HereFlow/PMW3901 optik akış, `12S8P` Aspilsan + `Matek FCHUB-12S V2` batarya/PDB ve `4` aktif motorlu Quadcopter / `MAX_ESC_CHANNELS = 8` ESC telemetrisi) C++20 ile yazılacaktır.
  - Tüm sensörler verilerini `#2` Wait-Free Triple Buffer SHM kanallarına `CLOCK_MONOTONIC_RAW` damgası ve CRC32 ile yazar.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Kaymış bayt, eksik paket ve bozuk checksum içeren sentetik UART akış testinde ayrıştırıcı `0` çökme ile yeniden senkronize olur (`ctest`).
  - [ ] `MAX_ESC_CHANNELS = 8` ile 4 ve 6 motorlu telemetri paketleri `simulation=true` ve `simulation=false` modlarında SHM'ye geçerli CRC32 ile yayınlanır.

---

### Issue #9

- **Mevcut Durum:**
  - **Başlık:** `[P1] C++ Ucus Gorev Makinesi (FSM), SafetySupervisor ve Komut Hakemi (Arbiter)`
  - **Etiketler:** `P1-onemli`, `area:otonomi` | **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` | **Branch:** `feat/cpp-flight-fsm-arbiter`
  - **Bağımlılıklar:** `Blocked by #4, Blocked by #6, Blocked by #8`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. Erken MVP uçuş karar çekirdeği iken `P1-onemli` etiketli.
  2. `#4` (donanım çipi BOM'da doğrulanmamış NFC) tarafından gereksiz bloke edilmiş; `#3` (`IModuleProfile`) üzerinden bağımlı olmalı.
  3. `control/mission_fsm.py` içindeki `RELEASE_IKA` fazı kaldırılmalı, `SystemFaultMonitor` BOM'da olmayan 360° LiDAR yüzünden sahte `LIDAR_BLINDED` üretmemeli ve Core 1–2 Vision durduğunda Core 3'ün bloklanmadığı kanıtlanmalıdır.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P0] C++20 MissionFSM, SafetySupervisor, SensorHealth ve CommandArbiter`
  - **Yeni Etiketler:** `P0-kritik`, `area:otonomi`
  - **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` *(Erken MVP)*
  - **Yeni Bağımlılıklar:** `Blocked by #3, Blocked by #6, Blocked by #7, Blocked by #8`
  - **Branch:** `feat/cpp-flight-fsm-arbiter`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `flight_core` süreci Core 3 üzerinde **`SCHED_FIFO priority = 60`**, `mlockall`, `50–100 Hz` aktif / `5 Hz` nöbet hedefiyle çalışacaktır.
  - `mission_fsm.cpp` (`RELEASE_IKA` kaldırılarak `PAYLOAD_EXECUTE`), `safety_supervisor.cpp` (geofence `120 m`, `alt <= 45 m`, `tilt <= 35°`, `1500 ms` MAVLink kaybında `RTL`), `arbiter.cpp` (`PILOT 100 > COLLISION 80..100 > PRECISION_LANDING 60 > AUTONOMOUS_NAV 50`), `fault_monitor.cpp` (opsiyonel 360° LiDAR kontrolü BOM uyumlu) ve `density_filter.cpp` C++20'ye taşınacaktır.
  - `5 Hz` nöbet modunda sensör tazelik eşiği `max(active_max_age_ms, 350 ms)` olarak uygulanacaktır; Core 3 döngüsü Core 1–2 Vision SHM kanalını asla beklemez.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Tüm `MissionFSM` faz geçişleri, `Arbiter` öncelik/çarpan testleri ve `SafetySupervisor` zarf kısıtları `ctest` ile %100 geçer.
  - [ ] `5 Hz` nöbet modunda 60 s koşuda `0` adet sahte stale sensör düşümü kaydedilir.
  - [ ] Vision SHM kanalı boş/bayat bırakıldığında `flight_core` 30 s boyunca bloklanmadan sabit döngü periyodunu korur.

---

### Issue #10

- **Mevcut Durum:**
  - **Başlık:** `[P2] C++ Otonom Arama Rotasi, Yanal Engel Kacinma ve PD Hassas Inis`
  - **Etiketler:** `P2-iyilestirme`, `area:otonomi` | **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler` | **Branch:** `feat/cpp-autonomy-algorithms`
  - **Bağımlılıklar:** `Blocked by #9`
- **Tespit Edilen Çelişkiler / Eksikler:**
  - Referans dosyalar arasında `algorithms/pilot_override.py` eksik; ayrıca PD iniş kontrolcüsünde türev filtresi ve hız doyumu tanımları netleştirilmelidir.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P2] C++20 Arama Rotasi, Yanal Engel Kacinma, Pilot Override ve PD Hassas Inis`
  - **Yeni Etiketler:** `P2-iyilestirme`, `area:otonomi`
  - **Milestone:** `M2: C/C++ Ucus Cekirdegi, Guvenlik ve Sensorler`
  - **Yeni Bağımlılıklar:** `Blocked by #9`
  - **Branch:** `feat/cpp-autonomy-algorithms`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `autonomous_nav.cpp` (lawnmower/spiral poligon tarama), `collision_avoidance.cpp` (`OBSTACLE_DISTANCE` yan açılarından yanal kaçış vektörü), `precision_landing.cpp` (hız sönümlemeli ve türev filtreli PD + rüzgar telafisi) ve `pilot_override.cpp` C++20'ye taşınacaktır.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Test poligon setinde alan kapsama `>= %95` olarak `ctest` ile doğrulanır.
  - [ ] Ön ve yan engelli SITL senaryosunda güvenli mesafe (`1.0 m`) ihlali `0` olur ve rüzgar bozuntusu altında PD iniş yatay hatası `< 0.25 m` içine sönümlenir.

---

### Issue #11

- **Mevcut Durum:**
  - **Başlık:** `[P1] C++ Kamera, FLIR Lepton Termal ve ArUco/AprilTag Yakalama Modulu`
  - **Etiketler:** `P1-onemli`, `area:goruntu` | **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu` | **Branch:** `feat/cpp-camera-thermal-aruco`
  - **Bağımlılıklar:** `Blocked by #2`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. **Kritik Kamera Çakışması:** Gövde V4L2/OpenCV `VideoCapture` istiyor; RPi OS Bookworm'da Camera Module 3 (IMX708) için tek sahip **`libcamerasrc` + `tee` + `queue leaky=downstream` + `shmsink`** gereklidir.
  2. **FLIR Lepton BOM'da Yok (`PARÇA.docx` / `ee info.txt`):** Zorunlu donanım olarak bırakılamaz (`GOKAY_HAS_THERMAL=OFF` opsiyonel stub).
  3. Analog 5.8 GHz VTX (Rush Tank Solo 1.6W, `enable_tvout=1`) ile birlikte çalışma doğrulaması ve `shmsink`'in DMA-buf olmadan kopyasız olmadığı notu eklenmelidir.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] C++20 libcamerasrc + tee Kamera Yakalama, SHM Akisi ve ArUco Tespiti`
  - **Yeni Etiketler:** `P1-onemli`, `area:goruntu`
  - **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu`
  - **Yeni Bağımlılıklar:** `Blocked by #2`
  - **Branch:** `feat/cpp-camera-thermal-aruco`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - Core 0 üzerinde tek kamera sahibi (`gokay_camd`) `libcamerasrc` (`af-mode=manual lens-position=0.0` ile sonsuz odak kilidi; gerekirse `libcamera` C++ API fallback) -> `tee` boru hattını yönetir:
    - Kol 1 (`queue leaky=downstream` -> `#13` RTSP `v4l2h264enc`),
    - Kol 2 (`queue leaky=downstream` -> `videoscale` -> `shmsink socket-path=/run/gokay/cam_shm.sock`, `shm-size=16777216`).
  - Masaüstü testleri için `filesrc`/`videotestsrc` yedek kaynağı desteklenir; ArUco/AprilTag dedektörü OpenCV C++ ile yazılır. FLIR Lepton yalnızca opsiyonel (`GOKAY_HAS_THERMAL=OFF`) arayüzdür.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Tek `libcamerasrc + tee` boru hattı açıkken Kol 1 (RTSP) kesilse veya yavaşlasa dahi Kol 2 (`shmsink`) kare düşürmeden/tıkanmadan çalışır.
  - [ ] Örnek video ve ArUco test akışında `>= 30 FPS` hedef kare üretimi, doğru ID/poz tespiti ve ASan/Valgrind ile `0` bellek sızıntısı doğrulanır.

---

### Issue #12

- **Mevcut Durum:**
  - **Başlık:** `[P0] C++ NCNN INT8 YOLOv8n + Plaka Modeli ve MOSSE/IoU Kalici Takip`
  - **Etiketler:** `P0-kritik`, `area:goruntu` | **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu` | **Branch:** `feat/cpp-ncnn-yolo-mosse`
  - **Bağımlılıklar:** `Blocked by #11`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. M3 görüntü işleme `P0-kritik` iken M1/M2 çekirdekleri `P1` kalmıştır; Erken MVP sınırını korumak için M3 **`P1-onemli`** seviyesine alınmalıdır.
  2. BCM2711 Cortex-A72'de `SDOT/UDOT` ve yerel FP16 NEON yoktur; `INT8` hızlanması RPi 4'te ölçülmeden varsayılamaz.
  3. `25–30 FPS` takipçi çıkış hızı ile `<= 100 ms` YOLO anahtar-kare çıkarımı ve tam kare plaka vs seyrek ROI plaka / YKİ offload ayrımı yapılmalıdır. Ayrıca `MOSSE` `opencv_contrib` gerektirdiği için birincil takipçi **Kalman + IoU** olmalıdır.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] C++20 NCNN (YOLO + Seyrek ROI Plaka) ve Kalman/IoU(MOSSE) Takip`
  - **Yeni Etiketler:** `P1-onemli`, `area:goruntu`
  - **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu`
  - **Yeni Bağımlılıklar:** `Blocked by #2, Blocked by #11`
  - **Branch:** `feat/cpp-ncnn-yolo-mosse`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - Core 1–2 (`num_threads=2`) üzerinde `shmsrc` (`/run/gokay/cam_shm.sock`) üzerinden kare okuyup sonuçları `SHM_VISION_TARGET` (`0x09`) ile non-blocking olarak `flight_core`'a aktaracaktır.
  - Her 4–5 karede bir asenkron NCNN anahtar-kare çıkarımı (`YOLOv8n` vs `YOLO11n`, `320x320` vs `416x416`, `FP32` vs `INT8` RPi 4 benchmark'lı), ara karelerde **Kalman + IoU** (opsiyonel `MOSSE`) takipçi ve `TargetVerifier` (3 ardışık kare + `1.2 m` sıçrama reddi) kurulacaktır.
  - Plaka modeli tam karede çalıştırılmaz: RPi 4'te varsayılan kapalıdır veya yalnızca onaylı araç ROI'sinde seyrek (`<= 1–2 Hz`) tetiklenir / YKİ tarafına (`DirectML`) bırakılır.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Test videosunda `track_id` >= 30 kare korunur ve `TargetVerifier` 3 ardışık tutarlı karede `TARGET_LOCKED` üretir (`ctest`).
  - [ ] Core 1–2 üzerinde RPi 4 donanım hedefleri: anahtar-kare NCNN çıkarımı `<= 100 ms`, takipçi birleşik çıkış hızı `25–30 FPS` olarak `#19` benchmarkında ölçülüp raporlanır (INT8 vs FP32 tablosu dahil).

---

### Issue #13

- **Mevcut Durum:**
  - **Başlık:** `[P1] Linux Yerel Canli Video Yayini (FFmpeg/GStreamer RTSP)`
  - **Etiketler:** `P1-onemli`, `area:goruntu` | **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu` | **Branch:** `feat/cpp-linux-rtsp-streamer`
  - **Bağımlılıklar:** `Blocked by #11`
- **Tespit Edilen Çelişkiler / Eksikler:**
  - `NATIVE_GECIS_REHBERI_origin.md` C derken C++20 kararımıza hizalanmalı; kamerayı ikinci kez açmadan `#11` `tee` Kol 1 (`v4l2h264enc`) üzerinden Core 0'da çalışmalı; YKİ `#16` için MediaMTX üzerinden RTSP + HLS sunumu doğrulanmalıdır.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] Core 0 C++20 GStreamer (v4l2h264enc) Canli RTSP/HLS Yayin Kontrolcusu`
  - **Yeni Etiketler:** `P1-onemli`, `area:goruntu`
  - **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu`
  - **Yeni Bağımlılıklar:** `Blocked by #11`
  - **Branch:** `feat/cpp-linux-rtsp-streamer`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `wsl` alt süreç çağrıları tamamen kaldırılır. Core 0 üzerinde `libcamerasrc + tee` Kol 1'i (`queue leaky=downstream -> v4l2convert -> v4l2h264enc -> h264parse -> rtspclientsink`) yapılandırılabilir MediaMTX URL'sine gönderir ve bağlantı kopmasında Core 1–2'yi tıkamadan yeniden bağlanır.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] `c/` ve `cpp/` altında `wsl` komutu `0` adet bulunur.
  - [ ] MediaMTX sunucusuna `720p@30` veya `1080p@30` kesintisiz RTSP (ve MediaMTX HLS) akışı başlar; sunucu kesilip açıldığında `<= 5 s` içinde otomatik yeniden bağlanır.

---

### Issue #14

- **Mevcut Durum:**
  - **Başlık:** `[P1] C++ SQLite3 Sinirli Kara Kutu Kayitcisi, YKI ve RF Spektrum Koprusu`
  - **Etiketler:** `P1-onemli`, `area:donanim` | **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu` | **Branch:** `feat/cpp-sqlite-gcs-rf`
  - **Bağımlılıklar:** `Blocked by #2, Blocked by #7, Blocked by #4`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. `NATIVE_GECIS_REHBERI_origin.md` C derken hedef **C++20**'dir; ayrıca ZeroMQ (`ipc:///run/gokay/*.sock`, `SAFETY_EVENTS` `PUSH->PULL`) ve SHM okuma sınırları netleştirilmelidir.
  2. `#4` donanım blokajı gereksizdir (`#3` `ModuleIdentity` şeması yeterlidir).
  3. Üretilen SQLite `.db` dosyası geliştirme PC'sindeki `scripts/flight_report.py` ve `scripts/explain_flight_decisions.py` şemalarıyla uyumlu olmalıdır; ayrıca `PARÇA.docx` içinde ayrı RF spektrum donanımı olmadığı için `rf_bridge.cpp` opsiyonel donanım/simülasyon arayüzü olarak tanımlanmalıdır.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] C++20 Core 0 SQLite3 Kara Kutu, YKI MAVLink ve RF UDP Koprusu`
  - **Yeni Etiketler:** `P1-onemli`, `area:donanim`, `area:gcs`
  - **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu`
  - **Yeni Bağımlılıklar:** `Blocked by #2, Blocked by #3, Blocked by #7`
  - **Branch:** `feat/cpp-sqlite-gcs-rf`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `blackbox_sqlite.cpp`: Core 0'da `libsqlite3` (WAL modu) + sınırlı halka tampon (`maxsize` aşımında kritik `SAFETY_EVENTS`/`decision_audit` korunarak düşük öncelikli telemetri düşürülür), `scripts/flight_report.py` ile uyumlu şema.
  - `gcs_gateway.cpp`: UDP `14550` üzerinden gerçek LiDAR/altimetre, uydu, GPS fix, Roll/Pitch, `MissionPhase`, aktif `ModuleMode` (`NONE/MODE1/2/3`) ve gerçek `COMMAND_ACK` döndürecek.
  - `rf_bridge.cpp`: Sabit `127.0.0.1` yerine ayarlanabilir YKI IP'si (`UDP 14555`), opsiyonel seri alıcı + test/simülasyon modu sunacak.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Disk yavaşlatma testinde `blackbox_sqlite` RSS belleği sabit sınırın (`<= 32 MB`) altında kalır ve üretilen `.db` dosyası `scripts/flight_report.py` ile hatasız okunur.
  - [ ] `gcs_gateway` birim/entegrasyon testinde `ModuleMode`, altimetre ve gerçek `COMMAND_ACK` paketlemesi doğrulanır; `rf_bridge` ayarlanan IP:14555'e geçerli `Esp32RfPacket` JSON gönderir.

---

### Issue #15

- **Mevcut Durum:**
  - **Başlık:** `[P1] Core 0/1-2/3 Cekirdek Atamali C++ Calistirici ve Python Kodunun Kaldirilmasi`
  - **Etiketler:** `P1-onemli`, `area:altyapi` | **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu` | **Branch:** `feat/cpp-launcher-retire-python`
  - **Bağımlılıklar:** `Blocked by #9, Blocked by #12, Blocked by #13, Blocked by #14`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. **KRİTİK PYTHON SİLME RİSKİ:** Listelenen 10 Python klasörünün (`runtime/`, `core/`, `control/`, `algorithms/`, `vision/`, `sensors/`, `mavlink/`, `rf/`, `video/`, `storage/`) doğrudan silinmesi `simulation/`, `tests/`, `scripts/` (`flight_report.py`, `explain_flight_decisions.py`, `benchmark_performance.py`) ve `.github/workflows/tests.yml` iş akışını **%100 kırar**.
  2. Yalnızca `pthread_setaffinity_np`/`taskset` RT determinizmi vermez; `isolcpus`/`nohz_full`/`rcu_nocbs`, `irqaffinity=0`, `SCHED_FIFO` hiyerarşisi (`80 > 65 > 60`), `gokay-preinit` (`/dev/shm/gokay_*` temizliği) ve `#6` bağımlılığı gereklidir.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] Core 0/1-2/3 Cekirdek Atamali Launcher, Systemd ve RPi Python Emekliligi`
  - **Yeni Etiketler:** `P1-onemli`, `area:altyapi`
  - **Milestone:** `M3: C++ Goruntu Isleme, Video ve Kara Kutu`
  - **Yeni Bağımlılıklar:** `Blocked by #6, Blocked by #9, Blocked by #12, Blocked by #13, Blocked by #14`
  - **Branch:** `feat/cpp-launcher-retire-python`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `gokay_launcher.cpp`, `deploy/systemd/gokay-*.service` ve `scripts/start_gokay_cpp.sh` Core 0 (`gokay_camd`/RTSP, `blackbox_sqlite`, `gcs_gateway`, `rf_bridge`), Core 1–2 (`vision_proc`), Core 3 (`gokay_safetyd` `SCHED_FIFO 80`, `pixhawk_mavlink` `65`, `flight_core` `60`, kritik sensörler) atamalarıyla başlatır; `gokay-preinit` eski `/dev/shm/gokay_*` ve `/run/gokay/*.sock` kalıntılarını temizler.
  - **Python Emekliliği Kuralı:** RPi 4 üretim imajından/servislerinden Python uçuş çalışma zamanı tamamen çıkarılır; geliştirme PC'sindeki `simulation/`, `tests/`, `scripts/` ve CI iş akışlarının ihtiyaç duyduğu Python modülleri ise C++ ikili arayüzlerine/bağımsız analiz modüllerine ayrıştırılmadan **silinmez**.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Tek komutla tüm C11/C++20 süreçleri ayağa kalkar; `taskset -p` ve `chrt -p` çıktıları Core 0/1-2/3 ve `SCHED_FIFO` `80 > 65 > 60` hiyerarşisini doğrular.
  - [ ] RPi 4 hedefinde aktif çalışan Python uçuş süreci `0` olur; buna rağmen PC üzerindeki `simulation/`, `tests/` ve `scripts/flight_report.py` tüm testlerden kırılmadan geçer.

---

### Issue #16

- **Mevcut Durum:**
  - **Başlık:** `[P1] YKI (.NET) Gercek Telemetri, NFC Mod Gostergesi, Canli Video ve RF Duzeltmesi`
  - **Etiketler:** `P1-onemli`, `area:gcs` | **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi` | **Branch:** `feat/gcs-telemetry-video-nfc-ui`
  - **Bağımlılıklar:** `Blocked by #14, Blocked by #13`
- **Tespit Edilen Çelişkiler / Eksikler:**
  - Tüm UI/telemetri temizliği (`TelemetryData.cs` içindeki sahte `14` uydu / `99.0` m LiDAR, `MavlinkService.cs` `YawDeg == 65535` koruması, `<= 3 s` kopma watchdog'u, `LiveCameraPage.xaml.cs` HLS/LibVLC düzeltmesi, `aikamera` port birliği) gereksiz yere `#13/#14` arkasına kilitlenmiştir. Geliştirme M1–M3 ile paralel yapılabilir.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] YKI (.NET) Gercek Telemetri, Modul Gostergesi, HLS/LibVLC Video ve RF Duzeltmesi`
  - **Yeni Etiketler:** `P1-onemli`, `area:gcs`
  - **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi` *(M1–M3 ile paralel)*
  - **Yeni Bağımlılıklar:** `Gelistirme: Yok (paralel); Uctan Uca Canli Entegrasyon: Blocked by #13, Blocked by #14`
  - **Branch:** `feat/gcs-telemetry-video-nfc-ui`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `TelemetryData.cs` sahte başlangıç değerleri sıfırlanır; bağlantı kopma watchdog'u (`<= 3 s`), `YawDeg == 65535` (`UINT16_MAX`) koruması ve aktif modül göstergesi (`NONE/MODE1/2/3`) eklenir.
  - `LiveCameraPage.xaml.cs` MediaMTX HLS (`.m3u8` + `hls.js`) veya LibVLC ile `rtsp://` oynatacak şekilde düzeltilir; `aikamera` RF/MAVLink portları (`14550`/`14555`) tutarlı hale getirilir.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] `apps/aikamera` ve `apps/GokayNavControl` `dotnet build` ile 0 hatayla derlenir.
  - [ ] Telemetri kesildiğinde `<= 3.0 s` içinde UI uyarısı çıkar; sahte `14 uydu` / `99 m` başlangıç değeri gösterilmez ve `YawDeg = 65535` geldiğinde ibre hatası oluşmaz.
  - [ ] Canlı test akışı (`#13`/`#14` ile E2E doğrulamada) kesintisiz oynatılır.

---

### Issue #17

- **Mevcut Durum:**
  - **Başlık:** `[P1] YKI Ag Profilleri, Yerel Guvenli Saklama ve Internetsiz Yarisma Haritasi`
  - **Etiketler:** `P1-onemli`, `area:gcs` | **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi` | **Branch:** `hardening/gcs-profiles-offline-map`
  - **Bağımlılıklar:** `Yok (ilk adim olarak baslanabilir)`
- **Tespit Edilen Çelişkiler / Eksikler:**
  - Paralel yürütülebilir durumda (`Yok`); ancak `apps/aikamera/0_source/drone-map.html` ve `apps/GokayNavControl/Services/MavlinkService.cs` içindeki sabit `dronekontrol.ardas.online` / `kamera.ardas.online` adresleri de profile alınmalıdır.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] YKI Ag Profilleri, Yerel Guvenli Saklama ve Internetsiz Yarisma Haritasi` *(Korunur)*
  - **Yeni Etiketler:** `P1-onemli`, `area:gcs`
  - **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi` *(Paralel)*
  - **Yeni Bağımlılıklar:** `Yok (ilk adim olarak baslanabilir)`
  - **Branch:** `hardening/gcs-profiles-offline-map`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - Her iki YKİ uygulamasındaki (`aikamera` + `GokayNavControl`) `ayarlar.json`/`maps_config.json` DPAPI / `SecureStorage` ile şifrelenir; sabit host/URL'ler `Saha LAN / VDS / SITL` profillerine toplanır; her iki `drone-map.html` dosyasına internetsiz ızgara/tile fallback ve `120 m` geofence çizimi eklenir.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] İnternet bağlantısı kesik ortamda her iki YKİ haritası Drone konumunu, Home noktasını ve `120 m` geofence çemberini çizer.
  - [ ] Diskte düz metin şifre veya API anahtarı içeren JSON dosyası oluşturulmaz.

---

### Issue #18

- **Mevcut Durum:**
  - **Başlık:** `[P1] GoogleTest Hata Enjeksiyonu Paketi ve GitHub Actions C++/NET CI Hatti`
  - **Etiketler:** `P1-onemli`, `area:altyapi` | **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi` | **Branch:** `test/cpp-gtest-faults-and-ci`
  - **Bağımlılıklar:** `Blocked by #9, Blocked by #16`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. Temel CI kurulumu M4'e ve `#16`'ya bağlandığı için M1–M3 boyunca C++ CI kör kalır (temel CI `#1`'e çekilmelidir).
  2. ARM64 (`aarch64-linux-gnu`) cross-compile CI işi ve `gokay_safetyd` statik sembol denetimi (`malloc`/`libzmq` yokluğu) eksiktir.
  3. "radar donması" yerine BOM'daki altimetre/optik akış (`TFmini-S`/`HereFlow`) ve `FI-01..FI-14` isimlendirmesi hizalanmalıdır.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] GoogleTest Hata Enjeksiyonu (FI-01..FI-14), SITL/HIL ve ARM64 Cross-Compile CI`
  - **Yeni Etiketler:** `P1-onemli`, `area:altyapi`, `area:guvenlik`
  - **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi`
  - **Yeni Bağımlılıklar:** `Blocked by #9`
  - **Branch:** `test/cpp-gtest-faults-and-ci`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `cpp/tests/test_fault_injection.cpp` ve `test_sitl_hil.cpp`: `FI-01..FI-10` + modüler etiket kaybı/yanlış etiket, aktüatör kilidi, altimetre/LiDAR donması ve ESC kaybı (`FI-11..FI-14`) senaryoları yazılır.
  - `.github/workflows/tests.yml` 4 ayrık işi koşar: (1) Desktop C11/C++20 `ctest` (ASan/UBSan/TSan), (2) `aarch64-linux-gnu` RPi 4 cross-compile + `gokay_safetyd` `nm` kontrolü, (3) Python simülasyon/regresyon, (4) Windows `.NET` (`aikamera` + `GokayNavControl`) build.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] `FI-01..FI-14` GoogleTest ve SITL/HIL testlerinin %100'ü `ctest` ile `PASS` alır.
  - [ ] GitHub Actions üzerinde 4 ayrı işin (Desktop Sanitizer CTest, ARM64 Cross-Compile + `nm`, Python Regresyon, `.NET` Build) tamamı yeşil geçer.
  - [ ] Rapor/kapanışta SITL sonuçlarının gerçek donanım uçuşa elverişliliği yerine geçmediği açıkça not edilir (`#19`'a devreder).

---

### Issue #19

- **Mevcut Durum:**
  - **Başlık:** `[P1] Raspberry Pi 4 Benchmark Olcumu ve Asamali Saha Ucus Dogrulamasi`
  - **Etiketler:** `P1-onemli`, `area:donanim` | **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi` | **Branch:** `test/rpi4-bench-and-field-flights`
  - **Bağımlılıklar:** `Blocked by #15, Blocked by #18`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. `scripts/run_rpi_benchmark.sh` şu an Python çalıştırıyor; C/C++ ikililerini ölçmeye geçmelidir.
  2. `docs/SAHA_TEST_PLANI.md` içinde Kademe (d) ve (e)'de `RELEASE_IKA`, `WGM46-A`, `4x Hobbywing X8` ve `achieved_hz >= 27.0 Hz` yer alırken issue `>= 30 Hz` yazıyor.
  3. Analog 5.8 GHz VTX (`enable_tvout=1`) bellek saati etkisi, `cyclictest` RT jitter ölçümü ve NCNN INT8 vs FP32 benchmark'ı da saha donanım kapısına girmelidir.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P1] Raspberry Pi 4 Donanim Benchmarki ve 4 Kademeli Saha Dogrulamasi`
  - **Yeni Etiketler:** `P1-onemli`, `area:donanim`, `area:guvenlik`
  - **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi`
  - **Yeni Bağımlılıklar:** `Blocked by #5, Blocked by #15, Blocked by #18`
  - **Branch:** `test/rpi4-bench-and-field-flights`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `scripts/run_rpi_benchmark.sh` C11/C++20 ikilileri + `cyclictest` + `libcamerasrc`/NCNN (`INT8` vs `FP32`, `enable_tvout=1` açık/kapalı) ölçümüne güncellenecektir.
  - `docs/SAHA_TEST_PLANI.md` Kademe (a)–(d) **4 aktif + 2 yedek Hobbywing X8 G2 Quadcopter**, `12S8P` Aspilsan + `Matek FCHUB-12S V2` + `Matek MikroBEC` 5V rayı doğrulaması, **`XR 6S 30A` BMS deşarj sınırı güvenlik kapısı**, Boxer CC2500 + İHA RC alıcı ve modüler faydalı yük (`mode1/2/3`) geçişleriyle güncellenip eski İKA Kademe (e) kaldırılacaktır.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Gerçek RPi 4 üzerinde en az 10 dakikalık tam yük testinde kabul hedefleri sağlanıp kaydedilir: `vcgencmd get_throttled == 0x0`, `SoC < 75.0 °C`, Core 3 aktif kontrol `>= 27.0 Hz` (hedef `30–100 Hz`), `jitter P95 < 5.0 ms`, NCNN anahtar-kare `<= 100 ms` ve takipçi `25–30 FPS`.
  - [ ] Kademe (a) Pervanesiz Bench (`SIGSTOP` -> `<= 200 ms` `gokay_safetyd` + Pixhawk `LOITER`), Kademe (b) İpli Hover (`60 s`), Kademe (c) Serbest Hover/RTL ve Kademe (d) Modüler Faydalı Yük geçişleri `0` istenmeyen `CRITICAL` olay ile tamamlanır.

---

### Issue #20

- **Mevcut Durum:**
  - **Başlık:** `[P2] Mimari Dokumanlar, PDF Rehber ve Yarisma Raporunun C/C++ + NFC Sistemine Gore Guncellenmesi`
  - **Etiketler:** `P2-iyilestirme`, `area:dokuman` | **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi` | **Branch:** `docs/sync-cpp-nfc-reports`
  - **Bağımlılıklar:** `Blocked by #19`
- **Tespit Edilen Çelişkiler / Eksikler:**
  1. `create_issues.ps1` satır 308'de `gokay-uav yazlm rapor.docx` CP1254 bozuk bayt (`0xfd`) içeriyor; script UTF-8'e düzeltilmelidir.
  2. Güncellenecek belgeler listesine `docs/IPC_CONTRACT.md`, `docs/SAFETY_C_DAEMON_DESIGN.md`, `docs/NATIVE_GECIS_REHBERI.md`, `docs/ARCHITECTURE_DECISIONS.md` ve `docs/MODULER_SISTEM_MIMARISI.md` eklenmelidir.
  3. Python'un PC simülasyon/test/analiz araçlarında korunduğu doğru ifade edilmelidir.
- **Önerilen Güncellemeler:**
  - **Yeni Başlık:** `[P2] Tum Dokumanlar, PDF Rehber ve Yarisma Raporunun Native C11/C++20 Mimariyle Senkronu`
  - **Yeni Etiketler:** `P2-iyilestirme`, `area:dokuman`
  - **Milestone:** `M4: YKI (.NET), Test/CI ve Saha Dogrulamasi`
  - **Yeni Bağımlılıklar:** `Blocked by #19`
  - **Branch:** `docs/sync-cpp-nfc-reports`
- **Güncellenmiş Açıklama ve Kapsam (`Body` Revizyonu):**
  - `docs/MIMARI_VE_DIZIN_YAPISI.md`, `docs/GOREV_OTONOMISI_VE_GUVENLIK_MIMARISI.md`, `docs/SAFETY_C_DAEMON_DESIGN.md`, `docs/NATIVE_GECIS_REHBERI.md`, `docs/IPC_CONTRACT.md`, `docs/GOKAY_IHA_Yazilim_ve_Algoritma_Rehberi.pdf` ve `gokay-uav yazılım rapor.docx` nihai mimari ve `#19` gerçek RPi 4 ölçümleriyle senkronize edilecektir.
  - RPi 4 üzerinde Saf C11 (`gokay_safetyd`) + C++20 hibrit ayrımı, POSIX SHM + ZeroMQ hibrit IPC, `libcamerasrc + tee` kamera hattı, `PARÇA.docx` BOM gerçekleri (**4 aktif + 2 yedek Hobbywing X8 G2 Quadcopter**, `12S8P` Aspilsan, `Matek FCHUB-12S V2`, `Matek MikroBEC`, `XR 6S 30A` BMS uyarısı, modüler faydalı yük / NFC durumu) ve PC'de korunan Python simülasyon/analiz araçları tutarlı şekilde yazılacaktır.
- **Ölçülebilir Kabul Kriterleri (Definition of Done):**
  - [ ] Tüm dokümanlardaki dosya ağaçları, IPC kanalları ve çekirdek atamaları depodaki `c/` ve `cpp/` kaynak koduyla %100 örtüşür.
  - [ ] PDF rehber ve Word yarışma raporunda güncel olmayan Python-uçuş veya İKA iddiası kalmaz; tüm performans tabloları `#19` gerçek RPi 4 ölçüm verileriyle doldurulur.

---

## 4. Faz 5 Uygulama Notları (`gh` Senkronizasyonu İçin)

1. **Mevcut Etiket ve Milestone Yapısı Korunur:** `create_issues.ps1` içinde tanımlı 11 etiket (`P0-kritik`, `P1-onemli`, `P2-iyilestirme`, `area:*`) ve 4 milestone (`M1`–`M4`) tüm önerilen güncellemeler için yeterlidir; yeni etiket/milestone açmaya gerek yoktur.
2. **Issue Kapatma Yasağı:** `#1`–`#20` numaralı issue'ların hiçbiri kapatılmayacak (`gh issue close` yasak); her biri `gh issue edit <N> --title ... --add-label ... --remove-label ... --body-file ...` ile güncellenecektir.
3. **`create_issues.ps1` Kodlama Düzeltmesi:** Gelecekte script tekrar kullanılacaksa satır 308'deki CP1254 bozuk karakteri (`yazlm` -> `yazılım`) UTF-8 olarak düzeltilmelidir.
