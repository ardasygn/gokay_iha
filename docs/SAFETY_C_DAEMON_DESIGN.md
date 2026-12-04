# GÖKAY İHA TAKIMI — Bağımsız C Güvenlik Süreci (`gokay_safetyd`) Tasarım Notu

> **Amaç:** Python yorumlayıcısı (CPython GIL, Garbage Collector duraksamaları veya olası bir kütüphane çökmesi) tamamen donmuş olsa bile, **28 kg MTOW Ana Drone** ve **8 kg İKA**'nın fiziksel güvenliğini garanti altına alacak, MISRA-C:2012 kurallarına yakın, deterministik ve bağımsız bir C守护 (daemon) sürecinin (`gokay_safetyd`) mimari tasarımıdır.

---

## 1. Mimari Konumlandırma ve Süreç İzolasyonu

Raspberry Pi 4 (Linux PREEMPT / standart çekirdek) üzerinde `gokay_safetyd` ayrı bir işletim sistemi süreci (PID) olarak `SCHED_FIFO` gerçek-zamanlı önceliği (`priority = 80`) ile çalışır:

```text
[ Python 3.12 Otonomi Süreci ]
   │  (POSIX Shared Memory /dev/shm/gokay_safety_shm veya UNIX Datagram Socket)
   ▼
[ gokay_safetyd (Bağımsız C Süreci - Statik Bellek, Malloc Yok) ]
   ├──► Donanım Watchdog (/dev/watchdog - BCM2835 HW WDT)
   ├──► Opto-İzolatörlü Röle GPIO Hattı (WGM46-A Kepçe Fiziksel Kilidi)
   └──► UART / MAVLink Override (Pixhawk 6C TELEM2 Hattı)
```

---

## 2. Bellek ve Kodlama Kısıtları (MISRA-C Yaklaşımı)

1. **Dinamik Bellek Tahsisi Yasaktır (`No Heap / No malloc`):**
   * `malloc`, `calloc`, `realloc`, `free` kesinlikle kullanılmaz.
   * Tüm tamponlar derleme zamanında sabit boyutlu (`static` / stack) diziler olarak tanımlanır (`#define RING_BUF_SIZE 32U`).
   * Sayфа hatası (page fault) gecikmelerini önlemek için süreç başında `mlockall(MCL_CURRENT | MCL_FUTURE)` çağrılır.
2. **Kesin Tip Güvenliği ve Sabit Genişlikli Tipler (`<stdint.h>`):**
   * Standart `int`, `long`, `float` yerine `uint8_t`, `uint16_t`, `uint32_t`, `int32_t`, `uint64_t` kullanılır.
   * Kayan nokta yuvarlama belirsizliklerini önlemek için mesafe ve hız karşılaştırmaları **sabit noktalı (fixed-point) milimetre ve mm/s** (`int32_t`) cinsinden yapılır:
     * `IKA_MAX_ALT_MM = 350` (`0.35 m`)
     * `IKA_MAX_VZ_MMPS = 200` (`0.20 m/s`)
     * `IKA_MAX_TILT_CDEG = 800` (`8.00 derece`, centi-degree)
     * `WATCHDOG_TIMEOUT_US = 200000ULL` (`200 ms`)
3. **Zaman Tabanı:**
   * Yalnızca `clock_gettime(CLOCK_MONOTONIC_RAW, &ts)` kullanılır; NTP saat kaymalarından etkilenmez.
4. **Döngü ve Kontrol Akışı:**
   * Özyineleme (recursion) yasaktır, `goto` yasaktır, tüm döngüler üst sınırlıdır (`bounded loops`).

---

## 3. Sabit Boyutlu Veri Yapısı Taslağı (`.h` Arayüz Sözleşmesi)

Python süreci ile C süreci arasındaki paylaşımlı bellek (`mmap` / `/dev/shm/gokay_shm`) 64-byte önbellek satırına (`cache-line aligned`) hizalanmış, kilit gerektirmeyen (`SeqLock` / atomik sıra numaralı) tek bir yapı kullanır:

* **Alanlar (`gokay_shm_frame_t` - Sabit 64 Byte):**
  * `uint32_t seq_num` (Tek sayı = yazılıyor, Çift sayı = tutarlı okuma)
  * `uint64_t monotonic_ts_us` (Monotonik zaman damgası, mikrosaniye)
  * `int32_t centroid_alt_mm` (24GHz Radar merkez yüksekliği, mm)
  * `int32_t vertical_vel_mmps` (Dikey hız, mm/s)
  * `int32_t tilt_cdeg` (Toplam eğim $\sqrt{\text{roll}^2 + \text{pitch}^2}$, $0.01^\circ$)
  * `int32_t cmd_vx_mmps`, `cmd_vy_mmps`, `cmd_vz_mmps`, `cmd_yaw_cdps`
  * `uint8_t mission_phase` (`enum` kodu)
  * `uint8_t request_claw_open` (`0U` veya `1U`)
  * `uint32_t crc32` (Veri bütünlüğü doğrulaması)

---

## 4. Güvenli Taraf (Fail-Safe) Durum Makinesi Kuralları

C süreci `200 Hz` (`5 ms` periyotlu `clock_nanosleep`) sabit döngüde çalışır:

1. **Varsayılan Başlangıç (Default Safe State):**
   * Süreç başlar başlamaz WGM46-A opto-izolatör röle GPIO pinini **`LOW` (Kilitli)** seviyesine çeker.
2. **Bütünlük ve Zaman Aşımı Kontrolü (`Watchdog`):**
   * `crc32` hatalıysa VEYA `(now_us - frame.monotonic_ts_us) > 200000ULL` (`200 ms`) ise:
     * WGM46-A rölesi derhal **`LOW` (Kilitli)** tutulur.
     * Hız komutları `(0, 0, 0, 0)` olarak sıfırlanır ve Pixhawk 6C'ye `MAV_CMD_NAV_LOITER_UNLIM` / `SET_POSITION_TARGET_LOCAL_NED (vx=0, vy=0, vz=0)` paketi doğrudan statik byte dizisinden gönderilir.
3. **Donanım Kepçe Kilidi (`Safety Interlock`):**
   * Yalnızca `watchdog_ok == 1U` VE `request_claw_open == 1U` VE `mission_phase == PHASE_RELEASE_IKA` VE `centroid_alt_mm >= 0 && centroid_alt_mm <= 350` VE `abs_i32(vertical_vel_mmps) <= 200` VE `tilt_cdeg <= 800` koşullarının tamamı **ardışık 5 çevrim (25 ms debounce)** boyunca doğruysa WGM46-A rölesine açma izni verilir.
