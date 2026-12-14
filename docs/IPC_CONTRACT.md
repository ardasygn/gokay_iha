# GÖKAY İHA — Süreçler Arası Haberleşme Sözleşmesi (`IPC_CONTRACT.md`)

> **Durum:** Faz 3 Kesinleşmiş Mimari Sözleşme (`ARCH_LOCK.md` ile uyumlu)  
> **Hedef Platformlar:** Raspberry Pi 4 (ARM64 / Linux) + Pixhawk 6C + Geliştirme PC (Linux / Windows SITL)  
> **Kapsam:** Hibrit POSIX Shared Memory + ZeroMQ kanal sözleşmesi, C11/C++20 ABI sabit veri yapıları, bellek modeli kuralları, saat/tazelik sözleşmesi ve `/dev/shm` yaşam döngüsü.

---

## 1. Temel Mimari İlkeler ve Taşıma Ayrımı

GÖKAY İHA native yazılımında tek tip "her şey için ZeroMQ" veya "her şey için SHM" yaklaşımı yerine, determinizm ve izolasyon gereksinimlerine göre **Hibrit IPC Mimarisi** uygulanır:

1. **Tekil Taşıma Sahipliği (Single Transport Ownership):**
   - Her mantıksal kanalın **yalnızca bir birincil (authoritative) taşıma mekanizması** vardır. Aynı sensör veya komut akışı iki farklı IPC veriyolundan çift yayınlanmaz.
   - Her POSIX SHM bölgesinin **yalnızca tek bir yazıcı süreci (Single-Writer)** vardır.
2. **POSIX Shared Memory (`/dev/shm/gokay_*` — Zaman-Kritik & Yüksek Frekanslı Veri Düzlemi):**
   - Kapsam: `gokay_safetyd <-> flight_core <-> pixhawk_mavlink` güvenlik ve uçuş kontrol kanalları, yüksek frekanslı sensör durumları, `VisionTarget`, `ModuleIdentity` ve GStreamer kamera kareleri (`/run/gokay/cam_shm.sock`).
   - **Sıfır ZeroMQ Kuralı:** `gokay_safetyd` (Saf C11) ile `flight_core` / `pixhawk_mavlink` arasındaki zaman-kritik hatta **ZeroMQ (`libzmq`) kesinlikle yer almaz**. `gokay_safetyd` ikili dosyasına `libzmq` ve `libstdc++` link edilmez.
3. **ZeroMQ (`ipc:///run/gokay/*.sock` lokal / `tcp://` opsiyonel ağ — Kontrol & Log Düzlemi):**
   - Kapsam: Düşük frekanslı kontrol düzlemi (`gcs/pilot_cmd`, `mission/control`, `flight_core/status`), asenkron olaylar (`telemetry/safety_events`), karar denetimi (`telemetry/decision_audit`), sistem sağlığı (`telemetry/system_health`), batarya (`telemetry/battery_pdb`), SQLite kara kutu beslemesi (`telemetry/blackbox_snapshot`) ve yalnızca geliştirme PC'sine özel SITL köprüsü (`sitl/telemetry`).
   - **Core 3 Non-Blocking Kuralı:** Core 3 üzerindeki gerçek zamanlı uçuş döngüsü hiçbir zaman ZeroMQ soketine bloklanmaz (`ZMQ_DONTWAIT` / `poll(timeout=0)` ile yalnızca tick başında tüketir).
4. **Harici Protokoller ve YKİ Gerçeği:**
   - C# Yer Kontrol İstasyonları ([apps/aikamera](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/apps/aikamera) ve [apps/GokayNavControl](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/apps/GokayNavControl)) `NetMQ`/ZeroMQ **kullanmaz**. YKİ bağlantısı yalnızca **MAVLink v2 UDP `14550`**, **RF Spektrum JSON UDP `14555`** ve **RTSP `8554` / HLS `8888`** üzerindendir.

> **Performans Notu:** Bu belgede yer alan döngü hızları (`200 Hz` safety daemon, `50–100 Hz` uçuş döngüsü, `25–30 FPS` görüntü takipçisi) ve gecikme sınırları (`< 1 ms` SHM okuma/yazma hedefi) **gerçek Raspberry Pi 4 donanımı üzerinde doğrulanacak hedeflerdir**; masaüstü/SITL ölçümleri gerçek donanım garantisi yerine geçmez.

---

## 2. Bellek Modeli ve Eşzamanlılık Primitifleri

### 2.1 Geleneksel `SeqLock` Neden Yasaklanmıştır?
Eski tasarımda ([SAFETY_C_DAEMON_DESIGN.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/SAFETY_C_DAEMON_DESIGN.md) ve Issue #2 taslağı) önerilen klasik `SeqLock` mekanizmasında yalnızca sıra sayacı atomiktir; veri yapısı alanları ise atomik olmayan (non-atomic) yükleme/saklama ile okunur ve yazılır.
- **C11 (ISO/IEC 9899:2011 §5.1.2.4) ve C++20 (ISO/IEC 14882:2020 [intro.races]):** Eşzamanlı çalışan iki süreç/iş parçacığı aynı non-atomic bellek konumuna erişiyorsa ve en az biri yazıyorsa bu durum **Data Race** oluşturur ve **Tanımsız Davranıştır (Undefined Behavior — UB)**.
- Okuyucunun `seq_before != seq_after` görünce yırtılmış okumayı çöpe atması UB'yi ortadan kaldırmaz; derleyici non-atomic okumaları `seq` kontrolünün dışına taşıyabilir veya ThreadSanitizer/UBSan altında başarısız olur.
- Ayrıca yazıcı süreç `seq` tek sayı iken `SIGKILL` ile ölürse veya preempt edilirse okuyucu spin/retry döngüsüne girer.
- **Karar:** Non-atomic payload okuyan geleneksel `SeqLock` **yasaktır**.

### 2.2 Onaylı Primitif 1: Wait-Free Triple Buffering (Son-Durum SPSC Kanalları)
Tüm 1-yazıcı / 1-okuyucu (SPSC) son-durum (latest-state) SHM kanalları **Wait-Free Triple Buffering** kullanır:
- SHM bölgesinde **3 özdeş 64-byte slot** (`slots[3]`) ve tek bir atomik kontrol kelimesi (`ctrl_state`) bulunur.
- `ctrl_state` bit düzeni (`uint32_t`):
  - `bit 31`: `FRESH_FLAG` (`1` = okuyucunun henüz tüketmediği yeni kare mevcut)
  - `bits 1..0`: `LATEST_IDX` (`0`, `1` veya `2`)
  - Başlangıç değeri: `ctrl_state = 0U` (`latest_idx = 0`, `fresh = 0`). Yazıcının özel başlangıç indeksi `writer_idx = 1U`, okuyucunun özel başlangıç indeksi `reader_idx = 2U`.
- **Yazıcı Akışı (Wait-Free `O(1)`):**
  1. Yalnızca kendisine ait `slots[writer_idx]` alanına yazar (hiçbir okuyucu bu slota dokunamaz — sıfır veri yarışı).
  2. `seq`, `timestamp_ns` ve son 4 bayta `crc32` değerini yazar.
  3. `uint32_t next_ctrl = (1U << 31) | (writer_idx & 0x3U);`
  4. `uint32_t prev = atomic_exchange_acq_rel(&hdr->ctrl_state, next_ctrl);`
  5. `writer_idx = prev & 0x3U;` (eski `latest_idx` yazıcının yeni özel slotu olur; `reader_idx` ile asla çakışmaz).
- **Okuyucu Akışı (Wait-Free `O(1)`):**
  1. `uint32_t s = atomic_load_acquire(&hdr->ctrl_state);`
  2. Eğer `(s & (1U << 31)) == 0U` ise yeni veri yoktur; okuyucu son geçerli verisini kullanmaya devam eder veya yerel zaman aşımı denetimi yapar.
  3. Yeni veri varsa `uint32_t prev = atomic_exchange_acq_rel(&hdr->ctrl_state, (reader_idx & 0x3U));` çağrısı ile `fresh=0` bırakıp eski `latest_idx` değerini alır: `reader_idx = prev & 0x3U;`
  4. Okuyucu artık `slots[reader_idx]` üzerinde **tek başına** sahipliğe sahiptir; `magic`/`crc32`/`timestamp_ns` doğrulamasını race-free biçimde yapar.

### 2.3 Onaylı Primitif 2: Lock-Free SPSC Ring Buffer (Sıralı Komut & Override Kanalları)
Sıralı komut akışları (`0x03 SHM_FINAL_FLIGHT_CMD` ve `0x04 SHM_EMERGENCY_OVERRIDE`) **Lock-Free SPSC Ring Buffer** kullanır:
- Kapasite `N` her zaman `2^k` (`N = 16` veya `N = 8`) seçilir (`capacity_mask = N - 1`).
- `write_idx` ve `read_idx` ayrı **64-byte cache satırlarına** (`alignas(64)`) yerleştirilir (false sharing önlenir).
- **Yazıcı:** `read_idx`'i `memory_order_acquire` ile okur; `(write_idx - read_idx) < N` ise `slots[write_idx & mask]` içine yazar, CRC32 hesaplar ve `write_idx + 1`'i `memory_order_release` ile yayınlar.
  - *Doluluk Politikası:* Okuyucu durursa yazıcı **asla bloklanmaz**. `dropped_or_overwritten_count` sayacı artırılır ve `0x03`/`0x04` kanallarında güvenli tarafta kalma / timeout mekanizması devreye girer.
- **Okuyucu:** `write_idx`'i `memory_order_acquire` ile okur; `read_idx != write_idx` iken mevcut tüm bekleyen mesajları boşaltarak en güncel komutu uygular ve `read_idx`'i `memory_order_release` ile günceller.

### 2.4 Neden POSIX SHM Tek Başına Zero-Copy veya Deterministik Gecikme Sağlamaz?
1. **Zero-Copy Gerçeği:** `shm_open` + `mmap` yalnızca fiziksel bellek sayfalarını süreçler arasında paylaşır. GStreamer `shmsink`/`shmsrc` öncesinde `videoconvert`/`videoscale` (`YUV420 -> RGB/BGR 416x416`, ~`519 KB`/kare) CPU kopyalaması ve Unix soket metadata iletimi yapar; gerçek zero-copy ancak uçtan uca `DMA-BUF` hattıyla mümkündür. Kontrol kanallarında ise Triple Buffer slotuna yazma ve slot pointer üzerinden veya 64-byte stack kopyasıyla okuma yapılır.
2. **Deterministik Gecikme Gerçeği:**
   - **Sayfa Hataları (Page Faults):** `ftruncate` + `mmap` sayfaları fiziksel RAM'e anında yerleştirmez; uçuş sırasında minor page fault oluşmaması için başlatma anında tüm SHM sayfalarına dokunularak **pre-faulting** yapılmalı ve `gokay_safetyd` ile `flight_core` **`mlockall(MCL_CURRENT | MCL_FUTURE)`** + **64 KB stack pre-faulting** uygulamalıdır.
   - **Önbellek Satırı Sekmesi (Cache-Line Bouncing):** BCM2711 (Cortex-A72) 64-byte cache line kullanır. Yazıcı/okuyucu indekslerinin ve slotların `alignas(64)` ile ayrılmaması çekirdekler arası cache invalidation fırtınasına yol açar.
   - **Ortak L2 Cache ve OS Zamanlayıcı:** RPi 4'te 4 çekirdek **1 MB ortak L2 önbelleği** paylaşır. Core 1–2 görüntü işleme ve Core 0 RTSP/SQLite I/O yükü L2'yi etkileyebilir; ayrıca RPi OS Bookworm standart `PREEMPT` çekirdektir (`PREEMPT_RT` değildir). Determinizm yalnızca `SCHED_FIFO`, `isolcpus`/`nohz_full`/`rcu_nocbs` ve gerçek donanım yük testleriyle doğrulanabilir.

---

## 3. C11 / C++20 ABI ve Ortak Başlık Sözleşmesi

### 3.1 Derleyici, Hizalama ve Atomik Köprü Kuralları
- **Ortak ABI Başlığı:** `c/include/gokay/shm_abi.h` (`#ifdef __cplusplus extern "C" { #endif`).
- **Tip Kısıtları:** Yalnızca `<stdint.h>` sabit genişlikli tipleri (`uint8_t`, `int16_t`, `uint16_t`, `int32_t`, `uint32_t`, `int64_t`, `uint64_t`) ve IEEE-754 `float` (yalnızca C++20 kontrol komutlarında; Saf C11 `gokay_safetyd` güvenlik kararlarında yalnızca sabit noktalı tamsayı `mm`, `mm/s`, `cdeg` kullanır).
- **`#pragma pack(1)` Yasaktır:** ARMv8'de hizasız bellek erişimi ve atomik UB riskini önlemek için yapılar doğal hizalı yazılır, boşluklar açık `_pad` alanlarıyla doldurulur ve her yapı için `_Static_assert` / `static_assert` (`sizeof`, `alignof`, `offsetof(..., crc32)`) zorunludur.
- **C11 `_Atomic` vs C++20 `std::atomic` Köprüsü:** C11 `_Atomic(uint32_t)` tipi C++20 başlıklarına doğrudan açılmaz. SHM başlık yapılarındaki `ctrl_state`, `write_idx`, `read_idx` alanları **düz `uint32_t`** olarak tanımlanır ve aşağıdaki iki yöntemden biriyle erişilir:
  - **Yöntem 1 (Önerilen Ortak Köprü):** `c/include/gokay/shm_atomic_ops.h` + `c/src/shm_atomic_ops.c` (`-std=c11` ile derlenir, `<stdatomic.h>` kullanır ve `extern "C"` fonksiyonları olarak hem `gokay_safetyd` hem C++20 ikilileri tarafından çağrılır).
  - **Yöntem 2 (C++20 `std::atomic_ref`):** C++20 tarafında `static_assert(std::atomic_ref<uint32_t>::is_always_lock_free)` ve `static_assert(std::atomic_ref<uint32_t>::required_alignment <= alignof(uint32_t))` doğrulamasıyla `std::atomic_ref<uint32_t>` kullanılır.

### 3.2 Zaman Damgası ve CRC32 Kuralları
- **Zaman Tabanı (`CLOCK_MONOTONIC_RAW`):** Tüm C11 ve C++20 süreçleri **yalnızca** `clock_gettime(CLOCK_MONOTONIC_RAW, &ts)` ile üretilen `uint64_t timestamp_ns` (nanosaniye) değerini kullanır. Python `core/clock.py` içindeki süreç-başlangıç farkı (`_BOOT_PERF_COUNTER`) alma hatası native kodda kesinlikle tekrarlanmaz.
- **Bütünlük (`CRC32`):** IEEE 802.3 CRC32 (polinom `0xEDB88320`, başlangıç `0xFFFFFFFF`, çıkış XOR `0xFFFFFFFF`), her slot yapısının `[0 .. offsetof(T, crc32))` bayt aralığı üzerinden hesaplanır. `crc32` her zaman yapının **son 4 baytıdır (`offset 60..63`)**.

### 3.3 SHM Bölge Başlıkları (`c/include/gokay/shm_abi.h`)

```c
#define GOKAY_SHM_MAGIC          0x474B5931U /* "GKY1" */
#define GOKAY_SHM_SCHEMA_VERSION 1U
#define GOKAY_MAX_ESC_CHANNELS   8U

/* Wait-Free Triple Buffer Basligi: 128 Byte (2 x 64B cache line) */
typedef struct {
    /* Cache Line 0: Salt-okunur ustveri */
    uint32_t magic;
    uint32_t schema_version;
    uint32_t channel_id;
    uint32_t slot_size;
    uint32_t writer_pid;
    uint32_t flags;
    uint64_t init_ts_ns;
    uint8_t  _pad_l0[32];

    /* Cache Line 1: Atomik kontrol kelimesi (ayri cache line) */
    uint32_t ctrl_state;   /* [bit 31: fresh | bits 1..0: latest_idx] */
    uint32_t _pad_ctrl;
    uint64_t write_seq;
    uint8_t  _pad_l1[48];
} gokay_shm_triple_hdr_t;  /* static_assert(sizeof == 128) */

/* Lock-Free SPSC Ring Buffer Basligi: 192 Byte (3 x 64B cache line) */
typedef struct {
    /* Cache Line 0: Salt-okunur ustveri */
    uint32_t magic;
    uint32_t schema_version;
    uint32_t channel_id;
    uint32_t slot_size;
    uint32_t capacity;       /* 2^k, orn: 16 veya 8 */
    uint32_t capacity_mask;  /* capacity - 1 */
    uint32_t writer_pid;
    uint32_t overflow_policy;
    uint64_t init_ts_ns;
    uint8_t  _pad_l0[24];

    /* Cache Line 1: Yalnizca yazicinin guncelledigi indeks */
    uint32_t write_idx;
    uint32_t _pad_w;
    uint64_t dropped_count;
    uint8_t  _pad_l1[48];

    /* Cache Line 2: Yalnizca okuyucunun guncelledigi indeks */
    uint32_t read_idx;
    uint8_t  _pad_l2[60];
} gokay_shm_ring_hdr_t;    /* static_assert(sizeof == 192) */
```

### 3.4 Sabit Boyutlu Kanal Payload Yapıları (Her Biri 64 Byte, Doğal Hizalı)

```c
/* 0x01 SHM_SAFETY_STATE (64B) - flight_core -> gokay_safetyd */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    int32_t  alt_mm;
    int32_t  vertical_vel_mmps;
    int32_t  tilt_cdeg;               /* 0.01 derece */
    int32_t  cmd_vx_mmps;
    int32_t  cmd_vy_mmps;
    int32_t  cmd_vz_mmps;
    int32_t  cmd_yaw_cdps;            /* 0.01 deg/s */
    uint32_t payload_safety_ok_mask;  /* Bitmask: sensor/geofence/battery/module sagligi */
    uint8_t  mission_phase;           /* gokay_mission_phase_t */
    uint8_t  active_module_mode;      /* 0=NONE, 1=MODE1, 2=MODE2, 3=MODE3 */
    uint8_t  is_armed;                /* 0 veya 1 */
    uint8_t  request_payload_actuate; /* 0 veya 1 (moduler faydali yuk izni) */
    uint32_t watchdog_feed_seq;
    uint32_t _pad0;
    uint32_t crc32;                   /* offset 60 */
} gokay_safety_state_t;

/* 0x02 SHM_SAFETY_STATUS (64B) - gokay_safetyd -> flight_core */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint64_t daemon_alive_seq;
    uint32_t daemon_pid;
    uint32_t fault_flags;
    uint32_t last_trip_reason;
    uint8_t  watchdog_tripped;        /* 0 veya 1 */
    uint8_t  interlock_state;         /* 0=LOCKED, 1=ARMED_READY, 2=ACTUATING */
    uint8_t  relay_gpio_state;        /* 0=LOW(SAFE), 1=HIGH(ACTIVE) */
    uint8_t  uart_owner_state;        /* 0=MAVLINK_PROC, 1=SAFETYD_TAKEOVER */
    uint8_t  _pad0[20];
    uint32_t crc32;                   /* offset 60 */
} gokay_safety_status_t;

/* 0x03 SHM_FINAL_FLIGHT_CMD (64B) - flight_core -> pixhawk_mavlink */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint64_t source_capture_ns;
    float    vx_mps;
    float    vy_mps;
    float    vz_mps;
    float    yaw_rate_dps;
    float    braking_factor;
    uint8_t  dominant_source_id;
    uint8_t  mission_phase;
    uint8_t  active_module_mode;
    uint8_t  payload_act_approved;    /* Moduler faydali yuk aktivasyon onayi */
    uint8_t  watchdog_tripped;
    uint8_t  _pad0[11];
    uint32_t crc32;                   /* offset 60 */
} gokay_flight_cmd_t;

/* 0x04 SHM_EMERGENCY_OVERRIDE (64B) - gokay_safetyd -> pixhawk_mavlink */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint32_t reason_code;
    uint8_t  override_active;         /* 0 veya 1 */
    uint8_t  target_mav_mode;         /* or. LOITER=5, LAND=9, RTL=6 */
    uint8_t  payload_lock_cmd;        /* 1=ZORLA KILITLE */
    uint8_t  _pad0[37];
    uint32_t crc32;                   /* offset 60 */
} gokay_emg_override_t;

/* 0x05 SHM_SENSOR_GPS (64B) - pixhawk_mavlink/gps_driver -> flight_core */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    int64_t  north_mm;
    int64_t  east_mm;
    int32_t  down_mm;
    int32_t  lat_1e7;
    int32_t  lon_1e7;
    int32_t  alt_msl_mm;
    uint16_t hdop_cm;
    uint8_t  fix_type;
    uint8_t  satellites_visible;
    uint8_t  valid;
    uint8_t  _pad0[7];
    uint32_t crc32;                   /* offset 60 */
} gokay_gps_rtk_t;

/* 0x06 SHM_SENSOR_RADAR (64B) - TFmini-S/TF02-Pro/MAVLink/Radar -> flight_core */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    int32_t  surface_dist_mm;
    int32_t  vertical_vel_mmps;
    uint16_t signal_quality_pct;
    uint8_t  sensor_kind;             /* 0=TFMINI_S, 1=TF02_PRO, 2=MAV_DIST, 3=RADAR_24GHZ */
    uint8_t  valid;
    uint8_t  _pad0[32];
    uint32_t crc32;                   /* offset 60 */
} gokay_radar_alt_t;

/* 0x07 SHM_SENSOR_MOTORS_IMU (64B) - pixhawk_mavlink -> flight_core (4x aktif Quad + 2 yedek BOM, 8 kanal ABI rezervi) */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint16_t rpm[GOKAY_MAX_ESC_CHANNELS];        /* 16B: kanal 0..3 Quad (8'e kadar rezerv) */
    int16_t  current_ca[GOKAY_MAX_ESC_CHANNELS]; /* 16B: 0.01 A */
    int16_t  roll_cdeg;
    int16_t  pitch_cdeg;
    uint16_t yaw_cdeg;
    uint16_t throttle_cpct;
    uint8_t  motor_count;             /* 4 (Quadcopter BOM: 4 aktif + 2 yedek) veya 6/8 */
    uint8_t  armed;
    uint8_t  mav_mode;
    uint8_t  valid;
    uint32_t crc32;                   /* offset 60 */
} gokay_motor_imu_t;

/* 0x08 SHM_SENSOR_LIDAR (64B) - opsiyonel engel mesafesi -> flight_core */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    int32_t  min_dist_mm;
    int32_t  obs_x_mm;
    int32_t  obs_y_mm;
    int32_t  obs_z_mm;
    uint16_t points_count;
    uint8_t  valid;
    uint8_t  _pad0[25];
    uint32_t crc32;                   /* offset 60 */
} gokay_lidar_scan_t;

/* 0x09 SHM_VISION_TARGET (64B) - vision_proc (Core 1-2) -> flight_core (Core 3) */
typedef struct {
    uint64_t seq;
    uint64_t capture_ts_ns;
    uint64_t publish_ts_ns;
    uint32_t frame_id;
    uint32_t track_id;
    int32_t  u_px_q16;                /* Q16.16 sabit nokta piksel X */
    int32_t  v_px_q16;                /* Q16.16 sabit nokta piksel Y */
    uint32_t conf_q16;                /* Q16.16 guven [0..65536] */
    uint32_t proc_time_us;
    uint16_t width_px;
    uint16_t height_px;
    uint8_t  target_detected;
    uint8_t  target_locked_3f;        /* 3 ardisik kare kilit onayli */
    uint8_t  target_class;            /* 0=insan, 1=arac, 2=drone */
    uint8_t  valid;
    uint8_t  _pad0[4];
    uint32_t crc32;                   /* offset 60 */
} gokay_vision_target_t;

/* 0x0A SHM_MODULE_IDENTITY (64B) - module_mgr (Core 0) -> flight_core (Core 3) */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint8_t  uid[16];
    uint8_t  mode_enum;               /* 0=NONE(SAFE_IDLE), 1=MODE1, 2=MODE2, 3=MODE3 */
    uint8_t  tag_present;
    uint8_t  provider_kind;           /* 0=NONE, 1=SIM_FILE, 2=HW_NFC */
    uint8_t  armed_lock_rejected;     /* ARMED iken degisim reddedildiyse 1 */
    uint8_t  _pad0[24];
    uint32_t crc32;                   /* offset 60 */
} gokay_module_id_t;

/* 0x0C SHM_MAVLINK_HEARTBEAT (64B) - pixhawk_mavlink -> gokay_safetyd */
typedef struct {
    uint64_t seq;
    uint64_t timestamp_ns;
    uint64_t last_pixhawk_hb_ns;
    uint32_t mavlink_pid;             /* UART devralma oncesi SIGKILL/ESRCH icin */
    uint32_t tx_seq;
    uint32_t rx_packet_count;
    uint16_t autopilot_custom_mode;
    uint8_t  pixhawk_connected;
    uint8_t  autopilot_armed;
    uint8_t  uart_lock_held;          /* flock + TIOCEXCL durumu */
    uint8_t  self_failsafe_active;
    uint8_t  _pad0[18];
    uint32_t crc32;                   /* offset 60 */
} gokay_mavlink_hb_t;
```

---

## 4. Tam Kanal Matrisi

### 4.1 POSIX SHM Kanalları (`0x01` .. `0x0C` — Sıfır ZeroMQ)

| ID | Kanal / SHM Yolu | Mekanizma & Topoloji | Yazıcı -> Okuyucu | Hedef Frekans | Timeout / Stale Eşiği |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `0x01` | `SHM_SAFETY_STATE`<br>`/dev/shm/gokay_safety_state` | Wait-Free Triple Buffer (`SPSC`, 128B hdr + 3×64B = `320 B`) | `flight_core` -> `gokay_safetyd` | 50–200 Hz (5 Hz uykuda ≤ 50 ms ara kalp atışı) | **200 ms sabit** (her uçuş/bekleme modunda). Aşım veya CRC hatasında `gokay_safetyd` röle `LOW` + `LOITER`. |
| `0x02` | `SHM_SAFETY_STATUS`<br>`/dev/shm/gokay_safety_status` | Wait-Free Triple Buffer (`SPSC`, `320 B`) | `gokay_safetyd` -> `flight_core` | 200 Hz | **100 ms** (`gokay_safetyd` durursa `flight_core` uyarı + `EMERGENCY_HOLD`). |
| `0x03` | `SHM_FINAL_FLIGHT_CMD`<br>`/dev/shm/gokay_final_cmd` | Lock-Free SPSC Ring (`N=16`, 192B hdr + 16×64B = `1216 B`) | `flight_core` -> `pixhawk_mavlink` | 5–100 Hz | **200 ms** (kesilirse `pixhawk_mavlink` self-failsafe `LOITER` + `v=0`). |
| `0x04` | `SHM_EMERGENCY_OVERRIDE`<br>`/dev/shm/gokay_emg_override` | Lock-Free SPSC Ring (`N=8`, 192B hdr + 8×64B = `704 B`) | `gokay_safetyd` -> `pixhawk_mavlink` | Olay anında + 200 Hz durum | **≤ 5 ms** tepki. `pixhawk_mavlink` donduysa (`0x0C` timeout) `gokay_safetyd` önce GPIO röle `LOW`, sonra `SIGKILL` + `ESRCH` doğrulayıp `/dev/ttyAMA0` devralır. |
| `0x05` | `SHM_SENSOR_GPS`<br>`/dev/shm/gokay_sns_gps` | Wait-Free Triple Buffer (`SPSC`, `320 B`) | `pixhawk_mavlink` -> `flight_core` | 5 / 30 Hz | Aktif: `300 ms`; 5 Hz Nöbet: `500 ms`. |
| `0x06` | `SHM_SENSOR_RADAR`<br>`/dev/shm/gokay_sns_radar` | Wait-Free Triple Buffer (`SPSC`, `320 B`) | `rangefinder_uart` / `pixhawk_mavlink` -> `flight_core` | 5 / 50 Hz | Aktif: `150 ms`; 5 Hz Nöbet: `350 ms`. |
| `0x07` | `SHM_SENSOR_MOTORS_IMU`<br>`/dev/shm/gokay_sns_motors` | Wait-Free Triple Buffer (`SPSC`, `320 B`) | `pixhawk_mavlink` -> `flight_core` | 5 / 50 Hz | Aktif: `150 ms`; 5 Hz Nöbet: `350 ms`. |
| `0x08` | `SHM_SENSOR_LIDAR`<br>`/dev/shm/gokay_sns_lidar` | Wait-Free Triple Buffer (`SPSC`, `320 B`) | `pixhawk_mavlink` / `lidar_driver` -> `flight_core` | 5 / 30 Hz | Aktif: `150 ms`; 5 Hz Nöbet: `350 ms` (donanımda yoksa `valid=0`). |
| `0x09` | `SHM_VISION_TARGET`<br>`/dev/shm/gokay_vision_target` | Wait-Free Triple Buffer (`SPSC`, `320 B`) | `vision_proc` -> `flight_core` | 25–30 Hz (tracker) / 5 Hz | Aktif: `150 ms`; 5 Hz Nöbet: `350 ms`. Bayatsa `flight_core` **asla bloklanmaz**, `target_detected=0` sayar. |
| `0x0A` | `SHM_MODULE_IDENTITY`<br>`/dev/shm/gokay_module_id` | Wait-Free Triple Buffer (`SPSC`, `320 B`) | `module_mgr` -> `flight_core` | 2 Hz / Değişimde | `2000 ms`; zaman aşımında güvenli varsayılan `NONE (SAFE_IDLE)`. |
| `0x0B` | `SHM_CAMERA_FRAMES`<br>`/run/gokay/cam_shm.sock` | GStreamer `shmsink` -> `shmsrc` (`SPSC`, `shm-size=16777216`, `wait-for-connection=false`, `sync=false`) | `gokay_camd` -> `vision_proc` | 30 FPS (`416x416`) | `100 ms` (pipeline `queue max-size-buffers=1..2 leaky=downstream` ile RTSP kolunu korur). |
| `0x0C` | `SHM_MAVLINK_HEARTBEAT`<br>`/dev/shm/gokay_mavlink_hb` | Wait-Free Triple Buffer (`SPSC`, `320 B`) | `pixhawk_mavlink` -> `gokay_safetyd` | 50–100 Hz | **200 ms sabit**. Aşım veya `kill(mavlink_pid, 0) == ESRCH` durumunda UART Devralma Protokolü (Durum B) tetiklenir. |

### 4.2 ZeroMQ Kanalları (`Z01` .. `Z08` — Non-RT Kontrol, Telemetri ve Kara Kutu)

| ID | Topic | ZMQ Kalıbı & Uç Nokta | HWM / CONFLATE | Yayıncı -> Abone | Frekans | Notlar |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `Z01` | `telemetry/battery_pdb` | `PUB/SUB` `ipc:///run/gokay/battery.sock` | `CONFLATE=1`, `HWM=4` | `pixhawk_mavlink` -> `flight_core`, `blackbox_sqlite` | 2 Hz | 12S voltaj, toplam akım, %, PDB sıcaklık (`max_age=2000 ms`). |
| `Z02` | `telemetry/safety_events` | **`PUSH` (connect) -> `PULL` (bind)** `ipc:///run/gokay/safety_events.sock` | `CONFLATE=0`, `HWM=512` | `flight_core`, `pixhawk_mavlink`, `vision_proc`, `module_mgr` -> `blackbox_sqlite` | Olay anında | Çoklu üretici tek tüketici için `PUB bind` çakışmasını (`EADDRINUSE`) önler (`gokay_safetyd` buraya yazmaz; durumunu `0x02` üzerinden `flight_core` raporlar). |
| `Z03` | `telemetry/decision_audit` | `PUB/SUB` `ipc:///run/gokay/decision_audit.sock` | `CONFLATE=0`, `HWM=256` | `flight_core` -> `blackbox_sqlite` | Değişimde + 5 Hz | `DecisionAudit` karar kayıtları. |
| `Z04` | `telemetry/system_health` | `PUB/SUB` `ipc:///run/gokay/system_health.sock` | `CONFLATE=1`, `HWM=4` | `flight_core` / `gokay_launcher` -> `blackbox_sqlite` | 2 Hz | CPU, RAM, RPi 4 SoC sıcaklık, `get_throttled`, jitter. |
| `Z05` | `telemetry/blackbox_snapshot` | `PUB/SUB` `ipc:///run/gokay/bb_snapshot.sock` | `CONFLATE=0`, `HWM=128` | `flight_core` -> `blackbox_sqlite` | 10–30 Hz | `SyncedSensorBundle` + `FinalFlightCommand` + `SafetyStatus` log kopyası (Core 3 disk I/O görmez). |
| `Z06` | `gcs/pilot_cmd` & `mission/control` | `PUB/SUB` `ipc:///run/gokay/gcs_cmd.sock` | `CONFLATE=0`, `HWM=64` | `gcs_gateway` -> `flight_core`, `pixhawk_mavlink` | Olay anında / ≤ 20 Hz | YKI'den gelen mod, ARM/DISARM, TAKEOFF, RTL, manuel hız komutları. |
| `Z07` | `flight_core/status` | `PUB/SUB` `ipc:///run/gokay/fc_status.sock` | `CONFLATE=1`, `HWM=4` | `flight_core` -> `gcs_gateway`, `gokay_camd` | 10–25 Hz | Aktif faz, waypoint, baskın kaynak, `mode1/2/3`, RTSP OSD bilgisi. |
| `Z08` | `sitl/telemetry` | `PUB/SUB` `tcp://127.0.0.1:5669` | `CONFLATE=1`, `HWM=4` | `sitl_adapter` -> `gcs_gateway`, `vision_sim` | ~25 Hz | Yalnızca geliştirme PC'si SITL/Gazebo ortamı; RPi 4 uçuşunda kapalı. |

---

## 5. Tazelik (Stale-Data) Düzeltmesi, Çökme Kurtarma ve `/dev/shm` Yaşam Döngüsü

### 5.1 5 Hz Nöbet Modu Stale Eşikleri
Mevcut Python kodunda (`config/settings.py`) `PASSIVE_STANDBY_HZ = 5.0` (`200 ms` periyot) iken `SENSOR_MAX_AGE_*` eşikleri `100–150 ms` sabit olduğu için nöbet modunda sahte stale hataları oluşmaktadır. Sözleşme kuralı:
- `STANDBY_5HZ` modunda tüm sensör ve `VisionTarget` bayatlık eşikleri **`max(active_max_age_ms, 350 ms)`** (`>= 1.75 × 200 ms`) olarak uygulanır.
- Güvenlik kalp atışları (`0x01 SHM_SAFETY_STATE`, `0x03 SHM_FINAL_FLIGHT_CMD`, `0x0C SHM_MAVLINK_HEARTBEAT`) moddan bağımsız **sabit `200 ms`** kalır; `flight_core` 5 Hz uyku penceresi boyunca `<= 50 ms` aralıklarla ara heartbeat (`watchdog_feed_seq`) yayınlar.

### 5.2 Çökme Kurtarma (Crash Recovery) ve UART Tek-Yazıcı Devralma
1. **SHM Yazıcı Çökmesi:**
   - Wait-free Triple Buffer ve SPSC Ring kilit içermediği için okuyucu hiçbir koşulda deadlock'a düşmez.
   - `now_ns - slot.timestamp_ns > max_age_ns` veya `kill(hdr->writer_pid, 0) == -1 && errno == ESRCH` tespit edildiğinde kanal bayat sayılır.
   - `vision_proc` çökerse `flight_core` hedef kilidini sıfırlar ve GPS/Radar/IMU ile devam eder.
   - `flight_core` çökerse veya `SIGSTOP` ile donarsa `gokay_safetyd` `<= 200 ms` içinde faydalı yük rölesini `LOW` yapar ve `0x04` üzerinden `pixhawk_mavlink`'e `LOITER` + `v=0` bastırır (**Durum A**).
   - `pixhawk_mavlink` çökerse veya donarsa (`0x0C` `> 200 ms`): `gokay_safetyd` önce faydalı yük rölesini `LOW` yapar, sonra `mavlink_pid`'e `SIGKILL` yollar, `ESRCH` doğruladıktan sonra `/dev/ttyAMA0` portunu devralıp statik bayt dizisinden `MAV_CMD_NAV_LOITER_UNLIM` gönderir (**Durum B**).
   - `flight_core` yeniden başlatılırsa `gokay_safetyd` ilk karede kilidi açmaz; ardışık **10 geçerli döngü (`50 ms`)** CRC32 + artan `seq` + taze `CLOCK_MONOTONIC_RAW` doğrulaması bekler.
2. **SHM Okuyucu Çökmesi:**
   - `blackbox_sqlite` veya `vision_proc` ölürse üreticiler asla duraksamaz; ZMQ `PUSH`/`PUB` `HWM` sınırına ulaşınca eski/taşan mesajları bloklamadan düşürür.

### 5.3 `/dev/shm` ve `/run/gokay` Yaşam Döngüsü & İzinler
- **Kullanıcı & İzinler:** Tüm uçuş servisleri `gokay:gokay` kullanıcısı altında çalışır.
  - `/dev/shm/gokay_*`: `shm_open(..., O_CREAT | O_RDWR, 0660)` (`umask(0007)`).
  - `/run/gokay/*.sock`: `systemd` `RuntimeDirectory=gokay`, `RuntimeDirectoryMode=0750`.
- **Boyut Bütçesi:** Kontrol/sensör SHM kanalları toplamı `< 8 KB`, GStreamer `cam_shm` tamponu `16 MB` (`shm-size=16777216`). Toplam `/dev/shm` tüketimi `< 20 MB` olup 4 GB RPi 4'ün ~2 GB `tmpfs` sınırının `%1`'inin altındadır.
- **Açılış & Kapanış Temizliği:**
  - `gokay-preinit` (servisler başlamadan önce `ExecStartPre`): önceki çökmeden kalan `/dev/shm/gokay_*` ve `/run/gokay/*.sock` dosyalarını temizler (`shm_unlink` / `unlink`).
  - Üretici başlatma sırası: `shm_open` -> `ftruncate` -> `mmap` -> tüm bellek sayfalarını sıfırlama (pre-fault) -> `magic`, `schema_version`, `channel_id`, `slot_size`, `writer_pid` yazımı -> RT süreçlerde `mlockall(MCL_CURRENT | MCL_FUTURE)` + 64 KB stack pre-faulting.
