# GÖKAY İHA TAKIMI — Bağımsız C11 Güvenlik Süreci (`gokay_safetyd`) Tasarım Notu

> **Amaç:** C++20 `flight_core` veya `pixhawk_mavlink` süreçleri donmuş, çökmüş veya `SIGSTOP` almış olsa bile, **28 kg MTOW 4 aktif + 2 yedek Hobbywing X8 G2 Quadcopter İHA** (`12S8P` Aspilsan INR18650A28 `44.4V / 22.4Ah`, `Matek FCHUB-12S V2` PDB) ve **modüler faydalı yüklerinin** (`MODE1..MODE3`) fiziksel güvenliğini garanti altına alacak, MISRA-C:2012 ilkelerine yakın, sıfır dinamik bellekli (`0 malloc`, `0 libstdc++`, `0 libzmq`) deterministik C11 daemon sürecinin (`c/safety_daemon/gokay_safetyd.c`) kesinleşmiş mimari tasarımıdır.  
> **Bağlayıcı Sözleşmeler:** [IPC_CONTRACT.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IPC_CONTRACT.md), [ARCHITECTURE_DECISIONS.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/ARCHITECTURE_DECISIONS.md) (`ADR-001`, `ADR-003`, `ADR-005`, `ADR-008`, `ADR-009`), [shm_abi.h](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/include/gokay/shm_abi.h).

> [!WARNING]
> **12S Güç & `XR 6S 30A` BMS Güvenlik Notu:** [PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx) içindeki `2× XR 6S 30A` BMS modülünün `30 A` sürekli akım limiti, 28 kg `4× Hobbywing X8 G2` itki sisteminin gerçek uçuş akımının (`~70–140+ A`) çok altındadır. Ana deşarj hattında `30 A` BMS kullanımı uçuş ortası ani güç kesintisi riski taşıdığından BMS yalnız şarj/dengeleme için kullanılmalı veya deşarj hattından bypass edilmelidir.

---

## 1. Mimari Konumlandırma ve Core 3 İzolasyonu

Raspberry Pi 4 üzerinde `isolcpus=domain,managed_irq,3 nohz_full=3 rcu_nocbs=3 irqaffinity=0` ile ayrılmış **Core 3** üzerinde `gokay_safetyd` ayrı bir işletim sistemi süreci (PID) olarak en yüksek gerçek-zamanlı öncelikle (`SCHED_FIFO priority = 80`) çalışır (`gokay_safetyd (80) > pixhawk_mavlink (65) > flight_core (60)`):

```text
[ flight_core (C++20, Core 3, FIFO 60) ]        [ pixhawk_mavlink (C++20, Core 3, FIFO 65) ]
   │  0x01 SHM_SAFETY_STATE (Triple Buf)           │  0x0C SHM_MAVLINK_HEARTBEAT (Triple Buf)
   ▼                                               ▼
[ gokay_safetyd (Saf C11, Core 3, SCHED_FIFO 80 — 0 malloc, 0 libzmq, 0 libstdc++) ]
   ├──► 0x02 SHM_SAFETY_STATUS (Triple Buf) ──► flight_core
   ├──► 0x04 SHM_EMERGENCY_OVERRIDE (SPSC Ring) ──► pixhawk_mavlink (Durum A)
   ├──► Donanım Watchdog (/dev/watchdog — BCM2835 HW WDT, tek sahip)
   ├──► Modüler Faydalı Yük Röle / MOSFET / Servo Kesme GPIO (PAYLOAD_ARM_INTERLOCK)
   └──► /dev/ttyAMA0 (TELEM2 UART — Yalnızca Durum B'de SIGKILL+ESRCH sonrası devralma)
```

> **Sıfır ZeroMQ ve Sıfır Eski Yük Sembolü:** `gokay_safetyd` ve `c/` + `cpp/` katmanlarında `libzmq`, dinamik bellek tahsisi ve arşivlenmiş eski kara aracı/kepçe (`IKA`/`WGM46`) sembolleri kesinlikle yer almaz.

---

## 2. Bellek ve Kodlama Kısıtları (Saf C11)

1. **Dinamik Bellek Tahsisi Yasaktır (`No Heap / No malloc`):**
   - `malloc`, `calloc`, `realloc`, `free` kesinlikle kullanılmaz (`nm -u` CI kapısı).
   - Tüm tamponlar derleme zamanında sabit boyutludur; başlatmada `mlockall(MCL_CURRENT | MCL_FUTURE)` (ayrıcalıksız konteynerda non-fatal) ve **64 KB stack pre-faulting** uygulanır.
2. **Kesin Tip Güvenliği ve Sabit Genişlikli Tipler (`<stdint.h>`):**
   - Karşılaştırmalar kayan nokta yerine **sabit noktalı tamsayı (`mm`, `mm/s`, `cdeg`)** cinsinden yapılır (`200 ms` watchdog eşiği = `200000000ULL` ns).
   - `#pragma pack(1)` yasaktır; doğal hizalama, açık `_pad` alanları ve `_Static_assert` zorunludur.
3. **Zaman Tabanı ve Bütünlük:**
   - Yalnızca `clock_gettime(CLOCK_MONOTONIC_RAW, &ts)` (`uint64_t timestamp_ns`) kullanılır.
   - Her 64-byte slot son 4 baytında (`offset 60`) IEEE 802.3 CRC32 taşır (`gokay_crc32_ieee`).
4. **Kontrol Akışı:**
   - Özyineleme (recursion) ve `goto` yasaktır; tüm döngüler üst sınırlıdır (`bounded loops`).

---

## 3. POSIX SHM Primitifleri (Wait-Free Triple Buffer + Lock-Free SPSC Ring)

> [!IMPORTANT]
> **Klasik `SeqLock` Yasaktır (`ADR-003`):** Atomik olmayan veri yükü (payload) okuyan klasik `SeqLock`, C11 (§5.1.2.4) ve C++20 (`[intro.races]`) bellek modelinde **Data Race / Undefined Behavior (UB)** oluşturduğu ve yazıcı ölünce okuyucuyu spin döngüsünde bırakabildiği için kaldırılmıştır.

Ortak ABI başlığı [shm_abi.h](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/include/gokay/shm_abi.h) ve C11 atomik köprüsü [shm_atomic_ops.h](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/include/gokay/shm_atomic_ops.h) üzerinden iki race-free primitif kullanılır:

1. **Wait-Free Triple Buffering (`0x01`, `0x02`, `0x0C`):**
   - `gokay_shm_triple_hdr_t` (`128 B`, 2 × 64B cache line) + 3 özdeş 64-byte slot.
   - `ctrl_state` (`[bit 31: FRESH_FLAG | bits 1..0: LATEST_IDX]`) yalnızca `gokay_triple_publish` / `gokay_triple_consume` atomik `acq_rel` takaslarıyla güncellenir; yazıcı ve okuyucu aynı anda aynı slota asla erişmez.
   - **`0x01 SHM_SAFETY_STATE` (`/dev/shm/gokay_safety_state`, `flight_core -> gokay_safetyd`):** `alt_mm`, `vertical_vel_mmps`, `tilt_cdeg`, `cmd_vx_mmps..cmd_yaw_cdps`, `payload_safety_ok_mask`, `mission_phase`, `active_module_mode` (`0=NONE, 1=MODE1, 2=MODE2, 3=MODE3`), `is_armed`, `request_payload_actuate`, `watchdog_feed_seq`.
   - **`0x02 SHM_SAFETY_STATUS` (`/dev/shm/gokay_safety_status`, `gokay_safetyd -> flight_core`):** `daemon_alive_seq`, `daemon_pid`, `fault_flags`, `last_trip_reason`, `watchdog_tripped`, `interlock_state` (`LOCKED/ARMED_READY/ACTUATING`), `relay_gpio_state`, `uart_owner_state`.
   - **`0x0C SHM_MAVLINK_HEARTBEAT` (`/dev/shm/gokay_mavlink_hb`, `pixhawk_mavlink -> gokay_safetyd`):** `last_pixhawk_hb_ns`, `mavlink_pid`, `tx_seq`, `rx_packet_count`, `pixhawk_connected`, `autopilot_armed`, `uart_lock_held`, `self_failsafe_active`.
2. **Lock-Free SPSC Ring Buffer (`0x04` ve `0x03`):**
   - `gokay_shm_ring_hdr_t` (`192 B`, `write_idx` ve `read_idx` ayrı 64B cache satırlarında).
   - **`0x04 SHM_EMERGENCY_OVERRIDE` (`/dev/shm/gokay_emg_override`, `gokay_safetyd -> pixhawk_mavlink`, `N=8`):** `reason_code`, `override_active`, `target_mav_mode` (`LOITER=5`), `payload_lock_cmd` (`1=FORCE LOCK`).

---

## 4. `PAYLOAD_ARM_INTERLOCK` ve TELEM2 UART Tek-Yazıcı Tahkimi

`gokay_safetyd` `200 Hz` (`5 ms` periyot) sabit döngüde çalışır ve `/dev/watchdog` donanım zamanlayıcısını besler (`flight_core` çökse bile gereksiz 15s RPi reboot'unu önlemek için `gokay_safetyd` canlıyken `/dev/watchdog` beslemeye devam eder):

1. **Varsayılan Güvenli Başlangıç:**
   - Başlangıçta faydalı yük röle/MOSFET kesme GPIO pinini **`LOW` (Kilitli)** tutar (`interlock_state = GOKAY_INTERLOCK_LOCKED`, `relay_gpio_state = 0`).
2. **Modüler `PAYLOAD_ARM_INTERLOCK` Kuralları:**
   - `active_module_mode == GOKAY_MODULE_NONE` (`0`) ise röle GPIO **koşulsuz `LOW`** kalır.
   - `is_armed == 0` ise röle GPIO `LOW` kalır (`LOCKED`).
   - `is_armed == 1` iken `active_module_mode` değişimi girişimi veya `payload_safety_ok_mask == 0` / CRC32 hatası / `> 200 ms` zaman aşımı durumunda röle GPIO derhal `LOW` yapılır.
   - Yalnızca `watchdog_ok == 1` VE `is_armed == 1` VE `active_module_mode` (`MODE1..MODE3`) geçerli VE `request_payload_actuate == 1` VE `payload_safety_ok_mask` ilgili modül bitlerini sağladığında (ardışık debounce doğrulamasıyla) röle izni (`ACTUATING`) verilir.
   - `flight_core` yeniden başlatıldığında kilit ilk karede açılmaz; ardışık **10 geçerli döngü (`50 ms`)** boyunca CRC32 + artan `seq` + taze `CLOCK_MONOTONIC_RAW` doğrulanması beklenir.
3. **TELEM2 (`/dev/ttyAMA0`) Tek-Yazıcı Tahkim Protokolü (`ADR-005`):**
   - **Normal Çalışma:** `/dev/ttyAMA0` (`921600`) portu `flock(LOCK_EX | LOCK_NB)` ve `ioctl(TIOCEXCL)` ile yalnızca `pixhawk_mavlink` tarafından tutulur; `gokay_safetyd` UART'a yazmaz.
   - **Durum A (`flight_core` dondu/çöktü `> 200 ms`, `pixhawk_mavlink` canlı):** `gokay_safetyd` faydalı yük röle GPIO'sunu derhal `LOW` yapar ve `0x04 SHM_EMERGENCY_OVERRIDE` üzerinden `pixhawk_mavlink`'e `MAV_CMD_NAV_LOITER_UNLIM` + `v=0` + `payload_lock_cmd=1` bastırır. Tek UART yazıcısı korunur.
   - **Durum B (`pixhawk_mavlink` dondu/çöktü — `0x0C` `> 200 ms` veya `kill(mavlink_pid, 0) == -1 && errno == ESRCH`):** `gokay_safetyd` önce faydalı yük rölesini `LOW` yapar, ardından `mavlink_pid` sürecine **`SIGKILL`** gönderir, `kill(mavlink_pid, 0) == -1 && errno == ESRCH` ile sürecin tamamen kapandığını doğruladıktan **sonra** `/dev/ttyAMA0` portunu devralır (`uart_owner_state = GOKAY_UART_OWNER_SAFETYD`) ve statik bayt dizisinden `MAV_CMD_NAV_LOITER_UNLIM` gönderir.
