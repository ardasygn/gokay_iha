# GÖKAY İHA TAKIMI — Bağımsız C11 Güvenlik Süreci (`gokay_safetyd`) Tasarım Notu

> **Amaç:** C++20 `gokay_flight_core` veya `gokay_pixhawk_mavlink` süreçleri donmuş, çökmüş veya `SIGSTOP` almış olsa bile, **28 kg MTOW 4 aktif + 2 yedek Hobbywing X8 G2 Quadcopter İHA** (`12S8P` Aspilsan INR18650A28 `44.4 V / 22400 mAh`, `Matek FCHUB-12S V2` PDB, `Matek MikroBEC 5V/12V`, `RadioMaster Boxer CC2500 + İHA RC Alıcı`) ve **modüler faydalı yüklerinin** (`MODE1..MODE3`) fiziksel güvenliğini garanti altına alacak, sıfır dinamik bellekli (`0 malloc`, `0 libstdc++`, `0 libzmq`) deterministik Saf C11 daemon sürecinin ([gokay_safetyd.c](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/safety_daemon/gokay_safetyd.c), [gokay_safetyd_core.c](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/safety_daemon/gokay_safetyd_core.c), [safety_daemon.h](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/include/gokay/safety_daemon.h)) kesinleşmiş mimari tasarımıdır.  
> **Bağlayıcı Sözleşmeler:** [IPC_CONTRACT.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IPC_CONTRACT.md), [ARCHITECTURE_DECISIONS.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/ARCHITECTURE_DECISIONS.md) (`ADR-001`, `ADR-003`, `ADR-005`, `ADR-008`, `ADR-009`), [shm_abi.h](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/include/gokay/shm_abi.h).

> [!WARNING]
> **12S Güç & `XR 6S 30A` BMS Güvenlik Notu:** [PARÇA.docx](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/elektronik%20devre%20bilgi/PAR%C3%87A.docx) içindeki `2× XR 6S 30A` BMS modülünün `30 A` sürekli akım limiti, 28 kg `4× Hobbywing X8 G2` itki sisteminin gerçek uçuş akımının (`~70–140+ A`) çok altındadır. Ana deşarj hattında `30 A` BMS kullanımı uçuş ortası ani güç kesintisi riski taşıdığından BMS yalnız şarj/dengeleme için kullanılmalı veya Kademe (b) öncesi deşarj hattından bypass edilmelidir.

---

## 1. Mimari Konumlandırma ve Core 3 İzolasyonu

Raspberry Pi 4 üzerinde [cmdline-rpi4-rt.txt](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/deploy/systemd/cmdline-rpi4-rt.txt) (`isolcpus=3 nohz_full=3 rcu_nocbs=3 irqaffinity=0`) ve [gokay-safetyd.service](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/deploy/systemd/gokay-safetyd.service) (`CPUAffinity=3`, `CPUSchedulingPolicy=fifo`, `CPUSchedulingPriority=80`, `LimitMEMLOCK=infinity`) ile ayrılmış **Core 3** üzerinde `gokay_safetyd` ayrı bir işletim sistemi süreci (PID) olarak en yüksek gerçek-zamanlı öncelikle çalışır (`gokay_safetyd (80) > gokay_pixhawk_mavlink (65) > gokay_flight_core (60)` — sıfır Python uçuş süreci):

```text
[ gokay_flight_core (C++20, Core 3, FIFO 60) ]  [ gokay_pixhawk_mavlink (C++20, Core 3, FIFO 65) ]
   │  0x01 SHM_SAFETY_STATE (Triple Buf)           │  0x0C SHM_MAVLINK_HEARTBEAT (Triple Buf)
   ▼                                               ▼
[ gokay_safetyd (Saf C11, Core 3, SCHED_FIFO 80 — 0 malloc, 0 libzmq, 0 libstdc++) ]
   ├──► 0x02 SHM_SAFETY_STATUS (Triple Buf) ──► gokay_flight_core
   ├──► 0x04 SHM_EMERGENCY_OVERRIDE (SPSC Ring) ──► gokay_pixhawk_mavlink (Durum A)
   ├──► Donanım Watchdog (/dev/watchdog — WDIOC_KEEPALIVE / byte ping, kapanışta 'V')
   ├──► Modüler Faydalı Yük Röle / MOSFET / Servo Kesme Durumu (PAYLOAD_ARM_INTERLOCK)
   └──► /dev/ttyAMA0 (TELEM2 UART — Yalnızca Durum B'de SIGKILL+ESRCH sonrası devralma)
```

> **Sıfır ZeroMQ ve Sıfır Eski Yük Sembolü:** `gokay_safetyd` (`gokay_c_abi` + `gokay_safetyd_lib`) ve `c/` + `cpp/` katmanlarında `libzmq`, dinamik bellek tahsisi ve eski tek-amaçlı bırakma sembolleri kesinlikle yer almaz.

---

## 2. Bellek ve Kodlama Kısıtları (Saf C11)

1. **Dinamik Bellek Tahsisi Yasaktır (`No Heap / No malloc`):**
   - `malloc`, `calloc`, `realloc`, `free` kesinlikle kullanılmaz (`nm -u` CI kapısı).
   - Tüm tamponlar derleme zamanında sabit boyutludur (`gokay_safetyd_ctx_t`, `gokay_safetyd_config_t`); `gokay_safetyd_apply_rt_hardening(3, 80, &mlock_ok)` içinde `mlockall(MCL_CURRENT | MCL_FUTURE)` (ayrıcalıksız konteynerda non-fatal) ve **64 KB stack pre-faulting** (`GOKAY_SAFETYD_STACK_PREFAULT_BYTES = 65536U`) uygulanır.
2. **Kesin Tip Güvenliği ve Sabit Genişlikli Tipler (`<stdint.h>`):**
   - Karşılaştırmalar kayan nokta yerine **sabit noktalı tamsayı (`mm`, `mm/s`, `cdeg`)** cinsinden yapılır (`GOKAY_SAFETYD_TIMEOUT_NS = 200000000ULL` = `200 ms`).
   - `#pragma pack(1)` yasaktır; doğal hizalama, açık `_pad` alanları ve `GOKAY_STATIC_ASSERT` (`_Static_assert`) zorunludur.
3. **Zaman Tabanı ve Bütünlük:**
   - Yalnızca `clock_gettime(CLOCK_MONOTONIC_RAW, &ts)` (`gokay_safetyd_monotonic_now_ns()`) kullanılır.
   - Her 64-byte slot son 4 baytında (`offset 60`) IEEE 802.3 CRC32 taşır (`gokay_crc32_ieee`).
4. **Kontrol Akışı:**
   - Özyineleme (recursion) ve `goto` yasaktır; tüm döngüler üst sınırlıdır (`bounded loops`).

---

## 3. POSIX SHM Primitifleri (Wait-Free Triple Buffer + Lock-Free SPSC Ring)

> [!IMPORTANT]
> **Klasik `SeqLock` Yasaktır (`ADR-003`):** Atomik olmayan veri yükü (payload) okuyan klasik `SeqLock`, C11 (§5.1.2.4) ve C++20 (`[intro.races]`) bellek modelinde **Data Race / Undefined Behavior (UB)** oluşturduğu ve yazıcı ölünce okuyucuyu spin döngüsünde bırakabildiği için kaldırılmıştır.

Ortak ABI başlığı [shm_abi.h](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/include/gokay/shm_abi.h) ve C11 atomik köprüsü [shm_atomic_ops.h](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/include/gokay/shm_atomic_ops.h) ([shm_atomic_ops.c](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/src/shm_atomic_ops.c)) üzerinden iki race-free primitif kullanılır:

1. **Wait-Free Triple Buffering (`0x01`, `0x02`, `0x0C`):**
   - `gokay_shm_triple_hdr_t` (`128 B`, 2 × 64B cache line) + 3 özdeş 64-byte slot.
   - `ctrl_state` (`[bit 31: GOKAY_TRIPLE_FRESH_MASK | bits 1..0: GOKAY_TRIPLE_IDX_MASK]`) yalnızca `gokay_triple_writer_publish()` ve `gokay_triple_reader_acquire()` atomik `acq_rel` takaslarıyla güncellenir; yazıcı ve okuyucu aynı anda aynı slota asla erişmez.
   - **`0x01 GOKAY_CH_SAFETY_STATE` (`/dev/shm/gokay_safety_state`, `gokay_flight_core -> gokay_safetyd`):** `gokay_safety_state_t` (`alt_mm`, `vertical_vel_mmps`, `tilt_cdeg`, `cmd_vx_mmps..cmd_yaw_cdps`, `payload_safety_ok_mask`, `mission_phase`, `active_module_mode` [`GOKAY_MODULE_NONE..MODE3`], `is_armed`, `request_payload_actuate`, `watchdog_feed_seq`).
   - **`0x02 GOKAY_CH_SAFETY_STATUS` (`/dev/shm/gokay_safety_status`, `gokay_safetyd -> gokay_flight_core`):** `gokay_safety_status_t` (`daemon_alive_seq`, `daemon_pid`, `fault_flags` [`GOKAY_FAULT_*`], `last_trip_reason` [`GOKAY_TRIP_*`], `watchdog_tripped`, `interlock_state` [`GOKAY_INTERLOCK_*`], `relay_gpio_state`, `uart_owner_state`).
   - **`0x0C GOKAY_CH_MAVLINK_HEARTBEAT` (`/dev/shm/gokay_mavlink_hb`, `gokay_pixhawk_mavlink -> gokay_safetyd`):** `gokay_mavlink_hb_t` (`last_pixhawk_hb_ns`, `mavlink_pid`, `tx_seq`, `rx_packet_count`, `pixhawk_connected`, `autopilot_armed`, `uart_lock_held`, `self_failsafe_active`).
2. **Lock-Free SPSC Ring Buffer (`0x04` ve `0x03`):**
   - `gokay_shm_ring_hdr_t` (`192 B`, `write_idx` ve `read_idx` ayrı 64B cache satırlarında) — `gokay_ring_writer_reserve()`, `gokay_ring_writer_commit()`, `gokay_ring_reader_peek()`, `gokay_ring_reader_commit()`.
   - **`0x04 GOKAY_CH_EMERGENCY_OVERRIDE` (`/dev/shm/gokay_emg_override`, `gokay_safetyd -> gokay_pixhawk_mavlink`, `GOKAY_SAFETYD_OVERRIDE_RING_CAP = 8U`):** `gokay_emg_override_t` (`reason_code`, `override_active`, `target_mav_mode` [`GOKAY_COPTER_MODE_LOITER = 5U`], `payload_lock_cmd = 1U`).

---

## 4. `PAYLOAD_ARM_INTERLOCK` ve TELEM2 UART Tek-Yazıcı Tahkimi

`gokay_safetyd` `200 Hz` (`GOKAY_SAFETYD_DEFAULT_HZ = 200U`, `5 ms` periyot) sabit döngüde çalışır (`gokay_safetyd_step()`) ve `/dev/watchdog` donanım zamanlayıcısını besler (`gokay_flight_core` çökse bile gereksiz RPi reboot'unu önlemek için `gokay_safetyd` canlıyken beslemeye devam eder; `gokay_safetyd_shutdown()` sırasında `'V'` magic close yazar):

1. **Varsayılan Güvenli Başlangıç:**
   - Başlangıçta `interlock_state = GOKAY_INTERLOCK_LOCKED` ve `relay_gpio_state = 0U` (`LOW`) olarak kilitlenir.
2. **Modüler `PAYLOAD_ARM_INTERLOCK` Kuralları:**
   - `active_module_mode == GOKAY_MODULE_NONE` (`0`) ise röle **`LOW`** (`LOCKED`) kalır.
   - `is_armed == 0` ise röle `LOW` (`LOCKED`) kalır.
   - `is_armed == 1` iken `active_module_mode` değişirse `GOKAY_FAULT_MODE_SWITCH_ARMED` (`GOKAY_TRIP_ARMED_MODE_CHANGE`) tetiklenir; `payload_safety_ok_mask == 0`, CRC32 hatası veya `> 200 ms` zaman aşımı durumunda `watchdog_tripped = 1`, `interlock_state = GOKAY_INTERLOCK_LOCKED` ve `relay_gpio_state = 0` yapılır.
   - Yalnızca arıza yokken VE `recovery_valid_ticks >= GOKAY_SAFETYD_RECOVERY_TICKS` (`10` ardışık sağlıklı tik = `50 ms`) sağlandıktan sonra:
     - `is_armed != 0`, `active_module_mode` (`MODE1..MODE3`) geçerli ve `payload_safety_ok_mask != 0` ise `request_payload_actuate != 0` durumunda `GOKAY_INTERLOCK_ACTUATING` (`relay_gpio_state = 1`), aksi halde `GOKAY_INTERLOCK_ARMED_READY` (`relay_gpio_state = 0`) uygulanır.
3. **TELEM2 (`/dev/ttyAMA0`) Tek-Yazıcı Tahkim Protokolü (`ADR-005`, [mavlink_v2_wire.h](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/c/include/gokay/mavlink_v2_wire.h)):**
   - **Normal Çalışma:** `/dev/ttyAMA0` (`921600` baud) portu `flock(LOCK_EX | LOCK_NB)` ve `ioctl(TIOCEXCL)` ile yalnızca `gokay_pixhawk_mavlink` tarafından tutulur (`GOKAY_UART_OWNER_MAVLINK`); `gokay_safetyd` UART'a yazmaz.
   - **Durum A (`gokay_flight_core` dondu/çöktü `> 200 ms`, `gokay_pixhawk_mavlink` canlı):** `gokay_safetyd` röleyi `LOW` yapar ve `0x04 SHM_EMERGENCY_OVERRIDE` üzerinden `gokay_pixhawk_mavlink`'e `GOKAY_COPTER_MODE_LOITER` + `payload_lock_cmd = 1` bastırır. Tek UART yazıcısı korunur.
   - **Durum B (`gokay_pixhawk_mavlink` dondu/çöktü — `0x0C` `> 200 ms` veya `kill(mavlink_pid, 0) == -1 && errno == ESRCH`):** `gokay_safetyd` önce röleyi `LOW` yapar, ardından `known_mavlink_pid` sürecine **`SIGKILL`** gönderir, `ESRCH` ile sürecin tamamen kapandığını doğruladıktan **sonra** `/dev/ttyAMA0` portunu `flock` + `TIOCEXCL` ile devralır (`uart_owner_state = GOKAY_UART_OWNER_SAFETYD`) ve Saf C11 `gokay_mavlink_encode_loiter_unlim()` statik çerçevesini `200 ms` aralıklarla yollar.
