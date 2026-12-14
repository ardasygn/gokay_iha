# GÖKAY İHA TAKIMI — YAZILIM MİMARİSİ VE DİZİN YAPISI

**28 kg MTOW Quadcopter İHA (`4 aktif + 2 yedek Hobbywing X8 G2`, `12S8P` Aspilsan INR18650A28, `Pixhawk 6C`, `Raspberry Pi 4 4 GB`) + Modüler Faydalı Yük Mimarisi (`Mode1` Gaz Tespiti, `Mode2` Zirai İlaçlama, `Mode3` Arazi Tohumlama)**

Bu doküman; Gökay İHA'nın **Raspberry Pi 4 native C11 / C++20 gerçek zamanlı yazılım mimarisini**, **Hibrit POSIX SHM + ZeroMQ IPC topolojisini**, **Core 0 / Core 1–2 / Core 3 süreç dağılımını**, **C# .NET YKİ uygulamalarını** ve **PC-only Python simülasyon/test yapısını** belgeler.

> [!IMPORTANT]
> **RPi 4 Sıfır Python Kuralı:** Raspberry Pi 4 uçuş hedefinde **hiçbir Python uçuş süreci çalıştırılmaz** (`gokay_launcher --verify-plan` = `0` Python). `simulation/`, `tests/` ve `scripts/` içindeki Python kodları yalnızca geliştirme PC'si SITL/simülasyon ve regresyon testleri içindir.

---

## 1. Gerçek Depo Dizin Mimarisi

```text
gökay-safe/
├── CMakeLists.txt                   # C11 (gokay_c_abi, gokay_safetyd) + C++20 (gokay_cpp_core, gokay_preinit, gokay_launcher) + 20 CTest hedefi
├── cmake/
│   └── toolchains/
│       └── aarch64-rpi4.cmake       # ARM64 Cortex-A72 RPi 4 çapraz derleme toolchain'i
│
├── c/                               # [SAF C11] 0 malloc, 0 libstdc++, 0 libzmq
│   ├── include/gokay/
│   │   ├── shm_abi.h                # C11/C++20 ortak 64B sabit slot & başlık ABI sözleşmesi (0x01..0x0C)
│   │   ├── shm_atomic_ops.h         # Wait-Free Triple Buffer & Lock-Free SPSC Ring atomik köprü arayüzü
│   │   ├── safety_daemon.h          # gokay_safetyd yapı ve API tanımları
│   │   └── mavlink_v2_wire.h        # Saf C11 MAVLink v2 wire codec (UART devralma dahil)
│   ├── src/
│   │   ├── shm_atomic_ops.c         # <stdatomic.h> acq_rel / acquire / release primitifleri
│   │   └── mavlink_v2_wire.c        # MAVLink v2 paket kodlayıcı/çözücü & CRC-16/MCRF4XX
│   └── safety_daemon/
│       ├── gokay_safetyd.c          # Core 3 SCHED_FIFO(80) 200 Hz bağımsız güvenlik daemon giriş noktası
│       └── gokay_safetyd_core.c     # PAYLOAD_ARM_INTERLOCK, /dev/watchdog, Durum A override, Durum B SIGKILL+ESRCH UART devralma
│
├── cpp/                             # [C++20] RPi 4 Uçuş, Sensör, Görüntü, Video, Kara Kutu & YKİ Köprüleri
│   ├── include/gokay/               # Tüm modül başlıkları (config.hpp, types.hpp, shm_bus.hpp, zmq_control_bus.hpp, ...)
│   ├── src/
│   │   ├── core/                    # clock.cpp (CLOCK_MONOTONIC_RAW), shm_bus.cpp, zmq_control_bus.cpp, time_sync.cpp, centroid_tf.cpp
│   │   ├── control/                 # module_profiles.cpp, module_manager.cpp, density_filter.cpp, arbiter.cpp,
│   │   │                            # sensor_health.cpp, fault_monitor.cpp, mission_fsm.cpp, safety_supervisor.cpp, flight_core.cpp
│   │   ├── algorithms/              # autonomous_nav.cpp (50), precision_landing.cpp (90), collision_avoidance.cpp (80-100), pilot_override.cpp (100)
│   │   ├── vision/                  # camera_capture.cpp (libcamerasrc+tee), aruco_detector.cpp, ncnn_yolo.cpp,
│   │   │                            # kalman_iou_tracker.cpp, target_verifier.cpp
│   │   ├── video/                   # rtsp_streamer.cpp (MediaMTX RTSP 8554 / HLS 8888)
│   │   ├── storage/                 # blackbox_sqlite.cpp (WAL modlu asenkron libsqlite3 kara kutu)
│   │   ├── sensors/                 # nfc_scanner.cpp (IModuleIdentityProvider), rangefinder_uart.cpp (TFmini-S/TF02-Pro),
│   │   │                            # telemetry_sensors.cpp (ZED-F9P, HereFlow, 4x ESC/IMU, 12S8P PDB)
│   │   ├── comms/                   # pixhawk_mavlink.cpp (tek UART yazıcı), gcs_gateway.cpp (UDP 14550), rf_bridge.cpp (UDP 14555)
│   │   └── runtime/                 # gokay_preinit.cpp, gokay_launcher.cpp, launcher.cpp (Core 0/1-2/3 planlayıcı)
│   └── tests/                       # 19 C++20 GoogleTest + 1 Saf C11 test (test_shm_abi_c) = 20 CTest hedefi
│
├── deploy/systemd/                  # RPi 4 RT çekirdek & systemd servis birimleri
│   ├── cmdline-rpi4-rt.txt          # isolcpus=3 nohz_full=3 rcu_nocbs=3 irqaffinity=0
│   ├── gokay.target                 # Tüm native RPi 4 servis grubu (0 Python)
│   ├── gokay-preinit.service        # /dev/shm/gokay_* ve /run/gokay/*.sock açılış temizliği
│   ├── gokay-safetyd.service        # Core 3, SCHED_FIFO 80, LimitMEMLOCK=infinity
│   ├── gokay-flight-core.service    # Core 3, SCHED_FIFO 60 (pixhawk_mavlink ile 65 > 60 hiyerarşisi)
│   ├── gokay-vision.service         # Core 1-2, SCHED_OTHER (NCNN + Kalman/IoU + TargetVerifier)
│   └── gokay-core0.service          # Core 0, SCHED_OTHER (Kamera Tee, RTSP, SQLite, GCS/RF)
│
├── config/
│   ├── ardupilot/gokay_failsafe.param # FRAME_CLASS=1 (Quad X), 12S8P 22400 mAh, SERIAL2=921600, FENCE, SERVO9
│   ├── modules/modes.json           # Mode1..Mode3 tanımları, debounce_reads=3, hw_nfc_status=UNCONFIGURED_SAFE_NONE
│   └── settings.py / endpoints.py / requirements.txt # PC-only Python simülasyon/test yapılandırması
│
├── apps/                            # [YKİ UYGULAMALARI — NetMQ/ZeroMQ YOK]
│   ├── aikamera/                    # WPF C# (.NET 9) Yer Kontrol İstasyonu (UDP 14550/14555 + RTSP/HLS)
│   └── GokayNavControl/             # .NET MAUI Çapraz Platform YKİ (MAVLink UDP 14550 + HLS/RTSP)
│
├── elektronik devre bilgi/          # Donanım BOM & şemalar (PARÇA.docx, ee info.txt, sema1.png, sema2.png)
├── docs/                            # Normatif sözleşmeler (IPC_CONTRACT.md, NATIVE_GECIS_REHBERI.md, ARCHITECTURE_DECISIONS.md, ...)
├── simulation/                      # [PC-ONLY PYTHON] Gazebo Harmonic + SITL simülasyon ortamı
├── tests/                           # [PC-ONLY PYTHON] 52 birim/senaryo testi (unittest)
├── scripts/                         # start_gokay_cpp.sh, run_rpi_benchmark.sh, PC raporlama/başlatma betikleri
├── storage/logs/                    # SQLite .db uçuş kayıtları & rpi_native_benchmark_report.{md,json}
└── [algorithms, control, core, drivers, mavlink, rf, runtime, sensors, storage, video, vision]/
                                     # Eski Python referans paketleri (yalnızca PC simulation/ & tests/ uyumu için korunur; RPi 4'te ÇALIŞTIRILMAZ)
```

---

## 2. RPi 4 Çekirdek Dağılımı ve Hibrit IPC Mimarisi

```mermaid
flowchart LR
    subgraph Core0["Core 0 (SCHED_OTHER — Linux OS, IRQ, I/O)"]
        CAM["gokay_camd\n(libcamerasrc + tee)"]
        C0["gokay_core0_services\n(rtsp_streamer, blackbox_sqlite, gcs_gateway, rf_bridge, module_mgr)"]
    end

    subgraph Core12["Core 1 & 2 (SCHED_OTHER — Vision)"]
        VP["gokay_vision_proc\n(NCNN num_threads=2 + Kalman/IoU + TargetVerifier)"]
    end

    subgraph Core3["Core 3 (isolcpus=3, SCHED_FIFO, mlockall)"]
        SD["gokay_safetyd (Saf C11, FIFO 80, 200 Hz)"]
        PM["gokay_pixhawk_mavlink (C++20, FIFO 65)"]
        FC["gokay_flight_core (C++20, FIFO 60, 50-100 Hz hedef)"]
    end

    CAM -- "0x0B /run/gokay/cam_shm.sock\n(leaky=downstream)" --> VP
    VP -- "0x09 SHM_VISION_TARGET\n(Wait-Free Triple Buf)" --> FC
    C0 -- "0x0A SHM_MODULE_IDENTITY\n(Wait-Free Triple Buf)" --> FC
    PM -- "0x05..0x08 Sensor SHM\n(Triple Buf)" --> FC
    FC -- "0x03 SHM_FINAL_FLIGHT_CMD\n(Lock-Free SPSC Ring)" --> PM
    FC -- "0x01 SHM_SAFETY_STATE\n(Triple Buf)" --> SD
    SD -- "0x02 SHM_SAFETY_STATUS\n(Triple Buf)" --> FC
    SD -- "0x04 SHM_EMERGENCY_OVERRIDE\n(SPSC Ring - Durum A)" --> PM
    PM -- "0x0C SHM_MAVLINK_HEARTBEAT\n(Triple Buf)" --> SD
    FC -. "Z02..Z07 ZeroMQ IPC\n(Non-blocking ZMQ_DONTWAIT)" .-> C0
```

**Temel Mimari Kurallar ([IPC_CONTRACT.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/IPC_CONTRACT.md) & [NATIVE_GECIS_REHBERI.md](file:///c:/Users/Arda/Desktop/g%C3%B6kay-safe/docs/NATIVE_GECIS_REHBERI.md)):**
1. **Tekil Taşıma Sahipliği (Hibrit IPC):** Zaman-kritik güvenlik/sensör kanalları (`0x01..0x0C`) yalnızca POSIX SHM (`Wait-Free Triple Buffer` veya `Lock-Free SPSC Ring`, `CLOCK_MONOTONIC_RAW`, IEEE 802.3 CRC32) üzerinden akar; geleneksel `SeqLock` yasaktır. `gokay_safetyd` ikilisinde `libzmq`, `libstdc++` ve `malloc` bulunmaz. Düşük frekanslı kara kutu/YKİ akışları (`Z01..Z08`) ZeroMQ (`PUSH/PULL` ve `PUB/SUB`) kullanır; Core 3 asla ZMQ soketinde bloklanmaz.
2. **Neden ROS 2 değil?** ROS 2/DDS discovery ve serileştirme yükü olmadan `gokay_safetyd` Saf C11 sınırını korur; YKİ bağlantıları (`apps/aikamera`, `apps/GokayNavControl`) `NetMQ` kullanmaz, doğrudan MAVLink v2 UDP `14550`, RF JSON UDP `14555` ve RTSP `8554` / HLS `8888` üzerinden haberleşir.
3. **Donanım Gerçekliği (`PARÇA.docx` + `ee info.txt`):** `4 aktif + 2 yedek Hobbywing X8 G2` Quadcopter, `12S8P` Aspilsan (`44.4 V / 22400 mAh`), `Matek FCHUB-12S V2` PDB, `Matek MikroBEC`, `XR 6S 30A` BMS kritik deşarj uyarısı, `Holybro ZED-F9P`, `Benewake TFmini-S / TF02-Pro`, `HereFlow / PMW3901`, `RadioMaster Boxer CC2500 + İHA RC Alıcı`. (BOM'da 24 GHz radar, 360° LiDAR, FLIR Lepton ve fiziksel NFC çipi yoktur.)

---

## 3. Derleme, Doğrulama ve Çalıştırma

### A) Native C11/C++20 Derleme & CTest (Linux / WSL Ubuntu 22.04)
```bash
cmake -B build-x64 -DGOKAY_BUILD_TESTS=ON
cmake --build build-x64 -j
ctest --test-dir build-x64 --output-on-failure
```
*Doğrulanan x64 tabanı:* `x64 CTest: 20/20 Passed`, `ASan+UBSan: 20/20 Passed`, `TSan: 19/19 Passed [-E '^test_zmq_control_bus$']`.

### B) Raspberry Pi 4 Plan Kontrolü & Benchmark (Issue #19)
```bash
bash scripts/start_gokay_cpp.sh --check
bash scripts/run_rpi_benchmark.sh
```

### C) Geliştirme PC'si Python Simülasyonu & Regresyon Testleri (PC-Only)
```bash
python -B -m unittest discover -s tests -v   # 52/52 OK
python runtime/main.py --sim-duration-sec 5
```
