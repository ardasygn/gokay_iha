#include <gtest/gtest.h>

#include "gokay/clock.hpp"
#include "gokay/preinit.hpp"
#include "gokay/shm_bus.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <string>
#ifdef __unix__
#include <sys/mman.h>
#endif
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

std::string unique_prefix(const char* tag) {
    return "t_" + std::to_string(static_cast<unsigned long>(::getpid())) + "_" + tag + "_";
}

TEST(ShmBusTest, ChannelNamesAndMemoryLockNonFatal) {
    EXPECT_EQ(gokay::make_shm_name(gokay::ChannelId::SafetyState), "/gokay_safety_state");
    EXPECT_EQ(gokay::make_shm_name(gokay::ChannelId::MavlinkHeartbeat), "/gokay_mavlink_hb");
    EXPECT_EQ(gokay::make_shm_name(gokay::ChannelId::SafetyState, "unit_"),
              "/unit_gokay_safety_state");

    const gokay::MemoryLockResult lock_res = gokay::lock_memory_and_prefault(65536U);
    EXPECT_TRUE(lock_res.stack_prefaulted);
#ifdef __unix__
    // Unlock pages after testing so MCL_FUTURE does not exhaust tight CI
    // RLIMIT_MEMLOCK budgets when subsequent tests spawn worker threads.
    (void)::munlockall();
#endif
}

TEST(ShmBusTest, TripleBufferMultiThreadedStressZeroTornReads) {
    const std::string shm_name =
        gokay::make_shm_name(gokay::ChannelId::SafetyState, unique_prefix("triple"));
    (void)gokay::unlink_shm_object(shm_name);

    gokay::ShmTripleWriter<gokay::SafetyState> writer;
    ASSERT_TRUE(writer.open(shm_name, gokay::ChannelId::SafetyState));

    gokay::ShmTripleReader<gokay::SafetyState> reader;
    ASSERT_TRUE(reader.open(shm_name, gokay::ChannelId::SafetyState));

    constexpr uint64_t kIterations = 100000ULL;
    std::atomic<bool> writer_done{false};
    std::atomic<uint64_t> bad_reads{0ULL};
    std::atomic<uint64_t> good_reads{0ULL};

    std::thread w_thread([&]() {
        for (uint64_t i = 1ULL; i <= kIterations; ++i) {
            gokay::SafetyState st{};
            st.seq = i;
            st.timestamp_ns = gokay::monotonic_now_ns();
            st.alt_mm = static_cast<int32_t>(i * 3ULL);
            st.cmd_vx_mmps = static_cast<int32_t>(i % 5000ULL);
            st.active_module_mode = static_cast<uint8_t>(i % 4ULL);
            ASSERT_TRUE(writer.publish(st));
        }
        writer_done.store(true, std::memory_order_release);
    });

    std::thread r_thread([&]() {
        uint64_t last_seq = 0ULL;
        while (true) {
            gokay::SafetyState out{};
            const gokay::ShmReadStatus st =
                reader.read(out, 5'000'000'000ULL, 0ULL, false);
            if (st == gokay::ShmReadStatus::Ok) {
                if (out.seq <= last_seq ||
                    out.alt_mm != static_cast<int32_t>(out.seq * 3ULL)) {
                    bad_reads.fetch_add(1ULL, std::memory_order_relaxed);
                }
                last_seq = out.seq;
                good_reads.fetch_add(1ULL, std::memory_order_relaxed);
            } else if (st == gokay::ShmReadStatus::NoNewData) {
                if (writer_done.load(std::memory_order_acquire) && last_seq == kIterations) {
                    break;
                }
                if (writer_done.load(std::memory_order_acquire)) {
                    // Check one last time before exiting if writer finished at kIterations
                    gokay::SafetyState tail{};
                    if (reader.read(tail, 5'000'000'000ULL, 0ULL, false) ==
                        gokay::ShmReadStatus::NoNewData) {
                        break;
                    }
                    if (tail.seq <= last_seq ||
                        tail.alt_mm != static_cast<int32_t>(tail.seq * 3ULL)) {
                        bad_reads.fetch_add(1ULL, std::memory_order_relaxed);
                    }
                    last_seq = tail.seq;
                    good_reads.fetch_add(1ULL, std::memory_order_relaxed);
                    break;
                }
            } else {
                bad_reads.fetch_add(1ULL, std::memory_order_relaxed);
            }
        }
        EXPECT_EQ(last_seq, kIterations);
    });

    w_thread.join();
    r_thread.join();

    EXPECT_EQ(bad_reads.load(), 0ULL);
    EXPECT_GT(good_reads.load(), 0ULL);

    reader.close();
    writer.close(true);
}

TEST(ShmBusTest, RingBufferMultiThreadedStress) {
    const std::string shm_name =
        gokay::make_shm_name(gokay::ChannelId::FinalFlightCmd, unique_prefix("ring"));
    (void)gokay::unlink_shm_object(shm_name);

    gokay::ShmRingWriter<gokay::FlightCommand> writer;
    ASSERT_TRUE(writer.open(shm_name, gokay::ChannelId::FinalFlightCmd, 16U));

    gokay::ShmRingReader<gokay::FlightCommand> reader;
    ASSERT_TRUE(reader.open(shm_name, gokay::ChannelId::FinalFlightCmd, 16U));

    constexpr uint64_t kTotal = 50000ULL;
    std::atomic<uint64_t> errors{0ULL};

    std::thread w_thread([&]() {
        uint64_t seq = 1ULL;
        while (seq <= kTotal) {
            gokay::FlightCommand cmd{};
            cmd.seq = seq;
            cmd.timestamp_ns = gokay::monotonic_now_ns();
            cmd.vx_mps = static_cast<float>(seq % 50ULL) * 0.1f;
            if (writer.push(cmd)) {
                ++seq;
            } else {
                std::this_thread::yield();
            }
        }
    });

    std::thread r_thread([&]() {
        uint64_t expected = 1ULL;
        while (expected <= kTotal) {
            gokay::FlightCommand cmd{};
            const gokay::ShmReadStatus st =
                reader.pop(cmd, 5'000'000'000ULL, 0ULL, false);
            if (st == gokay::ShmReadStatus::Ok) {
                if (cmd.seq != expected) {
                    errors.fetch_add(1ULL, std::memory_order_relaxed);
                }
                ++expected;
            } else if (st == gokay::ShmReadStatus::NoNewData) {
                std::this_thread::yield();
            } else {
                errors.fetch_add(1ULL, std::memory_order_relaxed);
                break;
            }
        }
    });

    w_thread.join();
    r_thread.join();

    EXPECT_EQ(errors.load(), 0ULL);
    reader.close();
    writer.close(true);
}

TEST(ShmBusTest, RejectsInvalidMagicSchemaSizeCrcStaleAndDeadWriter) {
    const std::string shm_name =
        gokay::make_shm_name(gokay::ChannelId::SafetyStatus, unique_prefix("fault"));
    (void)gokay::unlink_shm_object(shm_name);

    gokay::ShmTripleWriter<gokay::SafetyStatus> writer;
    ASSERT_TRUE(writer.open(shm_name, gokay::ChannelId::SafetyStatus));
    gokay::ShmTripleReader<gokay::SafetyStatus> reader;
    ASSERT_TRUE(reader.open(shm_name, gokay::ChannelId::SafetyStatus));

    gokay::SafetyStatus out{};
    const uint64_t now_ns = 1'000'000'000ULL;

    // 1. Corrupt CRC32
    gokay::SafetyStatus bad_crc{};
    bad_crc.seq = 1ULL;
    bad_crc.timestamp_ns = now_ns;
    bad_crc.crc32 = 0xDEADBEEFU;
    ASSERT_TRUE(writer.publish_raw(bad_crc));
    EXPECT_EQ(reader.read(out, 200'000'000ULL, now_ns, false),
              gokay::ShmReadStatus::CrcMismatch);

    // 2. Stale timestamp
    gokay::SafetyStatus stale{};
    stale.seq = 2ULL;
    stale.timestamp_ns = now_ns - 300'000'000ULL;
    ASSERT_TRUE(writer.publish(stale));
    EXPECT_EQ(reader.read(out, 200'000'000ULL, now_ns, false),
              gokay::ShmReadStatus::StaleData);

    // 3. Invalid slot_size / channel_id
    auto* hdr = writer.mutable_header();
    ASSERT_NE(hdr, nullptr);
    const uint32_t orig_slot_size = hdr->slot_size;
    hdr->slot_size = 32U;
    EXPECT_EQ(reader.read(out, 200'000'000ULL, now_ns, false),
              gokay::ShmReadStatus::InvalidSlotSize);
    hdr->slot_size = orig_slot_size;

    // 4. Invalid schema_version
    hdr->schema_version = 99U;
    EXPECT_EQ(reader.read(out, 200'000'000ULL, now_ns, false),
              gokay::ShmReadStatus::InvalidSchemaVersion);
    hdr->schema_version = GOKAY_SHM_SCHEMA_VERSION;

    // 5. Invalid magic
    hdr->magic = 0x12345678U;
    EXPECT_EQ(reader.read(out, 200'000'000ULL, now_ns, false),
              gokay::ShmReadStatus::InvalidMagic);
    hdr->magic = GOKAY_SHM_MAGIC;

    // 6. Dead writer PID detection (ESRCH)
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0) {
        _exit(0);
    }
    int wstatus = 0;
    ASSERT_EQ(::waitpid(child, &wstatus, 0), child);
    hdr->writer_pid = static_cast<uint32_t>(child);

    gokay::SafetyStatus fresh{};
    fresh.seq = 3ULL;
    fresh.timestamp_ns = now_ns;
    ASSERT_TRUE(writer.publish(fresh));
    EXPECT_EQ(reader.read(out, 200'000'000ULL, now_ns, true),
              gokay::ShmReadStatus::WriterDead);

    reader.close();
    writer.close(true);
}

TEST(ShmBusTest, CrashUnlinkAndCleanReconnect) {
    const std::string shm_name =
        gokay::make_shm_name(gokay::ChannelId::SensorRadar, unique_prefix("reconn"));
    (void)gokay::unlink_shm_object(shm_name);

    gokay::ShmTripleWriter<gokay::RadarAlt> writer1;
    ASSERT_TRUE(writer1.open(shm_name, gokay::ChannelId::SensorRadar));
    gokay::ShmTripleReader<gokay::RadarAlt> reader;
    ASSERT_TRUE(reader.open(shm_name, gokay::ChannelId::SensorRadar));

    gokay::RadarAlt r1{};
    r1.seq = 10ULL;
    r1.timestamp_ns = 5'000'000'000ULL;
    r1.surface_dist_mm = 1234;
    ASSERT_TRUE(writer1.publish(r1));

    gokay::RadarAlt out{};
    EXPECT_EQ(reader.read(out, 200'000'000ULL, 5'010'000'000ULL, false),
              gokay::ShmReadStatus::Ok);
    EXPECT_EQ(out.surface_dist_mm, 1234);

    // Simulate crash + preinit unlink + new writer recreation
    writer1.close(true);
    gokay::ShmTripleWriter<gokay::RadarAlt> writer2;
    ASSERT_TRUE(writer2.open(shm_name, gokay::ChannelId::SensorRadar));
    ASSERT_TRUE(reader.reopen());

    gokay::RadarAlt r2{};
    r2.seq = 1ULL;
    r2.timestamp_ns = 6'000'000'000ULL;
    r2.surface_dist_mm = 5678;
    ASSERT_TRUE(writer2.publish(r2));

    EXPECT_EQ(reader.read(out, 200'000'000ULL, 6'010'000'000ULL, false),
              gokay::ShmReadStatus::Ok);
    EXPECT_EQ(out.surface_dist_mm, 5678);

    reader.close();
    writer2.close(true);
}

TEST(ShmBusTest, TenThousandPacketLatencyP95Under1Ms) {
    const std::string shm_name =
        gokay::make_shm_name(gokay::ChannelId::VisionTarget, unique_prefix("bench"));
    (void)gokay::unlink_shm_object(shm_name);

    gokay::ShmTripleWriter<gokay::VisionTarget> writer;
    ASSERT_TRUE(writer.open(shm_name, gokay::ChannelId::VisionTarget));
    gokay::ShmTripleReader<gokay::VisionTarget> reader;
    ASSERT_TRUE(reader.open(shm_name, gokay::ChannelId::VisionTarget));

    constexpr std::size_t kPackets = 10000U;
    std::vector<uint64_t> latencies_ns;
    latencies_ns.reserve(kPackets);

    for (std::size_t i = 0U; i < kPackets; ++i) {
        gokay::VisionTarget vt{};
        vt.seq = static_cast<uint64_t>(i + 1U);
        vt.publish_ts_ns = gokay::monotonic_now_ns();
        vt.valid = 1U;
        ASSERT_TRUE(writer.publish(vt));

        gokay::VisionTarget out{};
        const gokay::ShmReadStatus st = reader.read(out, 0ULL, 0ULL, false);
        ASSERT_EQ(st, gokay::ShmReadStatus::Ok);
        const uint64_t rx_ns = gokay::monotonic_now_ns();
        latencies_ns.push_back((rx_ns >= out.publish_ts_ns) ? (rx_ns - out.publish_ts_ns) : 0ULL);
    }

    std::sort(latencies_ns.begin(), latencies_ns.end());
    const std::size_t p95_idx = (kPackets * 95U) / 100U - 1U;
    const uint64_t p95_ns = latencies_ns[p95_idx];
    EXPECT_LT(p95_ns, 1'000'000ULL);  // < 1.0 ms

    reader.close();
    writer.close(true);
}

TEST(ShmBusTest, PreinitCleanupRemovesStaleShmAndSockets) {
    const std::string prefix = unique_prefix("preinit");
    const std::string shm_name =
        gokay::make_shm_name(gokay::ChannelId::ModuleIdentity, prefix);
    const std::string run_dir =
        "/tmp/gokay_preinit_test_" + std::to_string(static_cast<unsigned long>(::getpid()));

    {
        gokay::ShmTripleWriter<gokay::ModuleIdentity> writer;
        ASSERT_TRUE(writer.open(shm_name, gokay::ChannelId::ModuleIdentity));
        writer.close(false);  // Leave stale SHM segment intentionally
    }

    std::filesystem::create_directories(run_dir);
    {
        FILE* f = std::fopen((run_dir + "/stale.sock").c_str(), "w");
        ASSERT_NE(f, nullptr);
        std::fclose(f);
    }

    const gokay::PreinitReport report = gokay::cleanup_ipc_artifacts(prefix, run_dir);
    EXPECT_TRUE(report.run_dir_ready);
    EXPECT_GE(report.shm_removed, 1U);
    EXPECT_EQ(report.sock_removed, 1U);
    EXPECT_FALSE(std::filesystem::exists(run_dir + "/stale.sock"));

    std::filesystem::remove_all(run_dir);
}

TEST(ShmBusTest, SingleWriterOwnershipTripleAndRingBlocksSecondWriterWithoutWipingData) {
    // 1. Triple buffer in-process single-writer enforcement
    {
        const std::string shm_name =
            gokay::make_shm_name(gokay::ChannelId::SensorRadar, unique_prefix("sw_triple"));
        (void)gokay::unlink_shm_object(shm_name);

        gokay::ShmTripleWriter<gokay::RadarAlt> writer1;
        ASSERT_TRUE(writer1.open(shm_name, gokay::ChannelId::SensorRadar));

        gokay::ShmTripleReader<gokay::RadarAlt> reader;
        ASSERT_TRUE(reader.open(shm_name, gokay::ChannelId::SensorRadar));

        gokay::RadarAlt slot1{};
        slot1.seq = 77ULL;
        slot1.timestamp_ns = 3'000'000'000ULL;
        slot1.surface_dist_mm = 4321;
        slot1.valid = 1U;
        ASSERT_TRUE(writer1.publish(slot1));

        // Second writer on the same channel MUST be rejected without wiping writer1's data
        gokay::ShmTripleWriter<gokay::RadarAlt> writer2;
        EXPECT_FALSE(writer2.open(shm_name, gokay::ChannelId::SensorRadar));
        EXPECT_FALSE(writer2.is_open());

        gokay::RadarAlt read_out{};
        ASSERT_EQ(reader.read(read_out, 500'000'000ULL, 3'010'000'000ULL, false),
                  gokay::ShmReadStatus::Ok);
        EXPECT_EQ(read_out.seq, 77ULL);
        EXPECT_EQ(read_out.surface_dist_mm, 4321);

        // Once writer1 closes, writer2 CAN open cleanly
        writer1.close(false);
        ASSERT_TRUE(writer2.open(shm_name, gokay::ChannelId::SensorRadar));
        ASSERT_TRUE(reader.reopen());

        gokay::RadarAlt slot2{};
        slot2.seq = 88ULL;
        slot2.timestamp_ns = 4'000'000'000ULL;
        slot2.surface_dist_mm = 8765;
        slot2.valid = 1U;
        ASSERT_TRUE(writer2.publish(slot2));
        ASSERT_EQ(reader.read(read_out, 500'000'000ULL, 4'010'000'000ULL, false),
                  gokay::ShmReadStatus::Ok);
        EXPECT_EQ(read_out.surface_dist_mm, 8765);

        reader.close();
        writer2.close(true);
    }

    // 2. Ring buffer in-process single-writer enforcement
    {
        const std::string shm_name =
            gokay::make_shm_name(gokay::ChannelId::FinalFlightCmd, unique_prefix("sw_ring"));
        (void)gokay::unlink_shm_object(shm_name);

        gokay::ShmRingWriter<gokay::FlightCommand> writer1;
        ASSERT_TRUE(writer1.open(shm_name, gokay::ChannelId::FinalFlightCmd, 16U));

        gokay::ShmRingReader<gokay::FlightCommand> reader;
        ASSERT_TRUE(reader.open(shm_name, gokay::ChannelId::FinalFlightCmd, 16U));

        gokay::FlightCommand cmd1{};
        cmd1.seq = 55ULL;
        cmd1.timestamp_ns = 5'000'000'000ULL;
        cmd1.vx_mps = 1.75f;
        ASSERT_TRUE(writer1.push(cmd1));

        gokay::ShmRingWriter<gokay::FlightCommand> writer2;
        EXPECT_FALSE(writer2.open(shm_name, gokay::ChannelId::FinalFlightCmd, 16U));
        EXPECT_FALSE(writer2.is_open());

        // Data pushed by writer1 must still be intact
        gokay::FlightCommand popped{};
        ASSERT_EQ(reader.pop(popped, 500'000'000ULL, 5'010'000'000ULL, false),
                  gokay::ShmReadStatus::Ok);
        EXPECT_EQ(popped.seq, 55ULL);
        EXPECT_FLOAT_EQ(popped.vx_mps, 1.75f);

        // After writer1 closes, writer2 CAN open cleanly
        writer1.close(false);
        ASSERT_TRUE(writer2.open(shm_name, gokay::ChannelId::FinalFlightCmd, 16U));
        ASSERT_TRUE(reader.reopen());

        gokay::FlightCommand cmd2{};
        cmd2.seq = 66ULL;
        cmd2.timestamp_ns = 6'000'000'000ULL;
        cmd2.vx_mps = 2.5f;
        ASSERT_TRUE(writer2.push(cmd2));
        ASSERT_EQ(reader.pop(popped, 500'000'000ULL, 6'010'000'000ULL, false),
                  gokay::ShmReadStatus::Ok);
        EXPECT_EQ(popped.seq, 66ULL);
        EXPECT_FLOAT_EQ(popped.vx_mps, 2.5f);

        reader.close();
        writer2.close(true);
    }

    // 3. Cross-process POSIX flock single-writer enforcement
    {
        const std::string shm_name =
            gokay::make_shm_name(gokay::ChannelId::SensorGps, unique_prefix("sw_xproc"));
        (void)gokay::unlink_shm_object(shm_name);

        int ready_pipe[2]{-1, -1};
        int exit_pipe[2]{-1, -1};
        ASSERT_EQ(::pipe(ready_pipe), 0);
        ASSERT_EQ(::pipe(exit_pipe), 0);

        const pid_t child = ::fork();
        ASSERT_GE(child, 0);
        if (child == 0) {
            ::close(ready_pipe[0]);
            ::close(exit_pipe[1]);
            gokay::ShmTripleWriter<gokay::GpsRtk> child_writer;
            const bool ok = child_writer.open(shm_name, gokay::ChannelId::SensorGps);
            if (ok) {
                gokay::GpsRtk gps{};
                gps.seq = 909ULL;
                gps.timestamp_ns = 7'000'000'000ULL;
                gps.north_mm = 123456;
                gps.valid = 1U;
                (void)child_writer.publish(gps);
            }
            const uint8_t flag = ok ? 1U : 0U;
            if (::write(ready_pipe[1], &flag, 1) != 1) {
                child_writer.close(false);
                ::close(ready_pipe[1]);
                ::close(exit_pipe[0]);
                ::_exit(2);
            }
            uint8_t done = 0U;
            const ssize_t rn = ::read(exit_pipe[0], &done, 1);
            (void)rn;
            child_writer.close(false);
            ::close(ready_pipe[1]);
            ::close(exit_pipe[0]);
            ::_exit(ok ? 0 : 1);
        }

        ::close(ready_pipe[1]);
        ::close(exit_pipe[0]);
        uint8_t ready_flag = 0U;
        ASSERT_EQ(::read(ready_pipe[0], &ready_flag, 1), 1);
        ASSERT_EQ(ready_flag, 1U);

        // Parent's in-process registry does NOT have shm_name, so flock MUST block open()
        gokay::ShmTripleWriter<gokay::GpsRtk> parent_writer;
        EXPECT_FALSE(parent_writer.open(shm_name, gokay::ChannelId::SensorGps));
        EXPECT_FALSE(parent_writer.is_open());

        // Child's published data must still be intact
        gokay::ShmTripleReader<gokay::GpsRtk> reader;
        ASSERT_TRUE(reader.open(shm_name, gokay::ChannelId::SensorGps));
        gokay::GpsRtk gps_out{};
        ASSERT_EQ(reader.read(gps_out, 500'000'000ULL, 7'010'000'000ULL, true),
                  gokay::ShmReadStatus::Ok);
        EXPECT_EQ(gps_out.seq, 909ULL);
        EXPECT_EQ(gps_out.north_mm, 123456);
        reader.close();

        // Release child process and verify parent can now acquire ownership cleanly
        const uint8_t go = 1U;
        ASSERT_EQ(::write(exit_pipe[1], &go, 1), 1);
        ::close(ready_pipe[0]);
        ::close(exit_pipe[1]);
        int wstatus = 0;
        ASSERT_EQ(::waitpid(child, &wstatus, 0), child);
        ASSERT_TRUE(WIFEXITED(wstatus) && WEXITSTATUS(wstatus) == 0);

        ASSERT_TRUE(parent_writer.open(shm_name, gokay::ChannelId::SensorGps));
        parent_writer.close(true);
    }
}

}  // namespace
