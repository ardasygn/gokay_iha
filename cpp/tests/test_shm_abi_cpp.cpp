#include <gtest/gtest.h>

#include "gokay/config.hpp"
#include "gokay/shm_atomic_ops.h"
#include "gokay/types.hpp"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <string_view>
#include <thread>

namespace {

struct TripleTestRegion {
    gokay::ShmTripleHeader hdr{};
    std::array<gokay::SafetyState, GOKAY_TRIPLE_SLOT_COUNT> slots{};
};

struct RingTestRegion {
    static constexpr uint32_t kCapacity = 16U;
    gokay::ShmRingHeader hdr{};
    std::array<gokay::FlightCommand, kCapacity> slots{};
};

TEST(ShmAbiCpp, StructSizesAndOffsetsMatchContract) {
    EXPECT_EQ(sizeof(gokay::ShmTripleHeader), 128U);
    EXPECT_EQ(offsetof(gokay::ShmTripleHeader, ctrl_state), 64U);
    EXPECT_EQ(sizeof(gokay::ShmRingHeader), 192U);
    EXPECT_EQ(offsetof(gokay::ShmRingHeader, write_idx), 64U);
    EXPECT_EQ(offsetof(gokay::ShmRingHeader, read_idx), 128U);

    EXPECT_EQ(sizeof(gokay::SafetyState), 64U);
    EXPECT_EQ(sizeof(gokay::SafetyStatus), 64U);
    EXPECT_EQ(sizeof(gokay::FlightCommand), 64U);
    EXPECT_EQ(sizeof(gokay::EmergencyOverride), 64U);
    EXPECT_EQ(sizeof(gokay::GpsRtk), 64U);
    EXPECT_EQ(sizeof(gokay::RadarAlt), 64U);
    EXPECT_EQ(sizeof(gokay::MotorImu), 64U);
    EXPECT_EQ(sizeof(gokay::LidarScan), 64U);
    EXPECT_EQ(sizeof(gokay::VisionTarget), 64U);
    EXPECT_EQ(sizeof(gokay::ModuleIdentity), 64U);
    EXPECT_EQ(sizeof(gokay::MavlinkHeartbeat), 64U);
    EXPECT_EQ(sizeof(gokay_battery_status_t), 64U);
    EXPECT_EQ(alignof(gokay_battery_status_t), 64U);
    EXPECT_TRUE(gokay::validate_shm_slot_abi<gokay_battery_status_t>());

    EXPECT_EQ(offsetof(gokay::SafetyState, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::SafetyStatus, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::FlightCommand, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::EmergencyOverride, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::GpsRtk, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::RadarAlt, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::MotorImu, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::LidarScan, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::VisionTarget, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::ModuleIdentity, crc32), 60U);
    EXPECT_EQ(offsetof(gokay::MavlinkHeartbeat, crc32), 60U);
    EXPECT_EQ(offsetof(gokay_battery_status_t, crc32), 60U);

    EXPECT_EQ(GOKAY_SHM_BATTERY_STATUS, 0x0DU);
    EXPECT_EQ(GOKAY_CH_BATTERY_STATUS, 0x0DU);
    EXPECT_EQ(gokay::config::kShmBatteryStatus, "/gokay_sns_battery");
    EXPECT_EQ(GOKAY_PAYLOAD_SAFETY_BIT_SENSOR_HEALTH, 1U << 0U);
    EXPECT_EQ(GOKAY_PAYLOAD_SAFETY_BIT_ACTIVE_MODULE, 1U << 1U);
    EXPECT_EQ(GOKAY_PAYLOAD_SAFETY_BIT_GEOFENCE_OK, 1U << 2U);
    EXPECT_EQ(GOKAY_PAYLOAD_SAFETY_BIT_BATTERY_OK, 1U << 3U);
    EXPECT_EQ(GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK, 0x0FU);
    EXPECT_EQ(GOKAY_PAYLOAD_SAFETY_VALID_MASK, 0x0FU);
}

TEST(ShmAbiCpp, ConfigConstantsMatchArchitectureSpec) {
    EXPECT_FLOAT_EQ(gokay::config::kCameraHfovDeg, 66.0f);
    EXPECT_FLOAT_EQ(gokay::config::kCameraVfovDeg, 41.0f);
    EXPECT_EQ(gokay::config::kDefaultMotorCount, 4U);
    EXPECT_EQ(gokay::config::kMaxEscChannels, 8U);
    EXPECT_EQ(gokay::config::kBatteryCellCount, 12U);
    EXPECT_EQ(gokay::config::kBatteryParallelCount, 8U);
    EXPECT_EQ(gokay::config::kBatteryCapacityMah, 22400U);
    EXPECT_FLOAT_EQ(gokay::config::kBatteryNominalVoltageV, 44.4f);
    EXPECT_FLOAT_EQ(gokay::config::kBatteryFullVoltageV, 50.4f);
    EXPECT_EQ(gokay::config::kStandby5HzMinMaxAgeMs, 350ULL);
    EXPECT_EQ(gokay::config::kSafetyWatchdogTimeoutUs, 200000ULL);
    EXPECT_DOUBLE_EQ(gokay::config::kFlightTargetHz, 50.0);
    EXPECT_DOUBLE_EQ(gokay::config::kSafetyDaemonHz, 200.0);
    EXPECT_FLOAT_EQ(gokay::config::kGeofenceMaxRadiusM, 120.0f);
    EXPECT_FLOAT_EQ(gokay::config::kGeofenceMaxAltAglM, 45.0f);
    EXPECT_FLOAT_EQ(gokay::config::kSupervisorMaxTiltDeg, 35.0f);
    EXPECT_FALSE(gokay::config::kHasThermal);

    // 5 Hz standby stale rule: max(active, 350 ms)
    EXPECT_EQ(gokay::config::effective_sensor_max_age_ms(150ULL, true), 350ULL);
    EXPECT_EQ(gokay::config::effective_sensor_max_age_ms(150ULL, false), 150ULL);
    EXPECT_EQ(gokay::config::effective_sensor_max_age_ms(2000ULL, true), 2000ULL);
}

TEST(ShmAbiCpp, Crc32IeeeStandardVectorAndSlotVerification) {
    constexpr std::string_view kVector = "123456789";
    EXPECT_EQ(gokay_crc32_ieee(kVector.data(), kVector.size()), 0xCBF43926U);
    EXPECT_EQ(gokay_crc32_ieee(nullptr, 0U), 0U);

    gokay::SafetyState state{};
    state.seq = 42ULL;
    state.timestamp_ns = 987654321ULL;
    state.alt_mm = 15200;
    state.mission_phase = static_cast<uint8_t>(gokay::MissionPhase::CruiseToTarget);
    state.active_module_mode = static_cast<uint8_t>(gokay::ModuleMode::Mode1);
    gokay::stamp_slot_crc32(state);

    EXPECT_TRUE(gokay::verify_slot_crc32(state));
    state.alt_mm += 1;
    EXPECT_FALSE(gokay::verify_slot_crc32(state));

    gokay_battery_status_t bat{};
    bat.seq = 12ULL;
    bat.timestamp_ns = 123456789ULL;
    bat.hw_timestamp_ns = 123456000ULL;
    bat.voltage_mv = 44400U;
    bat.current_ma = 32000;
    bat.remaining_pct = 75U;
    bat.cells_count = 12U;
    bat.valid = 1U;
    gokay::stamp_slot_crc32(bat);
    EXPECT_TRUE(gokay::verify_slot_crc32(bat));
    bat.voltage_mv -= 100U;
    EXPECT_FALSE(gokay::verify_slot_crc32(bat));
}

TEST(ShmAbiCpp, WaitFreeTripleBufferMultiThreadedStress) {
    TripleTestRegion region{};
    gokay_triple_hdr_init(&region.hdr,
                          GOKAY_CH_SAFETY_STATE,
                          sizeof(gokay::SafetyState),
                          1001U,
                          123456ULL);

    constexpr uint64_t kIterations = 250000ULL;
    std::atomic<bool> writer_done{false};
    std::atomic<uint64_t> reader_reads{0ULL};
    std::atomic<uint64_t> crc_errors{0ULL};
    std::atomic<uint64_t> seq_errors{0ULL};

    std::thread writer([&]() {
        uint32_t writer_idx = 1U;
        for (uint64_t i = 1ULL; i <= kIterations; ++i) {
            auto& slot = region.slots[writer_idx];
            slot.seq = i;
            slot.timestamp_ns = i * 1000ULL;
            slot.alt_mm = static_cast<int32_t>(i & 0x7FFFFFFFULL);
            slot.cmd_vx_mmps = static_cast<int32_t>(i % 6000ULL);
            slot.cmd_vy_mmps = -static_cast<int32_t>(i % 6000ULL);
            slot.watchdog_feed_seq = static_cast<uint32_t>(i);
            slot.active_module_mode = static_cast<uint8_t>(i % 4ULL);
            gokay::stamp_slot_crc32(slot);

            gokay_triple_writer_publish(&region.hdr, &writer_idx);
        }
        writer_done.store(true, std::memory_order_release);
    });

    std::thread reader([&]() {
        uint32_t reader_idx = 2U;
        uint64_t last_seq = 0ULL;
        while (true) {
            if (gokay_triple_reader_acquire(&region.hdr, &reader_idx) != 0) {
                const auto slot = region.slots[reader_idx];
                if (!gokay::verify_slot_crc32(slot)) {
                    crc_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }
                if (slot.seq <= last_seq ||
                    slot.timestamp_ns != slot.seq * 1000ULL ||
                    slot.alt_mm != static_cast<int32_t>(slot.seq & 0x7FFFFFFFULL)) {
                    seq_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }
                last_seq = slot.seq;
                reader_reads.fetch_add(1ULL, std::memory_order_relaxed);
            } else if (writer_done.load(std::memory_order_acquire) &&
                       (gokay_atomic_load_u32_acquire(&region.hdr.ctrl_state) &
                        GOKAY_TRIPLE_FRESH_MASK) == 0U) {
                break;
            }
        }
        EXPECT_EQ(last_seq, kIterations);
    });

    writer.join();
    reader.join();

    EXPECT_EQ(crc_errors.load(), 0ULL);
    EXPECT_EQ(seq_errors.load(), 0ULL);
    EXPECT_GT(reader_reads.load(), 0ULL);
    EXPECT_EQ(region.hdr.write_seq, kIterations);
}

TEST(ShmAbiCpp, LockFreeSpscRingMultiThreadedStress) {
    RingTestRegion region{};
    gokay_ring_hdr_init(&region.hdr,
                        GOKAY_CH_FINAL_FLIGHT_CMD,
                        sizeof(gokay::FlightCommand),
                        RingTestRegion::kCapacity,
                        2002U,
                        0U,
                        999999ULL);

    constexpr uint64_t kTotalItems = 100000ULL;
    std::atomic<uint64_t> crc_errors{0ULL};
    std::atomic<uint64_t> order_errors{0ULL};
    std::atomic<uint64_t> consumed{0ULL};

    std::thread writer([&]() {
        uint64_t sent = 1ULL;
        while (sent <= kTotalItems) {
            uint32_t slot_idx = 0U;
            uint32_t next_w = 0U;
            if (gokay_ring_writer_reserve(&region.hdr, &slot_idx, &next_w) != 0) {
                auto& slot = region.slots[slot_idx];
                slot.seq = sent;
                slot.timestamp_ns = sent * 500ULL;
                slot.vx_mps = static_cast<float>(sent % 100ULL) * 0.1f;
                slot.mission_phase = static_cast<uint8_t>(gokay::MissionPhase::CruiseToTarget);
                gokay::stamp_slot_crc32(slot);
                gokay_ring_writer_commit(&region.hdr, next_w);
                ++sent;
            } else {
                std::this_thread::yield();
            }
        }
    });

    std::thread reader([&]() {
        uint64_t expected = 1ULL;
        while (expected <= kTotalItems) {
            uint32_t slot_idx = 0U;
            uint32_t next_r = 0U;
            if (gokay_ring_reader_peek(&region.hdr, &slot_idx, &next_r) != 0) {
                const auto slot = region.slots[slot_idx];
                if (!gokay::verify_slot_crc32(slot)) {
                    crc_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }
                if (slot.seq != expected) {
                    order_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }
                gokay_ring_reader_commit(&region.hdr, next_r);
                consumed.fetch_add(1ULL, std::memory_order_relaxed);
                ++expected;
            } else {
                std::this_thread::yield();
            }
        }
    });

    writer.join();
    reader.join();

    EXPECT_EQ(crc_errors.load(), 0ULL);
    EXPECT_EQ(order_errors.load(), 0ULL);
    EXPECT_EQ(consumed.load(), kTotalItems);
    EXPECT_EQ(gokay_ring_available_read(&region.hdr), 0U);
}

}  // namespace
