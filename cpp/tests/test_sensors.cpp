#include "gokay/rangefinder_uart.hpp"
#include "gokay/telemetry_sensors.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <array>
#include <string>
#include <vector>

namespace {

using namespace gokay;

std::string unique_shm(const char* base) {
    return "/" + std::string(base) + "_" + std::to_string(static_cast<long>(::getpid()));
}

TEST(SensorsTest, TfMiniUartResyncOverCorruptedMisalignedStream) {
    const std::string shm_name = unique_shm("sns_rf");
    unlink_shm_object(shm_name);

    RangefinderUartDriver drv(RangefinderModel::TfMiniS, false);
    ASSERT_TRUE(drv.open_shm(shm_name));
    ShmTripleReader<RadarAlt> reader;
    ASSERT_TRUE(reader.open(shm_name, ChannelId::SensorRadar));

    std::vector<uint8_t> stream;
    // 1. Leading garbage + false single 0x59 + false double 0x59 with bad checksum
    stream.push_back(0xAAU);
    stream.push_back(0x59U);
    stream.push_back(0x12U);
    // False header 0x59 0x59 followed immediately at offset +1 by a REAL frame!
    stream.push_back(0x59U);
    const auto real1 = RangefinderUartDriver::encode_tfmini_frame(345U, 1500U, 2400);
    stream.insert(stream.end(), real1.begin(), real1.end());
    // Truncated partial frame + bad checksum frame
    stream.push_back(0x59U);
    stream.push_back(0x59U);
    stream.push_back(0x10U);
    auto bad = RangefinderUartDriver::encode_tfmini_frame(999U, 1200U, 2400);
    bad[8] ^= 0xFFU; // corrupt checksum
    stream.insert(stream.end(), bad.begin(), bad.end());
    // Followed by real frame #2
    const auto real2 = RangefinderUartDriver::encode_tfmini_frame(512U, 1800U, 2400);
    stream.insert(stream.end(), real2.begin(), real2.end());

    // Feed byte-by-byte and chunk-by-chunk -> 0 crashes, full resync on real1 & real2
    std::size_t decoded = drv.feed_bytes(stream, 5'000'000'000ULL);
    EXPECT_EQ(decoded, 2U);
    EXPECT_EQ(drv.valid_frame_count(), 2ULL);
    EXPECT_GE(drv.checksum_error_count(), 1ULL);
    EXPECT_EQ(drv.latest_sample().distance_cm, 512U);
    EXPECT_TRUE(drv.latest_sample().valid);

    RadarAlt slot{};
    EXPECT_EQ(reader.read(slot, 0ULL, 5'000'000'000ULL), ShmReadStatus::Ok);
    EXPECT_EQ(slot.surface_dist_mm, 5120);
    EXPECT_EQ(slot.sensor_kind, GOKAY_SENSOR_KIND_TFMINI_S);
    EXPECT_TRUE(verify_slot_crc32(slot));

    drv.close(true);
}

TEST(SensorsTest, QuadcopterMotorTelemetrySimAndHardwareModesPublishValidCrc32) {
    const std::string shm_sim = unique_shm("sns_mot_sim");
    const std::string shm_hw = unique_shm("sns_mot_hw");
    unlink_shm_object(shm_sim);
    unlink_shm_object(shm_hw);

    // 1. simulation=true mode
    {
        MotorEscImuPublisher mot_sim(true);
        ASSERT_TRUE(mot_sim.open_shm(shm_sim));
        ShmTripleReader<MotorImu> reader;
        ASSERT_TRUE(reader.open(shm_sim, ChannelId::SensorMotorsImu));

        mot_sim.set_simulated_state(
            {3450U, 3460U, 3470U, 3480U}, {18.0f, 18.2f, 18.4f, 18.6f}, 66.5f, 1.5f, -2.0f, 90.0f, true, 4U);
        const auto s = mot_sim.step_and_publish(1'000'000'000ULL);
        EXPECT_EQ(s.motor_count, config::kDefaultMotorCount);
        EXPECT_EQ(s.motor_count, 4U);
        EXPECT_EQ(GOKAY_MAX_ESC_CHANNELS, 8U);

        MotorImu out{};
        EXPECT_EQ(reader.read(out, 0ULL, 1'000'000'000ULL), ShmReadStatus::Ok);
        EXPECT_TRUE(verify_slot_crc32(out));
        EXPECT_EQ(out.motor_count, 4U);
        EXPECT_EQ(out.rpm[0], 3450U);
        EXPECT_EQ(out.rpm[3], 3480U);
        for (std::size_t ch = 4U; ch < GOKAY_MAX_ESC_CHANNELS; ++ch) {
            EXPECT_EQ(out.rpm[ch], 0U);
            EXPECT_EQ(out.current_ca[ch], 0);
        }
        EXPECT_EQ(out.armed, 1U);
        mot_sim.close(true);
    }

    // 2. simulation=false mode (real MAVLink ESC_TELEMETRY_1_TO_4 + ATTITUDE ingestion)
    {
        MotorEscImuPublisher mot_hw(false);
        ASSERT_TRUE(mot_hw.open_shm(shm_hw));
        ShmTripleReader<MotorImu> reader;
        ASSERT_TRUE(reader.open(shm_hw, ChannelId::SensorMotorsImu));

        gokay_mav_esc_telemetry_t esc{};
        esc.rpm[0] = 4100U;
        esc.rpm[1] = 4120U;
        esc.rpm[2] = 4140U;
        esc.rpm[3] = 4160U;
        esc.current_ca[0] = 2200U;
        esc.current_ca[1] = 2210U;
        esc.current_ca[2] = 2220U;
        esc.current_ca[3] = 2230U;

        mot_hw.ingest_attitude(3.0f, -1.5f, 180.0f, true, GOKAY_COPTER_MODE_GUIDED, 2'000'000'000ULL);
        mot_hw.ingest_esc_telemetry(esc, 2'005'000'000ULL);

        MotorImu out{};
        EXPECT_EQ(reader.read(out, 0ULL, 2'005'000'000ULL), ShmReadStatus::Ok);
        EXPECT_TRUE(verify_slot_crc32(out));
        EXPECT_EQ(out.motor_count, 4U);
        EXPECT_EQ(out.rpm[2], 4140U);
        EXPECT_EQ(out.current_ca[3], 2230);
        EXPECT_EQ(out.roll_cdeg, 300);
        mot_hw.close(true);
    }
}

TEST(SensorsTest, GpsOpticalFlowOptionalLidarAnd12s8pBatteryPdb) {
    const std::string shm_gps = unique_shm("sns_gps");
    const std::string shm_lidar = unique_shm("sns_lidar");
    unlink_shm_object(shm_gps);
    unlink_shm_object(shm_lidar);

    // 1. ZED-F9P GPS SHM (0x05)
    GpsSensorPublisher gps_pub(true);
    ASSERT_TRUE(gps_pub.open_shm(shm_gps));
    gps_pub.set_simulated_position_ned(12.5, -4.0, -15.0, 6U, 0.42f, 20U);
    const auto gps_slot = gps_pub.step_and_publish(1'000'000'000ULL);
    EXPECT_TRUE(verify_slot_crc32(gps_slot));
    EXPECT_EQ(gps_slot.north_mm, 12500);
    EXPECT_EQ(gps_slot.east_mm, -4000);
    EXPECT_EQ(gps_slot.fix_type, 6U);
    gps_pub.close(true);

    // 2. HereFlow / PMW3901 Optical Flow
    OpticalFlowSensorDriver flow(false, 100U);
    gokay_mav_optical_flow_t mf{};
    mf.flow_comp_m_x = 0.75f;
    mf.flow_comp_m_y = -0.25f;
    mf.ground_distance = 2.5f;
    mf.quality = 210U;
    flow.ingest_mavlink_flow(mf, 1'000'000'000ULL);
    EXPECT_TRUE(flow.is_healthy(1'100'000'000ULL, 200'000'000ULL));
    EXPECT_FALSE(flow.is_healthy(1'300'000'000ULL, 200'000'000ULL));

    // 3. Optional LiDAR (0x08): disabled -> valid=0, enabled -> valid=1
    LidarObstaclePublisher lidar(false, true);
    ASSERT_TRUE(lidar.open_shm(shm_lidar));
    EXPECT_EQ(lidar.step_and_publish(1'000'000'000ULL).valid, 0U);
    lidar.set_enabled(true);
    lidar.set_simulated_obstacle(3000, 4000, 0, 72U);
    const auto lid = lidar.step_and_publish(1'010'000'000ULL);
    EXPECT_EQ(lid.valid, 1U);
    EXPECT_EQ(lid.min_dist_mm, 5000);
    lidar.close(true);

    // 4. 12S8P Aspilsan + Matek FCHUB-12S V2 + XR 6S 30A BMS advisory
    BatteryPdbPublisher batt(true);
    batt.set_reading(41.2f, 74.0f, 9.0f, 82.0f);
    const auto eval = batt.evaluate(2'000'000'000ULL);
    EXPECT_TRUE(eval.low_voltage_warn);
    EXPECT_TRUE(eval.critical_voltage);
    EXPECT_TRUE(eval.pdb_overtemp);
    EXPECT_TRUE(eval.bms_30a_overcurrent_risk);
    const std::string json = batt.serialize_json(2'000'000'000ULL);
    EXPECT_NE(json.find("\"critical_low\":true"), std::string::npos);
    EXPECT_NE(json.find("\"bms_30a_risk\":true"), std::string::npos);
}

TEST(SensorsTest, RangefinderSingleFrameBatchVelocityPartialBytesAndInvalidDt) {
    RangefinderConfig cfg{};
    cfg.nominal_period_ns = 10'000'000ULL;  // 10 ms (100 Hz)
    cfg.min_dt_ns = 1'000'000ULL;
    cfg.max_dt_ns = 1'000'000'000ULL;
    cfg.stale_timeout_ns = 200'000'000ULL;

    // 1. Single frame: distance decoded, first sample has no prior -> vel=0, invalid velocity
    {
        RangefinderUartDriver drv(RangefinderModel::TfMiniS, false, cfg);
        EXPECT_TRUE(drv.is_stale(1'000'000'000ULL));

        const auto f1 = RangefinderUartDriver::encode_tfmini_frame(500U, 1500U, 2400);
        EXPECT_EQ(drv.feed_bytes(f1, 1'000'000'000ULL), 1U);
        EXPECT_EQ(drv.latest_slot().surface_dist_mm, 5000);
        EXPECT_EQ(drv.latest_slot().vertical_vel_mmps, 0);
        EXPECT_FALSE(drv.is_velocity_valid());
        EXPECT_FALSE(drv.is_stale(1'100'000'000ULL));
        EXPECT_TRUE(drv.is_stale(1'250'000'000ULL));

        // Second single frame +20 ms later descending by 40 mm -> -2000 mm/s
        const auto f2 = RangefinderUartDriver::encode_tfmini_frame(496U, 1500U, 2400);
        EXPECT_EQ(drv.feed_bytes(f2, 1'020'000'000ULL), 1U);
        EXPECT_EQ(drv.latest_slot().surface_dist_mm, 4960);
        EXPECT_TRUE(drv.is_velocity_valid());
        EXPECT_EQ(drv.latest_slot().vertical_vel_mmps, -2000);
    }

    // 2. Multi-frame batch in a SINGLE feed_bytes() call: MUST compute non-zero accurate velocity!
    {
        RangefinderUartDriver drv(RangefinderModel::Tf02Pro, false, cfg);
        std::vector<uint8_t> batch;
        // Climbing at +2.0 m/s (+2000 mm/s) at 100 Hz -> +2 cm per 10 ms frame
        for (uint16_t d_cm : {300U, 302U, 304U, 306U}) {
            const auto f = RangefinderUartDriver::encode_tfmini_frame(d_cm, 1600U, 2400);
            batch.insert(batch.end(), f.begin(), f.end());
        }
        EXPECT_EQ(drv.feed_bytes(batch, 5'000'000'000ULL), 4U);
        EXPECT_EQ(drv.latest_slot().surface_dist_mm, 3060);
        EXPECT_EQ(drv.latest_slot().timestamp_ns, 5'000'000'000ULL);
        EXPECT_TRUE(drv.is_velocity_valid());
        EXPECT_EQ(drv.latest_slot().vertical_vel_mmps, 2000);

        // Second burst of 3 frames 30 ms later descending at -1.0 m/s (-1 cm per 10 ms)
        std::vector<uint8_t> batch2;
        for (uint16_t d_cm : {305U, 304U, 303U}) {
            const auto f = RangefinderUartDriver::encode_tfmini_frame(d_cm, 1600U, 2400);
            batch2.insert(batch2.end(), f.begin(), f.end());
        }
        EXPECT_EQ(drv.feed_bytes(batch2, 5'030'000'000ULL), 3U);
        EXPECT_EQ(drv.latest_slot().surface_dist_mm, 3030);
        EXPECT_TRUE(drv.is_velocity_valid());
        EXPECT_EQ(drv.latest_slot().vertical_vel_mmps, -1000);
    }

    // 3. Partial / fragmented bytes across calls + bad checksum
    {
        RangefinderUartDriver drv(RangefinderModel::TfMiniS, false, cfg);
        const auto f = RangefinderUartDriver::encode_tfmini_frame(420U, 1400U, 2400);
        EXPECT_EQ(drv.feed_bytes(std::span<const uint8_t>(f.data(), 3U), 2'000'000'000ULL), 0U);
        EXPECT_EQ(drv.feed_bytes(std::span<const uint8_t>(f.data() + 3U, 4U), 2'005'000'000ULL), 0U);
        EXPECT_EQ(drv.feed_bytes(std::span<const uint8_t>(f.data() + 7U, 2U), 2'010'000'000ULL), 1U);
        EXPECT_EQ(drv.latest_slot().surface_dist_mm, 4200);

        auto bad = RangefinderUartDriver::encode_tfmini_frame(888U, 1400U, 2400);
        bad[8] ^= 0x55U;
        EXPECT_EQ(drv.feed_bytes(bad, 2'020'000'000ULL), 0U);
        EXPECT_GE(drv.checksum_error_count(), 1ULL);
        EXPECT_EQ(drv.latest_slot().surface_dist_mm, 4200);
    }

    // 4. dt <= 0 (duplicate & backwards timestamp) and excessive dt > max_dt_ns guards
    {
        RangefinderUartDriver drv(RangefinderModel::TfMiniS, false, cfg);
        const auto f1 = RangefinderUartDriver::encode_tfmini_frame(200U, 1500U, 2400);
        const auto f2 = RangefinderUartDriver::encode_tfmini_frame(210U, 1500U, 2400);
        const auto f3 = RangefinderUartDriver::encode_tfmini_frame(220U, 1500U, 2400);
        const auto f4 = RangefinderUartDriver::encode_tfmini_frame(230U, 1500U, 2400);

        EXPECT_EQ(drv.feed_bytes(f1, 10'000'000'000ULL), 1U);
        // Duplicate timestamp (dt == 0) -> velocity marked invalid & zero
        EXPECT_EQ(drv.feed_bytes(f2, 10'000'000'000ULL), 1U);
        EXPECT_FALSE(drv.is_velocity_valid());
        EXPECT_EQ(drv.latest_slot().vertical_vel_mmps, 0);

        // Backwards timestamp (dt < 0) -> velocity marked invalid & zero, does not rewind clock
        EXPECT_EQ(drv.feed_bytes(f3, 9'990'000'000ULL), 1U);
        EXPECT_FALSE(drv.is_velocity_valid());
        EXPECT_EQ(drv.latest_slot().vertical_vel_mmps, 0);

        // Next valid frame +10 ms after 10.000s (from 210 cm to 230 cm) -> +20000 mm/s
        EXPECT_EQ(drv.feed_bytes(f4, 10'010'000'000ULL), 1U);
        EXPECT_TRUE(drv.is_velocity_valid());
        EXPECT_EQ(drv.latest_slot().vertical_vel_mmps, 20000);

        // Excessive dt > max_dt_ns (2.5 s gap) -> velocity marked invalid & zero
        const auto f5 = RangefinderUartDriver::encode_tfmini_frame(250U, 1500U, 2400);
        EXPECT_EQ(drv.feed_bytes(f5, 12'510'000'000ULL), 1U);
        EXPECT_FALSE(drv.is_velocity_valid());
        EXPECT_EQ(drv.latest_slot().vertical_vel_mmps, 0);
    }
}

}  // namespace
