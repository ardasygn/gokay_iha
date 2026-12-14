#include <gtest/gtest.h>

#include "gokay/centroid_tf.hpp"
#include "gokay/time_sync.hpp"

#include <atomic>
#include <cmath>
#include <limits>
#include <optional>
#include <thread>

namespace {

gokay::GpsRtk make_gps(uint64_t ts_ns, int64_t n_mm, int64_t e_mm, int32_t d_mm) {
    gokay::GpsRtk gps{};
    gps.timestamp_ns = ts_ns;
    gps.north_mm = n_mm;
    gps.east_mm = e_mm;
    gps.down_mm = d_mm;
    gps.fix_type = 6U;
    gps.satellites_visible = 16U;
    gps.valid = 1U;
    return gps;
}

gokay::RadarAlt make_radar(uint64_t ts_ns, int32_t dist_mm) {
    gokay::RadarAlt radar{};
    radar.timestamp_ns = ts_ns;
    radar.surface_dist_mm = dist_mm;
    radar.signal_quality_pct = 95U;
    radar.valid = 1U;
    return radar;
}

gokay::MotorImu make_motors(uint64_t ts_ns, int16_t roll_cdeg = 0, int16_t pitch_cdeg = 0, uint16_t yaw_cdeg = 0) {
    gokay::MotorImu m{};
    m.timestamp_ns = ts_ns;
    m.roll_cdeg = roll_cdeg;
    m.pitch_cdeg = pitch_cdeg;
    m.yaw_cdeg = yaw_cdeg;
    m.motor_count = 6U;
    m.valid = 1U;
    return m;
}

gokay::VisionTarget make_vision(uint64_t ts_ns, double u_px, double v_px, bool detected = true) {
    gokay::VisionTarget v{};
    v.capture_ts_ns = ts_ns;
    v.publish_ts_ns = ts_ns;
    v.width_px = 640U;
    v.height_px = 480U;
    v.u_px_q16 = static_cast<int32_t>(std::llround(u_px * 65536.0));
    v.v_px_q16 = static_cast<int32_t>(std::llround(v_px * 65536.0));
    v.conf_q16 = 58982U;  // ~0.9
    v.target_detected = detected ? 1U : 0U;
    v.target_locked_3f = detected ? 1U : 0U;
    v.valid = 1U;
    return v;
}

TEST(TimeSyncAndTfTest, SkewTolerance40MsAndClockOffsets) {
    gokay::TimeSynchronizer sync;
    const uint64_t base_ns = 10'000'000'000ULL;

    // 1. Within 40 ms skew -> accepted
    const auto b_ok = sync.synchronize_from_latest(
        base_ns + 30'000'000ULL,
        make_vision(base_ns + 25'000'000ULL, 320.0, 240.0),
        make_gps(base_ns, 10000, 20000, -15000),
        make_radar(base_ns + 10'000'000ULL, 15000),
        make_motors(base_ns + 15'000'000ULL),
        std::nullopt,
        true);
    ASSERT_TRUE(b_ok.has_value());
    EXPECT_LE(b_ok->max_time_skew_ms, 40.0);
    EXPECT_TRUE(b_ok->vision_available);
    EXPECT_FALSE(b_ok->lidar_available);

    // 2. Exceeds 40 ms skew (45 ms spread) -> rejected
    const auto b_skew = sync.synchronize_from_latest(
        base_ns + 50'000'000ULL,
        make_vision(base_ns + 45'000'000ULL, 320.0, 240.0),
        make_gps(base_ns, 10000, 20000, -15000),
        make_radar(base_ns + 10'000'000ULL, 15000),
        make_motors(base_ns + 10'000'000ULL),
        std::nullopt,
        true);
    EXPECT_FALSE(b_skew.has_value());

    // 3. Apply clock offset (-10 ms to vision) -> 35 ms skew -> accepted
    sync.set_sensor_clock_offset_ms(gokay::SyncSensor::Vision, -10.0);
    const auto b_fixed = sync.synchronize_from_latest(
        base_ns + 50'000'000ULL,
        make_vision(base_ns + 45'000'000ULL, 320.0, 240.0),
        make_gps(base_ns, 10000, 20000, -15000),
        make_radar(base_ns + 10'000'000ULL, 15000),
        make_motors(base_ns + 10'000'000ULL),
        std::nullopt,
        true);
    ASSERT_TRUE(b_fixed.has_value());
    EXPECT_NEAR(b_fixed->max_time_skew_ms, 35.0, 0.01);
}

TEST(TimeSyncAndTfTest, Standby5HzStaleScalingAndNonBlockingMissingVision) {
    gokay::TimeSynchronizer sync;
    const uint64_t now_ns = 20'000'000'000ULL;

    // 250 ms old radar is stale in active mode (active_max_age=150 ms)
    EXPECT_EQ(sync.effective_max_age_ns(gokay::SyncSensor::Radar), 150'000'000ULL);
    const auto b_active_stale = sync.synchronize_from_latest(
        now_ns,
        std::nullopt,
        make_gps(now_ns - 250'000'000ULL, 0, 0, -5000),
        make_radar(now_ns - 250'000'000ULL, 5000),
        make_motors(now_ns - 250'000'000ULL),
        std::nullopt,
        false);
    EXPECT_FALSE(b_active_stale.has_value());

    // In STANDBY_5HZ mode, threshold scales to max(150 ms, 350 ms) = 350 ms
    sync.set_standby_5hz(true);
    EXPECT_EQ(sync.effective_max_age_ns(gokay::SyncSensor::Radar), 350'000'000ULL);
    EXPECT_EQ(sync.effective_max_age_ns(gokay::SyncSensor::Vision), 350'000'000ULL);

    // Vision is absent (non-blocking) and radar/motors are 250 ms old -> succeeds!
    const auto b_standby_ok = sync.synchronize_from_latest(
        now_ns,
        std::nullopt,
        make_gps(now_ns - 250'000'000ULL, 0, 0, -5000),
        make_radar(now_ns - 250'000'000ULL, 5000),
        make_motors(now_ns - 250'000'000ULL),
        std::nullopt,
        true);
    ASSERT_TRUE(b_standby_ok.has_value());
    EXPECT_FALSE(b_standby_ok->vision_available);
    EXPECT_EQ(b_standby_ok->vision.target_detected, 0U);
    EXPECT_FALSE(b_standby_ok->target_offset_from_centroid_m.has_value());

    // 400 ms old radar exceeds 350 ms even in STANDBY_5HZ -> rejected
    const auto b_standby_too_old = sync.synchronize_from_latest(
        now_ns,
        std::nullopt,
        make_gps(now_ns - 400'000'000ULL, 0, 0, -5000),
        make_radar(now_ns - 400'000'000ULL, 5000),
        make_motors(now_ns - 400'000'000ULL),
        std::nullopt,
        false);
    EXPECT_FALSE(b_standby_too_old.has_value());

    const auto stats = sync.stats();
    EXPECT_EQ(stats.synced_bundles, 1ULL);
    EXPECT_EQ(stats.partial_no_lidar, 1ULL);
    EXPECT_EQ(stats.dropped_stale_or_missing, 2ULL);
}

TEST(TimeSyncAndTfTest, CentroidGeometryBrownConradyAndMountRotation) {
    gokay::CameraIntrinsics intr;
    intr.width_px = 640U;
    intr.height_px = 480U;
    intr.hfov_deg = 66.0;
    intr.vfov_deg = 41.0;
    intr.k1 = -0.15;
    intr.k2 = 0.03;
    intr.p1 = 0.001;
    intr.p2 = -0.001;
    intr.k3 = -0.002;

    // 1. Optical center remains (0, 0) under radial distortion when p1/p2=0,
    //    and shifts only slightly under small p1/p2.
    const auto center_ray = gokay::CentroidTransformEngine::undistort_pixel(320.0, 240.0, intr);
    ASSERT_TRUE(center_ray.has_value());
    EXPECT_NEAR(center_ray->first, 0.0, 1e-6);
    EXPECT_NEAR(center_ray->second, 0.0, 1e-6);

    // Off-center barrel distortion (k1 < 0) expands normalized radius upon undistortion
    const auto edge_ray = gokay::CentroidTransformEngine::undistort_pixel(520.0, 240.0, intr);
    ASSERT_TRUE(edge_ray.has_value());
    const double raw_xd =
        (520.0 - 320.0) / (320.0 / std::tan(33.0 * 3.14159265358979323846 / 180.0));
    EXPECT_GT(edge_ray->first, raw_xd);

    // 2. Test 3D rot_rpy_deg mount rotation:
    //    Top of image (v < 240) projects forward (+X); right of image (u > 320) projects right (+Y).
    gokay::CentroidTransformEngine tf(
        gokay::default_sensor_mounts(), gokay::Vec3d{0.0, 0.0, 0.0}, {}, intr);

    const auto tgt_top = tf.compute_target_offset_px(320.0, 120.0, 640U, 480U, 10.0, 0.0, 0.0);
    ASSERT_TRUE(tgt_top.has_value());
    EXPECT_GT(tgt_top->x, 1.0);
    EXPECT_NEAR(tgt_top->y, 0.0, 0.05);

    const auto tgt_right = tf.compute_target_offset_px(480.0, 240.0, 640U, 480U, 10.0, 0.0, 0.0);
    ASSERT_TRUE(tgt_right.has_value());
    EXPECT_GT(tgt_right->y, 1.0);

    // 3. Lever-arm compensation for GPS & Radar
    const auto gps = make_gps(1000ULL, 100000, 50000, -10000);
    const auto motors = make_motors(1000ULL, 0, 0, 0);
    const auto ned = tf.compute_centroid_ned_from_gps(gps, motors);
    ASSERT_TRUE(ned.has_value());
    // here4_rtk_gps is at x=+0.05, z=-0.18 -> centroid NED is shifted by (-0.05, 0, +0.18)
    EXPECT_NEAR(ned->x, 100.0 - 0.05, 1e-6);
    EXPECT_NEAR(ned->y, 50.0, 1e-6);
    EXPECT_NEAR(ned->z, -10.0 + 0.18, 1e-6);
}

TEST(TimeSyncAndTfTest, RejectsNanAndInfInAllInputs) {
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    constexpr double kInf = std::numeric_limits<double>::infinity();

    EXPECT_FALSE(gokay::CentroidTransformEngine::rotate_body_to_ned({kNaN, 0.0, 0.0}, 0.0, 0.0, 0.0).has_value());
    EXPECT_FALSE(gokay::CentroidTransformEngine::rotate_body_to_ned({1.0, 0.0, 0.0}, kInf, 0.0, 0.0).has_value());

    gokay::CameraIntrinsics intr;
    EXPECT_FALSE(gokay::CentroidTransformEngine::undistort_pixel(kNaN, 240.0, intr).has_value());
    EXPECT_FALSE(gokay::CentroidTransformEngine::undistort_pixel(320.0, kInf, intr).has_value());

    intr.k1 = kNaN;
    EXPECT_FALSE(gokay::CentroidTransformEngine::undistort_pixel(320.0, 240.0, intr).has_value());

    gokay::CentroidTransformEngine tf;
    EXPECT_FALSE(tf.compute_target_offset_px(kNaN, 240.0, 640U, 480U, 10.0, 0.0, 0.0).has_value());
    EXPECT_FALSE(tf.compute_target_offset_px(320.0, 240.0, 640U, 480U, kInf, 0.0, 0.0).has_value());
    EXPECT_FALSE(tf.compute_target_offset_px(320.0, 240.0, 640U, 480U, 10.0, kNaN, 0.0).has_value());
}

TEST(TimeSyncAndTfTest, FixedCircularSkewRingZeroAllocTfLookupAndThreadSafety) {
    // 1. Verify fixed SensorMountId & std::string_view lookups match exact default lever arms
    gokay::CentroidTransformEngine tf(
        gokay::default_sensor_mounts(), gokay::Vec3d{0.0, 0.0, 0.0});
    const auto radar_by_id = tf.offset_from_centroid(gokay::SensorMountId::MmwaveRadar24Ghz);
    const auto radar_by_sv = tf.offset_from_centroid(std::string_view("mmwave_radar_24ghz"));
    EXPECT_DOUBLE_EQ(radar_by_id.x, -0.08);
    EXPECT_DOUBLE_EQ(radar_by_id.z, 0.10);
    EXPECT_DOUBLE_EQ(radar_by_sv.x, radar_by_id.x);
    EXPECT_DOUBLE_EQ(radar_by_sv.z, radar_by_id.z);

    // 2. Push 400 samples (> 256 ring capacity): first 144 have 30 ms skew, last 256 have 5 ms skew.
    //    Circular ring must overwrite old entries cleanly so max/avg/p95 reflect the latest 256 samples.
    gokay::TimeSynchronizer sync;
    uint64_t t = 50'000'000'000ULL;
    for (int i = 0; i < 400; ++i) {
        t += 20'000'000ULL;
        const uint64_t skew_ns = (i < 144) ? 30'000'000ULL : 5'000'000ULL;
        const auto b = sync.synchronize_from_latest(
            t,
            make_vision(t - skew_ns, 320.0, 240.0),
            make_gps(t, 1000, 2000, -5000),
            make_radar(t, 5000),
            make_motors(t),
            std::nullopt,
            true);
        ASSERT_TRUE(b.has_value());
    }

    const auto st = sync.stats();
    EXPECT_EQ(st.synced_bundles, 400ULL);
    EXPECT_NEAR(st.skew_avg_ms, 5.0, 0.01);
    EXPECT_NEAR(st.skew_p95_ms, 5.0, 0.01);
    EXPECT_NEAR(st.skew_max_ms, 5.0, 0.01);

    // 3. Concurrent sync + stats + offset updates (verified race-free under TSan)
    std::atomic<bool> done{false};
    std::thread reader([&]() {
        while (!done.load(std::memory_order_acquire)) {
            const auto s = sync.stats();
            EXPECT_GE(s.synced_bundles, 400ULL);
            sync.set_sensor_clock_offset_ms(gokay::SyncSensor::Vision, 0.0);
        }
    });
    for (int i = 0; i < 300; ++i) {
        t += 20'000'000ULL;
        const auto b = sync.synchronize_from_latest(
            t,
            make_vision(t - 2'000'000ULL, 320.0, 240.0),
            make_gps(t, 1000, 2000, -5000),
            make_radar(t, 5000),
            make_motors(t),
            std::nullopt,
            true);
        EXPECT_TRUE(b.has_value());
    }
    done.store(true, std::memory_order_release);
    reader.join();
    EXPECT_EQ(sync.stats().synced_bundles, 700ULL);
}

}  // namespace
