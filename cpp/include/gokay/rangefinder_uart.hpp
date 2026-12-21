#pragma once

#include "gokay/clock.hpp"
#include "gokay/config.hpp"
#include "gokay/shm_bus.hpp"
#include "gokay/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>

namespace gokay {

enum class RangefinderModel : uint8_t {
    TfMiniS = GOKAY_SENSOR_KIND_TFMINI_S,
    Tf02Pro = GOKAY_SENSOR_KIND_TF02_PRO,
};

struct TfMiniSample {
    uint16_t distance_cm{0U};
    uint16_t strength{0U};
    float chip_temp_c{0.0f};
    bool valid{false};
};

struct RangefinderConfig {
    uint64_t nominal_period_ns{10'000'000ULL};  // 10 ms (100 Hz Benewake default output rate)
    uint64_t min_dt_ns{1'000'000ULL};           // 1 ms lower bound for finite-difference velocity
    uint64_t max_dt_ns{1'000'000'000ULL};       // 1 s upper bound (stale gap guard)
    uint64_t stale_timeout_ns{500'000'000ULL};  // 500 ms sensor staleness threshold
};

/**
 * Single-Point 1D Optical Rangefinder Driver — Benewake TFmini-S / TF02-Pro (Issue #8).
 *
 * IMPORTANT DATA MODEL DISTINCTION:
 * - This driver decodes a SINGLE-POINT 1D rangefinder (downward AGL altitude or single-beam
 *   distance), NOT a 3D or 360-degree scanning LiDAR. It publishes scalar surface distance and
 *   vertical velocity to 0x06 SHM_SENSOR_RADAR (`RadarAlt`).
 * - Multi-sector 2D/3D obstacle scans use 0x08 SHM_SENSOR_LIDAR (`LidarScan`) via
 *   `LidarObstaclePublisher` or MAVLink `OBSTACLE_DISTANCE`.
 *
 * Protocol frame (9 bytes):
 *   [0x59, 0x59, Dist_L, Dist_H, Strength_L, Strength_H, Temp_L, Temp_H, Checksum]
 * Uses a fixed 256-byte circular buffer with byte-level resynchronization and zero heap allocations.
 */
class RangefinderUartDriver {
public:
    static constexpr std::size_t kFrameSize = 9U;
    static constexpr std::size_t kRingCapacity = 256U;
    static constexpr uint8_t kHeaderByte = 0x59U;

    explicit RangefinderUartDriver(RangefinderModel model = RangefinderModel::TfMiniS,
                                   bool simulation_mode = true,
                                   RangefinderConfig cfg = {});
    ~RangefinderUartDriver();

    RangefinderUartDriver(const RangefinderUartDriver&) = delete;
    RangefinderUartDriver& operator=(const RangefinderUartDriver&) = delete;

    bool open_uart(std::string_view device_path, int baudrate = 115200);
    bool open_shm(std::string_view shm_name = config::kShmSensorRadar);
    void close(bool unlink_shm = false) noexcept;

    /** Feeds raw UART bytes into circular buffer and decodes all valid frames. */
    std::size_t feed_bytes(std::span<const uint8_t> bytes, uint64_t now_ns = 0ULL);

    /** Non-blocking poll of opened UART FD, then publishes latest sample if SHM attached. */
    std::size_t poll_uart(uint64_t now_ns = 0ULL);

    /** Updates simulated distance (m), vertical velocity (m/s), quality (%) for simulation mode. */
    void set_simulated_reading(float distance_m,
                               float vertical_vel_mps = 0.0f,
                               uint16_t signal_quality_pct = 98U) noexcept;

    /** Publishes current sample (simulated or hardware-decoded) to 0x06 SHM_SENSOR_RADAR. */
    RadarAlt step_and_publish(uint64_t now_ns = 0ULL);

    /** Helper to build a valid 9-byte Benewake frame (useful in HIL/unit tests). */
    [[nodiscard]] static std::array<uint8_t, kFrameSize> encode_tfmini_frame(
        uint16_t distance_cm,
        uint16_t strength = 1200U,
        int16_t raw_temp = 2400) noexcept;

    [[nodiscard]] bool simulation_mode() const noexcept { return simulation_mode_; }
    [[nodiscard]] bool is_uart_open() const noexcept { return uart_fd_ >= 0; }
    [[nodiscard]] bool is_velocity_valid() const noexcept { return last_velocity_valid_; }
    [[nodiscard]] bool is_stale(uint64_t now_ns) const noexcept;
    [[nodiscard]] const RangefinderConfig& config() const noexcept { return cfg_; }
    [[nodiscard]] const TfMiniSample& latest_sample() const noexcept { return latest_sample_; }
    [[nodiscard]] const RadarAlt& latest_slot() const noexcept { return latest_slot_; }
    [[nodiscard]] uint64_t valid_frame_count() const noexcept { return valid_frames_; }
    [[nodiscard]] uint64_t checksum_error_count() const noexcept { return checksum_errors_; }
    [[nodiscard]] uint64_t resync_drop_count() const noexcept { return resync_drops_; }

private:
    bool pop_front_byte(uint8_t& out) noexcept;
    bool peek_byte(std::size_t offset, uint8_t& out) const noexcept;
    void discard_bytes(std::size_t count) noexcept;
    std::size_t buffered_size() const noexcept;
    void apply_decoded_batch(const TfMiniSample* samples,
                             std::size_t count,
                             uint64_t batch_end_ns) noexcept;
    void apply_decoded_sample(const TfMiniSample& s, uint64_t frame_ts_ns) noexcept;

    RangefinderModel model_;
    bool simulation_mode_{true};
    RangefinderConfig cfg_{};
    int uart_fd_{-1};

    std::array<uint8_t, kRingCapacity> ring_{};
    std::size_t ring_head_{0U};
    std::size_t ring_tail_{0U};
    std::size_t ring_count_{0U};

    TfMiniSample latest_sample_{};
    RadarAlt latest_slot_{};
    bool has_prev_hw_dist_{false};
    bool last_velocity_valid_{false};
    int32_t prev_hw_dist_mm_{0};
    uint64_t prev_hw_ts_ns_{0ULL};

    float sim_distance_m_{10.0f};
    float sim_vertical_vel_mps_{0.0f};
    uint16_t sim_quality_pct_{98U};

    uint64_t seq_{0ULL};
    uint64_t valid_frames_{0ULL};
    uint64_t checksum_errors_{0ULL};
    uint64_t resync_drops_{0ULL};

    ShmTripleWriter<RadarAlt> shm_writer_;
};

}  // namespace gokay
