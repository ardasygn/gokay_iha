#include "gokay/rangefinder_uart.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace gokay {

RangefinderUartDriver::RangefinderUartDriver(RangefinderModel model,
                                             bool simulation_mode,
                                             RangefinderConfig cfg)
    : model_(model), simulation_mode_(simulation_mode), cfg_(cfg) {
    if (cfg_.nominal_period_ns == 0ULL) {
        cfg_.nominal_period_ns = 10'000'000ULL;
    }
    if (cfg_.min_dt_ns == 0ULL) {
        cfg_.min_dt_ns = 1'000'000ULL;
    }
    if (cfg_.max_dt_ns < cfg_.min_dt_ns) {
        cfg_.max_dt_ns = 1'000'000'000ULL;
    }
}

bool RangefinderUartDriver::is_stale(uint64_t now_ns) const noexcept {
    if (!has_prev_hw_dist_ || prev_hw_ts_ns_ == 0ULL) {
        return true;
    }
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    if (now_ns <= prev_hw_ts_ns_) {
        return false;
    }
    return (now_ns - prev_hw_ts_ns_) > cfg_.stale_timeout_ns;
}

RangefinderUartDriver::~RangefinderUartDriver() {
    close(false);
}

bool RangefinderUartDriver::open_uart(std::string_view device_path, int baudrate) {
    if (uart_fd_ >= 0) {
        ::close(uart_fd_);
        uart_fd_ = -1;
    }

    const std::string path_str(device_path);
    const int fd = ::open(path_str.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        return false;
    }

    struct termios tio{};
    if (::tcgetattr(fd, &tio) == 0) {
        tio.c_iflag &= ~static_cast<unsigned>(IGNBRK | BRKINT | PARMRK | ISTRIP |
                                             INLCR | IGNCR | ICRNL | IXON);
        tio.c_oflag &= ~static_cast<unsigned>(OPOST);
        tio.c_lflag &= ~static_cast<unsigned>(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
        tio.c_cflag &= ~static_cast<unsigned>(CSIZE | PARENB);
        tio.c_cflag |= (CS8 | CREAD | CLOCAL);
        const speed_t spd = (baudrate == 921600) ? B921600 : B115200;
        ::cfsetispeed(&tio, spd);
        ::cfsetospeed(&tio, spd);
        (void)::tcsetattr(fd, TCSANOW, &tio);
    }

    uart_fd_ = fd;
    simulation_mode_ = false;
    return true;
}

bool RangefinderUartDriver::open_shm(std::string_view shm_name) {
    return shm_writer_.open(shm_name, ChannelId::SensorRadar);
}

void RangefinderUartDriver::close(bool unlink_shm) noexcept {
    if (uart_fd_ >= 0) {
        ::close(uart_fd_);
        uart_fd_ = -1;
    }
    shm_writer_.close(unlink_shm);
}

std::size_t RangefinderUartDriver::buffered_size() const noexcept {
    return ring_count_;
}

bool RangefinderUartDriver::pop_front_byte(uint8_t& out) noexcept {
    if (ring_count_ == 0U) {
        return false;
    }
    out = ring_[ring_tail_];
    ring_tail_ = (ring_tail_ + 1U) % kRingCapacity;
    --ring_count_;
    return true;
}

bool RangefinderUartDriver::peek_byte(std::size_t offset, uint8_t& out) const noexcept {
    if (offset >= ring_count_) {
        return false;
    }
    const std::size_t idx = (ring_tail_ + offset) % kRingCapacity;
    out = ring_[idx];
    return true;
}

void RangefinderUartDriver::discard_bytes(std::size_t count) noexcept {
    const std::size_t n = std::min(count, ring_count_);
    ring_tail_ = (ring_tail_ + n) % kRingCapacity;
    ring_count_ -= n;
    resync_drops_ += n;
}

std::array<uint8_t, RangefinderUartDriver::kFrameSize>
RangefinderUartDriver::encode_tfmini_frame(uint16_t distance_cm,
                                           uint16_t strength,
                                           int16_t raw_temp) noexcept {
    std::array<uint8_t, kFrameSize> f{};
    f[0] = kHeaderByte;
    f[1] = kHeaderByte;
    f[2] = static_cast<uint8_t>(distance_cm & 0xFFU);
    f[3] = static_cast<uint8_t>((distance_cm >> 8U) & 0xFFU);
    f[4] = static_cast<uint8_t>(strength & 0xFFU);
    f[5] = static_cast<uint8_t>((strength >> 8U) & 0xFFU);
    const uint16_t t_u16 = static_cast<uint16_t>(raw_temp);
    f[6] = static_cast<uint8_t>(t_u16 & 0xFFU);
    f[7] = static_cast<uint8_t>((t_u16 >> 8U) & 0xFFU);
    uint32_t sum = 0U;
    for (std::size_t i = 0U; i < 8U; ++i) {
        sum += f[i];
    }
    f[8] = static_cast<uint8_t>(sum & 0xFFU);
    return f;
}

void RangefinderUartDriver::apply_decoded_batch(const TfMiniSample* samples,
                                                std::size_t count,
                                                uint64_t batch_end_ns) noexcept {
    if (samples == nullptr || count == 0U) {
        return;
    }
    if (count == 1U) {
        apply_decoded_sample(samples[0], batch_end_ns);
        return;
    }

    const uint64_t nominal_step = cfg_.nominal_period_ns;
    if (has_prev_hw_dist_) {
        if (batch_end_ns <= prev_hw_ts_ns_) {
            // Non-monotonic batch timestamp: let apply_decoded_sample guard dt <= 0 safely.
            for (std::size_t i = 0U; i < count; ++i) {
                apply_decoded_sample(samples[i], batch_end_ns);
            }
            return;
        }
        const uint64_t avail_ns = batch_end_ns - prev_hw_ts_ns_;
        const uint64_t ideal_span = static_cast<uint64_t>(count) * nominal_step;
        if (avail_ns >= ideal_span) {
            for (std::size_t i = 0U; i < count; ++i) {
                const uint64_t offset = static_cast<uint64_t>(count - 1U - i) * nominal_step;
                apply_decoded_sample(samples[i], batch_end_ns - offset);
            }
        } else {
            const uint64_t base_ts = prev_hw_ts_ns_;
            for (std::size_t i = 0U; i < count; ++i) {
                const uint64_t ts =
                    (i + 1U == count)
                        ? batch_end_ns
                        : (base_ts +
                           (avail_ns * static_cast<uint64_t>(i + 1U)) / static_cast<uint64_t>(count));
                apply_decoded_sample(samples[i], ts);
            }
        }
        return;
    }

    // First batch ever: step backwards from batch_end_ns by nominal sensor period so
    // consecutive frames in the batch have strictly monotonic, realistic timestamps.
    const uint64_t ideal_backspan = static_cast<uint64_t>(count - 1U) * nominal_step;
    const uint64_t eff_step =
        (batch_end_ns > ideal_backspan)
            ? nominal_step
            : (batch_end_ns / static_cast<uint64_t>(count));
    for (std::size_t i = 0U; i < count; ++i) {
        const uint64_t offset = static_cast<uint64_t>(count - 1U - i) * eff_step;
        apply_decoded_sample(samples[i], batch_end_ns - offset);
    }
}

void RangefinderUartDriver::apply_decoded_sample(const TfMiniSample& s,
                                                 uint64_t frame_ts_ns) noexcept {
    latest_sample_ = s;
    const int32_t dist_mm = static_cast<int32_t>(s.distance_cm) * 10;
    int32_t vel_mmps = 0;
    bool vel_valid = false;
    if (s.valid && has_prev_hw_dist_ && frame_ts_ns > prev_hw_ts_ns_) {
        const uint64_t dt_ns = frame_ts_ns - prev_hw_ts_ns_;
        if (dt_ns >= cfg_.min_dt_ns && dt_ns <= cfg_.max_dt_ns) {
            const double dt_s = static_cast<double>(dt_ns) / 1e9;
            vel_mmps = static_cast<int32_t>(
                std::llround(static_cast<double>(dist_mm - prev_hw_dist_mm_) / dt_s));
            vel_valid = true;
        }
    }
    last_velocity_valid_ = vel_valid;
    if (s.valid) {
        if (!has_prev_hw_dist_ || frame_ts_ns >= prev_hw_ts_ns_) {
            has_prev_hw_dist_ = true;
            prev_hw_dist_mm_ = dist_mm;
            prev_hw_ts_ns_ = frame_ts_ns;
        }
    }

    uint16_t qual_pct = 0U;
    if (s.valid) {
        qual_pct = static_cast<uint16_t>(std::min<uint32_t>(100U, (s.strength * 100U) / 2000U));
        if (qual_pct == 0U && s.strength > 0U) {
            qual_pct = 10U;
        }
    }

    latest_slot_ = RadarAlt{};
    latest_slot_.seq = ++seq_;
    latest_slot_.timestamp_ns = frame_ts_ns;
    latest_slot_.surface_dist_mm = dist_mm;
    latest_slot_.vertical_vel_mmps = vel_mmps;
    latest_slot_.signal_quality_pct = qual_pct;
    latest_slot_.sensor_kind = static_cast<uint8_t>(model_);
    latest_slot_.valid = s.valid ? 1U : 0U;
    stamp_slot_crc32(latest_slot_);
}

std::size_t RangefinderUartDriver::feed_bytes(std::span<const uint8_t> bytes, uint64_t now_ns) {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }

    constexpr std::size_t kBatchCap = 128U;
    std::array<TfMiniSample, kBatchCap> batch{};
    std::size_t batch_count = 0U;
    std::size_t decoded_count = 0U;

    for (uint8_t b : bytes) {
        if (ring_count_ == kRingCapacity) {
            uint8_t dummy = 0U;
            (void)pop_front_byte(dummy);
            ++resync_drops_;
        }
        ring_[ring_head_] = b;
        ring_head_ = (ring_head_ + 1U) % kRingCapacity;
        ++ring_count_;

        while (buffered_size() >= kFrameSize) {
            uint8_t b0 = 0U;
            uint8_t b1 = 0U;
            (void)peek_byte(0U, b0);
            if (b0 != kHeaderByte) {
                discard_bytes(1U);
                continue;
            }
            (void)peek_byte(1U, b1);
            if (b1 != kHeaderByte) {
                // Slide past first 0x59; keep b1 intact in case b1 == 0x59
                discard_bytes(1U);
                continue;
            }

            std::array<uint8_t, kFrameSize> frame{};
            uint32_t sum = 0U;
            for (std::size_t i = 0U; i < kFrameSize; ++i) {
                (void)peek_byte(i, frame[i]);
                if (i < 8U) {
                    sum += frame[i];
                }
            }

            const uint8_t expected_chk = static_cast<uint8_t>(sum & 0xFFU);
            if (expected_chk != frame[8]) {
                // Corrupt frame: slide ONLY 1 byte forward to re-align safely
                ++checksum_errors_;
                discard_bytes(1U);
                continue;
            }

            // Valid frame confirmed: consume all 9 bytes
            for (std::size_t i = 0U; i < kFrameSize; ++i) {
                uint8_t consumed = 0U;
                (void)pop_front_byte(consumed);
            }

            const uint16_t dist_cm =
                static_cast<uint16_t>(frame[2]) | (static_cast<uint16_t>(frame[3]) << 8U);
            const uint16_t strength =
                static_cast<uint16_t>(frame[4]) | (static_cast<uint16_t>(frame[5]) << 8U);
            const uint16_t raw_t =
                static_cast<uint16_t>(frame[6]) | (static_cast<uint16_t>(frame[7]) << 8U);

            TfMiniSample sample{};
            sample.distance_cm = dist_cm;
            sample.strength = strength;
            sample.chip_temp_c = static_cast<float>(raw_t) / 8.0f - 256.0f;
            // Benewake TFmini-S validity: strength >= 100 and strength != 65535 and dist <= 1200 cm (or 4000 cm TF02-Pro)
            const uint16_t max_cm = (model_ == RangefinderModel::Tf02Pro) ? 4000U : 1200U;
            sample.valid = (strength >= 100U && strength != 65535U && dist_cm <= max_cm);

            ++valid_frames_;
            ++decoded_count;
            batch[batch_count++] = sample;
            if (batch_count == kBatchCap) {
                apply_decoded_batch(batch.data(), batch_count, now_ns);
                batch_count = 0U;
            }
        }
    }

    if (batch_count > 0U) {
        apply_decoded_batch(batch.data(), batch_count, now_ns);
    }

    if (decoded_count > 0U && shm_writer_.is_open()) {
        (void)shm_writer_.publish(latest_slot_);
    }
    return decoded_count;
}

std::size_t RangefinderUartDriver::poll_uart(uint64_t now_ns) {
    if (uart_fd_ < 0) {
        return 0U;
    }
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }

    // Aggregate all available bytes from this poll cycle into one stack buffer so
    // feed_bytes() assigns strictly monotonic timestamps across the entire burst.
    uint8_t buf[512];
    std::size_t total_read = 0U;
    for (int round = 0; round < 8 && total_read < sizeof(buf); ++round) {
        struct pollfd pfd{uart_fd_, POLLIN, 0};
        if (::poll(&pfd, 1, 0) <= 0 || (pfd.revents & POLLIN) == 0) {
            break;
        }
        const ssize_t n = ::read(uart_fd_, buf + total_read, sizeof(buf) - total_read);
        if (n <= 0) {
            break;
        }
        total_read += static_cast<std::size_t>(n);
    }
    if (total_read == 0U) {
        return 0U;
    }
    return feed_bytes(std::span<const uint8_t>(buf, total_read), now_ns);
}

void RangefinderUartDriver::set_simulated_reading(float distance_m,
                                                  float vertical_vel_mps,
                                                  uint16_t signal_quality_pct) noexcept {
    sim_distance_m_ = std::max(0.0f, distance_m);
    sim_vertical_vel_mps_ = vertical_vel_mps;
    sim_quality_pct_ = std::min<uint16_t>(100U, signal_quality_pct);
}

RadarAlt RangefinderUartDriver::step_and_publish(uint64_t now_ns) {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    if (!simulation_mode_) {
        (void)poll_uart(now_ns);
        return latest_slot_;
    }

    latest_slot_ = RadarAlt{};
    latest_slot_.seq = ++seq_;
    latest_slot_.timestamp_ns = now_ns;
    latest_slot_.surface_dist_mm = static_cast<int32_t>(std::llround(sim_distance_m_ * 1000.0f));
    latest_slot_.vertical_vel_mmps =
        static_cast<int32_t>(std::llround(sim_vertical_vel_mps_ * 1000.0f));
    latest_slot_.signal_quality_pct = sim_quality_pct_;
    latest_slot_.sensor_kind = static_cast<uint8_t>(model_);
    latest_slot_.valid = 1U;
    stamp_slot_crc32(latest_slot_);

    if (shm_writer_.is_open()) {
        (void)shm_writer_.publish(latest_slot_);
    }
    return latest_slot_;
}

}  // namespace gokay
