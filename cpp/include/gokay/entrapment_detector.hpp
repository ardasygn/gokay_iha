#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace gokay {

enum class EntrapmentState : uint8_t {
    Clear = 0,
    Avoiding = 1,
    Trapped = 2,
    Unavoidable = 3,
};

enum class EntrapmentAction : uint8_t {
    None = 0,
    AdvisoryPilotLimited = 1,
    AutoEscapeGap = 2,
    ControlledLand = 3,
};

constexpr std::string_view to_string(EntrapmentState s) noexcept {
    switch (s) {
        case EntrapmentState::Clear: return "CLEAR";
        case EntrapmentState::Avoiding: return "AVOIDING";
        case EntrapmentState::Trapped: return "TRAPPED";
        case EntrapmentState::Unavoidable: return "UNAVOIDABLE";
    }
    return "CLEAR";
}

struct EntrapmentConfig {
    // NOTE: NOT measured in sim or field; calibrate thresholds in SITL/bench tests.
    uint64_t window_ns{5'000'000'000ULL};            // 5.0 s sliding window
    uint64_t min_box_window_ns{4'500'000'000ULL};    // Minimum span for box-oscillation check
    float trapped_box_diag_m{3.0f};                  // < 3.0 m box diagonal with active CA -> Trapped
    float trapped_min_avg_ca_speed_mps{1.0f};        // Mean |CA| > 1.0 m/s
    uint32_t trapped_min_id_switches{4U};            // >= 4 nearest-obstacle ID switches in window
    float stop_distance_m{1.0f};
    float a_fren_mps2{3.0f};
    float advisory_pilot_max_speed_mps{1.0f};
    uint64_t pilot_advisory_timeout_ns{3'000'000'000ULL};  // Wait 3 s for pilot response before gap escape
    uint64_t trap_land_timeout_ns{25'000'000'000ULL};      // T_trap = 25 s -> controlled LAND
    bool enable_auto_escape{true};
    bool enable_breadcrumb_retreat{false};                 // Aggressive options OFF by default
    bool enable_vertical_escape{false};                    // OFF by default without upward sensor
};

struct EntrapmentSample {
    uint64_t timestamp_ns{0ULL};
    float north_m{0.0f};
    float east_m{0.0f};
    float ca_vx_mps{0.0f};
    float ca_vy_mps{0.0f};
    bool ca_active{false};
    bool has_obstacle{false};
    int32_t nearest_obstacle_id{-1};
    float nearest_dist_m{999.0f};
    float v_closing_mps{0.0f};
    bool pilot_responded{false};
};

struct EntrapmentStatus {
    EntrapmentState state{EntrapmentState::Clear};
    EntrapmentAction action{EntrapmentAction::None};
    float window_box_diag_m{0.0f};
    float avg_ca_speed_mps{0.0f};
    uint32_t id_switches{0U};
    uint64_t trapped_elapsed_ns{0ULL};
    bool unavoidable_braking{false};
};

/**
 * Zero-heap fixed-ring Entrapment & Unavoidable-Collision Detector (noexcept).
 * Detects both obstacle-cluster oscillation/local-minimum entrapment (Trapped)
 * and physical braking distance exceedance v_closing^2/(2*a_fren) > d - d_stop (Unavoidable),
 * driving the 4-stage safety escalation ladder.
 */
class EntrapmentDetector {
public:
    explicit EntrapmentDetector(EntrapmentConfig cfg = {}) noexcept;

    void reset() noexcept;
    [[nodiscard]] EntrapmentStatus update(const EntrapmentSample& sample) noexcept;
    [[nodiscard]] const EntrapmentStatus& last_status() const noexcept { return last_status_; }
    [[nodiscard]] const EntrapmentConfig& config() const noexcept { return cfg_; }

private:
    static constexpr std::size_t kRingCap = 320U;

    EntrapmentConfig cfg_{};
    std::array<EntrapmentSample, kRingCap> ring_{};
    std::size_t head_{0U};
    std::size_t count_{0U};
    bool trapped_latched_{false};
    uint64_t trapped_start_ns_{0ULL};
    EntrapmentStatus last_status_{};
};

struct LandedDetectorConfig {
    float takeoff_arm_alt_m{0.45f};
    float max_landed_alt_m{0.35f};
    float max_landed_vz_mps{0.20f};
    float max_landed_throttle_pct{15.0f};
    uint64_t confirm_duration_ns{1'500'000'000ULL};
    uint64_t auto_disarm_delay_ns{2'000'000'000ULL};
};

struct LandedStatus {
    bool is_airborne{false};
    bool on_ground{true};
    bool landed_confirmed{false};
    bool should_auto_disarm{false};
};

/**
 * Zero-heap Landed / Auto-Disarm detector (noexcept).
 * Clears manual_airborne on sustained low-altitude, low-vertical-speed, low-throttle
 * touchdown (or MAVLink landed_state) so ground inhibit re-engages and motors disarm.
 */
class LandedDetector {
public:
    explicit LandedDetector(LandedDetectorConfig cfg = {}) noexcept;

    void reset() noexcept;

    [[nodiscard]] LandedStatus update(float alt_m,
                                      float vz_mps,
                                      float throttle_pct,
                                      bool armed,
                                      bool pilot_climb_requested,
                                      bool mav_landed_on_ground,
                                      uint64_t now_ns) noexcept;

private:
    LandedDetectorConfig cfg_{};
    bool is_airborne_{false};
    bool has_ever_flown_{false};
    uint64_t ground_since_ns_{0ULL};
    uint64_t landed_since_ns_{0ULL};
    bool auto_disarm_fired_{false};
};

}  // namespace gokay
