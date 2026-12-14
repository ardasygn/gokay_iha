#pragma once

#include "gokay/density_filter.hpp"
#include "gokay/module_interface.hpp"
#include "gokay/types.hpp"

#include <array>
#include <cstdint>

namespace gokay {

struct ArbiterResult {
    FlightCommand cmd{};
    AlgorithmSourceId dominant_source{AlgorithmSourceId::None};
    float combined_effective_score{0.0f};
    bool payload_act_requested{false};
    PayloadActuatorMask requested_actuator_mask{kActuatorNone};
};

/**
 * Priority and multiplier-weighted CommandArbiter (Issue #9).
 * Combines active sources weighted by effective_score = base_score * dynamic_multiplier
 * and applies the strictest (minimum) braking_damping_factor across all active inputs.
 */
class CommandArbiter {
public:
    explicit CommandArbiter(uint64_t active_timeout_ns = 150'000'000ULL,
                            MissionPhase initial_phase = MissionPhase::Idle) noexcept;

    void set_mission_phase(MissionPhase phase) noexcept { mission_phase_ = phase; }
    [[nodiscard]] MissionPhase mission_phase() const noexcept { return mission_phase_; }

    void set_active_module_mode(ModuleMode mode) noexcept { active_module_mode_ = mode; }
    [[nodiscard]] ModuleMode active_module_mode() const noexcept { return active_module_mode_; }

    /** Updates/stores filtered command for its source without computing final output yet. */
    void submit_filtered(const AlgorithmCommand& cmd) noexcept;

    /** Purges stale inputs, fuses active weighted commands, and stamps CRC32. */
    [[nodiscard]] ArbiterResult evaluate(uint64_t now_ns = 0ULL) noexcept;

    void clear_inputs() noexcept;
    [[nodiscard]] const ArbiterResult& last_result() const noexcept { return last_result_; }

private:
    struct Slot {
        bool active{false};
        AlgorithmCommand cmd{};
    };

    void purge_stale(uint64_t now_ns) noexcept;

    uint64_t active_timeout_ns_{150'000'000ULL};
    MissionPhase mission_phase_{MissionPhase::Idle};
    ModuleMode active_module_mode_{ModuleMode::None};
    uint64_t seq_{0ULL};
    std::array<Slot, DensityConsensusFilter::kSourceCount> inputs_{};
    ArbiterResult last_result_{};
};

}  // namespace gokay
