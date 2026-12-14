#pragma once

#include "gokay/types.hpp"

#include <cstdint>
#include <memory>
#include <string_view>
#include <unordered_map>

namespace gokay {

/* ============================================================================
 * 1. Extensible Payload Actuator Bitmask
 * ============================================================================ */

using PayloadActuatorMask = uint32_t;

inline constexpr PayloadActuatorMask kActuatorNone = 0U;
inline constexpr PayloadActuatorMask kGasPump = 1U << 0U;
inline constexpr PayloadActuatorMask kSprayPumpMosfet = 1U << 1U;
inline constexpr PayloadActuatorMask kCorrosionTool = 1U << 2U;
inline constexpr PayloadActuatorMask kSeederRelease = 1U << 3U;
inline constexpr PayloadActuatorMask kActuatorCustomBase = 1U << 8U;

/** Returns a custom actuator bit in the extensible [8..31] bit range, or 0 if out of range. */
constexpr PayloadActuatorMask custom_actuator_bit(uint8_t custom_index) noexcept {
    if (custom_index >= 24U) {
        return kActuatorNone;
    }
    return static_cast<PayloadActuatorMask>(1U) << (8U + custom_index);
}

/* ============================================================================
 * 2. Safety Context, Actuation Decision & Mode Change Status
 * ============================================================================ */

struct PayloadSafetyContext {
    double altitude_agl_m{0.0};
    double tilt_deg{0.0};
    double abs_vz_mps{0.0};
    bool is_armed{false};
    bool watchdog_ok{false};
    bool sensors_healthy{false};
    bool geofence_ok{false};
};

struct ActuationDecision {
    bool allowed{false};
    std::string_view reject_reason{};
};

enum class ModeChangeResult : uint8_t {
    Accepted = 0,
    RejectedArmed = 1,
    ProfileNotFound = 2,
    InvalidMode = 3,
};

constexpr std::string_view to_string(ModeChangeResult result) noexcept {
    switch (result) {
        case ModeChangeResult::Accepted:
            return "ACCEPTED";
        case ModeChangeResult::RejectedArmed:
            return "REJECTED_ARMED";
        case ModeChangeResult::ProfileNotFound:
            return "PROFILE_NOT_FOUND";
        case ModeChangeResult::InvalidMode:
            return "INVALID_MODE";
    }
    return "UNKNOWN";
}

/* ============================================================================
 * 3. Abstract Modular Payload Profile Contract
 * ============================================================================ */

/**
 * Hardware-independent contract for modular UAV payloads.
 * Built-in profiles map to ModuleMode::None..Mode3, while custom profiles
 * can register extensible profile_id values (>= 4).
 */
class IModuleProfile {
public:
    virtual ~IModuleProfile() = default;

    [[nodiscard]] virtual ModuleMode mode() const noexcept = 0;
    [[nodiscard]] virtual uint16_t profile_id() const noexcept = 0;
    [[nodiscard]] virtual std::string_view name() const noexcept = 0;
    [[nodiscard]] virtual PayloadActuatorMask allowed_actuator_mask() const noexcept = 0;
    [[nodiscard]] virtual double min_alt_m() const noexcept = 0;
    [[nodiscard]] virtual double max_alt_m() const noexcept = 0;
    [[nodiscard]] virtual double max_tilt_deg() const noexcept = 0;
    [[nodiscard]] virtual double max_abs_vz_mps() const noexcept = 0;

    [[nodiscard]] virtual ActuationDecision evaluate_actuation(
        const PayloadSafetyContext& ctx,
        PayloadActuatorMask requested_mask) const noexcept = 0;
};

/* ============================================================================
 * 4. Built-In Payload Profiles
 * ============================================================================ */

/**
 * Mode 0 (NONE): Default fail-closed idle profile.
 * Allowed mask is 0 and every actuation request is unconditionally rejected.
 */
class SafeIdleProfile final : public IModuleProfile {
public:
    [[nodiscard]] ModuleMode mode() const noexcept override;
    [[nodiscard]] uint16_t profile_id() const noexcept override;
    [[nodiscard]] std::string_view name() const noexcept override;
    [[nodiscard]] PayloadActuatorMask allowed_actuator_mask() const noexcept override;
    [[nodiscard]] double min_alt_m() const noexcept override;
    [[nodiscard]] double max_alt_m() const noexcept override;
    [[nodiscard]] double max_tilt_deg() const noexcept override;
    [[nodiscard]] double max_abs_vz_mps() const noexcept override;

    [[nodiscard]] ActuationDecision evaluate_actuation(
        const PayloadSafetyContext& ctx,
        PayloadActuatorMask requested_mask) const noexcept override;
};

/**
 * Shared envelope-backed implementation for active modular payload profiles.
 */
class EnvelopeModuleProfile : public IModuleProfile {
public:
    EnvelopeModuleProfile(ModuleMode mode,
                          uint16_t profile_id,
                          std::string_view name,
                          PayloadActuatorMask allowed_mask,
                          double min_alt_m,
                          double max_alt_m,
                          double max_tilt_deg,
                          double max_abs_vz_mps) noexcept;

    [[nodiscard]] ModuleMode mode() const noexcept override { return mode_; }
    [[nodiscard]] uint16_t profile_id() const noexcept override { return profile_id_; }
    [[nodiscard]] std::string_view name() const noexcept override { return name_; }
    [[nodiscard]] PayloadActuatorMask allowed_actuator_mask() const noexcept override {
        return allowed_mask_;
    }
    [[nodiscard]] double min_alt_m() const noexcept override { return min_alt_m_; }
    [[nodiscard]] double max_alt_m() const noexcept override { return max_alt_m_; }
    [[nodiscard]] double max_tilt_deg() const noexcept override { return max_tilt_deg_; }
    [[nodiscard]] double max_abs_vz_mps() const noexcept override { return max_abs_vz_mps_; }

    [[nodiscard]] ActuationDecision evaluate_actuation(
        const PayloadSafetyContext& ctx,
        PayloadActuatorMask requested_mask) const noexcept override;

private:
    ModuleMode mode_;
    uint16_t profile_id_;
    std::string_view name_;
    PayloadActuatorMask allowed_mask_;
    double min_alt_m_;
    double max_alt_m_;
    double max_tilt_deg_;
    double max_abs_vz_mps_;
};

/** Mode 1: Gas Detection (Winsen MQ-4, Bosch BME680, ADS1115, 5V micro vacuum pump). */
class GasDetectionProfile final : public EnvelopeModuleProfile {
public:
    GasDetectionProfile() noexcept;
};

/** Mode 2: Agricultural Spraying (FL-2203 pump, T-Jet nozzles, YF-S401, AOD4184/IRF520 MOSFET). */
class AgriculturalSprayProfile final : public EnvelopeModuleProfile {
public:
    AgriculturalSprayProfile() noexcept;
};

/** Mode 3: Terrain Seeding (EMAX ES08MD II digital servo + Vishay TCST2103/ITR9606 optocoupler). */
class SeedingPayloadProfile final : public EnvelopeModuleProfile {
public:
    SeedingPayloadProfile() noexcept;
};

/** Optional / Extensible (profile_id = 4): HV Powerline Corrosion Removal (BOM unverified). */
class CorrosionPayloadProfile final : public EnvelopeModuleProfile {
public:
    explicit CorrosionPayloadProfile(uint16_t profile_id = 4U) noexcept;
};

/** Extensible custom utility payload helper for additional Mode 3 profiles (profile_id >= 4). */
class UtilityPayloadProfile final : public EnvelopeModuleProfile {
public:
    explicit UtilityPayloadProfile(
        uint16_t profile_id = 4U,
        std::string_view name = "UTILITY_PAYLOAD",
        PayloadActuatorMask allowed_mask = kCorrosionTool | kSeederRelease,
        double min_alt_m = 0.20,
        double max_alt_m = 15.0,
        double max_tilt_deg = 12.0,
        double max_abs_vz_mps = 0.80) noexcept;
};

/* ============================================================================
 * 5. Module Profile Manager (ARMED Mode-Lock & Safety Gate)
 * ============================================================================ */

/**
 * Evaluates standard safety flags, finite telemetry, actuator bitmask, and
 * geometric flight envelope against any IModuleProfile.
 */
[[nodiscard]] ActuationDecision evaluate_standard_actuation(
    const IModuleProfile& profile,
    const PayloadSafetyContext& ctx,
    PayloadActuatorMask requested_mask) noexcept;

/**
 * Manages active payload profile selection with strict ARMED mode-lock.
 * Always starts with SafeIdleProfile (ModuleMode::None) active.
 */
class ModuleProfileManager {
public:
    static constexpr uint16_t kSafeIdleProfileId = 0U;
    static constexpr uint16_t kGasDetectionProfileId = 1U;
    static constexpr uint16_t kAgriculturalSprayProfileId = 2U;
    static constexpr uint16_t kSeedingPayloadProfileId = 3U;
    static constexpr uint16_t kUtilityPayloadProfileId = kSeedingPayloadProfileId;
    static constexpr uint16_t kCorrosionPayloadProfileId = 4U;

    ModuleProfileManager();

    /**
     * Switches to the built-in profile corresponding to `mode`.
     * Strictly rejects any change when `is_armed == true`.
     */
    [[nodiscard]] ModeChangeResult select_mode(ModuleMode mode, bool is_armed) noexcept;

    /**
     * Registers an extensible custom profile (requires non-null, non-empty name,
     * mode != ModuleMode::None, and non-duplicate profile_id != 0).
     */
    bool register_profile(std::shared_ptr<const IModuleProfile> profile);

    /**
     * Switches to a registered profile by `profile_id`.
     * Strictly rejects any change when `is_armed == true`.
     */
    [[nodiscard]] ModeChangeResult select_profile(uint16_t profile_id, bool is_armed) noexcept;

    /**
     * Evaluates whether `requested_mask` can actuate under `ctx`.
     * Enforces NONE lock, watchdog_ok, sensors_healthy, geofence_ok, armed state,
     * and active profile mask/envelope preconditions.
     */
    [[nodiscard]] ActuationDecision can_actuate(
        const PayloadSafetyContext& ctx,
        PayloadActuatorMask requested_mask) const noexcept;

    [[nodiscard]] const IModuleProfile& active_profile() const noexcept;
    [[nodiscard]] ModuleMode active_mode() const noexcept;
    [[nodiscard]] uint16_t active_profile_id() const noexcept;
    [[nodiscard]] bool has_profile(uint16_t profile_id) const noexcept;
    [[nodiscard]] uint64_t rejected_armed_switches() const noexcept {
        return rejected_armed_switches_;
    }

private:
    std::unordered_map<uint16_t, std::shared_ptr<const IModuleProfile>> profiles_;
    std::shared_ptr<const IModuleProfile> active_profile_;
    uint64_t rejected_armed_switches_{0ULL};
};

}  // namespace gokay
