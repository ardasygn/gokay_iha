#include "gokay/module_interface.hpp"

#include <cmath>
#include <utility>

namespace gokay {

namespace {

constexpr double kGasMinAltM = 0.50;
constexpr double kGasMaxAltM = 30.0;
constexpr double kGasMaxTiltDeg = 20.0;
constexpr double kGasMaxAbsVzMps = 1.50;

constexpr double kSprayMinAltM = 1.00;
constexpr double kSprayMaxAltM = 10.0;
constexpr double kSprayMaxTiltDeg = 15.0;
constexpr double kSprayMaxAbsVzMps = 1.00;

constexpr double kSeedingMinAltM = 0.50;
constexpr double kSeedingMaxAltM = 15.0;
constexpr double kSeedingMaxTiltDeg = 12.0;
constexpr double kSeedingMaxAbsVzMps = 0.80;

constexpr double kCorrosionMinAltM = 0.20;
constexpr double kCorrosionMaxAltM = 20.0;
constexpr double kCorrosionMaxTiltDeg = 10.0;
constexpr double kCorrosionMaxAbsVzMps = 0.50;

}  // namespace

/* ============================================================================
 * SafeIdleProfile
 * ============================================================================ */

ModuleMode SafeIdleProfile::mode() const noexcept {
    return ModuleMode::None;
}

uint16_t SafeIdleProfile::profile_id() const noexcept {
    return ModuleProfileManager::kSafeIdleProfileId;
}

std::string_view SafeIdleProfile::name() const noexcept {
    return "SAFE_IDLE";
}

PayloadActuatorMask SafeIdleProfile::allowed_actuator_mask() const noexcept {
    return kActuatorNone;
}

double SafeIdleProfile::min_alt_m() const noexcept {
    return 0.0;
}

double SafeIdleProfile::max_alt_m() const noexcept {
    return 0.0;
}

double SafeIdleProfile::max_tilt_deg() const noexcept {
    return 0.0;
}

double SafeIdleProfile::max_abs_vz_mps() const noexcept {
    return 0.0;
}

ActuationDecision SafeIdleProfile::evaluate_actuation(
    const PayloadSafetyContext& /*ctx*/,
    PayloadActuatorMask /*requested_mask*/) const noexcept {
    return ActuationDecision{false, "SAFE_IDLE_LOCKED"};
}

/* ============================================================================
 * Standard Envelope Evaluation Helper
 * ============================================================================ */

ActuationDecision evaluate_standard_actuation(
    const IModuleProfile& profile,
    const PayloadSafetyContext& ctx,
    PayloadActuatorMask requested_mask) noexcept {
    if (profile.mode() == ModuleMode::None || profile.allowed_actuator_mask() == kActuatorNone) {
        return ActuationDecision{false, "SAFE_IDLE_LOCKED"};
    }
    if (!std::isfinite(ctx.altitude_agl_m) ||
        !std::isfinite(ctx.tilt_deg) ||
        !std::isfinite(ctx.abs_vz_mps)) {
        return ActuationDecision{false, "NON_FINITE_TELEMETRY"};
    }
    if (ctx.tilt_deg < 0.0 || ctx.abs_vz_mps < 0.0) {
        return ActuationDecision{false, "NEGATIVE_MAGNITUDE"};
    }
    if (requested_mask == kActuatorNone) {
        return ActuationDecision{false, "EMPTY_ACTUATOR_MASK"};
    }
    if ((requested_mask & ~profile.allowed_actuator_mask()) != 0U) {
        return ActuationDecision{false, "ACTUATOR_MASK_MISMATCH"};
    }
    if (!ctx.is_armed) {
        return ActuationDecision{false, "VEHICLE_DISARMED"};
    }
    if (!ctx.watchdog_ok) {
        return ActuationDecision{false, "WATCHDOG_FAULT"};
    }
    if (!ctx.sensors_healthy) {
        return ActuationDecision{false, "SENSORS_UNHEALTHY"};
    }
    if (!ctx.geofence_ok) {
        return ActuationDecision{false, "GEOFENCE_VIOLATION"};
    }
    if (ctx.altitude_agl_m < profile.min_alt_m() || ctx.altitude_agl_m > profile.max_alt_m()) {
        return ActuationDecision{false, "ALTITUDE_OUT_OF_ENVELOPE"};
    }
    if (ctx.tilt_deg > profile.max_tilt_deg()) {
        return ActuationDecision{false, "TILT_EXCEEDED"};
    }
    if (ctx.abs_vz_mps > profile.max_abs_vz_mps()) {
        return ActuationDecision{false, "VERTICAL_SPEED_EXCEEDED"};
    }
    return ActuationDecision{true, ""};
}

/* ============================================================================
 * EnvelopeModuleProfile & Built-In Profiles
 * ============================================================================ */

EnvelopeModuleProfile::EnvelopeModuleProfile(ModuleMode mode,
                                             uint16_t profile_id,
                                             std::string_view name,
                                             PayloadActuatorMask allowed_mask,
                                             double min_alt_m,
                                             double max_alt_m,
                                             double max_tilt_deg,
                                             double max_abs_vz_mps) noexcept
    : mode_(mode),
      profile_id_(profile_id),
      name_(name),
      allowed_mask_(allowed_mask),
      min_alt_m_(min_alt_m),
      max_alt_m_(max_alt_m),
      max_tilt_deg_(max_tilt_deg),
      max_abs_vz_mps_(max_abs_vz_mps) {}

ActuationDecision EnvelopeModuleProfile::evaluate_actuation(
    const PayloadSafetyContext& ctx,
    PayloadActuatorMask requested_mask) const noexcept {
    return evaluate_standard_actuation(*this, ctx, requested_mask);
}

GasDetectionProfile::GasDetectionProfile() noexcept
    : EnvelopeModuleProfile(ModuleMode::Mode1,
                            ModuleProfileManager::kGasDetectionProfileId,
                            "GAS_DETECTION",
                            kGasPump,
                            kGasMinAltM,
                            kGasMaxAltM,
                            kGasMaxTiltDeg,
                            kGasMaxAbsVzMps) {}

AgriculturalSprayProfile::AgriculturalSprayProfile() noexcept
    : EnvelopeModuleProfile(ModuleMode::Mode2,
                            ModuleProfileManager::kAgriculturalSprayProfileId,
                            "AGRICULTURAL_SPRAY",
                            kSprayPumpMosfet,
                            kSprayMinAltM,
                            kSprayMaxAltM,
                            kSprayMaxTiltDeg,
                            kSprayMaxAbsVzMps) {}

SeedingPayloadProfile::SeedingPayloadProfile() noexcept
    : EnvelopeModuleProfile(ModuleMode::Mode3,
                            ModuleProfileManager::kSeedingPayloadProfileId,
                            "TERRAIN_SEEDING",
                            kSeederRelease,
                            kSeedingMinAltM,
                            kSeedingMaxAltM,
                            kSeedingMaxTiltDeg,
                            kSeedingMaxAbsVzMps) {}

CorrosionPayloadProfile::CorrosionPayloadProfile(uint16_t profile_id) noexcept
    : EnvelopeModuleProfile(ModuleMode::Mode3,
                            profile_id,
                            "HV_CORROSION_REMOVAL",
                            kCorrosionTool,
                            kCorrosionMinAltM,
                            kCorrosionMaxAltM,
                            kCorrosionMaxTiltDeg,
                            kCorrosionMaxAbsVzMps) {}

UtilityPayloadProfile::UtilityPayloadProfile(uint16_t profile_id,
                                             std::string_view name,
                                             PayloadActuatorMask allowed_mask,
                                             double min_alt_m,
                                             double max_alt_m,
                                             double max_tilt_deg,
                                             double max_abs_vz_mps) noexcept
    : EnvelopeModuleProfile(ModuleMode::Mode3,
                            profile_id,
                            name,
                            allowed_mask,
                            min_alt_m,
                            max_alt_m,
                            max_tilt_deg,
                            max_abs_vz_mps) {}

/* ============================================================================
 * ModuleProfileManager
 * ============================================================================ */

ModuleProfileManager::ModuleProfileManager() {
    auto safe_idle = std::make_shared<SafeIdleProfile>();
    profiles_.emplace(kSafeIdleProfileId, safe_idle);
    profiles_.emplace(kGasDetectionProfileId, std::make_shared<GasDetectionProfile>());
    profiles_.emplace(kAgriculturalSprayProfileId, std::make_shared<AgriculturalSprayProfile>());
    profiles_.emplace(kSeedingPayloadProfileId, std::make_shared<SeedingPayloadProfile>());
    active_profile_ = std::move(safe_idle);
}

ModeChangeResult ModuleProfileManager::select_mode(ModuleMode mode, bool is_armed) noexcept {
    if (is_armed) {
        ++rejected_armed_switches_;
        return ModeChangeResult::RejectedArmed;
    }

    uint16_t target_id = 0U;
    switch (mode) {
        case ModuleMode::None:
            target_id = kSafeIdleProfileId;
            break;
        case ModuleMode::Mode1:
            target_id = kGasDetectionProfileId;
            break;
        case ModuleMode::Mode2:
            target_id = kAgriculturalSprayProfileId;
            break;
        case ModuleMode::Mode3:
            target_id = kSeedingPayloadProfileId;
            break;
        default:
            return ModeChangeResult::InvalidMode;
    }

    const auto it = profiles_.find(target_id);
    if (it == profiles_.end() || !it->second) {
        return ModeChangeResult::ProfileNotFound;
    }
    active_profile_ = it->second;
    return ModeChangeResult::Accepted;
}

bool ModuleProfileManager::register_profile(std::shared_ptr<const IModuleProfile> profile) {
    if (!profile) {
        return false;
    }
    const uint16_t id = profile->profile_id();
    if (id == kSafeIdleProfileId || profile->mode() == ModuleMode::None || profile->name().empty()) {
        return false;
    }
    if (profiles_.find(id) != profiles_.end()) {
        return false;
    }
    profiles_.emplace(id, std::move(profile));
    return true;
}

ModeChangeResult ModuleProfileManager::select_profile(uint16_t profile_id, bool is_armed) noexcept {
    if (is_armed) {
        ++rejected_armed_switches_;
        return ModeChangeResult::RejectedArmed;
    }
    const auto it = profiles_.find(profile_id);
    if (it == profiles_.end() || !it->second) {
        return ModeChangeResult::ProfileNotFound;
    }
    active_profile_ = it->second;
    return ModeChangeResult::Accepted;
}

ActuationDecision ModuleProfileManager::can_actuate(
    const PayloadSafetyContext& ctx,
    PayloadActuatorMask requested_mask) const noexcept {
    if (!active_profile_) {
        return ActuationDecision{false, "NO_ACTIVE_PROFILE"};
    }
    if (active_profile_->mode() == ModuleMode::None) {
        return ActuationDecision{false, "SAFE_IDLE_LOCKED"};
    }

    const ActuationDecision common_gate =
        evaluate_standard_actuation(*active_profile_, ctx, requested_mask);
    if (!common_gate.allowed) {
        return common_gate;
    }

    // Allow custom extensible profiles to enforce additional domain checks.
    return active_profile_->evaluate_actuation(ctx, requested_mask);
}

const IModuleProfile& ModuleProfileManager::active_profile() const noexcept {
    return *active_profile_;
}

ModuleMode ModuleProfileManager::active_mode() const noexcept {
    return active_profile_ ? active_profile_->mode() : ModuleMode::None;
}

uint16_t ModuleProfileManager::active_profile_id() const noexcept {
    return active_profile_ ? active_profile_->profile_id() : kSafeIdleProfileId;
}

bool ModuleProfileManager::has_profile(uint16_t profile_id) const noexcept {
    return profiles_.find(profile_id) != profiles_.end();
}

}  // namespace gokay
