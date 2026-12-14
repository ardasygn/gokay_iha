#include <gtest/gtest.h>

#include "gokay/module_interface.hpp"

#include <limits>
#include <memory>

namespace {

gokay::PayloadSafetyContext make_healthy_context(double alt_m,
                                                 double tilt_deg,
                                                 double abs_vz_mps) {
    gokay::PayloadSafetyContext ctx{};
    ctx.altitude_agl_m = alt_m;
    ctx.tilt_deg = tilt_deg;
    ctx.abs_vz_mps = abs_vz_mps;
    ctx.is_armed = true;
    ctx.watchdog_ok = true;
    ctx.sensors_healthy = true;
    ctx.geofence_ok = true;
    return ctx;
}

class CustomTerrainSeederProfile final : public gokay::IModuleProfile {
public:
    static constexpr uint16_t kCustomProfileId = 101U;
    static constexpr gokay::PayloadActuatorMask kCustomAugerBit = gokay::custom_actuator_bit(0U);

    [[nodiscard]] gokay::ModuleMode mode() const noexcept override {
        return gokay::ModuleMode::Mode3;
    }
    [[nodiscard]] uint16_t profile_id() const noexcept override {
        return kCustomProfileId;
    }
    [[nodiscard]] std::string_view name() const noexcept override {
        return "CUSTOM_TERRAIN_SEEDER";
    }
    [[nodiscard]] gokay::PayloadActuatorMask allowed_actuator_mask() const noexcept override {
        return gokay::kSeederRelease | kCustomAugerBit;
    }
    [[nodiscard]] double min_alt_m() const noexcept override { return 1.5; }
    [[nodiscard]] double max_alt_m() const noexcept override { return 8.0; }
    [[nodiscard]] double max_tilt_deg() const noexcept override { return 10.0; }
    [[nodiscard]] double max_abs_vz_mps() const noexcept override { return 0.5; }

    [[nodiscard]] gokay::ActuationDecision evaluate_actuation(
        const gokay::PayloadSafetyContext& ctx,
        gokay::PayloadActuatorMask requested_mask) const noexcept override {
        const auto base = gokay::evaluate_standard_actuation(*this, ctx, requested_mask);
        if (!base.allowed) {
            return base;
        }
        // Custom rule: require both seeder release and custom auger bit when actuating auger alone.
        if (requested_mask == kCustomAugerBit) {
            return gokay::ActuationDecision{false, "AUGER_REQUIRES_SEEDER_GATE"};
        }
        return gokay::ActuationDecision{true, ""};
    }
};

TEST(ModuleInterfaceTest, SafeIdleIsDefaultAndRejectsAllActuation) {
    gokay::ModuleProfileManager mgr;
    EXPECT_EQ(mgr.active_mode(), gokay::ModuleMode::None);
    EXPECT_EQ(mgr.active_profile_id(), gokay::ModuleProfileManager::kSafeIdleProfileId);
    EXPECT_EQ(mgr.active_profile().allowed_actuator_mask(), gokay::kActuatorNone);

    const auto healthy = make_healthy_context(3.0, 2.0, 0.1);
    const gokay::PayloadActuatorMask masks[] = {
        gokay::kActuatorNone,
        gokay::kGasPump,
        gokay::kSprayPumpMosfet,
        gokay::kCorrosionTool,
        gokay::kSeederRelease,
        gokay::kGasPump | gokay::kSprayPumpMosfet | gokay::kCorrosionTool | gokay::kSeederRelease,
        gokay::custom_actuator_bit(0U),
    };

    for (const auto mask : masks) {
        const auto decision = mgr.can_actuate(healthy, mask);
        EXPECT_FALSE(decision.allowed);
        EXPECT_FALSE(decision.reject_reason.empty());

        const auto direct = mgr.active_profile().evaluate_actuation(healthy, mask);
        EXPECT_FALSE(direct.allowed);
    }
}

TEST(ModuleInterfaceTest, ModeAndProfileSwitchingRejectedWhileArmed) {
    gokay::ModuleProfileManager mgr;

    // Cannot switch from NONE to MODE1 while armed.
    EXPECT_EQ(mgr.select_mode(gokay::ModuleMode::Mode1, true),
              gokay::ModeChangeResult::RejectedArmed);
    EXPECT_EQ(mgr.active_mode(), gokay::ModuleMode::None);
    EXPECT_EQ(mgr.rejected_armed_switches(), 1ULL);

    // Switch while disarmed succeeds.
    EXPECT_EQ(mgr.select_mode(gokay::ModuleMode::Mode2, false),
              gokay::ModeChangeResult::Accepted);
    EXPECT_EQ(mgr.active_mode(), gokay::ModuleMode::Mode2);
    EXPECT_EQ(mgr.active_profile_id(), gokay::ModuleProfileManager::kAgriculturalSprayProfileId);

    // Register a custom profile while disarmed.
    auto custom = std::make_shared<CustomTerrainSeederProfile>();
    EXPECT_TRUE(mgr.register_profile(custom));

    // Attempt to switch mode or custom profile while armed must reject & preserve MODE2.
    EXPECT_EQ(mgr.select_mode(gokay::ModuleMode::None, true),
              gokay::ModeChangeResult::RejectedArmed);
    EXPECT_EQ(mgr.active_mode(), gokay::ModuleMode::Mode2);
    EXPECT_EQ(mgr.active_profile_id(), gokay::ModuleProfileManager::kAgriculturalSprayProfileId);

    EXPECT_EQ(mgr.select_profile(CustomTerrainSeederProfile::kCustomProfileId, true),
              gokay::ModeChangeResult::RejectedArmed);
    EXPECT_EQ(mgr.active_mode(), gokay::ModuleMode::Mode2);
    EXPECT_EQ(mgr.active_profile_id(), gokay::ModuleProfileManager::kAgriculturalSprayProfileId);
    EXPECT_EQ(mgr.rejected_armed_switches(), 3ULL);
}

TEST(ModuleInterfaceTest, Mode1GasDetectionEnvelopeAndSingleFaultRejections) {
    gokay::ModuleProfileManager mgr;
    ASSERT_EQ(mgr.select_mode(gokay::ModuleMode::Mode1, false),
              gokay::ModeChangeResult::Accepted);
    EXPECT_EQ(mgr.active_profile().allowed_actuator_mask(), gokay::kGasPump);

    const auto ok_ctx = make_healthy_context(5.0, 5.0, 0.3);
    EXPECT_TRUE(mgr.can_actuate(ok_ctx, gokay::kGasPump).allowed);

    // Wrong actuator masks
    EXPECT_FALSE(mgr.can_actuate(ok_ctx, gokay::kActuatorNone).allowed);
    EXPECT_FALSE(mgr.can_actuate(ok_ctx, gokay::kSprayPumpMosfet).allowed);
    EXPECT_FALSE(mgr.can_actuate(ok_ctx, gokay::kGasPump | gokay::kCorrosionTool).allowed);

    // Single flag violations
    {
        auto ctx = ok_ctx;
        ctx.is_armed = false;
        EXPECT_FALSE(mgr.can_actuate(ctx, gokay::kGasPump).allowed);
    }
    {
        auto ctx = ok_ctx;
        ctx.watchdog_ok = false;
        EXPECT_FALSE(mgr.can_actuate(ctx, gokay::kGasPump).allowed);
    }
    {
        auto ctx = ok_ctx;
        ctx.sensors_healthy = false;
        EXPECT_FALSE(mgr.can_actuate(ctx, gokay::kGasPump).allowed);
    }
    {
        auto ctx = ok_ctx;
        ctx.geofence_ok = false;
        EXPECT_FALSE(mgr.can_actuate(ctx, gokay::kGasPump).allowed);
    }

    // Envelope violations
    {
        auto ctx = ok_ctx;
        ctx.altitude_agl_m = mgr.active_profile().min_alt_m() - 0.05;
        EXPECT_FALSE(mgr.can_actuate(ctx, gokay::kGasPump).allowed);
    }
    {
        auto ctx = ok_ctx;
        ctx.altitude_agl_m = mgr.active_profile().max_alt_m() + 0.5;
        EXPECT_FALSE(mgr.can_actuate(ctx, gokay::kGasPump).allowed);
    }
    {
        auto ctx = ok_ctx;
        ctx.tilt_deg = mgr.active_profile().max_tilt_deg() + 0.1;
        EXPECT_FALSE(mgr.can_actuate(ctx, gokay::kGasPump).allowed);
    }
    {
        auto ctx = ok_ctx;
        ctx.abs_vz_mps = mgr.active_profile().max_abs_vz_mps() + 0.05;
        EXPECT_FALSE(mgr.can_actuate(ctx, gokay::kGasPump).allowed);
    }
    {
        auto ctx = ok_ctx;
        ctx.altitude_agl_m = std::numeric_limits<double>::quiet_NaN();
        EXPECT_FALSE(mgr.can_actuate(ctx, gokay::kGasPump).allowed);
    }
}

TEST(ModuleInterfaceTest, Mode2AgriculturalSprayEnvelopeAndRejections) {
    gokay::ModuleProfileManager mgr;
    ASSERT_EQ(mgr.select_mode(gokay::ModuleMode::Mode2, false),
              gokay::ModeChangeResult::Accepted);
    EXPECT_EQ(mgr.active_profile().allowed_actuator_mask(), gokay::kSprayPumpMosfet);

    const auto ok_ctx = make_healthy_context(3.5, 6.0, 0.4);
    EXPECT_TRUE(mgr.can_actuate(ok_ctx, gokay::kSprayPumpMosfet).allowed);
    EXPECT_FALSE(mgr.can_actuate(ok_ctx, gokay::kGasPump).allowed);

    auto bad_alt = ok_ctx;
    bad_alt.altitude_agl_m = 12.0;  // above 10.0m spray ceiling
    EXPECT_FALSE(mgr.can_actuate(bad_alt, gokay::kSprayPumpMosfet).allowed);

    auto bad_wd = ok_ctx;
    bad_wd.watchdog_ok = false;
    EXPECT_FALSE(mgr.can_actuate(bad_wd, gokay::kSprayPumpMosfet).allowed);

    auto bad_sns = ok_ctx;
    bad_sns.sensors_healthy = false;
    EXPECT_FALSE(mgr.can_actuate(bad_sns, gokay::kSprayPumpMosfet).allowed);

    auto bad_gf = ok_ctx;
    bad_gf.geofence_ok = false;
    EXPECT_FALSE(mgr.can_actuate(bad_gf, gokay::kSprayPumpMosfet).allowed);

    auto bad_tilt = ok_ctx;
    bad_tilt.tilt_deg = 16.0;
    EXPECT_FALSE(mgr.can_actuate(bad_tilt, gokay::kSprayPumpMosfet).allowed);

    auto bad_vz = ok_ctx;
    bad_vz.abs_vz_mps = 1.2;
    EXPECT_FALSE(mgr.can_actuate(bad_vz, gokay::kSprayPumpMosfet).allowed);
}

TEST(ModuleInterfaceTest, Mode3SeedingPayloadEnvelopeAndRejections) {
    gokay::ModuleProfileManager mgr;
    ASSERT_EQ(mgr.select_mode(gokay::ModuleMode::Mode3, false),
              gokay::ModeChangeResult::Accepted);
    EXPECT_EQ(mgr.active_profile_id(), gokay::ModuleProfileManager::kSeedingPayloadProfileId);
    EXPECT_EQ(mgr.active_profile().name(), "TERRAIN_SEEDING");
    EXPECT_EQ(mgr.active_profile().allowed_actuator_mask(), gokay::kSeederRelease);

    const auto ok_ctx = make_healthy_context(4.0, 4.0, 0.2);
    EXPECT_TRUE(mgr.can_actuate(ok_ctx, gokay::kSeederRelease).allowed);
    EXPECT_FALSE(mgr.can_actuate(ok_ctx, gokay::kCorrosionTool).allowed);
    EXPECT_FALSE(mgr.can_actuate(ok_ctx, gokay::kGasPump).allowed);
    EXPECT_FALSE(mgr.can_actuate(ok_ctx, gokay::kSprayPumpMosfet).allowed);

    auto bad_alt = ok_ctx;
    bad_alt.altitude_agl_m = 0.1;
    EXPECT_FALSE(mgr.can_actuate(bad_alt, gokay::kSeederRelease).allowed);

    auto bad_tilt = ok_ctx;
    bad_tilt.tilt_deg = 13.0;
    EXPECT_FALSE(mgr.can_actuate(bad_tilt, gokay::kSeederRelease).allowed);

    auto bad_vz = ok_ctx;
    bad_vz.abs_vz_mps = 0.9;
    EXPECT_FALSE(mgr.can_actuate(bad_vz, gokay::kSeederRelease).allowed);

    auto bad_wd = ok_ctx;
    bad_wd.watchdog_ok = false;
    EXPECT_FALSE(mgr.can_actuate(bad_wd, gokay::kSeederRelease).allowed);

    // Optional extensible CorrosionPayloadProfile (profile_id = 4)
    auto corrosion = std::make_shared<gokay::CorrosionPayloadProfile>();
    EXPECT_TRUE(mgr.register_profile(corrosion));
    ASSERT_EQ(mgr.select_profile(gokay::ModuleProfileManager::kCorrosionPayloadProfileId, false),
              gokay::ModeChangeResult::Accepted);
    EXPECT_EQ(mgr.active_profile().name(), "HV_CORROSION_REMOVAL");
    EXPECT_TRUE(mgr.can_actuate(ok_ctx, gokay::kCorrosionTool).allowed);
    EXPECT_FALSE(mgr.can_actuate(ok_ctx, gokay::kSeederRelease).allowed);
}

TEST(ModuleInterfaceTest, RegisterAndActivateCustomExtensibleProfile) {
    gokay::ModuleProfileManager mgr;

    // Invalid registrations must fail cleanly.
    EXPECT_FALSE(mgr.register_profile(nullptr));
    auto duplicate_builtin = std::make_shared<gokay::UtilityPayloadProfile>(3U);
    EXPECT_FALSE(mgr.register_profile(duplicate_builtin));
    auto illegal_zero = std::make_shared<gokay::UtilityPayloadProfile>(0U);
    EXPECT_FALSE(mgr.register_profile(illegal_zero));

    // Selecting unknown profile returns ProfileNotFound.
    EXPECT_EQ(mgr.select_profile(CustomTerrainSeederProfile::kCustomProfileId, false),
              gokay::ModeChangeResult::ProfileNotFound);

    // Register custom profile and activate while disarmed.
    auto custom = std::make_shared<CustomTerrainSeederProfile>();
    EXPECT_TRUE(mgr.register_profile(custom));
    EXPECT_TRUE(mgr.has_profile(CustomTerrainSeederProfile::kCustomProfileId));
    EXPECT_EQ(mgr.select_profile(CustomTerrainSeederProfile::kCustomProfileId, false),
              gokay::ModeChangeResult::Accepted);
    EXPECT_EQ(mgr.active_mode(), gokay::ModuleMode::Mode3);
    EXPECT_EQ(mgr.active_profile_id(), CustomTerrainSeederProfile::kCustomProfileId);
    EXPECT_EQ(mgr.active_profile().name(), "CUSTOM_TERRAIN_SEEDER");

    const auto ok_ctx = make_healthy_context(3.0, 5.0, 0.25);
    EXPECT_TRUE(mgr.can_actuate(ok_ctx, gokay::kSeederRelease).allowed);
    EXPECT_TRUE(
        mgr.can_actuate(ok_ctx, gokay::kSeederRelease | CustomTerrainSeederProfile::kCustomAugerBit)
            .allowed);

    // Custom profile rule enforcement via ModuleProfileManager::can_actuate.
    const auto custom_reject = mgr.can_actuate(ok_ctx, CustomTerrainSeederProfile::kCustomAugerBit);
    EXPECT_FALSE(custom_reject.allowed);
    EXPECT_EQ(custom_reject.reject_reason, "AUGER_REQUIRES_SEEDER_GATE");

    // Envelope rejection on custom profile.
    auto out_of_alt = ok_ctx;
    out_of_alt.altitude_agl_m = 9.0;
    EXPECT_FALSE(mgr.can_actuate(out_of_alt, gokay::kSeederRelease).allowed);
}

}  // namespace
