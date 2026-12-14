#include "gokay/module_identity_provider.hpp"
#include "gokay/clock.hpp"
#include "gokay/config.hpp"

#include <gtest/gtest.h>
#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

namespace {

using namespace gokay;

std::string unique_shm_name(const char* base) {
    return "/" + std::string(base) + "_" + std::to_string(static_cast<long>(::getpid()));
}

TEST(NfcModesTest, Modes1Through3DebounceAndShmPublish) {
    const std::string shm_name = unique_shm_name("test_nfc_mod_id");
    unlink_shm_object(shm_name);

    ShmTripleWriter<ModuleIdentity> writer;
    ASSERT_TRUE(writer.open(shm_name, ChannelId::ModuleIdentity));
    ShmTripleReader<ModuleIdentity> reader;
    ASSERT_TRUE(reader.open(shm_name, ChannelId::ModuleIdentity));

    SimFileModuleIdentityProvider provider;
    ModuleProfileManager profiles;
    ModuleIdentityManager mgr(provider, profiles, 3U, &writer);

    EXPECT_EQ(mgr.active_mode(), ModuleMode::None);

    const std::pair<const char*, ModuleMode> cases[] = {
        {"mode1", ModuleMode::Mode1},
        {"NDEF:en:mode2", ModuleMode::Mode2},
        {"{\"mode\":\"mode3\",\"uid\":\"TAG-03\"}", ModuleMode::Mode3},
    };

    for (const auto& [payload, expected_mode] : cases) {
        const ModuleMode prev_mode = mgr.active_mode();
        provider.set_injected_payload(payload);

        // First 2 reads must NOT switch yet (debounce = 3)
        (void)mgr.poll_and_update(false);
        EXPECT_EQ(mgr.active_mode(), prev_mode);
        (void)mgr.poll_and_update(false);
        EXPECT_EQ(mgr.active_mode(), prev_mode);

        // 3rd consecutive read switches cleanly
        const auto slot = mgr.poll_and_update(false);
        EXPECT_EQ(mgr.active_mode(), expected_mode);
        EXPECT_EQ(slot.mode_enum, static_cast<uint8_t>(expected_mode));
        EXPECT_EQ(slot.tag_present, 1U);
        EXPECT_EQ(slot.provider_kind, GOKAY_MODULE_PROVIDER_SIM_FILE);
        EXPECT_EQ(slot.armed_lock_rejected, 0U);
    }

    // Read back latest from 0x0A SHM with CRC32 verification
    ModuleIdentity out{};
    EXPECT_EQ(reader.read(out, 2'000'000'000ULL), ShmReadStatus::Ok);
    EXPECT_EQ(out.mode_enum, static_cast<uint8_t>(ModuleMode::Mode3));
    EXPECT_TRUE(verify_slot_crc32(out));

    writer.close(true);
}

TEST(NfcModesTest, EmptyCorruptedAndQuickPullFailClosedToNone) {
    SimFileModuleIdentityProvider provider;
    ModuleProfileManager profiles;
    ModuleIdentityManager mgr(provider, profiles, 3U, nullptr);

    // Activate mode2 cleanly
    provider.set_injected_payload("mode2");
    for (int i = 0; i < 3; ++i) {
        (void)mgr.poll_and_update(false);
    }
    ASSERT_EQ(mgr.active_mode(), ModuleMode::Mode2);

    // Quick card pull (1 empty read) followed immediately by mode2 must keep mode2
    provider.set_injected_payload("");
    (void)mgr.poll_and_update(false);
    EXPECT_EQ(mgr.active_mode(), ModuleMode::Mode2);
    provider.set_injected_payload("mode2");
    (void)mgr.poll_and_update(false);
    EXPECT_EQ(mgr.active_mode(), ModuleMode::Mode2);

    // Corrupted binary NDEF data for 3 reads -> drops to SAFE_IDLE (None)
    provider.set_injected_payload(std::string("NDEF:\x01\xFF\x02\x00", 9));
    (void)mgr.poll_and_update(false);
    EXPECT_EQ(mgr.last_sample().status, ProviderReadStatus::Corrupted);
    (void)mgr.poll_and_update(false);
    const auto corrupt_slot = mgr.poll_and_update(false);
    EXPECT_EQ(mgr.active_mode(), ModuleMode::None);
    EXPECT_EQ(corrupt_slot.tag_present, 0U);
    EXPECT_EQ(corrupt_slot.mode_enum, GOKAY_MODULE_NONE);

    // Corrupted malformed JSON / unknown token -> NONE
    provider.set_injected_payload("{\"mode\":\"unknown_payload_99\"}");
    for (int i = 0; i < 3; ++i) {
        (void)mgr.poll_and_update(false);
    }
    EXPECT_EQ(mgr.last_sample().status, ProviderReadStatus::Corrupted);
    EXPECT_EQ(mgr.active_mode(), ModuleMode::None);
}

TEST(NfcModesTest, ArmedRejectsModeSwitchAndPublishesLockFlag) {
    SimFileModuleIdentityProvider provider;
    ModuleProfileManager profiles;
    ModuleIdentityManager mgr(provider, profiles, 2U, nullptr);

    provider.set_injected_payload("mode1");
    (void)mgr.poll_and_update(false);
    (void)mgr.poll_and_update(false);
    ASSERT_EQ(mgr.active_mode(), ModuleMode::Mode1);

    // Arm the aircraft and try switching to mode3 -> must reject after debounce
    provider.set_injected_payload("mode3");
    const auto s1 = mgr.poll_and_update(true);
    EXPECT_EQ(s1.armed_lock_rejected, 0U);
    const auto s2 = mgr.poll_and_update(true);
    EXPECT_EQ(s2.armed_lock_rejected, 1U);
    EXPECT_EQ(s2.mode_enum, static_cast<uint8_t>(ModuleMode::Mode1));
    EXPECT_EQ(mgr.active_mode(), ModuleMode::Mode1);
    EXPECT_EQ(mgr.rejected_armed_count(), 1ULL);

    // Disarm -> switch proceeds on next poll (streak already >= debounce)
    const auto s3 = mgr.poll_and_update(false);
    EXPECT_EQ(s3.armed_lock_rejected, 0U);
    EXPECT_EQ(mgr.active_mode(), ModuleMode::Mode3);
}

TEST(NfcModesTest, UnconfiguredHwNfcAlwaysReturnsSafeNoneAndReadsFileAndJsonConfig) {
    UnconfiguredHwNfcProvider hw_provider;
    ModuleProfileManager profiles;
    ModuleIdentityManager hw_mgr(hw_provider, profiles, 1U, nullptr);

    const auto slot = hw_mgr.poll_and_update(false);
    EXPECT_EQ(hw_mgr.last_sample().status, ProviderReadStatus::UnconfiguredSafeNone);
    EXPECT_EQ(hw_mgr.active_mode(), ModuleMode::None);
    EXPECT_EQ(slot.provider_kind, GOKAY_MODULE_PROVIDER_HW_NFC);
    EXPECT_EQ(slot.tag_present, 0U);

    // Verify SimFile provider reading a real temp file
    const auto tmp_file =
        std::filesystem::temp_directory_path() / ("gokay_tag_" + std::to_string(::getpid()) + ".txt");
    {
        std::ofstream out(tmp_file);
        out << "mode2\n";
    }
    SimFileModuleIdentityProvider file_provider(tmp_file.string());
    const auto sample = file_provider.read_sample();
    EXPECT_EQ(sample.status, ProviderReadStatus::Ok);
    EXPECT_EQ(sample.mode, ModuleMode::Mode2);
    std::filesystem::remove(tmp_file);

    // Verify config/modules/modes.json when running from repo root or build dir
    for (const char* candidate : {"config/modules/modes.json", "../config/modules/modes.json"}) {
        if (std::filesystem::exists(candidate)) {
            const auto cfg = load_module_runtime_config(candidate);
            EXPECT_TRUE(cfg.loaded);
            EXPECT_EQ(cfg.debounce_reads, 3U);
            EXPECT_EQ(cfg.hw_nfc_status, "UNCONFIGURED_SAFE_NONE");
            break;
        }
    }
}

}  // namespace
