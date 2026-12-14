#pragma once

#include "gokay/module_interface.hpp"
#include "gokay/shm_bus.hpp"
#include "gokay/types.hpp"

#include <cstdint>
#include <string>
#include <string_view>

namespace gokay {

enum class ProviderReadStatus : uint8_t {
    Ok = 0,
    NoTag = 1,
    Corrupted = 2,
    UnconfiguredSafeNone = 3,
    IoError = 4,
};

struct ModuleTagSample {
    ProviderReadStatus status{ProviderReadStatus::NoTag};
    ModuleMode mode{ModuleMode::None};
    uint8_t uid[16]{};
    uint8_t provider_kind{GOKAY_MODULE_PROVIDER_NONE};
    std::string raw_label{};
};

struct ModuleRuntimeConfig {
    bool loaded{false};
    uint32_t debounce_reads{3U};
    uint32_t poll_interval_ms{500U};
    uint32_t stale_timeout_ms{2000U};
    std::string hw_nfc_status{"UNCONFIGURED_SAFE_NONE"};
};

/**
 * Abstract payload tag / connector identity provider (Issue #4).
 * Decouples NFC/connector hardware specifics from ModuleIdentityManager and FlightCore.
 */
class IModuleIdentityProvider {
public:
    virtual ~IModuleIdentityProvider() = default;

    [[nodiscard]] virtual ModuleTagSample read_sample() = 0;
    [[nodiscard]] virtual uint8_t provider_kind() const noexcept = 0;
    [[nodiscard]] virtual std::string_view name() const noexcept = 0;
};

/**
 * Desktop / SITL simulated or file-backed module identity provider.
 * Supports plain tokens ("mode1".."mode3", "none"), NDEF text payloads
 * ("NDEF:en:mode2"), or minimal JSON ("{\"mode\":\"mode1\"}").
 * Empty/unrecognized/corrupted NDEF tokens return NoTag or Corrupted (fail-closed NONE).
 */
class SimFileModuleIdentityProvider final : public IModuleIdentityProvider {
public:
    SimFileModuleIdentityProvider() = default;
    explicit SimFileModuleIdentityProvider(std::string file_path);

    void set_file_path(std::string file_path);
    void set_injected_payload(std::string payload);
    void clear_injected_payload();

    /** Parses a tag payload string deterministically (shared by file & injected tests). */
    [[nodiscard]] static ModuleTagSample parse_tag_payload(std::string_view payload);

    [[nodiscard]] ModuleTagSample read_sample() override;
    [[nodiscard]] uint8_t provider_kind() const noexcept override {
        return GOKAY_MODULE_PROVIDER_SIM_FILE;
    }
    [[nodiscard]] std::string_view name() const noexcept override {
        return "SIM_FILE_PROVIDER";
    }

private:
    std::string file_path_;
    bool has_injected_{false};
    std::string injected_payload_;
};

/**
 * Physical NFC reader placeholder until hardware BOM (PARCA.docx) confirms
 * exact chip (e.g. PN532/RC522), bus (I2C/SPI/UART), and RPi 4 GPIO pinout.
 * Always fails closed to UNCONFIGURED_SAFE_NONE (ModuleMode::None).
 */
class UnconfiguredHwNfcProvider final : public IModuleIdentityProvider {
public:
    [[nodiscard]] ModuleTagSample read_sample() override;
    [[nodiscard]] uint8_t provider_kind() const noexcept override {
        return GOKAY_MODULE_PROVIDER_HW_NFC;
    }
    [[nodiscard]] std::string_view name() const noexcept override {
        return "UNCONFIGURED_HW_NFC";
    }
};

/** Loads debounce/poll settings from config/modules/modes.json. */
[[nodiscard]] ModuleRuntimeConfig load_module_runtime_config(std::string_view json_path);

/**
 * Manages debounced module recognition, ARMED mode-lock enforcement,
 * ModuleProfileManager selection, and 0x0A SHM_MODULE_IDENTITY publication.
 */
class ModuleIdentityManager {
public:
    ModuleIdentityManager(IModuleIdentityProvider& provider,
                          ModuleProfileManager& profile_manager,
                          uint32_t debounce_reads = 3U,
                          ShmTripleWriter<ModuleIdentity>* shm_writer = nullptr) noexcept;

    /**
     * Polls provider once, applies consecutive-read debounce, enforces ARMED
     * mode-lock, and returns/publishes the resulting 64-byte ModuleIdentitySlot.
     */
    ModuleIdentity poll_and_update(bool is_armed, uint64_t now_ns = 0ULL);

    [[nodiscard]] ModuleMode active_mode() const noexcept {
        return profile_manager_.active_mode();
    }
    [[nodiscard]] uint32_t debounce_reads() const noexcept { return debounce_reads_; }
    [[nodiscard]] uint32_t candidate_streak() const noexcept { return candidate_streak_; }
    [[nodiscard]] bool last_armed_lock_rejected() const noexcept {
        return last_armed_lock_rejected_;
    }
    [[nodiscard]] uint64_t rejected_armed_count() const noexcept {
        return rejected_armed_count_;
    }
    [[nodiscard]] const ModuleTagSample& last_sample() const noexcept { return last_sample_; }

private:
    IModuleIdentityProvider& provider_;
    ModuleProfileManager& profile_manager_;
    uint32_t debounce_reads_;
    ShmTripleWriter<ModuleIdentity>* shm_writer_;

    ModuleMode candidate_mode_{ModuleMode::None};
    uint32_t candidate_streak_{0U};
    uint64_t seq_{0ULL};
    bool last_armed_lock_rejected_{false};
    uint64_t rejected_armed_count_{0ULL};
    ModuleTagSample last_sample_{};
};

}  // namespace gokay
