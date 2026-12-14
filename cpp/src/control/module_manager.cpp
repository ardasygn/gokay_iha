#include "gokay/module_identity_provider.hpp"
#include "gokay/clock.hpp"

#include <algorithm>
#include <charconv>
#include <cstring>
#include <fstream>
#include <sstream>

namespace gokay {

namespace {

bool parse_json_uint_field(std::string_view json, std::string_view key, uint32_t& out) {
    const std::string needle = "\"" + std::string(key) + "\"";
    const auto key_pos = json.find(needle);
    if (key_pos == std::string_view::npos) {
        return false;
    }
    auto pos = json.find(':', key_pos + needle.size());
    if (pos == std::string_view::npos) {
        return false;
    }
    ++pos;
    while (pos < json.size() && (json[pos] == ' ' || json[pos] == '\t')) {
        ++pos;
    }
    uint32_t val = 0U;
    const auto res = std::from_chars(json.data() + pos, json.data() + json.size(), val);
    if (res.ec != std::errc{}) {
        return false;
    }
    out = val;
    return true;
}

std::string parse_json_str_field(std::string_view json, std::string_view key) {
    const std::string needle = "\"" + std::string(key) + "\"";
    const auto key_pos = json.find(needle);
    if (key_pos == std::string_view::npos) {
        return {};
    }
    const auto colon = json.find(':', key_pos + needle.size());
    if (colon == std::string_view::npos) {
        return {};
    }
    const auto q1 = json.find('"', colon + 1U);
    if (q1 == std::string_view::npos) {
        return {};
    }
    const auto q2 = json.find('"', q1 + 1U);
    if (q2 == std::string_view::npos || q2 <= q1) {
        return {};
    }
    return std::string(json.substr(q1 + 1U, q2 - q1 - 1U));
}

}  // namespace

ModuleRuntimeConfig load_module_runtime_config(std::string_view json_path) {
    ModuleRuntimeConfig cfg{};
    std::ifstream in{std::string(json_path)};
    if (!in.is_open()) {
        return cfg;
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string text = ss.str();

    uint32_t v = 0U;
    if (parse_json_uint_field(text, "debounce_reads", v) && v > 0U) {
        cfg.debounce_reads = v;
    }
    if (parse_json_uint_field(text, "poll_interval_ms", v) && v > 0U) {
        cfg.poll_interval_ms = v;
    }
    if (parse_json_uint_field(text, "stale_timeout_ms", v) && v > 0U) {
        cfg.stale_timeout_ms = v;
    }
    const std::string status = parse_json_str_field(text, "hw_nfc_status");
    if (!status.empty()) {
        cfg.hw_nfc_status = status;
    }
    cfg.loaded = true;
    return cfg;
}

ModuleIdentityManager::ModuleIdentityManager(IModuleIdentityProvider& provider,
                                             ModuleProfileManager& profile_manager,
                                             uint32_t debounce_reads,
                                             ShmTripleWriter<ModuleIdentity>* shm_writer) noexcept
    : provider_(provider),
      profile_manager_(profile_manager),
      debounce_reads_(std::max<uint32_t>(1U, debounce_reads)),
      shm_writer_(shm_writer) {}

ModuleIdentity ModuleIdentityManager::poll_and_update(bool is_armed, uint64_t now_ns) {
    last_sample_ = provider_.read_sample();

    const ModuleMode observed_mode =
        (last_sample_.status == ProviderReadStatus::Ok) ? last_sample_.mode
                                                        : ModuleMode::None;

    if (observed_mode == candidate_mode_) {
        if (candidate_streak_ < debounce_reads_) {
            ++candidate_streak_;
        }
    } else {
        candidate_mode_ = observed_mode;
        candidate_streak_ = 1U;
    }

    last_armed_lock_rejected_ = false;
    if (candidate_streak_ >= debounce_reads_ &&
        candidate_mode_ != profile_manager_.active_mode()) {
        const ModeChangeResult res = profile_manager_.select_mode(candidate_mode_, is_armed);
        if (res == ModeChangeResult::RejectedArmed) {
            last_armed_lock_rejected_ = true;
            ++rejected_armed_count_;
        }
    }

    ModuleIdentity slot{};
    slot.seq = ++seq_;
    slot.timestamp_ns = (now_ns != 0ULL) ? now_ns : monotonic_now_ns();
    std::memcpy(slot.uid, last_sample_.uid, sizeof(slot.uid));
    slot.mode_enum = static_cast<uint8_t>(profile_manager_.active_mode());
    slot.tag_present = (last_sample_.status == ProviderReadStatus::Ok) ? 1U : 0U;
    slot.provider_kind = last_sample_.provider_kind;
    slot.armed_lock_rejected = last_armed_lock_rejected_ ? 1U : 0U;
    stamp_slot_crc32(slot);

    if (shm_writer_ != nullptr && shm_writer_->is_open()) {
        (void)shm_writer_->publish(slot);
    }

    return slot;
}

}  // namespace gokay
