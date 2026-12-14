#include "gokay/module_identity_provider.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <fstream>
#include <sstream>

namespace gokay {

namespace {

std::string trim_copy(std::string_view sv) {
    std::size_t start = 0U;
    while (start < sv.size() &&
           std::isspace(static_cast<unsigned char>(sv[start])) != 0) {
        ++start;
    }
    std::size_t end = sv.size();
    while (end > start &&
           std::isspace(static_cast<unsigned char>(sv[end - 1U])) != 0) {
        --end;
    }
    return std::string(sv.substr(start, end - start));
}

std::string lower_copy(std::string_view sv) {
    std::string out(sv);
    for (char& ch : out) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return out;
}

bool contains_control_bytes(std::string_view sv) {
    for (unsigned char c : sv) {
        if (c < 0x20U && c != '\n' && c != '\r' && c != '\t') {
            return true;
        }
        if (c == 0xFFU) {
            return true;
        }
    }
    return false;
}

std::string extract_json_string_field(std::string_view json, std::string_view key) {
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

void fill_uid_from_label(std::string_view label, uint8_t (&uid)[16]) {
    std::memset(uid, 0, sizeof(uid));
    const std::size_t n = std::min<std::size_t>(label.size(), sizeof(uid));
    if (n > 0U) {
        std::memcpy(uid, label.data(), n);
    }
}

bool parse_mode_token(std::string_view token, ModuleMode& out_mode) {
    const std::string norm = lower_copy(trim_copy(token));
    if (norm == "mode1" || norm == "mode_1" || norm == "1" || norm == "gas" ||
        norm == "gas_detection") {
        out_mode = ModuleMode::Mode1;
        return true;
    }
    if (norm == "mode2" || norm == "mode_2" || norm == "2" || norm == "spray" ||
        norm == "agricultural_spray") {
        out_mode = ModuleMode::Mode2;
        return true;
    }
    if (norm == "mode3" || norm == "mode_3" || norm == "3" || norm == "seeding" ||
        norm == "terrain_seeding") {
        out_mode = ModuleMode::Mode3;
        return true;
    }
    if (norm == "none" || norm == "safe_idle" || norm == "0") {
        out_mode = ModuleMode::None;
        return true;
    }
    return false;
}

}  // namespace

SimFileModuleIdentityProvider::SimFileModuleIdentityProvider(std::string file_path)
    : file_path_(std::move(file_path)) {}

void SimFileModuleIdentityProvider::set_file_path(std::string file_path) {
    file_path_ = std::move(file_path);
}

void SimFileModuleIdentityProvider::set_injected_payload(std::string payload) {
    has_injected_ = true;
    injected_payload_ = std::move(payload);
}

void SimFileModuleIdentityProvider::clear_injected_payload() {
    has_injected_ = false;
    injected_payload_.clear();
}

ModuleTagSample SimFileModuleIdentityProvider::parse_tag_payload(std::string_view payload) {
    ModuleTagSample sample{};
    sample.provider_kind = GOKAY_MODULE_PROVIDER_SIM_FILE;

    if (contains_control_bytes(payload)) {
        sample.status = ProviderReadStatus::Corrupted;
        sample.mode = ModuleMode::None;
        return sample;
    }

    const std::string trimmed = trim_copy(payload);
    if (trimmed.empty()) {
        sample.status = ProviderReadStatus::NoTag;
        sample.mode = ModuleMode::None;
        return sample;
    }

    std::string mode_token = trimmed;
    std::string uid_source = trimmed;

    // Support minimal JSON format: {"mode":"mode2","uid":"NFC-02"}
    if (trimmed.front() == '{') {
        if (trimmed.back() != '}') {
            sample.status = ProviderReadStatus::Corrupted;
            sample.mode = ModuleMode::None;
            return sample;
        }
        mode_token = extract_json_string_field(trimmed, "mode");
        const std::string explicit_uid = extract_json_string_field(trimmed, "uid");
        if (!explicit_uid.empty()) {
            uid_source = explicit_uid;
        }
        if (mode_token.empty()) {
            sample.status = ProviderReadStatus::Corrupted;
            sample.mode = ModuleMode::None;
            return sample;
        }
    } else if (trimmed.rfind("NDEF:", 0U) == 0U || trimmed.rfind("ndef:", 0U) == 0U) {
        // Support NDEF text envelope: NDEF:en:mode1
        const auto last_colon = trimmed.rfind(':');
        if (last_colon == std::string::npos || last_colon + 1U >= trimmed.size()) {
            sample.status = ProviderReadStatus::Corrupted;
            sample.mode = ModuleMode::None;
            return sample;
        }
        mode_token = trimmed.substr(last_colon + 1U);
    }

    ModuleMode parsed_mode = ModuleMode::None;
    if (!parse_mode_token(mode_token, parsed_mode)) {
        sample.status = ProviderReadStatus::Corrupted;
        sample.mode = ModuleMode::None;
        return sample;
    }

    sample.status = ProviderReadStatus::Ok;
    sample.mode = parsed_mode;
    sample.raw_label = lower_copy(trim_copy(mode_token));
    fill_uid_from_label(uid_source, sample.uid);
    return sample;
}

ModuleTagSample SimFileModuleIdentityProvider::read_sample() {
    if (has_injected_) {
        return parse_tag_payload(injected_payload_);
    }

    if (file_path_.empty()) {
        ModuleTagSample sample{};
        sample.status = ProviderReadStatus::NoTag;
        sample.mode = ModuleMode::None;
        sample.provider_kind = GOKAY_MODULE_PROVIDER_SIM_FILE;
        return sample;
    }

    std::ifstream in(file_path_, std::ios::in | std::ios::binary);
    if (!in.is_open()) {
        ModuleTagSample sample{};
        sample.status = ProviderReadStatus::NoTag;
        sample.mode = ModuleMode::None;
        sample.provider_kind = GOKAY_MODULE_PROVIDER_SIM_FILE;
        return sample;
    }

    std::ostringstream ss;
    ss << in.rdbuf();
    return parse_tag_payload(ss.str());
}

ModuleTagSample UnconfiguredHwNfcProvider::read_sample() {
    ModuleTagSample sample{};
    sample.status = ProviderReadStatus::UnconfiguredSafeNone;
    sample.mode = ModuleMode::None;
    sample.provider_kind = GOKAY_MODULE_PROVIDER_HW_NFC;
    sample.raw_label = "UNCONFIGURED_SAFE_NONE";
    return sample;
}

}  // namespace gokay
