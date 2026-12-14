#include "gokay/fault_monitor.hpp"
#include "gokay/arbiter.hpp"

#include <algorithm>
#include <cmath>

namespace gokay {

void SystemFaultMonitor::evaluate_bundle(const SyncedSensorBundle& bundle,
                                           bool target_verified) noexcept {
    const uint64_t ts_ns = bundle.sync_timestamp_ns;
    latest_alt_agl_m_ = bundle.centroid_altitude_agl_m;
    target_verified_ = target_verified;

    // 1. GPS Fix/HDOP & Spoofing Check
    const float hdop = static_cast<float>(bundle.gps.hdop_cm) / 100.0f;
    const bool fix_ok =
        (bundle.gps.valid != 0U) &&
        (bundle.gps.fix_type >= cfg_.min_gps_fix_type) &&
        (hdop <= cfg_.max_gps_hdop);

    if (!fix_ok) {
        if (!gps_fix_lost_active_) {
            gps_fix_lost_active_ = true;
            ++counts_.gps_fix_loss;
        }
        gps_fault_active_ = true;
    } else {
        gps_fix_lost_active_ = false;
        const double north_m = static_cast<double>(bundle.gps.north_mm) / 1000.0;
        const double east_m = static_cast<double>(bundle.gps.east_mm) / 1000.0;
        if (!has_last_valid_gps_) {
            has_last_valid_gps_ = true;
            last_valid_gps_n_m_ = north_m;
            last_valid_gps_e_m_ = east_m;
            last_valid_gps_ts_ns_ = ts_ns;
        } else {
            const double dt_s = std::max(
                1e-3,
                (ts_ns > last_valid_gps_ts_ns_)
                    ? static_cast<double>(ts_ns - last_valid_gps_ts_ns_) / 1e9
                    : 1e-3);
            const double jump_m =
                std::hypot(north_m - last_valid_gps_n_m_, east_m - last_valid_gps_e_m_);
            const double max_allowed_m =
                cfg_.gps_spoof_jump_m + (cfg_.gps_max_physical_speed_mps * dt_s);
            const double implied_speed = jump_m / dt_s;

            const bool is_spoof =
                (jump_m > cfg_.gps_spoof_jump_m && implied_speed > cfg_.gps_spoof_speed_mps) ||
                (gps_spoof_active_ && jump_m > max_allowed_m);

            if (is_spoof) {
                if (!gps_spoof_active_) {
                    gps_spoof_active_ = true;
                    ++counts_.gps_spoof;
                }
                gps_fault_active_ = true;
            } else {
                last_valid_gps_n_m_ = north_m;
                last_valid_gps_e_m_ = east_m;
                last_valid_gps_ts_ns_ = ts_ns;
                gps_fault_active_ = false;
                gps_spoof_active_ = false;
            }
        }
    }

    // 2. Optional LiDAR Blinding Check (BOM: disabled unless installed or active stream)
    if (bundle.lidar_available && bundle.lidar.has_value()) {
        const auto& lid = *bundle.lidar;
        const bool lidar_valid =
            (lid.valid != 0U) &&
            (lid.min_dist_mm >= 0) &&
            (lid.points_count >= cfg_.min_lidar_points);
        if (lidar_valid) {
            lidar_ever_healthy_ = true;
            lidar_fault_active_ = false;
        } else if (cfg_.lidar_installed || lidar_ever_healthy_) {
            if (!lidar_fault_active_) {
                lidar_fault_active_ = true;
                ++counts_.lidar_blinded;
            }
        }
    } else if ((cfg_.lidar_installed || lidar_ever_healthy_) &&
               bundle.centroid_altitude_agl_m >= 0.50) {
        if (!lidar_fault_active_) {
            lidar_fault_active_ = true;
            ++counts_.lidar_blinded;
        }
    } else if (!cfg_.lidar_installed && !lidar_ever_healthy_) {
        lidar_fault_active_ = false;
    }
}

bool SystemFaultMonitor::evaluate_battery(float voltage_v,
                                            float total_current_a,
                                            float remaining_pct,
                                            float pdb_temp_c) noexcept {
    const bool is_critical =
        (voltage_v <= cfg_.battery_critical_voltage_v) ||
        (remaining_pct <= cfg_.battery_critical_pct) ||
        (pdb_temp_c >= cfg_.battery_max_temp_c);

    const bool is_warning = !is_critical && (
        (voltage_v <= cfg_.battery_warn_voltage_v) ||
        (remaining_pct <= cfg_.battery_warn_pct) ||
        (total_current_a >= cfg_.battery_max_current_a));

    const bool is_recovered =
        (voltage_v > (cfg_.battery_warn_voltage_v + 0.6f)) &&
        (remaining_pct > (cfg_.battery_warn_pct + 2.0f)) &&
        (pdb_temp_c < (cfg_.battery_max_temp_c - 5.0f)) &&
        (total_current_a < (cfg_.battery_max_current_a - 10.0f));

    if (is_critical) {
        if (battery_state_ != BatteryHealthState::Critical) {
            battery_state_ = BatteryHealthState::Critical;
            ++counts_.battery_critical;
            return true;
        }
        return false;
    }
    if (is_warning) {
        if (battery_state_ == BatteryHealthState::Nominal) {
            battery_state_ = BatteryHealthState::Warning;
            ++counts_.battery_warn;
            return true;
        }
        return false;
    }
    if (is_recovered && battery_state_ != BatteryHealthState::Nominal) {
        battery_state_ = BatteryHealthState::Nominal;
    }
    return false;
}

FlightCommand SystemFaultMonitor::enforce_command(const FlightCommand& cmd) noexcept {
    FlightCommand out = cmd;

    if (battery_state_ == BatteryHealthState::Critical) {
        vision_fallback_active_ = false;
        out.dominant_source_id = static_cast<uint8_t>(AlgorithmSourceId::FaultGuardBattery);
        out.braking_factor = 0.0f;
        out.vx_mps = 0.0f;
        out.vy_mps = 0.0f;
        out.vz_mps = (latest_alt_agl_m_ > 0.35) ? 0.35f : 0.0f;
        out.yaw_rate_dps = 0.0f;
        out.payload_act_approved = 0U;
        out.mission_phase = (latest_alt_agl_m_ > 0.35)
            ? static_cast<uint8_t>(MissionPhase::PrecisionLanding)
            : static_cast<uint8_t>(MissionPhase::EmergencyHold);
        stamp_slot_crc32(out);
        return out;
    }

    if (lidar_fault_active_ && latest_alt_agl_m_ >= 0.50) {
        vision_fallback_active_ = false;
        out.dominant_source_id = static_cast<uint8_t>(AlgorithmSourceId::FaultGuardLidar);
        out.braking_factor = 0.0f;
        out.vx_mps = 0.0f;
        out.vy_mps = 0.0f;
        out.vz_mps = 0.0f;
        out.yaw_rate_dps = 0.0f;
        out.payload_act_approved = 0U;
        out.mission_phase = static_cast<uint8_t>(MissionPhase::EmergencyHold);
        stamp_slot_crc32(out);
        return out;
    }

    if (gps_fault_active_) {
        const bool vision_ok =
            cfg_.allow_vision_gps_fallback &&
            target_verified_ &&
            (latest_alt_agl_m_ <= cfg_.vision_fallback_max_alt_m);
        if (vision_ok) {
            vision_fallback_active_ = true;
            const double horiz = std::hypot(static_cast<double>(out.vx_mps),
                                            static_cast<double>(out.vy_mps));
            if (horiz > 0.8 && horiz > 1e-6) {
                const float scale = static_cast<float>(0.8 / horiz);
                out.vx_mps *= scale;
                out.vy_mps *= scale;
            }
            out.vz_mps = std::max(0.0f, out.vz_mps);
        } else {
            vision_fallback_active_ = false;
            out.dominant_source_id = static_cast<uint8_t>(AlgorithmSourceId::FaultGuardGps);
            out.braking_factor = 0.0f;
            out.vx_mps = 0.0f;
            out.vy_mps = 0.0f;
            out.vz_mps = 0.0f;
            out.yaw_rate_dps = 0.0f;
            out.payload_act_approved = 0U;
            out.mission_phase = static_cast<uint8_t>(MissionPhase::EmergencyHold);
            stamp_slot_crc32(out);
            return out;
        }
    } else {
        vision_fallback_active_ = false;
    }

    if (battery_state_ == BatteryHealthState::Warning) {
        out.payload_act_approved = 0U;
        out.mission_phase = static_cast<uint8_t>(MissionPhase::ReturnToHome);
    }

    stamp_slot_crc32(out);
    return out;
}

}  // namespace gokay
