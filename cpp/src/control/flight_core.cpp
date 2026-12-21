#include "gokay/flight_core.hpp"
#include "gokay/clock.hpp"

#include <algorithm>
#include <cmath>
#include <sched.h>
#ifdef __unix__
#include <unistd.h>
#endif

namespace gokay {

bool apply_flight_core_rt_hardening(int core_id, int fifo_prio) noexcept {
    const auto mem_res = lock_memory_and_prefault(65536U);
    bool ok = mem_res.stack_prefaulted;

    if (core_id >= 0) {
        cpu_set_t set{};
        CPU_ZERO(&set);
        CPU_SET(core_id, &set);
        if (sched_setaffinity(0, sizeof(set), &set) != 0) {
            ok = false;
        }
    }

    if (fifo_prio > 0) {
        struct sched_param sp{};
        sp.sched_priority = fifo_prio;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0) {
            ok = false;
        }
    }

    return ok && mem_res.mlock_succeeded;
}

FlightCore::FlightCore(const FlightCoreConfig& cfg)
    : cfg_(cfg),
      time_sync_(cfg_.time_sync),
      density_filter_(cfg_.density),
      arbiter_(150'000'000ULL, MissionPhase::Idle),
      sensor_health_(cfg_.health),
      fault_monitor_(cfg_.fault),
      mission_fsm_(profile_mgr_, cfg_.fsm, MissionPhase::Idle, monotonic_now_ns()),
      supervisor_(profile_mgr_, fault_monitor_, &mission_fsm_, cfg_.supervisor) {
    time_sync_.set_standby_5hz(cfg_.standby_5hz);
}

FlightCore::~FlightCore() {
    close(false);
}

bool FlightCore::open_shm(const FlightCoreShmConfig& shm_cfg) {
    close(false);
    shm_cfg_ = shm_cfg;

    if (!safety_state_writer_.open(shm_cfg_.shm_safety_state, ChannelId::SafetyState)) {
        return false;
    }
    if (!flight_cmd_writer_.open(shm_cfg_.shm_final_cmd, ChannelId::FinalFlightCmd, 16U)) {
        safety_state_writer_.close(true);
        return false;
    }

    // Readers are opened non-fatally (other processes may start before or after FlightCore)
    (void)safety_status_reader_.open(shm_cfg_.shm_safety_status, ChannelId::SafetyStatus);
    (void)gps_reader_.open(shm_cfg_.shm_sensor_gps, ChannelId::SensorGps);
    (void)radar_reader_.open(shm_cfg_.shm_sensor_radar, ChannelId::SensorRadar);
    (void)motors_reader_.open(shm_cfg_.shm_sensor_motors, ChannelId::SensorMotorsImu);
    (void)lidar_reader_.open(shm_cfg_.shm_sensor_lidar, ChannelId::SensorLidar);
    (void)vision_reader_.open(shm_cfg_.shm_vision_target, ChannelId::VisionTarget);
    (void)module_id_reader_.open(shm_cfg_.shm_module_id, ChannelId::ModuleIdentity);
    (void)mavlink_hb_reader_.open(shm_cfg_.shm_mavlink_hb, ChannelId::MavlinkHeartbeat);
    (void)battery_reader_.open(shm_cfg_.shm_battery_status, ChannelId::BatteryStatus);

    last_open_attempt_ns_.fill(0ULL);
    shm_open_retry_attempts_ = 0ULL;
    shm_opened_ = true;
    return true;
}

void FlightCore::close(bool unlink_owned_shm) noexcept {
    safety_status_reader_.close();
    gps_reader_.close();
    radar_reader_.close();
    motors_reader_.close();
    lidar_reader_.close();
    vision_reader_.close();
    module_id_reader_.close();
    mavlink_hb_reader_.close();
    battery_reader_.close();

    safety_state_writer_.close(unlink_owned_shm);
    flight_cmd_writer_.close(unlink_owned_shm);

    cached_gps_.reset();
    cached_radar_.reset();
    cached_motors_.reset();
    cached_lidar_.reset();
    cached_vision_.reset();
    cached_safety_status_.reset();
    cached_mavlink_hb_.reset();
    cached_battery_.reset();
    last_safety_status_rx_ns_ = 0ULL;
    last_mavlink_hb_rx_ns_ = 0ULL;
    last_battery_rx_ns_ = 0ULL;
    last_open_attempt_ns_.fill(0ULL);
    shm_opened_ = false;
}

void FlightCore::set_standby_5hz(bool standby) noexcept {
    cfg_.standby_5hz = standby;
    time_sync_.set_standby_5hz(standby);
}

void FlightCore::submit_raw_command(const AlgorithmCommand& raw_cmd, uint64_t now_ns) noexcept {
    const AlgorithmCommand filtered = density_filter_.filter(raw_cmd, now_ns);
    arbiter_.submit_filtered(filtered);
}

void FlightCore::update_battery_status(float voltage_v,
                                       float total_current_a,
                                       float remaining_pct,
                                       float pdb_temp_c) noexcept {
    has_battery_telemetry_ = true;
    battery_from_shm_ = false;
    battery_stale_ = false;
    battery_valid_ = std::isfinite(voltage_v) && voltage_v > 0.0f &&
                     std::isfinite(total_current_a) &&
                     std::isfinite(remaining_pct) &&
                     std::isfinite(pdb_temp_c);
    if (battery_valid_) {
        (void)fault_monitor_.evaluate_battery(voltage_v, total_current_a, remaining_pct, pdb_temp_c);
    }
}

void FlightCore::poll_shm_inputs(uint64_t now_ns) noexcept {
    if (!shm_opened_) {
        return;
    }

    auto try_open_rate_limited = [&]<typename SlotT>(ShmTripleReader<SlotT>& rdr,
                                                     std::size_t retry_idx,
                                                     const std::string& name,
                                                     ChannelId ch) {
        if (rdr.is_open() || name.empty()) {
            return;
        }
        const uint64_t last_try = last_open_attempt_ns_[retry_idx];
        const bool due = (last_try == 0ULL) ||
                         (now_ns >= last_try &&
                          (now_ns - last_try) >= cfg_.shm_open_retry_interval_ns);
        if (!due) {
            return;
        }
        last_open_attempt_ns_[retry_idx] = (now_ns != 0ULL) ? now_ns : 1ULL;
        ++shm_open_retry_attempts_;
        (void)rdr.open(name, ch);
    };

    auto poll_triple = [&]<typename SlotT>(ShmTripleReader<SlotT>& rdr,
                                           std::size_t retry_idx,
                                           const std::string& name,
                                           ChannelId ch,
                                           std::optional<SlotT>& cache,
                                           uint64_t* rx_ts = nullptr) {
        try_open_rate_limited(rdr, retry_idx, name, ch);
        if (!rdr.is_open()) {
            return;
        }
        SlotT slot{};
        const ShmReadStatus st = rdr.read(slot, 0ULL, now_ns, true);
        if (st == ShmReadStatus::Ok) {
            cache = slot;
            if (rx_ts != nullptr) {
                *rx_ts = now_ns;
            }
        } else if (st == ShmReadStatus::WriterDead) {
            cache.reset();
            rdr.close();
        } else if (st == ShmReadStatus::CrcMismatch ||
                   st == ShmReadStatus::InvalidMagic ||
                   st == ShmReadStatus::InvalidSlotSize) {
            cache.reset();
        }
    };

    poll_triple(safety_status_reader_, 0U, shm_cfg_.shm_safety_status, ChannelId::SafetyStatus,
                cached_safety_status_, &last_safety_status_rx_ns_);
    poll_triple(gps_reader_, 1U, shm_cfg_.shm_sensor_gps, ChannelId::SensorGps, cached_gps_);
    poll_triple(radar_reader_, 2U, shm_cfg_.shm_sensor_radar, ChannelId::SensorRadar, cached_radar_);
    poll_triple(motors_reader_, 3U, shm_cfg_.shm_sensor_motors, ChannelId::SensorMotorsImu, cached_motors_);
    poll_triple(lidar_reader_, 4U, shm_cfg_.shm_sensor_lidar, ChannelId::SensorLidar, cached_lidar_);
    // Strict non-blocking Vision read: missing/stale/dead writer clears cached_vision_ and NEVER stalls
    poll_triple(vision_reader_, 5U, shm_cfg_.shm_vision_target, ChannelId::VisionTarget, cached_vision_);
    poll_triple(mavlink_hb_reader_, 6U, shm_cfg_.shm_mavlink_hb, ChannelId::MavlinkHeartbeat,
                cached_mavlink_hb_, &last_mavlink_hb_rx_ns_);

    // Optional ModuleIdentity SHM update (rate-limited open retry; never blocks if absent)
    try_open_rate_limited(module_id_reader_, 7U, shm_cfg_.shm_module_id, ChannelId::ModuleIdentity);
    if (module_id_reader_.is_open()) {
        ModuleIdentity mod_slot{};
        const ShmReadStatus st = module_id_reader_.read(mod_slot, 0ULL, now_ns, true);
        if (st == ShmReadStatus::Ok) {
            const uint64_t age_ns =
                (now_ns > mod_slot.timestamp_ns) ? (now_ns - mod_slot.timestamp_ns) : 0ULL;
            if (age_ns <= config::kModuleIdentityMaxAgeMs * 1'000'000ULL &&
                mod_slot.mode_enum <= GOKAY_MODULE_MODE3) {
                const bool armed_now =
                    cached_motors_.has_value() && cached_motors_->armed != 0U;
                (void)profile_mgr_.select_mode(
                    static_cast<ModuleMode>(mod_slot.mode_enum), armed_now);
            }
        } else if (st == ShmReadStatus::WriterDead) {
            module_id_reader_.close();
        }
    }

    // Optional 0x0D SHM_BATTERY_STATUS consumer (rate-limited open retry)
    try_open_rate_limited(battery_reader_, 8U, shm_cfg_.shm_battery_status, ChannelId::BatteryStatus);
    if (battery_reader_.is_open()) {
        gokay_battery_status_t bat_slot{};
        const ShmReadStatus st = battery_reader_.read(bat_slot, 0ULL, now_ns, true);
        if (st == ShmReadStatus::Ok) {
            cached_battery_ = bat_slot;
            last_battery_rx_ns_ = now_ns;
            has_battery_telemetry_ = true;
            battery_from_shm_ = true;
            const uint64_t slot_age =
                (now_ns > bat_slot.timestamp_ns) ? (now_ns - bat_slot.timestamp_ns) : 0ULL;
            if (bat_slot.valid != 0U && bat_slot.voltage_mv > 0U &&
                slot_age <= cfg_.battery_max_age_ns) {
                battery_valid_ = true;
                battery_stale_ = false;
                const float voltage_v = static_cast<float>(bat_slot.voltage_mv) * 0.001f;
                const float current_a = static_cast<float>(bat_slot.current_ma) * 0.001f;
                const float rem_pct = (bat_slot.remaining_pct <= 100U)
                                          ? static_cast<float>(bat_slot.remaining_pct)
                                          : 100.0f;
                const float pdb_temp_c = static_cast<float>(bat_slot.pdb_temp_cdeg) * 0.01f;
                (void)fault_monitor_.evaluate_battery(voltage_v, current_a, rem_pct, pdb_temp_c);
            } else {
                battery_valid_ = false;
                battery_stale_ = (slot_age > cfg_.battery_max_age_ns);
            }
        } else if (st == ShmReadStatus::WriterDead) {
            cached_battery_.reset();
            battery_reader_.close();
            if (battery_from_shm_) {
                battery_valid_ = false;
                battery_stale_ = true;
            }
        } else if (st == ShmReadStatus::CrcMismatch ||
                   st == ShmReadStatus::InvalidMagic ||
                   st == ShmReadStatus::InvalidSlotSize) {
            cached_battery_.reset();
            if (battery_from_shm_) {
                battery_valid_ = false;
                battery_stale_ = true;
            }
        }
    }

    // Re-evaluate SHM battery staleness even when no new slot arrived this tick
    if (battery_from_shm_) {
        if (!cached_battery_.has_value()) {
            battery_valid_ = false;
            battery_stale_ = true;
        } else {
            const uint64_t rx_age =
                (now_ns > last_battery_rx_ns_) ? (now_ns - last_battery_rx_ns_) : 0ULL;
            const uint64_t slot_age = (now_ns > cached_battery_->timestamp_ns)
                                          ? (now_ns - cached_battery_->timestamp_ns)
                                          : 0ULL;
            if (rx_age > cfg_.battery_max_age_ns || slot_age > cfg_.battery_max_age_ns) {
                battery_stale_ = true;
                battery_valid_ = false;
            } else if (cached_battery_->valid == 0U || cached_battery_->voltage_mv == 0U) {
                battery_valid_ = false;
            }
        }
    }
}

void FlightCore::publish_safety_state(uint64_t now_ns,
                                      const SyncedSensorBundle* bundle,
                                      const FlightCommand& final_cmd,
                                      const SensorHealthSnapshot* health,
                                      bool geofence_ok) noexcept {
    if (!safety_state_writer_.is_open()) {
        return;
    }

    SafetyState st{};
    st.seq = ++safety_state_seq_;
    st.timestamp_ns = now_ns;
    if (bundle != nullptr) {
        st.alt_mm = static_cast<int32_t>(std::llround(bundle->centroid_altitude_agl_m * 1000.0));
        st.vertical_vel_mmps = bundle->radar.vertical_vel_mmps;
        const double roll_deg = static_cast<double>(bundle->motors.roll_cdeg) / 100.0;
        const double pitch_deg = static_cast<double>(bundle->motors.pitch_cdeg) / 100.0;
        st.tilt_cdeg = static_cast<int32_t>(std::llround(std::hypot(roll_deg, pitch_deg) * 100.0));
    }
    st.cmd_vx_mmps = static_cast<int32_t>(std::llround(final_cmd.vx_mps * 1000.0f));
    st.cmd_vy_mmps = static_cast<int32_t>(std::llround(final_cmd.vy_mps * 1000.0f));
    st.cmd_vz_mmps = static_cast<int32_t>(std::llround(final_cmd.vz_mps * 1000.0f));
    st.cmd_yaw_cdps = static_cast<int32_t>(std::llround(final_cmd.yaw_rate_dps * 100.0f));

    uint32_t ok_mask = 0U;
    if (!sensor_loss_failsafe_active_) {
        if (health != nullptr &&
            health->mode != DegradationMode::EmergencyHold &&
            health->mode != DegradationMode::RtlRequired) {
            ok_mask |= GOKAY_PAYLOAD_SAFETY_BIT_SENSOR_HEALTH;
        }
        if (profile_mgr_.active_mode() != ModuleMode::None) {
            ok_mask |= GOKAY_PAYLOAD_SAFETY_BIT_ACTIVE_MODULE;
        }
        if (geofence_ok) {
            ok_mask |= GOKAY_PAYLOAD_SAFETY_BIT_GEOFENCE_OK;
        }
        if (battery_telemetry_ok()) {
            ok_mask |= GOKAY_PAYLOAD_SAFETY_BIT_BATTERY_OK;
        }
    }
    st.payload_safety_ok_mask = ok_mask;
    st.mission_phase = sensor_loss_failsafe_active_
                           ? static_cast<uint8_t>(MissionPhase::EmergencyHold)
                           : final_cmd.mission_phase;
    st.active_module_mode = static_cast<uint8_t>(profile_mgr_.active_mode());
    st.is_armed = (cached_motors_.has_value() && cached_motors_->armed != 0U) ? 1U : 0U;
    st.request_payload_actuate = sensor_loss_failsafe_active_ ? 0U : final_cmd.payload_act_approved;
    st.watchdog_feed_seq = ++watchdog_feed_seq_;
    stamp_slot_crc32(st);

    (void)safety_state_writer_.publish(st);
    last_result_.safety_state = st;
}

void FlightCore::publish_watchdog_keepalive(uint64_t now_ns) {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }
    const SensorHealthSnapshot* health_ptr =
        (!sensor_loss_failsafe_active_ && last_result_.synced_bundle_ok)
            ? &sensor_health_.last_snapshot()
            : nullptr;
    const bool geofence_ok = (!sensor_loss_failsafe_active_ && last_result_.synced_bundle_ok)
                                 ? last_geofence_ok_
                                 : false;
    publish_safety_state(now_ns, nullptr, last_result_.final_cmd, health_ptr, geofence_ok);
}

FlightCoreStepResult FlightCore::step(uint64_t now_ns) {
    if (now_ns == 0ULL) {
        now_ns = monotonic_now_ns();
    }

    poll_shm_inputs(now_ns);

    const bool safetyd_link_ok = !cfg_.require_safetyd_link || (
        cached_safety_status_.has_value() &&
        now_ns >= last_safety_status_rx_ns_ &&
        (now_ns - last_safety_status_rx_ns_) <= cfg_.safety_status_timeout_ns);

    const bool mavlink_link_ok = !cfg_.require_mavlink_link || (
        cached_mavlink_hb_.has_value() &&
        cached_mavlink_hb_->pixhawk_connected != 0U &&
        now_ns >= last_mavlink_hb_rx_ns_ &&
        (now_ns - last_mavlink_hb_rx_ns_) <= cfg_.mavlink_hb_timeout_ns);

    // Non-blocking multi-sensor sync (0x09 Vision missing/stale NEVER blocks!)
    const auto bundle = time_sync_.synchronize_from_latest(
        now_ns,
        cached_vision_,
        cached_gps_,
        cached_radar_,
        cached_motors_,
        cached_lidar_);

    const bool is_armed =
        (cached_motors_.has_value() && cached_motors_->armed != 0U) || mission_inputs_.is_armed;

    const bool safetyd_tripped =
        (!safetyd_link_ok) ||
        (cached_safety_status_.has_value() && cached_safety_status_->watchdog_tripped != 0U);

    std::optional<SensorHealthSnapshot> health_opt;
    bool geofence_ok = false;
    if (bundle.has_value()) {
        consecutive_sensor_loss_ticks_ = 0ULL;
        sensor_loss_failsafe_active_ = false;

        const bool cam_verified =
            mission_inputs_.target_verified ||
            (bundle->vision_available && bundle->vision.target_locked_3f != 0U);
        fault_monitor_.evaluate_bundle(*bundle, cam_verified);
        health_opt = sensor_health_.evaluate(
            *bundle, fault_monitor_.gps_spoof_active(), cam_verified);

        const bool propulsion_loss =
            (health_opt->reason_flags & health_reason::kPropulsionLoss) != 0U;
        const bool battery_critical =
            (fault_monitor_.battery_state() == BatteryHealthState::Critical);

        MissionInputs fsm_in = mission_inputs_;
        fsm_in.is_armed = is_armed;
        fsm_in.watchdog_ok = !safetyd_tripped;
        fsm_in.safetyd_watchdog_tripped = safetyd_tripped;
        fsm_in.propulsion_fault_active = propulsion_loss;
        fsm_in.mavlink_ok = mavlink_link_ok;
        fsm_in.battery_critical = battery_critical;
        fsm_in.sensors_healthy =
            (health_opt->mode != DegradationMode::EmergencyHold) &&
            (health_opt->mode != DegradationMode::RtlRequired) &&
            (!fault_monitor_.gps_fault_active() || fault_monitor_.vision_fallback_active()) &&
            !fault_monitor_.lidar_fault_active();
        const double dist_home = std::hypot(
            bundle->centroid_ned_m.x - mission_inputs_.home_n_m,
            bundle->centroid_ned_m.y - mission_inputs_.home_e_m);
        geofence_ok =
            (dist_home < cfg_.supervisor.max_radius_m) &&
            (bundle->centroid_altitude_agl_m < cfg_.supervisor.max_alt_agl_m);
        fsm_in.geofence_ok = geofence_ok;
        last_geofence_ok_ = geofence_ok;

        (void)mission_fsm_.evaluate_bundle(*bundle, fsm_in);
    } else {
        // Mandatory sensors missing/stale -> immediate SENSOR_LOSS_FAILSAFE (transient unless safetyd tripped)
        ++consecutive_sensor_loss_ticks_;
        sensor_loss_failsafe_active_ = true;
        geofence_ok = false;
        last_geofence_ok_ = false;
        mission_fsm_.reset_emergency_recovery_window();
    }

    arbiter_.set_mission_phase(mission_fsm_.current_phase());
    arbiter_.set_active_module_mode(profile_mgr_.active_mode());
    const ArbiterResult arb = arbiter_.evaluate(now_ns);

    SupervisorInputContext sup_ctx{};
    sup_ctx.bundle = bundle ? &(*bundle) : nullptr;
    sup_ctx.health = health_opt ? &(*health_opt) : nullptr;
    sup_ctx.safetyd_status = cached_safety_status_ ? &(*cached_safety_status_) : nullptr;
    sup_ctx.safetyd_link_ok = safetyd_link_ok;
    sup_ctx.mavlink_connected = mavlink_link_ok;
    sup_ctx.is_armed = is_armed;
    sup_ctx.geofence_ok = geofence_ok;
    sup_ctx.sensor_loss_failsafe = sensor_loss_failsafe_active_;
    sup_ctx.payload_act_requested =
        (!sensor_loss_failsafe_active_) &&
        (arb.payload_act_requested ||
         (mission_fsm_.current_phase() == kPayloadExecutePhase && mission_inputs_.actuation_commanded));
    sup_ctx.requested_actuator_mask =
        (arb.requested_actuator_mask != kActuatorNone)
            ? arb.requested_actuator_mask
            : mission_inputs_.requested_actuator_mask;
    sup_ctx.home_n_m = mission_inputs_.home_n_m;
    sup_ctx.home_e_m = mission_inputs_.home_e_m;
    sup_ctx.now_ns = now_ns;

    const FlightCommand final_cmd = supervisor_.enforce(arb.cmd, sup_ctx);

    if (final_cmd.mission_phase == static_cast<uint8_t>(MissionPhase::EmergencyHold) &&
        mission_fsm_.current_phase() != MissionPhase::EmergencyHold) {
        const EmergencyHoldCause fallback_cause =
            safetyd_tripped ? EmergencyHoldCause::PermanentSafetyDaemon
                            : EmergencyHoldCause::TransientFault;
        (void)mission_fsm_.enter_emergency_hold(fallback_cause, now_ns);
    }

    if (flight_cmd_writer_.is_open()) {
        (void)flight_cmd_writer_.push(final_cmd);
    }

    last_result_.timestamp_ns = now_ns;
    last_result_.synced_bundle_ok = bundle.has_value();
    last_result_.sensor_loss_failsafe = sensor_loss_failsafe_active_;
    last_result_.consecutive_sensor_loss_ticks = consecutive_sensor_loss_ticks_;
    last_result_.supervisor_reason_flags = supervisor_.last_audit().reason_flags;
    last_result_.vision_available = bundle.has_value() && bundle->vision_available;
    last_result_.safetyd_link_ok = safetyd_link_ok;
    last_result_.mavlink_link_ok = mavlink_link_ok;
    last_result_.battery_ok = battery_telemetry_ok();
    last_result_.battery_stale = battery_stale_;
    last_result_.emergency_latched = mission_fsm_.emergency_latched();
    last_result_.emergency_cause = mission_fsm_.emergency_cause();
    last_result_.emergency_recovery_samples = mission_fsm_.emergency_recovery_samples();
    last_result_.phase = mission_fsm_.current_phase();
    last_result_.degradation_mode =
        sensor_loss_failsafe_active_
            ? DegradationMode::EmergencyHold
            : (health_opt ? health_opt->mode : DegradationMode::EmergencyHold);
    last_result_.final_cmd = final_cmd;

    publish_safety_state(now_ns, sup_ctx.bundle, final_cmd, sup_ctx.health, geofence_ok);
    return last_result_;
}

}  // namespace gokay
