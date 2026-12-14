#pragma once

#include "gokay/types.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifndef GOKAY_HAS_SQLITE3
#define GOKAY_HAS_SQLITE3 0
#endif

struct sqlite3;

namespace gokay {

struct BlackboxConfig {
    std::string db_path{};
    std::size_t max_non_critical_queue{2048U};
    std::size_t max_critical_queue{2048U};
    std::size_t batch_size{64U};
    uint32_t flush_interval_ms{50U};
    uint32_t slow_disk_inject_delay_ms{0U};
};

struct BlackboxStats {
    uint64_t written_rows{0ULL};
    uint64_t dropped_non_critical{0ULL};
    uint64_t dropped_critical{0ULL};
    uint64_t sqlite_errors{0ULL};
    std::size_t non_critical_depth{0U};
    std::size_t critical_depth{0U};
};

struct BlackboxRawEvent {
    double timestamp_ms{0.0};
    double wall_ms{0.0};
    std::string topic{};
    std::string payload_json{};
};

struct BlackboxSyncedBundle {
    uint64_t bundle_id{0ULL};
    double sync_timestamp_ms{0.0};
    double centroid_north_m{0.0};
    double centroid_east_m{0.0};
    double centroid_alt_agl_m{0.0};
    double battery_voltage_v{0.0};
    double battery_current_a{0.0};
    double obstacle_dist_m{999.0};
    double max_time_skew_ms{0.0};
    bool target_detected{false};
};

struct BlackboxFinalCommand {
    double timestamp_ms{0.0};
    std::string mission_phase{};
    std::string dominant_source{};
    double vx_mps{0.0};
    double vy_mps{0.0};
    double vz_mps{0.0};
    double yaw_rate_dps{0.0};
    bool payload_actuate_approved{false};
    bool watchdog_tripped{false};
};

struct BlackboxBatteryTelemetry {
    double timestamp_ms{0.0};
    double voltage_v{0.0};
    double total_current_a{0.0};
    double remaining_pct{100.0};
    double pdb_temp_c{25.0};
};

struct BlackboxSafetyEvent {
    double timestamp_ms{0.0};
    std::string severity{"INFO"};
    std::string event_code{};
    std::string description{};
};

struct BlackboxSystemHealth {
    double timestamp_ms{0.0};
    std::string platform_tag{"RPi4"};
    bool is_raspberry_pi{false};
    std::string rate_mode{"FLIGHT_50HZ"};
    double achieved_sensor_hz{0.0};
    double achieved_motor_hz{0.0};
    double cpu_process_pct{0.0};
    double cpu_temp_c{0.0};
    double ram_rss_mb{0.0};
    double e2e_cmd_avg_ms{0.0};
    double e2e_cmd_p95_ms{0.0};
    double e2e_cmd_max_ms{0.0};
};

struct BlackboxDecisionAudit {
    double timestamp_ms{0.0};
    std::string mission_phase{};
    std::string dominant_source{};
    double raw_vx_mps{0.0};
    double raw_vy_mps{0.0};
    double raw_vz_mps{0.0};
    double final_vx_mps{0.0};
    double final_vy_mps{0.0};
    double final_vz_mps{0.0};
    bool payload_actuate_approved{false};
    std::string safety_action{"ALLOW"};
    std::string reason_codes_json{"[]"};
    double altitude_agl_m{0.0};
    double north_m{0.0};
    double east_m{0.0};
    double obstacle_dist_m{999.0};
    double battery_v{0.0};
};

/**
 * Core 0 C++20 Asynchronous WAL-Mode SQLite3 Blackbox Logger (Issue #14).
 * Uses bounded priority-separated queues so slow SD cards drop non-critical high-rate
 * telemetry while preserving critical safety_events and decision_audit rows and
 * keeping process RSS strictly bounded.
 */
class BlackboxSqliteLogger {
public:
    BlackboxSqliteLogger() = default;
    ~BlackboxSqliteLogger();

    BlackboxSqliteLogger(const BlackboxSqliteLogger&) = delete;
    BlackboxSqliteLogger& operator=(const BlackboxSqliteLogger&) = delete;

    [[nodiscard]] static constexpr bool is_sqlite3_enabled() noexcept {
        return (GOKAY_HAS_SQLITE3 != 0);
    }

    bool start(const BlackboxConfig& cfg);
    void stop() noexcept;
    bool flush(uint32_t timeout_ms = 3000U);

    bool enqueue_raw_event(BlackboxRawEvent ev);
    bool enqueue_synced_bundle(BlackboxSyncedBundle b);
    bool enqueue_final_command(BlackboxFinalCommand cmd);
    bool enqueue_battery_telemetry(BlackboxBatteryTelemetry bat);
    bool enqueue_safety_event(BlackboxSafetyEvent ev);
    bool enqueue_system_health(BlackboxSystemHealth health);
    bool enqueue_decision_audit(BlackboxDecisionAudit audit);

    [[nodiscard]] BlackboxStats stats() const noexcept;
    [[nodiscard]] bool is_running() const noexcept {
        return running_.load(std::memory_order_acquire);
    }

private:
    enum class RecordKind : uint8_t {
        RawEvent = 0,
        SyncedBundle = 1,
        FinalCommand = 2,
        BatteryTelemetry = 3,
        SafetyEvent = 4,
        SystemHealth = 5,
        DecisionAudit = 6,
    };

    struct RecordItem {
        RecordKind kind{RecordKind::RawEvent};
        BlackboxRawEvent raw{};
        BlackboxSyncedBundle bundle{};
        BlackboxFinalCommand cmd{};
        BlackboxBatteryTelemetry bat{};
        BlackboxSafetyEvent safety{};
        BlackboxSystemHealth health{};
        BlackboxDecisionAudit audit{};
    };

    bool enqueue_item(RecordItem item, bool critical);
    bool init_schema();
    void writer_loop();
    bool write_batch(const std::vector<RecordItem>& batch);

    BlackboxConfig cfg_{};
    sqlite3* db_{nullptr};
    std::atomic<bool> running_{false};
    std::thread writer_thread_;

    mutable std::mutex mtx_;
    std::condition_variable cv_;
    std::deque<RecordItem> critical_q_;
    std::deque<RecordItem> non_critical_q_;

    std::atomic<uint64_t> written_rows_{0ULL};
    std::atomic<uint64_t> dropped_non_critical_{0ULL};
    std::atomic<uint64_t> dropped_critical_{0ULL};
    std::atomic<uint64_t> sqlite_errors_{0ULL};
    std::atomic<bool> inflight_batch_{false};
};

}  // namespace gokay
