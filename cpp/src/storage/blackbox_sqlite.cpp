#include "gokay/blackbox_sqlite.hpp"

#include <chrono>
#include <vector>

#if GOKAY_HAS_SQLITE3
#include <sqlite3.h>
#endif

namespace gokay {

BlackboxSqliteLogger::~BlackboxSqliteLogger() {
    stop();
}

bool BlackboxSqliteLogger::start(const BlackboxConfig& cfg) {
    if (running_.load(std::memory_order_acquire)) {
        return false;
    }
    cfg_ = cfg;
    if (cfg_.batch_size == 0U) {
        cfg_.batch_size = 64U;
    }
    if (cfg_.max_non_critical_queue == 0U) {
        cfg_.max_non_critical_queue = 256U;
    }
    if (cfg_.max_critical_queue == 0U) {
        cfg_.max_critical_queue = 256U;
    }

#if GOKAY_HAS_SQLITE3
    if (cfg_.db_path.empty()) {
        return false;
    }
    const int rc = sqlite3_open_v2(
        cfg_.db_path.c_str(),
        &db_,
        SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE | SQLITE_OPEN_FULLMUTEX,
        nullptr);
    if (rc != SQLITE_OK || db_ == nullptr) {
        if (db_ != nullptr) {
            sqlite3_close(db_);
            db_ = nullptr;
        }
        return false;
    }

    char* err_msg = nullptr;
    const char* pragmas =
        "PRAGMA journal_mode=WAL;"
        "PRAGMA synchronous=NORMAL;"
        "PRAGMA temp_store=MEMORY;"
        "PRAGMA busy_timeout=1000;";
    if (sqlite3_exec(db_, pragmas, nullptr, nullptr, &err_msg) != SQLITE_OK) {
        if (err_msg != nullptr) {
            sqlite3_free(err_msg);
        }
        sqlite3_close(db_);
        db_ = nullptr;
        return false;
    }

    if (!init_schema()) {
        sqlite3_close(db_);
        db_ = nullptr;
        return false;
    }
#else
    return false;
#endif

    {
        std::lock_guard<std::mutex> lk(mtx_);
        critical_q_.clear();
        non_critical_q_.clear();
    }
    written_rows_.store(0ULL, std::memory_order_relaxed);
    dropped_non_critical_.store(0ULL, std::memory_order_relaxed);
    dropped_critical_.store(0ULL, std::memory_order_relaxed);
    sqlite_errors_.store(0ULL, std::memory_order_relaxed);
    inflight_batch_.store(false, std::memory_order_relaxed);

    running_.store(true, std::memory_order_release);
    writer_thread_ = std::thread([this]() { writer_loop(); });
    return true;
}

bool BlackboxSqliteLogger::init_schema() {
#if GOKAY_HAS_SQLITE3
    const char* ddl =
        "CREATE TABLE IF NOT EXISTS raw_events ("
        "id INTEGER PRIMARY KEY AUTOINCREMENT,"
        "timestamp_ms REAL NOT NULL,"
        "wall_ms REAL,"
        "topic TEXT NOT NULL,"
        "payload_json TEXT NOT NULL);"
        "CREATE TABLE IF NOT EXISTS synced_bundles ("
        "bundle_id INTEGER PRIMARY KEY,"
        "sync_timestamp_ms REAL NOT NULL,"
        "centroid_north_m REAL,"
        "centroid_east_m REAL,"
        "centroid_altitude_agl_m REAL,"
        "battery_voltage_v REAL,"
        "battery_current_a REAL,"
        "obstacle_dist_m REAL,"
        "max_time_skew_ms REAL,"
        "target_detected INTEGER);"
        "CREATE TABLE IF NOT EXISTS final_commands ("
        "id INTEGER PRIMARY KEY AUTOINCREMENT,"
        "timestamp_ms REAL NOT NULL,"
        "mission_phase TEXT,"
        "dominant_source TEXT,"
        "vx_mps REAL,"
        "vy_mps REAL,"
        "vz_mps REAL,"
        "yaw_rate_dps REAL,"
        "payload_actuate_approved INTEGER,"
        "watchdog_tripped INTEGER);"
        "CREATE TABLE IF NOT EXISTS battery_telemetry ("
        "id INTEGER PRIMARY KEY AUTOINCREMENT,"
        "timestamp_ms REAL NOT NULL,"
        "voltage_v REAL,"
        "total_current_a REAL,"
        "remaining_pct REAL,"
        "pdb_temp_c REAL);"
        "CREATE TABLE IF NOT EXISTS safety_events ("
        "id INTEGER PRIMARY KEY AUTOINCREMENT,"
        "timestamp_ms REAL NOT NULL,"
        "severity TEXT,"
        "event_code TEXT,"
        "description TEXT);"
        "CREATE TABLE IF NOT EXISTS system_health ("
        "id INTEGER PRIMARY KEY AUTOINCREMENT,"
        "timestamp_ms REAL NOT NULL,"
        "platform_tag TEXT,"
        "is_raspberry_pi INTEGER,"
        "rate_mode TEXT,"
        "achieved_sensor_hz REAL,"
        "achieved_motor_hz REAL,"
        "cpu_process_pct REAL,"
        "cpu_temp_c REAL,"
        "ram_rss_mb REAL,"
        "e2e_cmd_avg_ms REAL,"
        "e2e_cmd_p95_ms REAL,"
        "e2e_cmd_max_ms REAL);"
        "CREATE TABLE IF NOT EXISTS decision_audit ("
        "id INTEGER PRIMARY KEY AUTOINCREMENT,"
        "timestamp_ms REAL NOT NULL,"
        "mission_phase TEXT,"
        "dominant_source TEXT,"
        "raw_vx_mps REAL,"
        "raw_vy_mps REAL,"
        "raw_vz_mps REAL,"
        "final_vx_mps REAL,"
        "final_vy_mps REAL,"
        "final_vz_mps REAL,"
        "payload_actuate_approved INTEGER,"
        "safety_action TEXT,"
        "reason_codes_json TEXT,"
        "altitude_agl_m REAL,"
        "north_m REAL,"
        "east_m REAL,"
        "obstacle_dist_m REAL,"
        "battery_v REAL);";

    char* err_msg = nullptr;
    if (sqlite3_exec(db_, ddl, nullptr, nullptr, &err_msg) != SQLITE_OK) {
        if (err_msg != nullptr) {
            sqlite3_free(err_msg);
        }
        return false;
    }
    return true;
#else
    return false;
#endif
}

void BlackboxSqliteLogger::stop() noexcept {
    if (running_.exchange(false, std::memory_order_acq_rel)) {
        cv_.notify_all();
        if (writer_thread_.joinable()) {
            writer_thread_.join();
        }
    }
#if GOKAY_HAS_SQLITE3
    if (db_ != nullptr) {
        sqlite3_wal_checkpoint_v2(db_, nullptr, SQLITE_CHECKPOINT_TRUNCATE, nullptr, nullptr);
        sqlite3_close(db_);
        db_ = nullptr;
    }
#endif
}

bool BlackboxSqliteLogger::flush(uint32_t timeout_ms) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (true) {
        {
            std::lock_guard<std::mutex> lk(mtx_);
            if ((critical_q_.empty() && non_critical_q_.empty() &&
                 !inflight_batch_.load(std::memory_order_acquire)) ||
                !running_.load(std::memory_order_acquire)) {
                return true;
            }
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

bool BlackboxSqliteLogger::enqueue_item(RecordItem item, bool critical) {
    if (!running_.load(std::memory_order_acquire)) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lk(mtx_);
        if (critical) {
            if (critical_q_.size() >= cfg_.max_critical_queue) {
                dropped_critical_.fetch_add(1ULL, std::memory_order_relaxed);
                return false;
            }
            critical_q_.push_back(std::move(item));
        } else {
            if (non_critical_q_.size() >= cfg_.max_non_critical_queue) {
                dropped_non_critical_.fetch_add(1ULL, std::memory_order_relaxed);
                return false;
            }
            non_critical_q_.push_back(std::move(item));
        }
    }
    cv_.notify_one();
    return true;
}

bool BlackboxSqliteLogger::enqueue_raw_event(BlackboxRawEvent ev) {
    RecordItem item{};
    item.kind = RecordKind::RawEvent;
    item.raw = std::move(ev);
    return enqueue_item(std::move(item), false);
}

bool BlackboxSqliteLogger::enqueue_synced_bundle(BlackboxSyncedBundle b) {
    RecordItem item{};
    item.kind = RecordKind::SyncedBundle;
    item.bundle = std::move(b);
    return enqueue_item(std::move(item), false);
}

bool BlackboxSqliteLogger::enqueue_final_command(BlackboxFinalCommand cmd) {
    RecordItem item{};
    item.kind = RecordKind::FinalCommand;
    item.cmd = std::move(cmd);
    return enqueue_item(std::move(item), true);
}

bool BlackboxSqliteLogger::enqueue_battery_telemetry(BlackboxBatteryTelemetry bat) {
    RecordItem item{};
    item.kind = RecordKind::BatteryTelemetry;
    item.bat = std::move(bat);
    return enqueue_item(std::move(item), false);
}

bool BlackboxSqliteLogger::enqueue_safety_event(BlackboxSafetyEvent ev) {
    RecordItem item{};
    item.kind = RecordKind::SafetyEvent;
    item.safety = std::move(ev);
    return enqueue_item(std::move(item), true);
}

bool BlackboxSqliteLogger::enqueue_system_health(BlackboxSystemHealth health) {
    RecordItem item{};
    item.kind = RecordKind::SystemHealth;
    item.health = std::move(health);
    return enqueue_item(std::move(item), false);
}

bool BlackboxSqliteLogger::enqueue_decision_audit(BlackboxDecisionAudit audit) {
    RecordItem item{};
    item.kind = RecordKind::DecisionAudit;
    item.audit = std::move(audit);
    return enqueue_item(std::move(item), true);
}

void BlackboxSqliteLogger::writer_loop() {
    std::vector<RecordItem> batch;
    batch.reserve(cfg_.batch_size);

    while (true) {
        batch.clear();
        {
            std::unique_lock<std::mutex> lk(mtx_);
            cv_.wait(lk, [&]() {
                return !critical_q_.empty() || !non_critical_q_.empty() ||
                       !running_.load(std::memory_order_acquire);
            });

            if (critical_q_.empty() && non_critical_q_.empty() &&
                !running_.load(std::memory_order_acquire)) {
                break;
            }

            // Drain critical events first, then bounded non-critical telemetry
            while (!critical_q_.empty() && batch.size() < cfg_.batch_size) {
                batch.push_back(std::move(critical_q_.front()));
                critical_q_.pop_front();
            }
            while (!non_critical_q_.empty() && batch.size() < cfg_.batch_size) {
                batch.push_back(std::move(non_critical_q_.front()));
                non_critical_q_.pop_front();
            }
            if (!batch.empty()) {
                inflight_batch_.store(true, std::memory_order_release);
            }
        }

        if (!batch.empty()) {
            if (cfg_.slow_disk_inject_delay_ms > 0U) {
                std::this_thread::sleep_for(
                    std::chrono::milliseconds(cfg_.slow_disk_inject_delay_ms));
            }
            (void)write_batch(batch);
            inflight_batch_.store(false, std::memory_order_release);
        }
    }
}

bool BlackboxSqliteLogger::write_batch(const std::vector<RecordItem>& batch) {
#if GOKAY_HAS_SQLITE3
    if (db_ == nullptr || batch.empty()) {
        return false;
    }

    char* err_msg = nullptr;
    if (sqlite3_exec(db_, "BEGIN IMMEDIATE;", nullptr, nullptr, &err_msg) != SQLITE_OK) {
        if (err_msg != nullptr) {
            sqlite3_free(err_msg);
        }
        sqlite_errors_.fetch_add(1ULL, std::memory_order_relaxed);
        return false;
    }

    auto bind_text = [](sqlite3_stmt* s, int idx, const std::string& str) {
        sqlite3_bind_text(s, idx, str.c_str(), static_cast<int>(str.size()), SQLITE_TRANSIENT);
    };

    sqlite3_stmt* stmt_raw = nullptr;
    sqlite3_stmt* stmt_bundle = nullptr;
    sqlite3_stmt* stmt_cmd = nullptr;
    sqlite3_stmt* stmt_bat = nullptr;
    sqlite3_stmt* stmt_safety = nullptr;
    sqlite3_stmt* stmt_health = nullptr;
    sqlite3_stmt* stmt_audit = nullptr;

    uint64_t ok_rows = 0ULL;

    for (const auto& item : batch) {
        int rc = SQLITE_OK;
        switch (item.kind) {
            case RecordKind::RawEvent: {
                if (stmt_raw == nullptr) {
                    sqlite3_prepare_v2(
                        db_,
                        "INSERT INTO raw_events (timestamp_ms, wall_ms, topic, payload_json) "
                        "VALUES (?, ?, ?, ?);",
                        -1, &stmt_raw, nullptr);
                }
                if (stmt_raw != nullptr) {
                    sqlite3_reset(stmt_raw);
                    sqlite3_bind_double(stmt_raw, 1, item.raw.timestamp_ms);
                    sqlite3_bind_double(stmt_raw, 2, item.raw.wall_ms);
                    bind_text(stmt_raw, 3, item.raw.topic);
                    bind_text(stmt_raw, 4, item.raw.payload_json);
                    rc = sqlite3_step(stmt_raw);
                }
                break;
            }
            case RecordKind::SyncedBundle: {
                if (stmt_bundle == nullptr) {
                    sqlite3_prepare_v2(
                        db_,
                        "INSERT OR REPLACE INTO synced_bundles ("
                        "bundle_id, sync_timestamp_ms, centroid_north_m, centroid_east_m, "
                        "centroid_altitude_agl_m, battery_voltage_v, battery_current_a, "
                        "obstacle_dist_m, max_time_skew_ms, target_detected) "
                        "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?);",
                        -1, &stmt_bundle, nullptr);
                }
                if (stmt_bundle != nullptr) {
                    sqlite3_reset(stmt_bundle);
                    sqlite3_bind_int64(stmt_bundle, 1, static_cast<sqlite3_int64>(item.bundle.bundle_id));
                    sqlite3_bind_double(stmt_bundle, 2, item.bundle.sync_timestamp_ms);
                    sqlite3_bind_double(stmt_bundle, 3, item.bundle.centroid_north_m);
                    sqlite3_bind_double(stmt_bundle, 4, item.bundle.centroid_east_m);
                    sqlite3_bind_double(stmt_bundle, 5, item.bundle.centroid_alt_agl_m);
                    sqlite3_bind_double(stmt_bundle, 6, item.bundle.battery_voltage_v);
                    sqlite3_bind_double(stmt_bundle, 7, item.bundle.battery_current_a);
                    sqlite3_bind_double(stmt_bundle, 8, item.bundle.obstacle_dist_m);
                    sqlite3_bind_double(stmt_bundle, 9, item.bundle.max_time_skew_ms);
                    sqlite3_bind_int(stmt_bundle, 10, item.bundle.target_detected ? 1 : 0);
                    rc = sqlite3_step(stmt_bundle);
                }
                break;
            }
            case RecordKind::FinalCommand: {
                if (stmt_cmd == nullptr) {
                    sqlite3_prepare_v2(
                        db_,
                        "INSERT INTO final_commands ("
                        "timestamp_ms, mission_phase, dominant_source, vx_mps, vy_mps, "
                        "vz_mps, yaw_rate_dps, payload_actuate_approved, watchdog_tripped) "
                        "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?);",
                        -1, &stmt_cmd, nullptr);
                }
                if (stmt_cmd != nullptr) {
                    sqlite3_reset(stmt_cmd);
                    sqlite3_bind_double(stmt_cmd, 1, item.cmd.timestamp_ms);
                    bind_text(stmt_cmd, 2, item.cmd.mission_phase);
                    bind_text(stmt_cmd, 3, item.cmd.dominant_source);
                    sqlite3_bind_double(stmt_cmd, 4, item.cmd.vx_mps);
                    sqlite3_bind_double(stmt_cmd, 5, item.cmd.vy_mps);
                    sqlite3_bind_double(stmt_cmd, 6, item.cmd.vz_mps);
                    sqlite3_bind_double(stmt_cmd, 7, item.cmd.yaw_rate_dps);
                    sqlite3_bind_int(stmt_cmd, 8, item.cmd.payload_actuate_approved ? 1 : 0);
                    sqlite3_bind_int(stmt_cmd, 9, item.cmd.watchdog_tripped ? 1 : 0);
                    rc = sqlite3_step(stmt_cmd);
                }
                break;
            }
            case RecordKind::BatteryTelemetry: {
                if (stmt_bat == nullptr) {
                    sqlite3_prepare_v2(
                        db_,
                        "INSERT INTO battery_telemetry ("
                        "timestamp_ms, voltage_v, total_current_a, remaining_pct, pdb_temp_c) "
                        "VALUES (?, ?, ?, ?, ?);",
                        -1, &stmt_bat, nullptr);
                }
                if (stmt_bat != nullptr) {
                    sqlite3_reset(stmt_bat);
                    sqlite3_bind_double(stmt_bat, 1, item.bat.timestamp_ms);
                    sqlite3_bind_double(stmt_bat, 2, item.bat.voltage_v);
                    sqlite3_bind_double(stmt_bat, 3, item.bat.total_current_a);
                    sqlite3_bind_double(stmt_bat, 4, item.bat.remaining_pct);
                    sqlite3_bind_double(stmt_bat, 5, item.bat.pdb_temp_c);
                    rc = sqlite3_step(stmt_bat);
                }
                break;
            }
            case RecordKind::SafetyEvent: {
                if (stmt_safety == nullptr) {
                    sqlite3_prepare_v2(
                        db_,
                        "INSERT INTO safety_events ("
                        "timestamp_ms, severity, event_code, description) "
                        "VALUES (?, ?, ?, ?);",
                        -1, &stmt_safety, nullptr);
                }
                if (stmt_safety != nullptr) {
                    sqlite3_reset(stmt_safety);
                    sqlite3_bind_double(stmt_safety, 1, item.safety.timestamp_ms);
                    bind_text(stmt_safety, 2, item.safety.severity);
                    bind_text(stmt_safety, 3, item.safety.event_code);
                    bind_text(stmt_safety, 4, item.safety.description);
                    rc = sqlite3_step(stmt_safety);
                }
                break;
            }
            case RecordKind::SystemHealth: {
                if (stmt_health == nullptr) {
                    sqlite3_prepare_v2(
                        db_,
                        "INSERT INTO system_health ("
                        "timestamp_ms, platform_tag, is_raspberry_pi, rate_mode, "
                        "achieved_sensor_hz, achieved_motor_hz, cpu_process_pct, "
                        "cpu_temp_c, ram_rss_mb, e2e_cmd_avg_ms, e2e_cmd_p95_ms, e2e_cmd_max_ms) "
                        "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?);",
                        -1, &stmt_health, nullptr);
                }
                if (stmt_health != nullptr) {
                    sqlite3_reset(stmt_health);
                    sqlite3_bind_double(stmt_health, 1, item.health.timestamp_ms);
                    bind_text(stmt_health, 2, item.health.platform_tag);
                    sqlite3_bind_int(stmt_health, 3, item.health.is_raspberry_pi ? 1 : 0);
                    bind_text(stmt_health, 4, item.health.rate_mode);
                    sqlite3_bind_double(stmt_health, 5, item.health.achieved_sensor_hz);
                    sqlite3_bind_double(stmt_health, 6, item.health.achieved_motor_hz);
                    sqlite3_bind_double(stmt_health, 7, item.health.cpu_process_pct);
                    sqlite3_bind_double(stmt_health, 8, item.health.cpu_temp_c);
                    sqlite3_bind_double(stmt_health, 9, item.health.ram_rss_mb);
                    sqlite3_bind_double(stmt_health, 10, item.health.e2e_cmd_avg_ms);
                    sqlite3_bind_double(stmt_health, 11, item.health.e2e_cmd_p95_ms);
                    sqlite3_bind_double(stmt_health, 12, item.health.e2e_cmd_max_ms);
                    rc = sqlite3_step(stmt_health);
                }
                break;
            }
            case RecordKind::DecisionAudit: {
                if (stmt_audit == nullptr) {
                    sqlite3_prepare_v2(
                        db_,
                        "INSERT INTO decision_audit ("
                        "timestamp_ms, mission_phase, dominant_source, raw_vx_mps, raw_vy_mps, "
                        "raw_vz_mps, final_vx_mps, final_vy_mps, final_vz_mps, "
                        "payload_actuate_approved, safety_action, reason_codes_json, "
                        "altitude_agl_m, north_m, east_m, obstacle_dist_m, battery_v) "
                        "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?);",
                        -1, &stmt_audit, nullptr);
                }
                if (stmt_audit != nullptr) {
                    sqlite3_reset(stmt_audit);
                    sqlite3_bind_double(stmt_audit, 1, item.audit.timestamp_ms);
                    bind_text(stmt_audit, 2, item.audit.mission_phase);
                    bind_text(stmt_audit, 3, item.audit.dominant_source);
                    sqlite3_bind_double(stmt_audit, 4, item.audit.raw_vx_mps);
                    sqlite3_bind_double(stmt_audit, 5, item.audit.raw_vy_mps);
                    sqlite3_bind_double(stmt_audit, 6, item.audit.raw_vz_mps);
                    sqlite3_bind_double(stmt_audit, 7, item.audit.final_vx_mps);
                    sqlite3_bind_double(stmt_audit, 8, item.audit.final_vy_mps);
                    sqlite3_bind_double(stmt_audit, 9, item.audit.final_vz_mps);
                    sqlite3_bind_int(stmt_audit, 10, item.audit.payload_actuate_approved ? 1 : 0);
                    bind_text(stmt_audit, 11, item.audit.safety_action);
                    bind_text(stmt_audit, 12, item.audit.reason_codes_json);
                    sqlite3_bind_double(stmt_audit, 13, item.audit.altitude_agl_m);
                    sqlite3_bind_double(stmt_audit, 14, item.audit.north_m);
                    sqlite3_bind_double(stmt_audit, 15, item.audit.east_m);
                    sqlite3_bind_double(stmt_audit, 16, item.audit.obstacle_dist_m);
                    sqlite3_bind_double(stmt_audit, 17, item.audit.battery_v);
                    rc = sqlite3_step(stmt_audit);
                }
                break;
            }
        }

        if (rc == SQLITE_DONE) {
            ++ok_rows;
        } else {
            sqlite_errors_.fetch_add(1ULL, std::memory_order_relaxed);
        }
    }

    if (stmt_raw != nullptr) sqlite3_finalize(stmt_raw);
    if (stmt_bundle != nullptr) sqlite3_finalize(stmt_bundle);
    if (stmt_cmd != nullptr) sqlite3_finalize(stmt_cmd);
    if (stmt_bat != nullptr) sqlite3_finalize(stmt_bat);
    if (stmt_safety != nullptr) sqlite3_finalize(stmt_safety);
    if (stmt_health != nullptr) sqlite3_finalize(stmt_health);
    if (stmt_audit != nullptr) sqlite3_finalize(stmt_audit);

    if (sqlite3_exec(db_, "COMMIT;", nullptr, nullptr, &err_msg) != SQLITE_OK) {
        if (err_msg != nullptr) {
            sqlite3_free(err_msg);
        }
        sqlite_errors_.fetch_add(1ULL, std::memory_order_relaxed);
        return false;
    }

    written_rows_.fetch_add(ok_rows, std::memory_order_relaxed);
    return true;
#else
    (void)batch;
    return false;
#endif
}

BlackboxStats BlackboxSqliteLogger::stats() const noexcept {
    BlackboxStats s{};
    s.written_rows = written_rows_.load(std::memory_order_relaxed);
    s.dropped_non_critical = dropped_non_critical_.load(std::memory_order_relaxed);
    s.dropped_critical = dropped_critical_.load(std::memory_order_relaxed);
    s.sqlite_errors = sqlite_errors_.load(std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lk(mtx_);
        s.non_critical_depth = non_critical_q_.size();
        s.critical_depth = critical_q_.size();
    }
    return s;
}

}  // namespace gokay
