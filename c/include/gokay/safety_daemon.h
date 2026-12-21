#ifndef GOKAY_SAFETY_DAEMON_H
#define GOKAY_SAFETY_DAEMON_H

/*
 * GOKAY UAV - Pure C11 Safety Daemon (gokay_safetyd) Interface
 * Zero heap allocation, zero libstdc++, zero libzmq, zero recursion, zero goto.
 * Normative references: docs/SAFETY_C_DAEMON_DESIGN.md, docs/IPC_CONTRACT.md
 */

#include "gokay/mavlink_v2_wire.h"
#include "gokay/shm_abi.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define GOKAY_SAFETYD_DEFAULT_HZ              200U
#define GOKAY_SAFETYD_TIMEOUT_NS              200000000ULL /* 200 ms fixed */
#define GOKAY_SAFETYD_RECOVERY_TICKS          10U          /* 10 x 5ms = 50 ms */
#define GOKAY_SAFETYD_OVERRIDE_RING_CAP       8U
#define GOKAY_SAFETYD_STACK_PREFAULT_BYTES    65536U
#define GOKAY_SAFETYD_DEFAULT_MAX_TAKEOVER_TX 5U

/* Fault flags (bitmask) */
#define GOKAY_FAULT_NONE                      0U
#define GOKAY_FAULT_SAFETY_STATE_MISSING      (1U << 0U)
#define GOKAY_FAULT_SAFETY_STATE_CORRUPT      (1U << 1U)
#define GOKAY_FAULT_SAFETY_STATE_TIMEOUT      (1U << 2U)
#define GOKAY_FAULT_MODE_SWITCH_ARMED         (1U << 3U)
#define GOKAY_FAULT_MAVLINK_HB_TIMEOUT        (1U << 4U)
#define GOKAY_FAULT_WATCHDOG_IO_ERR           (1U << 5U)
#define GOKAY_FAULT_MAVLINK_PID_DEAD          (1U << 6U)
#define GOKAY_FAULT_WATCHDOG_OPEN_ERR         (1U << 7U)
#define GOKAY_FAULT_RT_HARDENING_ERR          (1U << 8U)
#define GOKAY_FAULT_GPIO_IO_ERR               (1U << 9U)

/* Pure C11 zero-allocation physical GPIO safety relay driver interface.
 * When no physical libgpiod/hardware driver is attached (default NULL),
 * gokay_safetyd leaves gpio_hw_attached = 0 and relay_hw_verified = 0 so
 * software interlock state NEVER falsely claims physical relay actuation. */
typedef struct {
    void* user_data;
    int (*init)(void* user_data);
    int (*set_relay)(void* user_data, uint8_t energized);
    int (*read_relay)(void* user_data, uint8_t* out_energized);
    void (*close)(void* user_data);
} gokay_gpio_ops_t;

/* Detailed result flags for RT hardening (Core affinity, SCHED_FIFO, mlockall). */
typedef struct {
    uint8_t affinity_ok;
    uint8_t sched_fifo_ok;
    uint8_t mlock_ok;
    uint8_t stack_prefault_ok;
    int     affinity_errno;
    int     sched_fifo_errno;
    int     mlock_errno;
} gokay_rt_hardening_status_t;

/* Last trip reasons */
#define GOKAY_TRIP_NONE                       0U
#define GOKAY_TRIP_STARTUP_MISSING            1U
#define GOKAY_TRIP_CRC_OR_HEADER              2U
#define GOKAY_TRIP_STATE_TIMEOUT              3U
#define GOKAY_TRIP_WRITER_DEAD                4U
#define GOKAY_TRIP_ARMED_MODE_CHANGE          5U
#define GOKAY_TRIP_MAVLINK_TIMEOUT            6U
#define GOKAY_TRIP_MAVLINK_DEAD               7U

typedef struct {
    char     shm_safety_state[128];
    char     shm_safety_status[128];
    char     shm_emg_override[128];
    char     shm_mavlink_hb[128];
    char     uart_device[256];
    char     watchdog_device[256];
    uint64_t watchdog_timeout_ns;
    uint64_t mavlink_timeout_ns;
    uint64_t startup_grace_ns;
    uint32_t recovery_valid_ticks_req;
    uint32_t loop_hz;
    uint32_t takeover_max_tx_attempts;
    uint8_t  target_sysid;
    uint8_t  target_compid;
    uint8_t  enable_uart_takeover;
    uint8_t  uart_release_after_takeover;
    uint8_t  enable_hw_watchdog;
    uint8_t  allow_sitl_no_hw_watchdog; /* 0=fail-closed if HW WDT open fails, 1=SITL/test opt-out */
    const gokay_gpio_ops_t* gpio_ops;   /* NULL = software-only (gpio_hw_attached=0) */
} gokay_safetyd_config_t;

typedef struct {
    gokay_safetyd_config_t cfg;

    int      fd_state;
    void*    map_state;
    size_t   size_state;
    uint32_t state_reader_idx;

    int      fd_hb;
    void*    map_hb;
    size_t   size_hb;
    uint32_t hb_reader_idx;

    int      fd_status;
    void*    map_status;
    size_t   size_status;
    uint32_t status_writer_idx;

    int      fd_override;
    void*    map_override;
    size_t   size_override;

    int      wdt_fd;
    int      uart_fd;

    uint64_t start_ns;
    uint64_t last_valid_state_ns;
    uint64_t last_state_seq;
    uint64_t last_valid_hb_ns;
    uint64_t last_hb_seq;

    uint64_t status_seq;
    uint64_t override_seq;
    uint64_t daemon_alive_seq;
    uint64_t tick_count;
    uint64_t watchdog_feed_count;

    uint32_t known_mavlink_pid;
    uint32_t fault_flags;
    uint32_t latched_fault_flags;
    uint32_t last_trip_reason;
    uint32_t recovery_valid_ticks;
    uint32_t override_cooldown_ticks;
    uint32_t uart_tx_cooldown_ticks;
    uint32_t uart_frames_sent;
    uint32_t sigkill_count;
    uint32_t sigkill_target_pid;
    uint32_t takeover_tx_attempts;
    uint32_t takeover_last_autopilot_mode;

    uint8_t  seen_state_ever;
    uint8_t  seen_hb_ever;
    uint8_t  watchdog_tripped;
    uint8_t  interlock_state;
    uint8_t  relay_gpio_state;       /* Software commanded relay state: 0=LOW(SAFE), 1=HIGH(ACTIVE) */
    uint8_t  relay_cmd_state;        /* Explicit alias of software commanded relay state */
    uint8_t  gpio_hw_attached;       /* 1 ONLY when physical GPIO driver initialized; 0 by default */
    uint8_t  relay_hw_verified;      /* 1 ONLY when HW GPIO write+readback verified; 0 if unattached */
    uint8_t  relay_hw_actual_state;  /* Last readback from physical GPIO driver (0 if unattached) */
    uint8_t  hw_watchdog_active;     /* 1 ONLY when wdt_fd >= 0; 0 otherwise */
    uint8_t  uart_owner_state;
    uint8_t  armed_mode_latched;
    uint8_t  armed_latched_mode;
    uint8_t  sigkill_sent;
    uint8_t  uart_takeover_done;
    uint8_t  takeover_loiter_confirmed;
    uint8_t  takeover_pilot_override;
    uint8_t  takeover_complete;
    uint8_t  takeover_seen_autopilot_hb;
    uint8_t  mav_tx_seq;
    uint8_t  last_override_pushed;

    gokay_gpio_ops_t              gpio_ops;
    gokay_rt_hardening_status_t   rt_status;
    gokay_safety_state_t          last_state;
    gokay_mavlink_hb_t            last_hb;
    gokay_mavlink_parser_t        uart_rx_parser;
} gokay_safetyd_ctx_t;

void gokay_safetyd_default_config(gokay_safetyd_config_t* cfg);
uint64_t gokay_safetyd_monotonic_now_ns(void);
void gokay_safetyd_sleep_until_ns(uint64_t target_ns);

/**
 * Apply Core affinity (default Core 3), SCHED_FIFO priority (default 80),
 * mlockall(MCL_CURRENT | MCL_FUTURE), and 64 KB stack pre-faulting.
 * Populates out_status with individual step outcomes and returns 0 ONLY if
 * all requested RT hardening operations succeeded; returns -1 on any failure.
 */
int gokay_safetyd_apply_rt_hardening_ex(int core_id,
                                        int fifo_prio,
                                        gokay_rt_hardening_status_t* out_status);

/**
 * Legacy wrapper returning 0 ONLY if all requested RT hardening steps succeeded
 * (non-zero on failure) and reporting mlockall outcome via out_mlock_ok.
 */
int gokay_safetyd_apply_rt_hardening(int core_id, int fifo_prio, int* out_mlock_ok);

/**
 * Records RT hardening outcome on ctx; latches GOKAY_FAULT_RT_HARDENING_ERR if
 * any requested step failed.
 */
void gokay_safetyd_record_rt_status(gokay_safetyd_ctx_t* ctx,
                                    const gokay_rt_hardening_status_t* status);

/** Strict payload safety bitmask validation using GOKAY_PAYLOAD_SAFETY_* constants. */
int gokay_safetyd_is_payload_mask_valid(uint32_t mask);

int gokay_safetyd_init(gokay_safetyd_ctx_t* ctx, const gokay_safetyd_config_t* cfg);
void gokay_safetyd_step(gokay_safetyd_ctx_t* ctx, uint64_t now_ns);
void gokay_safetyd_shutdown(gokay_safetyd_ctx_t* ctx, int unlink_owned_shm);

#ifdef __cplusplus
}
#endif

#endif /* GOKAY_SAFETY_DAEMON_H */
