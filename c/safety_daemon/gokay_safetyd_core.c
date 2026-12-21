#define _GNU_SOURCE

#include "gokay/safety_daemon.h"
#include "gokay/mavlink_v2_wire.h"
#include "gokay/shm_atomic_ops.h"

#include <errno.h>
#include <fcntl.h>
#include <sched.h>
#include <signal.h>
#include <string.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#ifdef __linux__
#include <linux/watchdog.h>
#endif

/* ============================================================================
 * 1. Bounded Low-Level Helpers (Zero Heap / Pure C11 / No Recursion / No goto)
 * ============================================================================ */

static void safe_copy_str(char* dst, size_t dst_cap, const char* src) {
    if (dst == NULL || dst_cap == 0U) {
        return;
    }
    if (src == NULL) {
        dst[0] = '\0';
        return;
    }
    size_t i = 0U;
    while (i + 1U < dst_cap && src[i] != '\0') {
        dst[i] = src[i];
        ++i;
    }
    dst[i] = '\0';
}

static void zero_and_prefault_bytes(void* ptr, size_t byte_len) {
    if (ptr == NULL || byte_len == 0U) {
        return;
    }
    volatile uint8_t* p = (volatile uint8_t*)ptr;
    for (size_t i = 0U; i < byte_len; ++i) {
        p[i] = 0U;
    }
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static void prefault_stack_64kb(void) {
    volatile uint8_t stack_scratch[GOKAY_SAFETYD_STACK_PREFAULT_BYTES];
    for (size_t i = 0U; i < sizeof(stack_scratch); i += 4096U) {
        stack_scratch[i] = 0U;
    }
    stack_scratch[sizeof(stack_scratch) - 1U] = 0U;
}

static int is_pid_dead(uint32_t pid) {
    if (pid <= 1U) {
        return 0;
    }
    if (kill((pid_t)pid, 0) == -1 && errno == ESRCH) {
        return 1;
    }
    return 0;
}

static uint32_t triple_crc_offset(void) {
    return (uint32_t)offsetof(gokay_safety_state_t, crc32);
}

static int verify_slot64_crc32(const void* slot_ptr) {
    const uint32_t payload_bytes = triple_crc_offset();
    const uint32_t expected = gokay_crc32_ieee(slot_ptr, payload_bytes);
    uint32_t actual = 0U;
    memcpy(&actual, (const uint8_t*)slot_ptr + payload_bytes, sizeof(actual));
    return actual == expected ? 1 : 0;
}

static void stamp_slot64_crc32(void* slot_ptr) {
    const uint32_t payload_bytes = triple_crc_offset();
    const uint32_t crc = gokay_crc32_ieee(slot_ptr, payload_bytes);
    memcpy((uint8_t*)slot_ptr + payload_bytes, &crc, sizeof(crc));
}

static int shm_open_create_rw(const char* name, size_t byte_len, void** out_ptr) {
    int fd = shm_open(name, O_CREAT | O_RDWR | O_CLOEXEC, 0660);
    if (fd < 0) {
        return -1;
    }
    if (ftruncate(fd, (off_t)byte_len) != 0) {
        close(fd);
        return -1;
    }
    void* ptr = mmap(NULL, byte_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (ptr == MAP_FAILED) {
        close(fd);
        return -1;
    }
    zero_and_prefault_bytes(ptr, byte_len);
    *out_ptr = ptr;
    return fd;
}

static int shm_open_existing_rw(const char* name, size_t min_bytes, void** out_ptr) {
    int fd = shm_open(name, O_RDWR | O_CLOEXEC, 0660);
    if (fd < 0) {
        return -1;
    }
    struct stat st;
    if (fstat(fd, &st) != 0 || (size_t)st.st_size < min_bytes) {
        close(fd);
        return -1;
    }
    void* ptr = mmap(NULL, min_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (ptr == MAP_FAILED) {
        close(fd);
        return -1;
    }
    *out_ptr = ptr;
    return fd;
}

static void close_shm_mapping(int* fd, void** ptr, size_t byte_len,
                              const char* unlink_name) {
    if (*ptr != NULL && byte_len > 0U) {
        munmap(*ptr, byte_len);
    }
    *ptr = NULL;
    if (*fd >= 0) {
        close(*fd);
        *fd = -1;
    }
    if (unlink_name != NULL && unlink_name[0] != '\0') {
        shm_unlink(unlink_name);
    }
}

static int write_all_nonblocking(int fd, const uint8_t* data, size_t len) {
    size_t written = 0U;
    for (uint32_t attempt = 0U; attempt < 8U && written < len; ++attempt) {
        ssize_t n = write(fd, data + written, len - written);
        if (n > 0) {
            written += (size_t)n;
        } else if (n == -1 && errno == EINTR) {
            continue;
        } else if (n == -1 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            struct timespec ts;
            ts.tv_sec = 0;
            ts.tv_nsec = 200000L; /* 200 us bounded wait (max 8 x 200 us = 1.6 ms) */
            nanosleep(&ts, NULL);
        } else {
            return -1;
        }
    }
    return written == len ? 0 : -1;
}

static void apply_relay_output(gokay_safetyd_ctx_t* ctx, uint8_t desired_energized) {
    const uint8_t cmd = (desired_energized != 0U) ? 1U : 0U;
    ctx->relay_cmd_state = cmd;
    ctx->relay_gpio_state = cmd;

    if (ctx->gpio_hw_attached == 0U || ctx->gpio_ops.set_relay == NULL) {
        /* No physical GPIO driver attached: NEVER falsely claim HW actuation */
        ctx->relay_hw_verified = 0U;
        ctx->relay_hw_actual_state = 0U;
        return;
    }

    if (ctx->gpio_ops.set_relay(ctx->gpio_ops.user_data, cmd) != 0) {
        ctx->fault_flags |= GOKAY_FAULT_GPIO_IO_ERR;
        ctx->relay_hw_verified = 0U;
        return;
    }

    if (ctx->gpio_ops.read_relay != NULL) {
        uint8_t actual = 0U;
        if (ctx->gpio_ops.read_relay(ctx->gpio_ops.user_data, &actual) == 0) {
            ctx->relay_hw_actual_state = (actual != 0U) ? 1U : 0U;
            ctx->relay_hw_verified = (ctx->relay_hw_actual_state == cmd) ? 1U : 0U;
            if (ctx->relay_hw_verified == 0U) {
                ctx->fault_flags |= GOKAY_FAULT_GPIO_IO_ERR;
            }
        } else {
            ctx->relay_hw_verified = 0U;
            ctx->fault_flags |= GOKAY_FAULT_GPIO_IO_ERR;
        }
    } else {
        /* Write-only backend without readback cannot claim verified HW state */
        ctx->relay_hw_actual_state = cmd;
        ctx->relay_hw_verified = 0U;
    }
}

static void feed_hw_watchdog(gokay_safetyd_ctx_t* ctx) {
    if (ctx->wdt_fd < 0) {
        return;
    }
#ifdef WDIOC_KEEPALIVE
    int dummy = 0;
    if (ioctl(ctx->wdt_fd, WDIOC_KEEPALIVE, &dummy) == 0) {
        ctx->watchdog_feed_count++;
        return;
    }
#endif
    {
        const uint8_t ping = 0U;
        if (write(ctx->wdt_fd, &ping, 1U) == 1) {
            ctx->watchdog_feed_count++;
        } else if (errno != EAGAIN && errno != EWOULDBLOCK) {
            ctx->fault_flags |= GOKAY_FAULT_WATCHDOG_IO_ERR;
        }
    }
}

static int acquire_and_configure_uart(const char* dev_path) {
    if (dev_path == NULL || dev_path[0] == '\0') {
        return -1;
    }
    int fd = open(dev_path, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
        return -1;
    }
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) {
        close(fd);
        return -1;
    }
#ifdef TIOCEXCL
    if (ioctl(fd, TIOCEXCL) != 0 && errno != ENOTTY && errno != EINVAL) {
        flock(fd, LOCK_UN);
        close(fd);
        return -1;
    }
#endif
    {
        struct termios tio;
        if (tcgetattr(fd, &tio) == 0) {
            tio.c_iflag &= ~(unsigned)(IGNBRK | BRKINT | PARMRK | ISTRIP |
                                       INLCR | IGNCR | ICRNL | IXON);
            tio.c_oflag &= ~(unsigned)OPOST;
            tio.c_lflag &= ~(unsigned)(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
            tio.c_cflag &= ~(unsigned)(CSIZE | PARENB);
            tio.c_cflag |= (CS8 | CREAD | CLOCAL);
#ifdef B921600
            cfsetispeed(&tio, B921600);
            cfsetospeed(&tio, B921600);
#endif
            (void)tcsetattr(fd, TCSANOW, &tio);
        }
    }
    return fd;
}

static void release_uart(gokay_safetyd_ctx_t* ctx) {
    if (ctx == NULL) {
        return;
    }
    if (ctx->uart_fd >= 0) {
#ifdef TIOCNXCL
        (void)ioctl(ctx->uart_fd, TIOCNXCL);
#endif
        (void)flock(ctx->uart_fd, LOCK_UN);
        close(ctx->uart_fd);
        ctx->uart_fd = -1;
    }
    ctx->uart_owner_state = GOKAY_UART_OWNER_MAVLINK;
}

static void reset_takeover_state(gokay_safetyd_ctx_t* ctx) {
    if (ctx == NULL) {
        return;
    }
    ctx->sigkill_sent = 0U;
    ctx->sigkill_target_pid = 0U;
    ctx->uart_takeover_done = 0U;
    ctx->uart_tx_cooldown_ticks = 0U;
    ctx->takeover_tx_attempts = 0U;
    ctx->takeover_loiter_confirmed = 0U;
    ctx->takeover_pilot_override = 0U;
    ctx->takeover_complete = 0U;
    ctx->takeover_seen_autopilot_hb = 0U;
    ctx->takeover_last_autopilot_mode = 0U;
    gokay_mavlink_parser_init(&ctx->uart_rx_parser);
}

static void poll_uart_autopilot_heartbeat(gokay_safetyd_ctx_t* ctx) {
    if (ctx == NULL || ctx->uart_fd < 0) {
        return;
    }
    uint8_t rx_buf[256];
    const ssize_t n = read(ctx->uart_fd, rx_buf, sizeof(rx_buf));
    if (n <= 0) {
        return;
    }
    for (ssize_t i = 0; i < n; ++i) {
        gokay_mavlink_msg_t msg;
        if (gokay_mavlink_parse_byte(&ctx->uart_rx_parser, rx_buf[i], &msg) == 0) {
            continue;
        }
        if (msg.sysid != ctx->cfg.target_sysid ||
            msg.compid != ctx->cfg.target_compid) {
            continue;
        }
        gokay_mav_heartbeat_t hb;
        if (gokay_mavlink_decode_heartbeat(&msg, &hb) == 0) {
            continue;
        }
        if (hb.autopilot == GOKAY_MAV_AUTOPILOT_INVALID ||
            hb.type == GOKAY_MAV_TYPE_GCS) {
            continue;
        }
        if (hb.custom_mode == GOKAY_COPTER_MODE_LOITER) {
            ctx->takeover_loiter_confirmed = 1U;
            ctx->takeover_complete = 1U;
        } else if (ctx->takeover_loiter_confirmed != 0U ||
                   (ctx->takeover_seen_autopilot_hb != 0U &&
                    hb.custom_mode != ctx->takeover_last_autopilot_mode)) {
            ctx->takeover_pilot_override = 1U;
            ctx->takeover_complete = 1U;
        }
        ctx->takeover_seen_autopilot_hb = 1U;
        ctx->takeover_last_autopilot_mode = hb.custom_mode;
    }
}

static void push_emergency_override(gokay_safetyd_ctx_t* ctx,
                                    uint64_t now_ns,
                                    uint32_t reason_code) {
    if (ctx->map_override == NULL) {
        return;
    }
    uint8_t* base = (uint8_t*)ctx->map_override;
    gokay_shm_ring_hdr_t* hdr = (gokay_shm_ring_hdr_t*)base;
    gokay_emg_override_t* slots =
        (gokay_emg_override_t*)(base + sizeof(gokay_shm_ring_hdr_t));

    uint32_t slot_idx = 0U;
    uint32_t next_write_idx = 0U;
    if (gokay_ring_writer_reserve(hdr, &slot_idx, &next_write_idx) == 0) {
        gokay_ring_writer_record_drop(hdr);
        return;
    }

    gokay_emg_override_t msg;
    memset(&msg, 0, sizeof(msg));
    msg.seq = ++ctx->override_seq;
    msg.timestamp_ns = now_ns;
    msg.reason_code = reason_code;
    msg.override_active = 1U;
    msg.target_mav_mode = GOKAY_COPTER_MODE_LOITER;
    msg.payload_lock_cmd = 1U;
    stamp_slot64_crc32(&msg);

    slots[slot_idx] = msg;
    gokay_ring_writer_commit(hdr, next_write_idx);
}

static void publish_safety_status(gokay_safetyd_ctx_t* ctx, uint64_t now_ns) {
    if (ctx->map_status == NULL) {
        return;
    }
    uint8_t* base = (uint8_t*)ctx->map_status;
    gokay_shm_triple_hdr_t* hdr = (gokay_shm_triple_hdr_t*)base;
    gokay_safety_status_t* slots =
        (gokay_safety_status_t*)(base + sizeof(gokay_shm_triple_hdr_t));

    gokay_safety_status_t st;
    memset(&st, 0, sizeof(st));
    st.seq = ++ctx->status_seq;
    st.timestamp_ns = now_ns;
    st.daemon_alive_seq = ++ctx->daemon_alive_seq;
    st.daemon_pid = (uint32_t)getpid();
    st.fault_flags = ctx->fault_flags;
    st.last_trip_reason = ctx->last_trip_reason;
    st.watchdog_tripped = ctx->watchdog_tripped;
    st.interlock_state = ctx->interlock_state;
    st.relay_gpio_state = ctx->relay_gpio_state;
    st.uart_owner_state = ctx->uart_owner_state;
    stamp_slot64_crc32(&st);

    slots[ctx->status_writer_idx] = st;
    (void)gokay_triple_writer_publish(hdr, &ctx->status_writer_idx);
}

/* ============================================================================
 * 2. Public C11 API
 * ============================================================================ */

void gokay_safetyd_default_config(gokay_safetyd_config_t* cfg) {
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    safe_copy_str(cfg->shm_safety_state, sizeof(cfg->shm_safety_state), "/gokay_safety_state");
    safe_copy_str(cfg->shm_safety_status, sizeof(cfg->shm_safety_status), "/gokay_safety_status");
    safe_copy_str(cfg->shm_emg_override, sizeof(cfg->shm_emg_override), "/gokay_emg_override");
    safe_copy_str(cfg->shm_mavlink_hb, sizeof(cfg->shm_mavlink_hb), "/gokay_mavlink_hb");
    safe_copy_str(cfg->uart_device, sizeof(cfg->uart_device), "/dev/ttyAMA0");
    safe_copy_str(cfg->watchdog_device, sizeof(cfg->watchdog_device), "/dev/watchdog");
    cfg->watchdog_timeout_ns = GOKAY_SAFETYD_TIMEOUT_NS;
    cfg->mavlink_timeout_ns = GOKAY_SAFETYD_TIMEOUT_NS;
    cfg->startup_grace_ns = GOKAY_SAFETYD_TIMEOUT_NS;
    cfg->recovery_valid_ticks_req = GOKAY_SAFETYD_RECOVERY_TICKS;
    cfg->loop_hz = GOKAY_SAFETYD_DEFAULT_HZ;
    cfg->takeover_max_tx_attempts = GOKAY_SAFETYD_DEFAULT_MAX_TAKEOVER_TX;
    cfg->target_sysid = 1U;
    cfg->target_compid = 1U;
    cfg->enable_uart_takeover = 1U;
    cfg->uart_release_after_takeover = 1U;
    cfg->enable_hw_watchdog = 1U;
    cfg->allow_sitl_no_hw_watchdog = 0U;
    cfg->gpio_ops = NULL;
}

uint64_t gokay_safetyd_monotonic_now_ns(void) {
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC_RAW, &ts) == 0) {
        return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
    }
    if (clock_gettime(CLOCK_MONOTONIC, &ts) == 0) {
        return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
    }
    return 0ULL;
}

void gokay_safetyd_sleep_until_ns(uint64_t target_ns) {
    for (uint32_t iter = 0U; iter < 64U; ++iter) {
        const uint64_t now = gokay_safetyd_monotonic_now_ns();
        if (now >= target_ns) {
            return;
        }
        const uint64_t rem = target_ns - now;
        struct timespec req;
        req.tv_sec = (time_t)(rem / 1000000000ULL);
        req.tv_nsec = (long)(rem % 1000000000ULL);
        const int rc = clock_nanosleep(CLOCK_MONOTONIC, 0, &req, NULL);
        if (rc == 0 && gokay_safetyd_monotonic_now_ns() >= target_ns) {
            return;
        }
        if (rc != 0 && rc != EINTR) {
            return;
        }
    }
}

int gokay_safetyd_is_payload_mask_valid(uint32_t mask) {
    return ((mask & GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK) == GOKAY_PAYLOAD_SAFETY_REQUIRED_MASK) &&
           ((mask & ~GOKAY_PAYLOAD_SAFETY_VALID_MASK) == 0U);
}

int gokay_safetyd_apply_rt_hardening_ex(int core_id,
                                        int fifo_prio,
                                        gokay_rt_hardening_status_t* out_status) {
    gokay_rt_hardening_status_t st;
    memset(&st, 0, sizeof(st));
    int rc = 0;

    if (mlockall(MCL_CURRENT | MCL_FUTURE) == 0) {
        st.mlock_ok = 1U;
    } else {
        st.mlock_ok = 0U;
        st.mlock_errno = errno;
        rc = -1;
    }

    prefault_stack_64kb();
    st.stack_prefault_ok = 1U;

    if (core_id >= 0) {
        if (core_id >= (int)CPU_SETSIZE) {
            st.affinity_ok = 0U;
            st.affinity_errno = EINVAL;
            rc = -1;
        } else {
            cpu_set_t set;
            CPU_ZERO(&set);
            CPU_SET(core_id, &set);
            if (sched_setaffinity(0, sizeof(set), &set) == 0) {
                st.affinity_ok = 1U;
            } else {
                st.affinity_ok = 0U;
                st.affinity_errno = errno;
                rc = -1;
            }
        }
    } else {
        st.affinity_ok = 1U;
    }

    if (fifo_prio > 0) {
        struct sched_param sp;
        memset(&sp, 0, sizeof(sp));
        sp.sched_priority = fifo_prio;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) == 0) {
            st.sched_fifo_ok = 1U;
        } else {
            st.sched_fifo_ok = 0U;
            st.sched_fifo_errno = errno;
            rc = -1;
        }
    } else {
        st.sched_fifo_ok = 1U;
    }

    if (out_status != NULL) {
        *out_status = st;
    }
    return rc;
}

int gokay_safetyd_apply_rt_hardening(int core_id, int fifo_prio, int* out_mlock_ok) {
    gokay_rt_hardening_status_t st;
    const int rc = gokay_safetyd_apply_rt_hardening_ex(core_id, fifo_prio, &st);
    if (out_mlock_ok != NULL) {
        *out_mlock_ok = (int)st.mlock_ok;
    }
    return rc;
}

void gokay_safetyd_record_rt_status(gokay_safetyd_ctx_t* ctx,
                                    const gokay_rt_hardening_status_t* status) {
    if (ctx == NULL || status == NULL) {
        return;
    }
    ctx->rt_status = *status;
    if (status->mlock_ok == 0U ||
        status->affinity_ok == 0U ||
        status->sched_fifo_ok == 0U) {
        ctx->latched_fault_flags |= GOKAY_FAULT_RT_HARDENING_ERR;
        ctx->fault_flags |= GOKAY_FAULT_RT_HARDENING_ERR;
    }
}

int gokay_safetyd_init(gokay_safetyd_ctx_t* ctx, const gokay_safetyd_config_t* cfg) {
    if (ctx == NULL) {
        return -1;
    }
    memset(ctx, 0, sizeof(*ctx));
    if (cfg != NULL) {
        ctx->cfg = *cfg;
    } else {
        gokay_safetyd_default_config(&ctx->cfg);
    }
    if (ctx->cfg.recovery_valid_ticks_req == 0U) {
        ctx->cfg.recovery_valid_ticks_req = GOKAY_SAFETYD_RECOVERY_TICKS;
    }
    if (ctx->cfg.watchdog_timeout_ns == 0ULL) {
        ctx->cfg.watchdog_timeout_ns = GOKAY_SAFETYD_TIMEOUT_NS;
    }
    if (ctx->cfg.mavlink_timeout_ns == 0ULL) {
        ctx->cfg.mavlink_timeout_ns = GOKAY_SAFETYD_TIMEOUT_NS;
    }
    if (ctx->cfg.takeover_max_tx_attempts == 0U) {
        ctx->cfg.takeover_max_tx_attempts = GOKAY_SAFETYD_DEFAULT_MAX_TAKEOVER_TX;
    }

    ctx->fd_state = -1;
    ctx->fd_hb = -1;
    ctx->fd_status = -1;
    ctx->fd_override = -1;
    ctx->wdt_fd = -1;
    ctx->uart_fd = -1;

    ctx->state_reader_idx = 2U;
    ctx->hb_reader_idx = 2U;
    ctx->status_writer_idx = 1U;
    ctx->interlock_state = GOKAY_INTERLOCK_LOCKED;
    ctx->relay_gpio_state = 0U;
    ctx->relay_cmd_state = 0U;
    ctx->gpio_hw_attached = 0U;
    ctx->relay_hw_verified = 0U;
    ctx->relay_hw_actual_state = 0U;
    ctx->hw_watchdog_active = 0U;
    ctx->uart_owner_state = GOKAY_UART_OWNER_MAVLINK;
    gokay_mavlink_parser_init(&ctx->uart_rx_parser);

    /* Attach optional physical GPIO safety output backend (zero malloc) */
    if (ctx->cfg.gpio_ops != NULL && ctx->cfg.gpio_ops->set_relay != NULL) {
        ctx->gpio_ops = *ctx->cfg.gpio_ops;
        if (ctx->gpio_ops.init == NULL || ctx->gpio_ops.init(ctx->gpio_ops.user_data) == 0) {
            ctx->gpio_hw_attached = 1U;
            apply_relay_output(ctx, 0U);
        } else {
            ctx->gpio_hw_attached = 0U;
            ctx->relay_hw_verified = 0U;
            ctx->latched_fault_flags |= GOKAY_FAULT_GPIO_IO_ERR;
            ctx->fault_flags |= GOKAY_FAULT_GPIO_IO_ERR;
        }
    }

    const size_t triple_bytes =
        sizeof(gokay_shm_triple_hdr_t) +
        GOKAY_TRIPLE_SLOT_COUNT * sizeof(gokay_safety_state_t);
    const size_t ring_bytes =
        sizeof(gokay_shm_ring_hdr_t) +
        GOKAY_SAFETYD_OVERRIDE_RING_CAP * sizeof(gokay_emg_override_t);

    ctx->size_state = triple_bytes;
    ctx->size_hb = triple_bytes;
    ctx->size_status = triple_bytes;
    ctx->size_override = ring_bytes;

    ctx->fd_status = shm_open_create_rw(ctx->cfg.shm_safety_status,
                                        ctx->size_status,
                                        &ctx->map_status);
    if (ctx->fd_status < 0) {
        return -1;
    }

    ctx->fd_override = shm_open_create_rw(ctx->cfg.shm_emg_override,
                                          ctx->size_override,
                                          &ctx->map_override);
    if (ctx->fd_override < 0) {
        gokay_safetyd_shutdown(ctx, 1);
        return -1;
    }

    const uint64_t now_ns = gokay_safetyd_monotonic_now_ns();
    ctx->start_ns = now_ns;

    gokay_triple_hdr_init((gokay_shm_triple_hdr_t*)ctx->map_status,
                          GOKAY_CH_SAFETY_STATUS,
                          (uint32_t)sizeof(gokay_safety_status_t),
                          (uint32_t)getpid(),
                          now_ns);

    gokay_ring_hdr_init((gokay_shm_ring_hdr_t*)ctx->map_override,
                        GOKAY_CH_EMERGENCY_OVERRIDE,
                        (uint32_t)sizeof(gokay_emg_override_t),
                        GOKAY_SAFETYD_OVERRIDE_RING_CAP,
                        (uint32_t)getpid(),
                        0U,
                        now_ns);

    /* Non-fatal: writers (flight_core, pixhawk_mavlink) may start after safetyd */
    if (ctx->cfg.shm_safety_state[0] != '\0') {
        ctx->fd_state = shm_open_existing_rw(ctx->cfg.shm_safety_state,
                                             ctx->size_state,
                                             &ctx->map_state);
    }
    if (ctx->cfg.shm_mavlink_hb[0] != '\0') {
        ctx->fd_hb = shm_open_existing_rw(ctx->cfg.shm_mavlink_hb,
                                          ctx->size_hb,
                                          &ctx->map_hb);
    }

    if (ctx->cfg.enable_hw_watchdog != 0U) {
        if (ctx->cfg.watchdog_device[0] != '\0') {
            ctx->wdt_fd = open(ctx->cfg.watchdog_device, O_WRONLY | O_NONBLOCK | O_CLOEXEC);
        }
        if (ctx->wdt_fd >= 0) {
            ctx->hw_watchdog_active = 1U;
        } else {
            ctx->hw_watchdog_active = 0U;
            ctx->latched_fault_flags |= GOKAY_FAULT_WATCHDOG_OPEN_ERR;
            ctx->fault_flags |= GOKAY_FAULT_WATCHDOG_OPEN_ERR;
            if (ctx->cfg.allow_sitl_no_hw_watchdog == 0U) {
                publish_safety_status(ctx, now_ns);
                gokay_safetyd_shutdown(ctx, 1);
                return -1;
            }
        }
    } else {
        ctx->hw_watchdog_active = 0U;
    }

    publish_safety_status(ctx, now_ns);
    return 0;
}

static void process_mavlink_hb_channel(gokay_safetyd_ctx_t* ctx,
                                       uint64_t now_ns,
                                       int* out_hb_fault,
                                       int* out_hb_pid_dead,
                                       int* out_hb_corrupt) {
    *out_hb_fault = 0;
    *out_hb_pid_dead = 0;
    *out_hb_corrupt = 0;

    if (ctx->map_hb == NULL && ctx->cfg.shm_mavlink_hb[0] != '\0') {
        ctx->fd_hb = shm_open_existing_rw(ctx->cfg.shm_mavlink_hb,
                                          ctx->size_hb,
                                          &ctx->map_hb);
        ctx->hb_reader_idx = 2U;
    }

    if (ctx->map_hb != NULL) {
        uint8_t* base = (uint8_t*)ctx->map_hb;
        gokay_shm_triple_hdr_t* hdr = (gokay_shm_triple_hdr_t*)base;
        const gokay_mavlink_hb_t* slots =
            (const gokay_mavlink_hb_t*)(base + sizeof(gokay_shm_triple_hdr_t));

        if (hdr->magic != GOKAY_SHM_MAGIC ||
            hdr->schema_version != GOKAY_SHM_SCHEMA_VERSION ||
            hdr->slot_size != (uint32_t)sizeof(gokay_mavlink_hb_t) ||
            hdr->channel_id != GOKAY_CH_MAVLINK_HEARTBEAT) {
            *out_hb_corrupt = 1;
            *out_hb_fault = 1;
            return;
        }

        if (hdr->writer_pid > 1U) {
            if (ctx->known_mavlink_pid == 0U) {
                ctx->known_mavlink_pid = hdr->writer_pid;
            }
            if (is_pid_dead(hdr->writer_pid)) {
                *out_hb_pid_dead = 1;
                *out_hb_fault = 1;
                close_shm_mapping(&ctx->fd_hb, &ctx->map_hb, ctx->size_hb, NULL);
                return;
            }
        }

        if (gokay_triple_reader_acquire(hdr, &ctx->hb_reader_idx) != 0) {
            gokay_mavlink_hb_t cand = slots[ctx->hb_reader_idx];
            if (verify_slot64_crc32(&cand) == 0) {
                *out_hb_corrupt = 1;
                *out_hb_fault = 1;
                return;
            }
            const uint32_t cand_pid =
                (cand.mavlink_pid > 1U) ? cand.mavlink_pid : hdr->writer_pid;
            int new_bridge_pid = 0;
            if (cand_pid > 1U &&
                ctx->known_mavlink_pid != 0U &&
                cand_pid != ctx->known_mavlink_pid &&
                is_pid_dead(cand_pid) == 0) {
                ctx->known_mavlink_pid = cand_pid;
                ctx->last_hb_seq = 0U;
                reset_takeover_state(ctx);
                if (ctx->uart_fd >= 0) {
                    release_uart(ctx);
                }
                new_bridge_pid = 1;
            }
            if (!ctx->seen_hb_ever || new_bridge_pid != 0 || cand.seq > ctx->last_hb_seq) {
                ctx->last_hb = cand;
                ctx->last_hb_seq = cand.seq;
                ctx->seen_hb_ever = 1U;
                if (cand_pid > 1U && ctx->known_mavlink_pid == 0U) {
                    ctx->known_mavlink_pid = cand_pid;
                }
                const uint64_t age_ns =
                    (now_ns > cand.timestamp_ns) ? (now_ns - cand.timestamp_ns) : 0ULL;
                if (age_ns <= ctx->cfg.mavlink_timeout_ns) {
                    ctx->last_valid_hb_ns = now_ns;
                }
            }
        }
    }

    if (ctx->seen_hb_ever != 0U) {
        const uint64_t age_since_valid =
            (now_ns > ctx->last_valid_hb_ns) ? (now_ns - ctx->last_valid_hb_ns) : 0ULL;
        const uint64_t slot_age =
            (now_ns > ctx->last_hb.timestamp_ns) ? (now_ns - ctx->last_hb.timestamp_ns) : 0ULL;
        if (age_since_valid > ctx->cfg.mavlink_timeout_ns ||
            slot_age > ctx->cfg.mavlink_timeout_ns) {
            *out_hb_fault = 1;
        }
        if (ctx->known_mavlink_pid > 1U && is_pid_dead(ctx->known_mavlink_pid)) {
            *out_hb_pid_dead = 1;
            *out_hb_fault = 1;
        }
    } else if (ctx->cfg.enable_uart_takeover != 0U &&
               now_ns > ctx->start_ns &&
               (now_ns - ctx->start_ns) > ctx->cfg.startup_grace_ns) {
        *out_hb_fault = 1;
    }
}

static void process_safety_state_channel(gokay_safetyd_ctx_t* ctx,
                                         uint64_t now_ns,
                                         int* out_state_corrupt,
                                         int* out_state_pid_dead,
                                         int* out_state_timeout,
                                         int* out_state_missing) {
    *out_state_corrupt = 0;
    *out_state_pid_dead = 0;
    *out_state_timeout = 0;
    *out_state_missing = 0;

    if (ctx->map_state == NULL && ctx->cfg.shm_safety_state[0] != '\0') {
        ctx->fd_state = shm_open_existing_rw(ctx->cfg.shm_safety_state,
                                             ctx->size_state,
                                             &ctx->map_state);
        ctx->state_reader_idx = 2U;
    }

    if (ctx->map_state == NULL) {
        if (ctx->seen_state_ever != 0U) {
            const uint64_t age =
                (now_ns > ctx->last_valid_state_ns) ? (now_ns - ctx->last_valid_state_ns) : 0ULL;
            if (age > ctx->cfg.watchdog_timeout_ns) {
                *out_state_timeout = 1;
            }
        } else if (now_ns > ctx->start_ns &&
                   (now_ns - ctx->start_ns) > ctx->cfg.startup_grace_ns) {
            *out_state_missing = 1;
        }
        return;
    }

    {
        uint8_t* base = (uint8_t*)ctx->map_state;
        gokay_shm_triple_hdr_t* hdr = (gokay_shm_triple_hdr_t*)base;
        const gokay_safety_state_t* slots =
            (const gokay_safety_state_t*)(base + sizeof(gokay_shm_triple_hdr_t));

        if (hdr->magic != GOKAY_SHM_MAGIC ||
            hdr->schema_version != GOKAY_SHM_SCHEMA_VERSION ||
            hdr->slot_size != (uint32_t)sizeof(gokay_safety_state_t) ||
            hdr->channel_id != GOKAY_CH_SAFETY_STATE) {
            *out_state_corrupt = 1;
            return;
        }

        if (hdr->writer_pid > 1U && is_pid_dead(hdr->writer_pid)) {
            *out_state_pid_dead = 1;
            close_shm_mapping(&ctx->fd_state, &ctx->map_state, ctx->size_state, NULL);
            return;
        }

        if (gokay_triple_reader_acquire(hdr, &ctx->state_reader_idx) != 0) {
            gokay_safety_state_t cand = slots[ctx->state_reader_idx];
            if (verify_slot64_crc32(&cand) == 0) {
                *out_state_corrupt = 1;
                return;
            }
            if (!ctx->seen_state_ever || cand.seq > ctx->last_state_seq) {
                ctx->last_state = cand;
                ctx->last_state_seq = cand.seq;
                ctx->seen_state_ever = 1U;
                const uint64_t age_ns =
                    (now_ns > cand.timestamp_ns) ? (now_ns - cand.timestamp_ns) : 0ULL;
                if (age_ns <= ctx->cfg.watchdog_timeout_ns) {
                    ctx->last_valid_state_ns = now_ns;
                }
            }
        }
    }

    if (ctx->seen_state_ever != 0U) {
        const uint64_t age_valid =
            (now_ns > ctx->last_valid_state_ns) ? (now_ns - ctx->last_valid_state_ns) : 0ULL;
        const uint64_t slot_age =
            (now_ns > ctx->last_state.timestamp_ns) ? (now_ns - ctx->last_state.timestamp_ns) : 0ULL;
        if (age_valid > ctx->cfg.watchdog_timeout_ns ||
            slot_age > ctx->cfg.watchdog_timeout_ns) {
            *out_state_timeout = 1;
        }
    } else if (now_ns > ctx->start_ns &&
               (now_ns - ctx->start_ns) > ctx->cfg.startup_grace_ns) {
        *out_state_missing = 1;
    }
}

static void handle_uart_case_b_takeover(gokay_safetyd_ctx_t* ctx, int hb_pid_dead) {
    /* 1. Hardware safety lock first (mandatory prior to SIGKILL / UART write) */
    ctx->interlock_state = GOKAY_INTERLOCK_LOCKED;
    apply_relay_output(ctx, 0U);

    /* 2. Terminate frozen mavlink process and confirm ESRCH before opening UART */
    int process_confirmed_gone = (ctx->known_mavlink_pid <= 1U) ? 1 : hb_pid_dead;
    if (ctx->known_mavlink_pid > 1U && process_confirmed_gone == 0) {
        if (ctx->sigkill_sent == 0U || ctx->sigkill_target_pid != ctx->known_mavlink_pid) {
            (void)kill((pid_t)ctx->known_mavlink_pid, SIGKILL);
            ctx->sigkill_sent = 1U;
            ctx->sigkill_target_pid = ctx->known_mavlink_pid;
            ctx->sigkill_count++;
            for (uint32_t i = 0U; i < 5U; ++i) {
                if (is_pid_dead(ctx->known_mavlink_pid) != 0) {
                    process_confirmed_gone = 1;
                    break;
                }
                struct timespec ts;
                ts.tv_sec = 0;
                ts.tv_nsec = 100000L; /* 100 us (max 5 x 100 us = 0.5 ms) */
                nanosleep(&ts, NULL);
            }
        } else {
            /* Subsequent ticks: single non-blocking poll, zero sleep */
            if (is_pid_dead(ctx->known_mavlink_pid) != 0) {
                process_confirmed_gone = 1;
            }
        }
    }

    if (process_confirmed_gone == 0 || ctx->cfg.uart_device[0] == '\0') {
        return;
    }

    if (ctx->takeover_complete != 0U) {
        if (ctx->uart_fd >= 0) {
            poll_uart_autopilot_heartbeat(ctx);
            if (ctx->cfg.uart_release_after_takeover != 0U) {
                release_uart(ctx);
            }
        }
        return;
    }

    if (ctx->uart_fd < 0) {
        ctx->uart_fd = acquire_and_configure_uart(ctx->cfg.uart_device);
    }
    if (ctx->uart_fd < 0) {
        return;
    }

    ctx->uart_owner_state = GOKAY_UART_OWNER_SAFETYD;
    poll_uart_autopilot_heartbeat(ctx);

    if (ctx->takeover_complete == 0U &&
        ctx->takeover_tx_attempts < ctx->cfg.takeover_max_tx_attempts &&
        (ctx->uart_takeover_done == 0U || ctx->uart_tx_cooldown_ticks == 0U)) {
        uint8_t frame[GOKAY_MAV_MAX_FRAME_LEN];
        const uint8_t confirmation =
            (ctx->takeover_tx_attempts < 255U) ? (uint8_t)ctx->takeover_tx_attempts : 255U;
        const size_t flen = gokay_mavlink_encode_do_set_mode(
            frame,
            sizeof(frame),
            254U, /* Companion safety daemon sysid */
            191U, /* MAV_COMP_ID_ONBOARD_COMPUTER2 */
            ctx->mav_tx_seq++,
            ctx->cfg.target_sysid,
            ctx->cfg.target_compid,
            confirmation,
            GOKAY_COPTER_MODE_LOITER);
        if (flen > 0U) {
            ctx->takeover_tx_attempts++;
            ctx->uart_tx_cooldown_ticks = 40U; /* 200 ms re-transmit interval */
            if (write_all_nonblocking(ctx->uart_fd, frame, flen) == 0) {
                ctx->uart_frames_sent++;
                ctx->uart_takeover_done = 1U;
            }
        }
    } else if (ctx->takeover_complete == 0U &&
               ctx->takeover_tx_attempts >= ctx->cfg.takeover_max_tx_attempts &&
               ctx->uart_tx_cooldown_ticks == 0U) {
        ctx->takeover_complete = 1U;
    }

    if (ctx->takeover_complete != 0U && ctx->cfg.uart_release_after_takeover != 0U) {
        release_uart(ctx);
    }
}

void gokay_safetyd_step(gokay_safetyd_ctx_t* ctx, uint64_t now_ns) {
    if (ctx == NULL) {
        return;
    }
    if (now_ns == 0ULL) {
        now_ns = gokay_safetyd_monotonic_now_ns();
    }
    ctx->tick_count++;

    if (ctx->override_cooldown_ticks > 0U) {
        ctx->override_cooldown_ticks--;
    }
    if (ctx->uart_tx_cooldown_ticks > 0U) {
        ctx->uart_tx_cooldown_ticks--;
    }

    ctx->fault_flags = ctx->latched_fault_flags;
    feed_hw_watchdog(ctx);

    int hb_fault = 0;
    int hb_pid_dead = 0;
    int hb_corrupt = 0;
    process_mavlink_hb_channel(ctx, now_ns, &hb_fault, &hb_pid_dead, &hb_corrupt);

    int state_corrupt = 0;
    int state_pid_dead = 0;
    int state_timeout = 0;
    int state_missing = 0;
    process_safety_state_channel(
        ctx, now_ns, &state_corrupt, &state_pid_dead, &state_timeout, &state_missing);

    int armed_mode_fault = 0;
    if (ctx->seen_state_ever != 0U &&
        state_corrupt == 0 &&
        state_pid_dead == 0 &&
        state_timeout == 0) {
        if (ctx->last_state.is_armed != 0U) {
            if (ctx->armed_mode_latched == 0U) {
                ctx->armed_mode_latched = 1U;
                ctx->armed_latched_mode = ctx->last_state.active_module_mode;
            } else if (ctx->last_state.active_module_mode != ctx->armed_latched_mode) {
                armed_mode_fault = 1;
            }
        } else {
            ctx->armed_mode_latched = 0U;
            ctx->armed_latched_mode = ctx->last_state.active_module_mode;
        }
    }

    uint32_t trip_reason = GOKAY_TRIP_NONE;
    if (state_corrupt != 0) {
        ctx->fault_flags |= GOKAY_FAULT_SAFETY_STATE_CORRUPT;
        trip_reason = GOKAY_TRIP_CRC_OR_HEADER;
    }
    if (state_pid_dead != 0) {
        ctx->fault_flags |= GOKAY_FAULT_SAFETY_STATE_TIMEOUT;
        if (trip_reason == GOKAY_TRIP_NONE) {
            trip_reason = GOKAY_TRIP_WRITER_DEAD;
        }
    }
    if (state_timeout != 0) {
        ctx->fault_flags |= GOKAY_FAULT_SAFETY_STATE_TIMEOUT;
        if (trip_reason == GOKAY_TRIP_NONE) {
            trip_reason = GOKAY_TRIP_STATE_TIMEOUT;
        }
    }
    if (state_missing != 0) {
        ctx->fault_flags |= GOKAY_FAULT_SAFETY_STATE_MISSING;
        if (trip_reason == GOKAY_TRIP_NONE) {
            trip_reason = GOKAY_TRIP_STARTUP_MISSING;
        }
    }
    if (armed_mode_fault != 0) {
        ctx->fault_flags |= GOKAY_FAULT_MODE_SWITCH_ARMED;
        if (trip_reason == GOKAY_TRIP_NONE) {
            trip_reason = GOKAY_TRIP_ARMED_MODE_CHANGE;
        }
    }
    if (hb_fault != 0) {
        ctx->fault_flags |= GOKAY_FAULT_MAVLINK_HB_TIMEOUT;
        if (hb_pid_dead != 0) {
            ctx->fault_flags |= GOKAY_FAULT_MAVLINK_PID_DEAD;
        }
        if (trip_reason == GOKAY_TRIP_NONE) {
            trip_reason = (hb_pid_dead != 0) ? GOKAY_TRIP_MAVLINK_DEAD
                                             : GOKAY_TRIP_MAVLINK_TIMEOUT;
        }
    }

    const int any_state_fault =
        (state_corrupt != 0 || state_pid_dead != 0 || state_timeout != 0 ||
         state_missing != 0 || armed_mode_fault != 0);

    if (any_state_fault || hb_fault != 0) {
        ctx->recovery_valid_ticks = 0U;
        ctx->watchdog_tripped = 1U;
        ctx->last_trip_reason = trip_reason;
        ctx->interlock_state = GOKAY_INTERLOCK_LOCKED;
        apply_relay_output(ctx, 0U);

        if (hb_fault != 0 && ctx->cfg.enable_uart_takeover != 0U) {
            /* Case B: pixhawk_mavlink frozen/dead -> SIGKILL+ESRCH then UART takeover */
            handle_uart_case_b_takeover(ctx, hb_pid_dead);
        } else if (any_state_fault) {
            /* Case A: flight_core fault while pixhawk_mavlink alive -> 0x04 override */
            ctx->uart_owner_state = GOKAY_UART_OWNER_MAVLINK;
            if (ctx->last_override_pushed == 0U || ctx->override_cooldown_ticks == 0U) {
                push_emergency_override(ctx, now_ns, trip_reason);
                ctx->last_override_pushed = 1U;
                ctx->override_cooldown_ticks = 5U; /* 25 ms bounded re-emit while tripped */
            }
        }
    } else if (ctx->seen_state_ever == 0U) {
        /* Within startup grace waiting for first flight_core state */
        ctx->recovery_valid_ticks = 0U;
        ctx->interlock_state = GOKAY_INTERLOCK_LOCKED;
        apply_relay_output(ctx, 0U);
    } else {
        /* Valid healthy tick: require recovery_valid_ticks_req consecutive ticks */
        if (ctx->recovery_valid_ticks < ctx->cfg.recovery_valid_ticks_req) {
            ctx->recovery_valid_ticks++;
        }
        if (ctx->recovery_valid_ticks < ctx->cfg.recovery_valid_ticks_req) {
            ctx->interlock_state = GOKAY_INTERLOCK_LOCKED;
            apply_relay_output(ctx, 0U);
        } else {
            ctx->watchdog_tripped = 0U;
            ctx->last_trip_reason = GOKAY_TRIP_NONE;
            ctx->last_override_pushed = 0U;

            const int valid_mode =
                (ctx->last_state.active_module_mode >= GOKAY_MODULE_MODE1 &&
                 ctx->last_state.active_module_mode <= GOKAY_MODULE_MODE3);
            const int mask_valid =
                gokay_safetyd_is_payload_mask_valid(ctx->last_state.payload_safety_ok_mask);

            if (ctx->last_state.is_armed != 0U &&
                valid_mode != 0 &&
                mask_valid != 0) {
                if (ctx->last_state.request_payload_actuate != 0U) {
                    ctx->interlock_state = GOKAY_INTERLOCK_ACTUATING;
                    apply_relay_output(ctx, 1U);
                } else {
                    ctx->interlock_state = GOKAY_INTERLOCK_ARMED_READY;
                    apply_relay_output(ctx, 0U);
                }
            } else {
                ctx->interlock_state = GOKAY_INTERLOCK_LOCKED;
                apply_relay_output(ctx, 0U);
            }
        }
    }

    publish_safety_status(ctx, now_ns);
}

void gokay_safetyd_shutdown(gokay_safetyd_ctx_t* ctx, int unlink_owned_shm) {
    if (ctx == NULL) {
        return;
    }

    ctx->interlock_state = GOKAY_INTERLOCK_LOCKED;
    apply_relay_output(ctx, 0U);
    if (ctx->gpio_hw_attached != 0U) {
        if (ctx->gpio_ops.close != NULL) {
            ctx->gpio_ops.close(ctx->gpio_ops.user_data);
        }
        ctx->gpio_hw_attached = 0U;
        ctx->relay_hw_verified = 0U;
    }

    if (ctx->wdt_fd >= 0) {
        /* Linux watchdog magic close character 'V' stops HW countdown safely */
        const uint8_t magic_close = (uint8_t)'V';
        const ssize_t w = write(ctx->wdt_fd, &magic_close, 1U);
        if (w < 0) {
            ctx->fault_flags |= GOKAY_FAULT_WATCHDOG_IO_ERR;
        }
        close(ctx->wdt_fd);
        ctx->wdt_fd = -1;
        ctx->hw_watchdog_active = 0U;
    }

    release_uart(ctx);

    close_shm_mapping(&ctx->fd_state, &ctx->map_state, ctx->size_state, NULL);
    close_shm_mapping(&ctx->fd_hb, &ctx->map_hb, ctx->size_hb, NULL);
    close_shm_mapping(&ctx->fd_status,
                      &ctx->map_status,
                      ctx->size_status,
                      unlink_owned_shm ? ctx->cfg.shm_safety_status : NULL);
    close_shm_mapping(&ctx->fd_override,
                      &ctx->map_override,
                      ctx->size_override,
                      unlink_owned_shm ? ctx->cfg.shm_emg_override : NULL);
}
