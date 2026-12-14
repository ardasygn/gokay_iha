#define _GNU_SOURCE

#include "gokay/safety_daemon.h"

#include <signal.h>
#include <stdint.h>
#include <string.h>

static volatile sig_atomic_t g_keep_running = 1;

static void handle_termination_signal(int sig) {
    (void)sig;
    g_keep_running = 0;
}

static int parse_u8(const char* s, uint8_t* out) {
    if (s == NULL || s[0] == '\0') {
        return -1;
    }
    uint32_t acc = 0U;
    for (size_t i = 0U; s[i] != '\0'; ++i) {
        if (s[i] < '0' || s[i] > '9') {
            return -1;
        }
        acc = acc * 10U + (uint32_t)(s[i] - '0');
        if (acc > 255U) {
            return -1;
        }
    }
    *out = (uint8_t)acc;
    return 0;
}

int main(int argc, char** argv) {
    gokay_safetyd_config_t cfg;
    gokay_safetyd_default_config(&cfg);

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--no-watchdog") == 0) {
            cfg.enable_hw_watchdog = 0U;
        } else if (strcmp(argv[i], "--no-uart") == 0) {
            cfg.enable_uart_takeover = 0U;
        } else if (strcmp(argv[i], "--uart") == 0 && (i + 1) < argc) {
            const char* src = argv[++i];
            size_t j = 0U;
            while (j + 1U < sizeof(cfg.uart_device) && src[j] != '\0') {
                cfg.uart_device[j] = src[j];
                ++j;
            }
            cfg.uart_device[j] = '\0';
        } else if (strcmp(argv[i], "--watchdog") == 0 && (i + 1) < argc) {
            const char* src = argv[++i];
            size_t j = 0U;
            while (j + 1U < sizeof(cfg.watchdog_device) && src[j] != '\0') {
                cfg.watchdog_device[j] = src[j];
                ++j;
            }
            cfg.watchdog_device[j] = '\0';
        } else if (strcmp(argv[i], "--sysid") == 0 && (i + 1) < argc) {
            (void)parse_u8(argv[++i], &cfg.target_sysid);
        }
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = handle_termination_signal;
    sigemptyset(&sa.sa_mask);
    (void)sigaction(SIGINT, &sa, NULL);
    (void)sigaction(SIGTERM, &sa, NULL);

    int mlock_ok = 0;
    (void)gokay_safetyd_apply_rt_hardening(3, 80, &mlock_ok);

    gokay_safetyd_ctx_t ctx;
    if (gokay_safetyd_init(&ctx, &cfg) != 0) {
        return 1;
    }

    const uint64_t period_ns =
        (cfg.loop_hz > 0U) ? (1000000000ULL / (uint64_t)cfg.loop_hz) : 5000000ULL;
    uint64_t next_tick_ns = gokay_safetyd_monotonic_now_ns();

    while (g_keep_running != 0) {
        const uint64_t now_ns = gokay_safetyd_monotonic_now_ns();
        gokay_safetyd_step(&ctx, now_ns);
        next_tick_ns += period_ns;
        if (next_tick_ns + period_ns < now_ns) {
            next_tick_ns = now_ns + period_ns;
        }
        gokay_safetyd_sleep_until_ns(next_tick_ns);
    }

    gokay_safetyd_shutdown(&ctx, 1);
    return 0;
}
