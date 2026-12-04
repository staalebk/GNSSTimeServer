#ifndef STARTUP_SLEW_H
#define STARTUP_SLEW_H

#include <stdbool.h>
#include <stdint.h>

/* Local implementation of the startup helper described in PPS_CAPTURE.md. */
enum {
    STARTUP_SLEW_LIMIT_PPB = 20000,
    STARTUP_SLEW_MAX_PHASE_NS = 200000,
    STARTUP_SLEW_TOTAL_LIMIT_PPB = 500000,
    STARTUP_SLEW_ENTER_NS = 250,
    STARTUP_SLEW_VERIFY_NS = 500,
    STARTUP_SLEW_VERIFY_SAMPLES = 3,
    STARTUP_SLEW_MIN_INTERVAL_US = 500000,
    STARTUP_SLEW_MAX_INTERVAL_US = 1500000,
    STARTUP_SLEW_TIMEOUT_US = 30000000,
};

typedef enum { STARTUP_SLEW_ABORT, STARTUP_SLEW_CONTINUE, STARTUP_SLEW_DONE } startup_slew_result_t;

typedef struct {
    bool active;
    bool verifying;
    unsigned good;
    int32_t base_ppb;
    int64_t start_us;
    int64_t last_us;
} startup_slew_t;

static inline void startup_slew_begin(startup_slew_t *s, int32_t base_ppb, int64_t now_us)
{
    *s = (startup_slew_t){.active = true, .base_ppb = base_ppb,
                          .start_us = now_us, .last_us = now_us};
}

static inline startup_slew_result_t startup_slew_step(startup_slew_t *s, int64_t phase_ns,
                                                       int64_t now_us, int32_t *command)
{
    if (!s->active || s->start_us < 0 || now_us < s->last_us ||
        now_us - s->last_us < STARTUP_SLEW_MIN_INTERVAL_US ||
        now_us - s->last_us > STARTUP_SLEW_MAX_INTERVAL_US ||
        now_us - s->start_us > STARTUP_SLEW_TIMEOUT_US ||
        phase_ns < -STARTUP_SLEW_MAX_PHASE_NS || phase_ns > STARTUP_SLEW_MAX_PHASE_NS)
        return STARTUP_SLEW_ABORT;

    s->last_us = now_us;
    if (s->verifying && phase_ns >= -STARTUP_SLEW_VERIFY_NS && phase_ns <= STARTUP_SLEW_VERIFY_NS) {
        *command = s->base_ppb;
        if (++s->good < STARTUP_SLEW_VERIFY_SAMPLES) return STARTUP_SLEW_CONTINUE;
        s->active = false;
        return STARTUP_SLEW_DONE;
    }

    s->good = 0;
    s->verifying = phase_ns >= -STARTUP_SLEW_ENTER_NS && phase_ns <= STARTUP_SLEW_ENTER_NS;
    int64_t extra = s->verifying ? 0 : -phase_ns;
    if (extra > STARTUP_SLEW_LIMIT_PPB) extra = STARTUP_SLEW_LIMIT_PPB;
    if (extra < -STARTUP_SLEW_LIMIT_PPB) extra = -STARTUP_SLEW_LIMIT_PPB;
    int64_t total = (int64_t)s->base_ppb + extra;
    if (total > STARTUP_SLEW_TOTAL_LIMIT_PPB) total = STARTUP_SLEW_TOTAL_LIMIT_PPB;
    if (total < -STARTUP_SLEW_TOTAL_LIMIT_PPB) total = -STARTUP_SLEW_TOTAL_LIMIT_PPB;
    *command = (int32_t)total;
    return STARTUP_SLEW_CONTINUE;
}

#endif
