#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Online recovery: no time steps, frozen frequency estimate, bounded slew.
 * Four-second phase target, at most 5 ppm extra and 1 ppm/s rate changes. */
typedef struct {
    bool active;
    int32_t base, extra;
    int64_t started_us, last_us;
    unsigned good;
} recovery_slew_t;
typedef enum { RECOVERY_TRACK, RECOVERY_DONE, RECOVERY_ABORT } recovery_result_t;

static inline void recovery_slew_begin(recovery_slew_t *s, int32_t base,
                                       int32_t applied, int64_t sample_us)
{
    *s = (recovery_slew_t){ .active = true, .base = base,
        .extra = applied - base, .started_us = sample_us, .last_us = sample_us };
}

/* Commit the copy only after a successful hardware command. */
static inline recovery_result_t recovery_slew_step(recovery_slew_t *s,
        int64_t phase, int64_t sample_us, int32_t *command)
{
    *command = s->base;
    int64_t dt = sample_us - s->last_us;
    if (!s->active || dt < 500000 || dt > 1500000 ||
        sample_us - s->started_us > 300000000LL ||
        phase < -1000000 || phase > 1000000) return RECOVERY_ABORT;
    s->last_us = sample_us;
    bool near = phase >= -500 && phase <= 500;
    int64_t desired = near ? 0 : -phase / 4;
    if (desired > 5000) desired = 5000;
    if (desired < -5000) desired = -5000;
    int64_t limit = 1000 * dt / 1000000;
    int64_t change = desired - s->extra;
    if (change > limit) change = limit;
    if (change < -limit) change = -limit;
    s->extra += change;
    int64_t requested = (int64_t)s->base + s->extra;
    if (requested > 500000) requested = 500000;
    if (requested < -500000) requested = -500000;
    *command = requested;
    if (near && !s->extra) ++s->good;
    else s->good = 0;
    if (s->good >= 3) {
        s->active = false;
        return RECOVERY_DONE;
    }
    return RECOVERY_TRACK;
}
