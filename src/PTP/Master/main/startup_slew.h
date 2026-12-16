#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Startup only: PTP remains closed until three fresh samples at base rate
 * verify alignment. Consistent fixed-rate drift may refine that base first.
 * Never feed the temporary rate into the locked integrator. */
#define STARTUP_SLEW_LIMIT_PPB 20000
#define STARTUP_SLEW_TARGET_NS 500
#define STARTUP_SLEW_ENTER_NS 250
#define STARTUP_SLEW_MAX_PHASE_NS 200000
#define STARTUP_SLEW_TIMEOUT_US 30000000LL
#define STARTUP_SLEW_VERIFY_SAMPLES 3U

typedef struct {
    bool active, verifying;
    int32_t base_ppb;
    int64_t started_us, last_us;
    unsigned good;
    int64_t verify_first_ns, verify_last_ns, verify_first_us, verify_last_us;
    double verify_min_rate, verify_max_rate;
    unsigned verify_intervals, refinements;
} startup_slew_t;
typedef enum { STARTUP_SLEW_TRACK, STARTUP_SLEW_DONE, STARTUP_SLEW_ABORT } startup_slew_result_t;

static inline void startup_slew_begin(startup_slew_t *s, int32_t base_ppb, int64_t sample_us)
{
    *s = (startup_slew_t){.active = true, .base_ppb = base_ppb,
                         .started_us = sample_us, .last_us = sample_us};
}

/* Call on a copy and commit it only after the hardware command succeeds. */
static inline startup_slew_result_t startup_slew_step(startup_slew_t *s,
        int64_t phase_ns, int64_t sample_us, int32_t *command_ppb)
{
    *command_ppb = s->base_ppb;
    if (!s->active || sample_us - s->last_us < 500000 ||
        sample_us - s->last_us > 1500000 ||
        sample_us - s->started_us > STARTUP_SLEW_TIMEOUT_US ||
        phase_ns < -STARTUP_SLEW_MAX_PHASE_NS || phase_ns > STARTUP_SLEW_MAX_PHASE_NS)
        return STARTUP_SLEW_ABORT;
    s->last_us = sample_us;
    bool near = phase_ns >= -STARTUP_SLEW_TARGET_NS && phase_ns <= STARTUP_SLEW_TARGET_NS;
    if (s->verifying) {
        /* Only these intervals held an unchanged base with no phase boost.
         * ns/s is ppb; never estimate drift from changing-rate slew samples. */
        double rate = (double)(phase_ns - s->verify_last_ns) * 1000000.0 /
                      (sample_us - s->verify_last_us);
        if (!s->verify_intervals || rate < s->verify_min_rate) s->verify_min_rate = rate;
        if (!s->verify_intervals || rate > s->verify_max_rate) s->verify_max_rate = rate;
        s->verify_last_ns = phase_ns;
        s->verify_last_us = sample_us;
        ++s->verify_intervals;
        double drift = (double)(phase_ns - s->verify_first_ns) * 1000000.0 /
                       (sample_us - s->verify_first_us);
        if (s->verify_intervals >= 2 && s->verify_max_rate - s->verify_min_rate <= 150.0 &&
            (drift >= 100.0 || drift <= -100.0) && s->refinements < 4) {
            /* A bounded startup-only frequency jump; then re-align phase and
             * require a new complete base-rate verification. */
            if (drift > 2000) drift = 2000;
            if (drift < -2000) drift = -2000;
            double base = s->base_ppb - drift;
            if (base > 500000) base = 500000;
            if (base < -500000) base = -500000;
            s->base_ppb = (int32_t)base;
            *command_ppb = s->base_ppb;
            ++s->refinements;
            s->verifying = false;
        } else if (near) {
            if (++s->good >= STARTUP_SLEW_VERIFY_SAMPLES) {
                s->active = false;
                return STARTUP_SLEW_DONE;
            }
            return STARTUP_SLEW_TRACK;
        } else if (s->verify_intervals < 2) {
            /* Allow one more fixed-rate observation to distinguish sustained
             * drift from a single spike, even outside the lock band. */
            s->good = 0;
            return STARTUP_SLEW_TRACK;
        }
    }
    s->good = 0;
    s->verifying = phase_ns >= -STARTUP_SLEW_ENTER_NS && phase_ns <= STARTUP_SLEW_ENTER_NS;
    if (s->verifying) {
        s->verify_first_ns = s->verify_last_ns = phase_ns;
        s->verify_first_us = s->verify_last_us = sample_us;
        s->verify_intervals = 0;
        return STARTUP_SLEW_TRACK; /* Restore base, then measure fixed-rate PPS. */
    }
    double extra = -(double)phase_ns; /* One-second phase-recovery target. */
    if (extra > STARTUP_SLEW_LIMIT_PPB) extra = STARTUP_SLEW_LIMIT_PPB;
    if (extra < -STARTUP_SLEW_LIMIT_PPB) extra = -STARTUP_SLEW_LIMIT_PPB;
    double requested = s->base_ppb + extra;
    if (requested > 500000) requested = 500000;
    if (requested < -500000) requested = -500000;
    *command_ppb = (int32_t)requested;
    return STARTUP_SLEW_TRACK;
}
