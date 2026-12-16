/* Standalone host test: cc -O2 -Wall -Wextra -Werror test-startup-slew.c -o test-startup-slew */
/* Let the cross compiler evaluate the deterministic vectors without a host
 * C runtime; optimized main must reduce to a constant success return. */
#define inline inline __attribute__((always_inline))
#include "../main/startup_slew.h"
#undef inline
#define CHECK(c) do { if (!(c)) return __LINE__; } while (0)

static inline __attribute__((always_inline)) int convergence(int64_t phase, int residual)
{
    int64_t initial_phase = phase;
    startup_slew_t s;
    const int32_t base = -51209;
    startup_slew_begin(&s, base, 1000000);
#pragma GCC unroll 29
    for (int t = 1; t <= 29; ++t) {
        bool was_verifying = s.verifying;
        int32_t cmd;
        startup_slew_result_t result = startup_slew_step(&s, phase, (t+1)*1000000LL, &cmd);
        CHECK(result != STARTUP_SLEW_ABORT);
        CHECK(cmd-base >= -STARTUP_SLEW_LIMIT_PPB && cmd-base <= STARTUP_SLEW_LIMIT_PPB);
        CHECK(s.base_ppb == base);
        if (result == STARTUP_SLEW_DONE) {
            CHECK(was_verifying && !s.active && cmd == base);
            CHECK(s.good == STARTUP_SLEW_VERIFY_SAMPLES);
            CHECK(phase >= -STARTUP_SLEW_TARGET_NS && phase <= STARTUP_SLEW_TARGET_NS);
            if (residual == 0 && (initial_phase == 32000 || initial_phase == -32000))
                CHECK(t <= 6);
            return 0;
        }
        phase += cmd-base+residual;
    }
    return __LINE__; /* No premature completion; must actually converge. */
}

static inline __attribute__((always_inline)) int frequency_convergence(int residual)
{
    startup_slew_t s;
    const int32_t initial_base = -53082;
    int64_t phase = 100;
    startup_slew_begin(&s, initial_base, 1000000);
#pragma GCC unroll 29
    for (int t = 1; t <= 29; ++t) {
        int32_t command;
        startup_slew_result_t r = startup_slew_step(&s, phase, (t+1)*1000000LL, &command);
        CHECK(r != STARTUP_SLEW_ABORT);
        if (r == STARTUP_SLEW_DONE) {
            CHECK(s.refinements > 0 && s.refinements <= 4);
            CHECK(s.base_ppb == initial_base - residual);
            CHECK(command == s.base_ppb && s.good == 3);
            return 0;
        }
        phase += command - initial_base + residual;
    }
    return __LINE__;
}

int main(void)
{
    CHECK(!frequency_convergence(-180));
    CHECK(!frequency_convergence(180));
    CHECK(!frequency_convergence(-800));
    CHECK(!frequency_convergence(800));
    CHECK(convergence(-32000, 0) == 0);
    CHECK(convergence(32000, 0) == 0);
    CHECK(convergence(-100000, 10) == 0);
    CHECK(convergence(100000, -10) == 0);
    CHECK(convergence(0, 0) == 0);
    startup_slew_t s;
    int32_t cmd;
    startup_slew_begin(&s, -51209, 1000000);
    CHECK(startup_slew_step(&s, 100, 2000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(s.verifying && s.good == 0 && cmd == s.base_ppb);
    CHECK(startup_slew_step(&s, 100, 3000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(s.good == 1);
    CHECK(startup_slew_step(&s, 400, 4000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(s.verifying && s.good == 2 && cmd == s.base_ppb); /* Hysteresis. */
    CHECK(startup_slew_step(&s, 1000, 5000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(!s.verifying && s.good == 0); /* Recovery must be verified again. */
    CHECK(startup_slew_step(&s, 0, 7000000, &cmd) == STARTUP_SLEW_ABORT);
    CHECK(cmd == s.base_ppb); /* A gap must request restoration, not a boost. */
    startup_slew_begin(&s, -51209, 1000000);
    CHECK(startup_slew_step(&s, 200001, 2000000, &cmd) == STARTUP_SLEW_ABORT);
    s.last_us = 31000000;
    CHECK(startup_slew_step(&s, 0, 32000000, &cmd) == STARTUP_SLEW_ABORT);
    startup_slew_begin(&s, 499990, 1000000);
    CHECK(startup_slew_step(&s, -32000, 2000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(cmd == 500000);
    startup_slew_begin(&s, -499990, 1000000);
    CHECK(startup_slew_step(&s, 32000, 2000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(cmd == -500000);
    startup_slew_begin(&s, -51209, 1000000);
    CHECK(startup_slew_step(&s, 300, 2000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(!s.verifying && cmd == -51509); /* Not inside the entry band yet. */
    /* Recorded startup drift: both intervals at fixed base point the same way. */
    startup_slew_begin(&s, -53082, 1000000);
    CHECK(startup_slew_step(&s, -164, 2000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, -354, 3000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, -479, 4000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(s.base_ppb == -52924 && s.refinements == 1 && s.good == 0);
    /* A single excursion followed by a reversal must not train base frequency. */
    startup_slew_begin(&s, -53082, 1000000);
    CHECK(startup_slew_step(&s, 0, 2000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, 1000, 3000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, 0, 4000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(s.base_ppb == -53082 && s.refinements == 0);
    /* Refinement bounds and retry cap remain effective before serving. */
    startup_slew_begin(&s, -53082, 1000000);
    CHECK(startup_slew_step(&s, 0, 2000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, 4000, 3000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, 8000, 4000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(s.base_ppb == -55082 && s.refinements == 1); /* 2000 ppb cap. */
    startup_slew_begin(&s, 499990, 1000000);
    CHECK(startup_slew_step(&s, 0, 2000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, -200, 3000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, -400, 4000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(s.base_ppb == 500000 && cmd == 500000);
    startup_slew_begin(&s, -53082, 1000000);
    s.refinements = 4;
    CHECK(startup_slew_step(&s, 0, 2000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, 200, 3000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(startup_slew_step(&s, 400, 4000000, &cmd) == STARTUP_SLEW_TRACK);
    CHECK(s.base_ppb == -53082 && s.refinements == 4);
    return 0;
}
