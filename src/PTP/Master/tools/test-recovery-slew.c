/* Pure deterministic vectors; -O3 evaluates the successful main to return 0. */
#define inline inline __attribute__((always_inline))
#include "../main/recovery_slew.h"
#undef inline
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)

static inline __attribute__((always_inline)) int converge(int64_t initial, int32_t drift)
{
    recovery_slew_t s;
    const int32_t base = -51363;
    recovery_slew_begin(&s, base, base, 1000000);
    int64_t phase = initial;
    int32_t applied = base;
    #pragma GCC unroll 100
    for (unsigned i = 1; i <= 100; ++i) {
        phase += applied - base + drift;
        int32_t previous = applied;
        recovery_result_t result = recovery_slew_step(&s, phase, 1000000 + i*1000000LL, &applied);
        CHECK(result != RECOVERY_ABORT);
        CHECK(applied - previous <= 1000 && applied - previous >= -1000);
        CHECK(applied - base <= 5000 && applied - base >= -5000);
        if (initial > 0) CHECK(phase >= -500);
        if (initial < 0) CHECK(phase <= 500);
        if (result == RECOVERY_DONE) {
            CHECK(applied == base && s.good == 3 && !s.active);
            CHECK(phase >= -500 && phase <= 500);
            return 0;
        }
    }
    return __LINE__;
}

int main(void)
{
    CHECK(!converge(31086, 0));
    CHECK(!converge(-31086, 0));
    CHECK(!converge(31086, 20));
    CHECK(!converge(-31086, -20));
    CHECK(!converge(0, 0));
    recovery_slew_t s;
    int32_t command;
    recovery_slew_begin(&s, -51363, -51363, 1000000);
    CHECK(recovery_slew_step(&s, 31000, 2000000, &command) == RECOVERY_TRACK);
    CHECK(command == -52363);
    CHECK(recovery_slew_step(&s, 30000, 4000000, &command) == RECOVERY_ABORT);
    CHECK(command == -51363); /* Safe command on missing samples. */
    recovery_slew_begin(&s, -51363, -51363, 1000000);
    CHECK(recovery_slew_step(&s, 0, 302000000, &command) == RECOVERY_ABORT);
    recovery_slew_begin(&s, -51363, -51363, 1000000);
    CHECK(recovery_slew_step(&s, 1000001, 2000000, &command) == RECOVERY_ABORT);
    recovery_slew_begin(&s, -51363, -51363, 1000000);
    CHECK(recovery_slew_step(&s, 0, 2000000, &command) == RECOVERY_TRACK);
    CHECK(s.good == 1);
    CHECK(recovery_slew_step(&s, 1000, 3000000, &command) == RECOVERY_TRACK);
    CHECK(s.good == 0 && s.extra == -250);
    CHECK(recovery_slew_step(&s, 0, 4000000, &command) == RECOVERY_TRACK);
    CHECK(s.good == 1 && command == s.base);
    recovery_slew_begin(&s, -499000, -499000, 1000000);
    CHECK(recovery_slew_step(&s, 31000, 2000000, &command) == RECOVERY_TRACK);
    CHECK(command >= -500000);
    return 0;
}
