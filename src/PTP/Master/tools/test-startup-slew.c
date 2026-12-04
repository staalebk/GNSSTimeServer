#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "startup_slew.h"

static void align_phase(int64_t phase, int32_t base)
{
    startup_slew_t s;
    int32_t command = 0;
    startup_slew_begin(&s, base, 0);
    assert(s.active);
    for (int i = 1; i <= 6; i++) {
        startup_slew_result_t result = startup_slew_step(&s, phase, i * 1000000LL, &command);
        if (i == 1) assert(command == base + (phase > 0 ? -20000 : 20000));
        if (i == 3) assert(command == base && s.good == 0);
        phase += (int64_t)command - base;
        if (i < 6) assert(result != STARTUP_SLEW_ABORT && result != STARTUP_SLEW_DONE && s.active);
        else assert(result == STARTUP_SLEW_DONE && !s.active && phase == 0);
    }
}

static void hysteresis(void)
{
    startup_slew_t s;
    int32_t command;
    startup_slew_begin(&s, 42, 0);
    assert(startup_slew_step(&s, 250, 1000000, &command) != STARTUP_SLEW_ABORT && command == 42 && s.good == 0);
    assert(startup_slew_step(&s, -400, 2000000, &command) != STARTUP_SLEW_DONE && command == 42 && s.good == 1);
    assert(startup_slew_step(&s, 501, 3000000, &command) != STARTUP_SLEW_DONE && command == 42 - 501 && s.good == 0);
    assert(startup_slew_step(&s, 300, 4000000, &command) != STARTUP_SLEW_DONE && command == 42 - 300 && s.good == 0);
    assert(startup_slew_step(&s, 0, 5000000, &command) != STARTUP_SLEW_DONE && command == 42 && s.good == 0);
    assert(startup_slew_step(&s, 500, 6000000, &command) != STARTUP_SLEW_DONE && command == 42 && s.good == 1);
    assert(startup_slew_step(&s, -500, 7000000, &command) != STARTUP_SLEW_DONE && command == 42 && s.good == 2);
    assert(startup_slew_step(&s, 0, 8000000, &command) == STARTUP_SLEW_DONE && command == 42);
}

static void guards(void)
{
    startup_slew_t s;
    int32_t command = 0;
    startup_slew_begin(&s, 123, 1000000);
    assert(startup_slew_step(&s, INT64_MIN, 2000000, &command) == STARTUP_SLEW_ABORT);
    startup_slew_begin(&s, 123, 1000000);
    assert(startup_slew_step(&s, 0, 1499999, &command) == STARTUP_SLEW_ABORT);
    startup_slew_begin(&s, 123, 1000000);
    assert(startup_slew_step(&s, 0, 2500001, &command) == STARTUP_SLEW_ABORT);
    startup_slew_begin(&s, 499000, 0);
    assert(startup_slew_step(&s, -200000, 500000, &command) != STARTUP_SLEW_ABORT && command == 500000);
    startup_slew_begin(&s, -499000, 0);
    assert(startup_slew_step(&s, 200000, 1500000, &command) != STARTUP_SLEW_ABORT && command == -500000);
    for (int i = 1; i <= 30; i++) assert(startup_slew_step(&s, 10000, 1500000LL + i * 950000LL, &command) != STARTUP_SLEW_ABORT);
    assert(startup_slew_step(&s, 10000, 31000000, &command) == STARTUP_SLEW_ABORT);
}

int main(void)
{
    align_phase(32000, 1200);
    align_phase(-32000, -1100);
    hysteresis();
    guards();
    puts("Startup slew: convergence in both directions, hysteresis, cadence, limits and timeout passed");
}
