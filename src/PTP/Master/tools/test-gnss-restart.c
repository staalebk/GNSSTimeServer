#define inline inline __attribute__((always_inline))
#include "../main/gnss_restart.h"
#undef inline
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
int main(void)
{
    gnss_restart_monitor_t m = {0};
    /* Lost fix at normal 5 Hz is not configuration loss. */
    #pragma GCC unroll 50
    for (unsigned i = 0; i < 50; ++i)
        CHECK(!gnss_restart_observe(&m, i/5, (i%5)*200, 1000000+i*200000LL, true));
    /* Power cycle: RMC and ZDA duplicates count once per UTC second. */
    m = (gnss_restart_monitor_t){0};
    #pragma GCC unroll 8
    for (unsigned i = 0; i < 8; ++i) {
        CHECK(!gnss_restart_observe(&m, i, 0, 1000000+i*1000000LL, true));
        CHECK(!gnss_restart_observe(&m, i, 0, 1000000+i*1000000LL+100, true));
    }
    CHECK(m.whole_epochs == 8);
    CHECK(gnss_restart_observe(&m, 8, 0, 9000000, true));
    CHECK(!gnss_restart_observe(&m, 9, 0, 10000000, false)); /* cooldown */
    CHECK(!gnss_restart_observe(&m, 9, 200, 10200000, true)); /* restored rate */
    CHECK(m.whole_epochs == 0);
    /* Stalled UTC, discontinuous seconds and UART silence are not 1 Hz evidence. */
    m = (gnss_restart_monitor_t){0};
    CHECK(!gnss_restart_observe(&m, 0, 0, 1000000, true));
    CHECK(!gnss_restart_observe(&m, 0, 0, 61000000, true));
    CHECK(m.whole_epochs == 1);
    CHECK(!gnss_restart_observe(&m, 60, 0, 62000000, true));
    CHECK(m.whole_epochs == 1);
    /* Consecutive UTC across midnight still detects the reset cadence. */
    m = (gnss_restart_monitor_t){0};
    #pragma GCC unroll 8
    for (unsigned i = 0; i < 8; ++i)
        CHECK(!gnss_restart_observe(&m, (86396+i)%86400, 0, 1000000+i*1000000LL, true));
    CHECK(gnss_restart_observe(&m, 4, 0, 9000000, true));
    return 0;
}
