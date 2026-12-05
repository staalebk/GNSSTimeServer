/* Host: cc -Wall -Wextra -Werror test-gnss-epoch.c -o test-gnss-epoch */
#include "../main/gnss_epoch.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
int main(void)
{
    const int64_t utc = 1792699125, rx = 1000000;
    int64_t expected, delta;
    /* No established date at boot: this guard cannot independently date GNSS. */
    CHECK(gnss_epoch_consistent(utc, rx, 0, 0, &expected, &delta));
    CHECK(gnss_epoch_consistent(utc + 1, rx + 1000000, utc, rx, &expected, &delta));
    CHECK(delta == 0);
    /* Exact observed era jump, sustained for 44 s, then real date recovery. */
    for (int s = 0; s < 44; ++s) {
        CHECK(!gnss_epoch_consistent(utc + s + 1238630400LL,
              rx + s * 1000000LL, utc, rx, &expected, &delta));
        CHECK(delta == 2048LL * 604800);
    }
    CHECK(gnss_epoch_consistent(utc + 44, rx + 44000000, utc, rx, &expected, &delta));
    CHECK(!gnss_epoch_consistent(utc - 619315200, rx, utc, rx, &expected, &delta));
    /* Fraction/arrival uncertainty and a leap second are permitted. */
    CHECK(gnss_epoch_consistent(utc, rx + 999999, utc, rx, &expected, &delta));
    CHECK(gnss_epoch_consistent(utc, rx + 1000000, utc, rx, &expected, &delta));
    CHECK(!gnss_epoch_consistent(utc + 10, rx, utc, rx, &expected, &delta));
    /* Twelve-hour outage with 52 ppm monotonic drift is not a date jump. */
    CHECK(gnss_epoch_consistent(utc + 43200, rx + 43202246400LL,
                               utc, rx, &expected, &delta));
    return 0;
}
