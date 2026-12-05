#include "../main/pps_epoch.h"
#define CHECK(x) do { if (!(x)) return __LINE__; } while (0)
int main(void)
{
    const uint32_t hz = 40002059;
    const uint64_t anchor = 1735774662648ULL;
    for (unsigned n = 1; n <= 3; ++n) {
        CHECK(pps_epoch_label_matches(1792764950, 1792764950+n, n, (int64_t)n*1000052));
        CHECK(!pps_epoch_label_matches(1792764950, 1792764951+n, n, (int64_t)n*1000052));
        CHECK(pps_epoch_slots(anchor, anchor + (uint64_t)hz*n, hz, 10, true,
                              (int64_t)n*1000052) == n);
        CHECK(pps_epoch_slots(anchor, anchor + (uint64_t)hz*n + 400, hz, 10, true,
                              (int64_t)n*1000000) == n);
        CHECK(!pps_epoch_slots(anchor, anchor + (uint64_t)hz*n + 401, hz, 10, true,
                               (int64_t)n*1000000));
        CHECK(!pps_epoch_slots(anchor, anchor + (uint64_t)hz*n, hz, 10, false,
                               (int64_t)n*1000000));
    }
    CHECK(!pps_epoch_label_matches(1792764950, 1792764951, 2, 2000000));
    CHECK(!pps_epoch_label_matches(1792764950, 1792764952, 1, 2000000));
    CHECK(!pps_epoch_label_matches(0, 1, 1, 1000000));
    CHECK(!pps_epoch_slots(anchor, anchor + (uint64_t)hz*4, hz, 10, true, 4000000));
    CHECK(!pps_epoch_slots(anchor, anchor + hz*2ULL, hz, 10, true, 1000000));
    CHECK(!pps_epoch_slots(anchor, anchor, hz, 10, true, 1000000));
    CHECK(!pps_epoch_slots(anchor, anchor-1, hz, 10, true, 1000000));
    CHECK(!pps_epoch_slots(0, hz, hz, 10, true, 1000000));
    CHECK(!pps_epoch_slots(anchor, anchor+hz, 0, 10, true, 1000000));
    return 0;
}
