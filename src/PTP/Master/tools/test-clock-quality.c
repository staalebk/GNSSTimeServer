#include "../main/clock_quality.h"
#include <stdio.h>
#define CHECK(x) do { if (!(x)) { printf("failed line %d\n", __LINE__); return 1; } } while (0)
static clock_quality_t q;
int main(void)
{
    /* IEEE published encoding example: PTPDEV = 7.6e-10 seconds. */
    CHECK(abs((int)cq_encode_variance(7.6e-10 * 7.6e-10) - 0x436a) <= 1);
    CHECK(cq_encode_variance(NAN) == 0xffff);
    CHECK(cq_accuracy(1000) == 0x23);
    CHECK(cq_accuracy(1001) == 0x24);
    CHECK(cq_accuracy(100000) == 0x27);
    CHECK(cq_accuracy(INFINITY) == 0xfe);
    CHECK(cq_error_ns(&q, 60) == 65000);
    /* Large, constant frequency correction is not residual holdover drift. */
    for (int s = 1; s <= 86400; ++s) cq_sample(&q, s, 0, 12000);
    CHECK(q.count == CQ_BUCKETS);
    CHECK(q.trials[0] >= 30 && q.trials[3] < 30);
    CHECK(q.rate[0] == 0 && q.rate[3] == 0);
    CHECK(cq_error_ns(&q, 60) == 11000);
    CHECK(cq_error_ns(&q, 3600) == 3605000);
    cq_gap(&q);
    CHECK(q.variance == 0xffff && q.contiguous == 0);
    /* Quadratic phase: second difference = 2 ns => PTPVAR = 2/3 ns². */
    memset(&q, 0, sizeof(q));
    q.variance = 0xffff;
    for (int s = 1; s <= 258; ++s) cq_sample(&q, s, (double)s*s, 0);
    CHECK(q.variance_count == 256);
    CHECK(q.variance == cq_encode_variance((2.0/3.0)*1e-18));
    /* Missed second must break variance and replay continuity. */
    cq_sample(&q, 260, 0, 0);
    CHECK(q.variance == 0xffff && q.variance_count == 0);
    memset(&q, 0, sizeof(q));
    /* Known +200 ppb change in required correction: freeze replay sees it. */
    for (int s = 1; s <= 3600; ++s)
        cq_sample(&q, s, 0, s <= 1800 ? 12000 : 12200);
    CHECK(q.rate[0] > 190 && q.rate[0] <= 200);
    CHECK(cq_error_ns(&q, 60) >= 27800);
    /* Old training data expires after a day, not after 1440 new samples. */
    cq_sample(&q, 200000, 0, 12200);
    for (int s = 200001; s < 200060; ++s) cq_sample(&q, s, 0, 12200);
    CHECK(q.count == 1 && q.trials[0] == 0);
    puts("clock quality tests passed");
    return 0;
}
