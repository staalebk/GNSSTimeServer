/* Host: cc -O2 -Wall -Wextra -Werror test-startup-fit.c -lm -o test-startup-fit */
#include "../main/pps_fit.h"
#define CHECK(c) do { if (!(c)) return __LINE__; } while (0)
int main(void)
{
    pps_fit_t data = {0};
    pps_fit_result_t fit;
    CHECK(!pps_fit_evaluate_seed(&data, &fit));
    for (unsigned i = 0; i < 16; ++i) {
        data.t[i] = i;
        data.y[i] = -25000.0 - 33.0 * i;
    }
    data.n = 16;
    CHECK(pps_fit_evaluate_seed(&data, &fit));
    CHECK(fabs(fit.slope + 33) < 0.001 && fit.p90 < 0.001 && fit.inliers == 16);
    CHECK(!pps_fit_evaluate(&data, &fit)); /* Normal verification stays full length. */
    data.y[8] += 100000; /* Isolated glitch must not corrupt the slope. */
    CHECK(pps_fit_evaluate_seed(&data, &fit));
    CHECK(fabs(fit.slope + 33) < 0.001 && fit.p90 < 0.001 && fit.inliers == 15);
    data.n = 11;
    CHECK(!pps_fit_evaluate_seed(&data, &fit));
    data.n = 12;
    CHECK(!pps_fit_evaluate_seed(&data, &fit)); /* Span is only 11 seconds. */
    /* Retained samples from a failed short attempt can form a full window. */
    for (unsigned i = 0; i < 32; ++i) {
        data.t[i] = i;
        data.y[i] = 300.0 * i;
    }
    data.n = 32;
    CHECK(pps_fit_evaluate(&data, &fit));
    CHECK(fabs(fit.slope - 300) < 0.001); /* Would fail the 200 ppb seed gate. */
    for (unsigned i = 0; i < 16; ++i)
        data.y[i] = -33.0 * i + ((i & 1) ? 2000 : -2000);
    data.n = 16;
    CHECK(pps_fit_evaluate_seed(&data, &fit));
    CHECK(fit.p90 > 500); /* A noisy short fit must not qualify for fast startup. */
    CHECK(!pps_fit_short_verify_ok(&fit, data.n));
    fit = (pps_fit_result_t){ .phase = 271, .slope = 9.3, .p90 = 49, .inliers = 16 };
    CHECK(pps_fit_short_verify_ok(&fit, 16));
    fit.phase = -1000;
    CHECK(!pps_fit_short_verify_ok(&fit, 16));
    fit.phase = 999;
    fit.slope = 100;
    CHECK(!pps_fit_short_verify_ok(&fit, 16));
    fit.slope = -99;
    fit.p90 = 501;
    CHECK(!pps_fit_short_verify_ok(&fit, 16));
    fit.p90 = 500;
    fit.inliers = 12;
    CHECK(!pps_fit_short_verify_ok(&fit, 16));
    fit.inliers = 13;
    CHECK(pps_fit_short_verify_ok(&fit, 16));
    CHECK(!pps_fit_short_verify_ok(&fit, 11));
    return 0;
}
