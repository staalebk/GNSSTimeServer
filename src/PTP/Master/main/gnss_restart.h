#pragma once
#include <stdbool.h>
#include <stdint.h>

/* GNSS RX-task-owned monitor. RMC and ZDA for the same epoch count once.
 * Navigation validity is deliberately irrelevant: loss of fix is not a reset. */
typedef struct {
    int64_t first_us, last_fraction_us;
    int last_whole_second;
    unsigned whole_epochs;
} gnss_restart_monitor_t;

static inline bool gnss_restart_observe(gnss_restart_monitor_t *m,
        int second_of_day, int fraction_ms, int64_t rx_us, bool cooldown_done)
{
    if (!m->first_us) {
        m->first_us = rx_us;
        m->last_whole_second = -1;
    }
    if (fraction_ms != 0) {
        m->last_fraction_us = rx_us;
        m->whole_epochs = 0;
        m->last_whole_second = -1;
        return false;
    }
    if (second_of_day != m->last_whole_second) {
        /* Consecutive receiver seconds, allowing midnight rollover. */
        if (m->last_whole_second >= 0 &&
            second_of_day != (m->last_whole_second + 1) % 86400)
            m->whole_epochs = 0;
        ++m->whole_epochs;
        m->last_whole_second = second_of_day;
    }
    int64_t anchor = m->last_fraction_us ? m->last_fraction_us : m->first_us;
    return cooldown_done && m->whole_epochs >= 8 && rx_us - anchor >= 8000000;
}
