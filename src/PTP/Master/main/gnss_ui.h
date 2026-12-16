#pragma once
#include <math.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>

/* Optional NMEA 4.x hexadecimal signal ID follows complete SV blocks.
 * Legacy, empty and invalid IDs remain unspecified (0). */
static inline int gnss_ui_gsv_signal(char *const *fields, int count)
{
    if (count < 5 || (count - 4) % 4 != 1 || !fields[count-1][0]) return 0;
    char *end;
    long id = strtol(fields[count-1], &end, 16);
    return !*end && id > 0 && id < 16 ? (int)id : 0;
}

typedef struct {
    double latitude, longitude, altitude_m, hdop_gga, pdop, hdop, vdop;
    int quality, fix_type;
    int64_t gga_ms, gsa_ms;
} gnss_ui_navigation_t;

static inline double gnss_ui_number(const char *s)
{
    if (!s || !*s) return NAN;
    char *end;
    double v = strtod(s, &end);
    return !*end && isfinite(v) ? v : NAN;
}

static inline double gnss_ui_coordinate(const char *s, const char *hemisphere, int latitude)
{
    double raw = gnss_ui_number(s);
    if (!isfinite(raw) || raw < 0 || !hemisphere || !*hemisphere || hemisphere[1]) return NAN;
    int max = latitude ? 90 : 180;
    if (raw > max * 100) return NAN;
    int degrees = (int)(raw / 100);
    double minutes = raw - degrees * 100;
    if (minutes >= 60 || (degrees == max && minutes != 0)) return NAN;
    char h = *hemisphere;
    if (latitude ? (h != 'N' && h != 'S') : (h != 'E' && h != 'W')) return NAN;
    return (degrees + minutes / 60) * ((h == 'S' || h == 'W') ? -1 : 1);
}

/* Same constellation/talker indexes as the existing GSV parser. Ambiguous
 * combined reports remain unknown rather than matching equal PRNs across systems. */
static inline int gnss_ui_system(int talker, int system_id)
{
    if (talker >= 0 && talker < 4) return talker;
    return talker == 4 && system_id >= 1 && system_id <= 4 ? system_id - 1 : -1;
}

static inline int gnss_ui_prn(int system, int prn)
{
    if (system == 1 && prn >= 65 && prn <= 96) prn -= 64;
    if (system == 2 && prn >= 301 && prn <= 336) prn -= 300;
    if (system == 3 && prn >= 201 && prn <= 263) prn -= 200;
    else if (system == 3 && prn >= 101 && prn <= 163) prn -= 100;
    return prn > 0 && prn < 256 ? prn : -1;
}
