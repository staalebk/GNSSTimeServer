/**
 * @file allystar_timing.h
 *
 * TAU1201 timing-mode configurator for the ESP32-P4 PTP Grandmaster.
 *
 * Applies a sequence of CFG-* messages to the TAU1201 over UART_NUM_1 every
 * boot and after detected receiver resets, in RAM only (no CFG-CFG save). Module reverts to factory default on
 * power-down by design.
 *
 * Protocol per ALLYSTAR GNSS Receiver Protocol Specification V2.3:
 *   Frame:    0xF1 0xD9 | GroupID | SubID | Length(LE u16) | Payload | CK1 CK2
 *   Checksum: 8-bit Fletcher over [GroupID .. end-of-payload], masked 0xFF
 *
 * Integration:
 *   1. Call initialize_allystar_timing_service(cb) once during boot, after
 *      gnss_uart_init() has installed the UART driver.
 *   2. Inside the existing gnss_task UART-read loop, after uart_read_bytes()
 *      returns >0, call allystar_timing_feed_data(buf, len). This forks the
 *      RX byte stream to the timing module's parser while leaving the normal
 *      NMEA pipeline intact.
 *   3. On any failed step the error callback fires with the step name. The
 *      callback runs in the timing task context.
 *
 * Threading: the configurator runs in its own FreeRTOS task. It uses a
 * stream-buffer pump driven by gnss_task; the timing task itself only writes
 * to UART (TX is mutex-protected). When the sequence terminates (success or
 * failure), initialization_sequence_done flips to true and feed_data() becomes
 * a cheap early-out until reconfiguration. The persistent task owns every
 * sequence; validated NMEA cadence monitoring stays active in gnss_task.
 */

#ifndef ALLYSTAR_TIMING_H
#define ALLYSTAR_TIMING_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Survey duration in seconds. The configurator caps the survey at this
 * many seconds; main.c reads this for OLED display purposes. */
#define ALLYSTAR_SURVEY_MAX_SECONDS  (15 * 60)

#ifdef __cplusplus
extern "C" {
#endif

/* When true, allystar_timing_feed_data() is a no-op. Polled by gnss_task to
 * avoid the cost of forwarding bytes once the sequence is finished. */
extern volatile bool initialization_sequence_done;

/* When non-NULL, last-known timing-config error step name (static string).
 * NULL means "no error so far". Polled by OLED render code to show status. */
extern const char *volatile g_timing_error_step;

/* When true, the sequence finished cleanly. */
extern volatile bool g_timing_config_ok;

/**
 * Error callback. Fires once if any CFG step fails after retries. (The
 * 3D-fix wait never times out: the survey starts whenever the fix arrives,
 * however long that takes.) failed_step_name is a static string from the
 * .rodata of this translation unit; no need to copy.
 */
typedef void (*allystar_timing_error_cb_t)(const char *failed_step_name);

/**
 * Spawn the configurator task. Safe to call multiple times; second and later
 * calls are no-ops (the task is only created once per boot).
 *
 * @param error_callback May be NULL.
 */
void initialize_allystar_timing_service(allystar_timing_error_cb_t error_callback);

/**
 * Fork UART RX bytes into the timing module. Cheap no-op while the sequence
 * is idle. Call from gnss_task immediately after uart_read_bytes().
 */
void allystar_timing_feed_data(const uint8_t *buffer, size_t length);

/* GNSS RX task: call for every checksum-valid NMEA sentence, regardless of
 * fix validity. Detects loss of the configured fractional-time cadence. */
void allystar_timing_observe_nmea(const char *line, int64_t rx_us);

typedef enum {
    ALLYSTAR_SURVEY_CONFIGURING, ALLYSTAR_SURVEY_WAIT_FIX,
    ALLYSTAR_SURVEY_MONITORING, ALLYSTAR_SURVEY_MONITOR_COMPLETE,
    ALLYSTAR_SURVEY_ERROR
} allystar_survey_phase_t;
typedef struct {
    allystar_survey_phase_t phase;
    int64_t started_us, finished_us, accuracy_us;
    uint32_t hacc_mm;
} allystar_survey_status_t;
/* Cached monitoring state only; no UART access or receiver polling. */
allystar_survey_status_t allystar_timing_survey_status(void);
typedef struct {
    int state; /* 0 unknown, 1 OK, 2 open circuit, 3 short circuit */
    int64_t report_us;
    int txt_config; /* 0 pending, 1 acknowledged, -1 failed */
    uint32_t txt_received;
    char last_txt[81];
} allystar_antenna_status_t;
allystar_antenna_status_t allystar_timing_antenna_status(void);

#ifdef __cplusplus
}
#endif

#endif /* ALLYSTAR_TIMING_H */
