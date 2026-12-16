/*
 * ═════════════════════════════════════════════════════════════════════════
 * PTPv2 Grandmaster Server for ESP32-P4
 * ═════════════════════════════════════════════════════════════════════════
 * Cristiano Reis Monteiro <cristianomonteiro@gmail.com> - May/2026
 * ═════════════════════════════════════════════════════════════════════════
 *
 * IEEE 1588-2008, Annex F (L2/Ethernet transport).
 * Target board : Guition JC-ESP32P4-M3-DEV board
 * ESP-IDF      : 5.5.4
 *
 * Build target: PTPv2 GRANDMASTER (master-only firmware).
 *
 * GNSS-disciplined grandmaster: drives the PHC from a 1-PPS edge captured on
 * the GNSS module, transmits Sync / Follow_Up / Announce, and answers
 * Delay_Req from connected slaves.
 *
 * High-level structure of this file (top to bottom):
 *   - Includes
 *   - Configuration #defines, grouped by subsystem
 *   - Type definitions (PTP wire structs, BMCA, servo, LED, GNSS)
 *   - Global state, grouped by subsystem with its protecting lock
 *   - Forward declarations
 *   - Small helpers (time conversion, filter resets, holdover advertise)
 *   - EMAC PHC + PTP wire helpers
 *   - BMCA
 *   - Slave tracking
 *   - PTP message handlers (Delay_Resp, Sync/FollowUp, Announce)
 *   - NMEA parsers (ZDA, RMC, GSV, GSA)
 *   - PPS ISR + pps_task + servo_task  (the timing core)
 *   - Background tasks (gnss, gnss_signal, ptp_rx/tx, heap, watchdog)
 *   - LED status indicator
 *   - OLED display + button
 *   - Network init (DHCP fallback, Ethernet, L2TAP, PHC start)
 *   - Hardware init (GNSS UART, PPS GPIO)
 *   - app_main
 *
 * ─────────────────────────────────────────────────────────────────────────
 * Performance / tuning notes (historical, kept for context)
 * ─────────────────────────────────────────────────────────────────────────
 * PTP is very time-sensitive. If PPS jitter is higher than desired, move the
 * timestamping logic in ptp_rx_task as high as possible after read() returns
 * to capture the state quickly. For a standard L2 implementation on the P4
 * the current structure is already optimized for sub-microsecond accuracy.
 *
 * What GNSS timing mode buys:
 *   - Holdover stability: with much lower PPS jitter, short GNSS outages leave
 *     the master with a far better free-running clock (timing-mode receivers
 *     typically advertise <100 ns holdover for several minutes vs. hundreds
 *     of ns in nav mode).
 *   - Headroom to tighten servo gains. The current acquisition-phase gains
 *     (SERVO_KP=0.4 / SERVO_KI=0.3, used only in SERVO_ACQUIRING; steady-state
 *     uses the much slower KP_SLOW/KI_SLOW pair) were tuned around ~100-200 ns
 *     PPS jitter; with ~10 ns PPS jitter Kp=0.6 / Ki=0.4 and faster lock
 *     acquisition would work without overshoot. Not needed — current
 *     performance is already excellent — but the headroom exists.
 *   - A shorter holdover threshold (currently 5 s) could be used safely
 *     without false alarms: with timing-mode PPS, missing 2 PPS edges
 *     genuinely indicates a problem rather than jitter eating a sample.
 *
 * None of these are required: the system performs at the practical limit of
 * the hardware combination. The takeaway is that GNSS timing mode is the
 * single highest-impact configuration change a PTP grandmaster can make.
 * ═════════════════════════════════════════════════════════════════════════
 */

/* ═════════════════════════════════════════════════════════════════════════
 * Includes
 * ═════════════════════════════════════════════════════════════════════════ */
#include <u8g2.h>
#include "sdkconfig.h"
#include "u8g2_esp32_hal.h"
#include <string.h>
#include <driver/spi_master.h>
#include <stdatomic.h>
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_flash.h"
#include <inttypes.h>
#include "esp_netif.h"
#include "esp_netif_types.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <sys/fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <time.h>
#include <arpa/inet.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_err.h"
#include "esp_app_desc.h" /* esp_app_get_description() — firmware version from version.txt */
#include "esp_event.h"
#include "esp_eth.h"
#include "esp_netif.h"
#include "esp_eth_mac.h"
#include "esp_eth_mac_esp.h"

#include "esp_vfs_l2tap.h"
#include "lwip/prot/ethernet.h"
#include "lwip/sockets.h"
#include "ptp_transport.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/gpio_etm.h"
#include "driver/gptimer.h"
#include "driver/gptimer_etm.h"
#include "esp_etm.h"
#include "pps_fit.h"
#include "pps_gate.h"
#include "gnss_epoch.h"
#include "gnss_ui.h"
#include "startup_slew.h"
#include "recovery_slew.h"
#include "pps_epoch.h"
#include "clock_quality.h"
#include "hal/timer_ll.h"
#include "esp_private/etm_interface.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "soc/emac_ptp_struct.h"
#include "esp_rom_sys.h"

#include "u8g2_esp32_hal.h"

#include "allystar_timing.h"
#include "mac_hostname.h" /* deterministic MAC -> hostname (components/mac_hostname) */

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Configuration #defines
 *
 * Compile-time constants grouped by subsystem. Servo PI(D) tuning gets the
 * most explanation because it encodes hard-won field-tuning history.
 * ═════════════════════════════════════════════════════════════════════════ */

/* ─── IDF version compatibility ─── */
#ifndef L2TAP_IREC_TYPE_TX_CONFIRM
#define L2TAP_IREC_TYPE_TX_CONFIRM 3
#endif

/* ─── Ethernet / PHY (IP101) ─── */
#define ETH_PHY_ADDR 1
#define ETH_PHY_RST_GPIO 51
#define ETH_MDC_GPIO 31
#define ETH_MDIO_GPIO 52
#define ETH_TYPE_PTP 0x88F7

/* ─── Network / DHCP fallback ───
 * Fallback static IP — used if DHCP doesn't reply in time. Pick a private
 * subnet you don't use elsewhere. */
#define DHCP_FALLBACK_TIMEOUT_MS 30000 /* wait up to 30 s for DHCP */
#define STATIC_IP_ADDR ESP_IP4TOADDR(192, 168, 1, 27)
#define STATIC_IP_NETMASK ESP_IP4TOADDR(255, 255, 255, 0)
#define STATIC_IP_GATEWAY ESP_IP4TOADDR(192, 168, 1, 1)

/* Boot-time PTP configuration. */
#define PTP_SYNC_INTERVAL_MS settings_interval_ms(g_settings.sync_log)
#define PTP_ANNOUNCE_INTERVAL_MS settings_interval_ms(g_settings.announce_log)
#define PTP_ANNOUNCE_DIV (PTP_ANNOUNCE_INTERVAL_MS / PTP_SYNC_INTERVAL_MS)
#define PTP_DOMAIN (g_settings.domain)

#define PTP_FLAG_TWO_STEP 0x0200

/* TimePropertiesDS flags (IEEE 1588-2008) */
#define PTP_FLAG_LEAP61 (1 << 0)
#define PTP_FLAG_LEAP59 (1 << 1)
#define PTP_FLAG_UTC_OFFSET_VALID (1 << 2)
#define PTP_FLAG_PTP_TIMESCALE (1 << 3)
#define PTP_FLAG_TIME_TRACEABLE (1 << 4)
#define PTP_FLAG_FREQ_TRACEABLE (1 << 5)

/* PTP message types (messageType field) */
#define PTP_MSG_SYNC 0x0
#define PTP_MSG_DELAY_REQ 0x1
#define PTP_MSG_FOLLOW_UP 0x8
#define PTP_MSG_DELAY_RESP 0x9
#define PTP_MSG_ANNOUNCE 0xB

#define ANNOUNCE_TIMEOUT_SEC 6

/* ─── BMCA ─── */
#define BMCA_STABILITY_THRESHOLD 3

/* ─── Slave tracking — count distinct slave clock IDs seen in last N sec ─── */
#define SLAVE_TRACK_MAX 8      /* max simultaneously-tracked slaves */
#define SLAVE_TIMEOUT_MS 30000 /* a slave is "active" if seen <30s ago */

/* ─── Heap monitor ─── */
#define HEAP_MON_INTERVAL_MS 60000 /* heap_monitor_task's steady-state loop period */

/* ─── GNSS UART + PPS pins ─── */
/* Device hostname: use lowercase letters, digits and hyphens (1-31 chars).
 * Give each device a unique name. Use "" for the MAC-derived name. */
#define DEVICE_HOSTNAME "TAG-ESP32-PTP-MASTER"
_Static_assert(sizeof(DEVICE_HOSTNAME) <= MAC_HOSTNAME_BUF_LEN,
               "DEVICE_HOSTNAME must be at most 31 characters");

#include "device_settings.h"

#define GNSS_UART_NUM UART_NUM_1
#define GNSS_UART_BAUD 115200
#define GNSS_TX_PIN 33
#define GNSS_RX_PIN 32
#define PPS_GPIO 20

/* Hardware PPS capture diagnostics. Keep correction off until PPS_CAPTURE
 * logs have been checked on the board. No wiring change is required. */
#define PPS_CAPTURE_APPLY_CORRECTION 1
#define PPS_CAPTURE_DIRECT_PHC 1 /* Raw register snapshot in the minimal ISR. */
#define GNSS_TIME_ASSOC_LOG 0 /* Full sentence logging is noisy at 5 Hz. */
#define PTP_RX_LOG_INTERVAL_MS 60000LL /* Aggregate healthy Delay_Req traffic. */
/* PLL_F80M is 80 MHz; the P4 timer prescaler must be at least 2. */
#define PPS_CAPTURE_RESOLUTION_HZ 40000000UL
_Static_assert(PPS_CAPTURE_RESOLUTION_HZ > 0 &&
               PPS_CAPTURE_RESOLUTION_HZ <= 40000000UL,
               "P4 GPTimer requires divider >= 2 from the 80 MHz source");
#define PPS_CAPTURE_MAX_DELAY_NS 100000ULL
#define PPS_CAPTURE_MAX_READ_WINDOW_NS 20000ULL
#define SERVO_MAX_READ_WINDOW_NS 5000ULL
#define TIMING_LOG_INTERVAL 10U
#define PPS_CADENCE_GATE_US 10U /* Tighten only after prediction-error validation. */
#define PPS_LABEL_MAX_COAST_SECONDS 5U /* Require fresh UTC confirmation after this gap. */
#define PPS_COMPARE_FITS 1 /* Identical acquisition samples, raw vs corrected. */
#define STARTUP_SEED_FIT_SAMPLES 16U
#define STARTUP_SEED_MAX_DRIFT_PPB 200.0
#define STARTUP_SEED_MAX_P90_NS 500.0
#define FREQUENCY_PERSIST_WRITES_ENABLED 1 /* Save stable calibration for the next boot. */
#define FREQUENCY_SAVE_SAMPLES 21U /* 30-second samples spanning >=10 minutes */
#define FREQUENCY_SAVE_SPREAD_PPB 200
#define FREQUENCY_SAVE_CHANGE_PPB 100
#define FREQUENCY_SAVE_INTERVAL_US 21600000000LL /* six hours per boot */

/* ─── Holdover ─── */
#define HOLDOVER_TIMEOUT_SEC 5

/* Post-holdover settling: keep advertising clockClass 7 until the servo
 * has been continuously LOCKED for this long after GNSS recovery. Prevents
 * downstream ptp4l clients from reacquiring/railing their servo while our
 * PHC is still settling from a COARSE STEP. */
#define POST_HOLDOVER_SETTLE_MS 30000 /* 30 s */

/* ─── Servo PI(D) tuning ───
 *
 * Two gain sets exist. The "fast" (KP/KI) pair is used during acquisition;
 * the "slow" (KP_SLOW/KI_SLOW/KD_SLOW) pair is the steady-state servo.
 *
 * PID tuning — KD term added to handle thermal transients.
 *
 *   KP_SLOW = 0.05     — proportional, responds to current averaged offset
 *   KI_SLOW = 0.001    — integral, learns crystal drift (~1000 s / ~17 min
 *                        timescale: 1/KI at the 1 Hz sample rate)
 *   KD_SLOW = 2.0      — derivative, reacts to rate of drift change
 *   D_WINDOW = 10      — derivative computed as slope of averaged offset
 *                        over the last 10 seconds, smoothing noise spikes.
 *
 * The D term is critical for tracking thermal transients during boot
 * warmup, where the crystal's natural frequency changes by hundreds of
 * ppb/sec. The integrator (KI) alone is too slow to catch this; the
 * derivative term sees the offset moving and adds immediate frequency
 * correction proportional to *how fast* it's diverging.
 *
 * Simulation against the actual recorded thermal-transient log:
 *   PI  (no D):  max avg offset 5,940 ns, lingering steady-state error
 *   PID (KD=2):  max avg offset 5,260 ns, drives to zero
 *
 * Steady-state (±300 ns receiver noise, 1 hour after settling, partially
 * obstructed sky view, urban jungle):
 *   30% of time within ±300 ns of true GNSS time
 *   74% of time within ±1 µs
 *   89% of time within ±2 µs
 *   Mean error -74 ns.
 *
 * SERVO_KD_ENABLE gates the D term off by default (set to 1 to re-enable). */
#define SERVO_KP 0.4 // was 0.7
#define SERVO_KI 0.3
#define SERVO_KP_SLOW 0.05
#define SERVO_TUNING_TRIAL 0 /* Original locked-servo gains; 1 selects lower-Ki trial. */
#define SERVO_KI_SLOW (SERVO_TUNING_TRIAL ? 0.00025 : 0.001)
#define SERVO_TUNING_LOG_ENABLED 1 /* Buffered 1 Hz locked-servo trace. */
#define SERVO_KD_SLOW 2.0
#define SERVO_D_WINDOW 10 /* derivative smoothing samples */
#define ADJ_SLEW_PPB_PER_S 100.0
#define SERVO_KD_ENABLE 0 // set to 1 to re-enable D term

/* Hardware output clamp for the PHC frequency adjustment. The ESP32-P4
 * EMAC accepts adjustments in the ±500,000 ppb (±500 ppm) range. The
 * actual crystal needs ~50 ppm of correction, so this is a sanity rail
 * to prevent runaway, not a tuning parameter. */
#define SERVO_FREQ_LIMIT_PPB 500000.0

/* Acquisition lock: two independent fit windows with phase <5 us,
 * residual drift <100 ppb, p90 residual <=5 us and >=24 clean samples.
 * Timing quality is checked separately from GNSS second association. */
#define LOCK_OFFSET_NS 5000LL
/* ACQUIRING sanity rail. A pre-lock offset beyond this bound cannot come
 * from normal acquisition (worst legitimate case is ~2.5 s: coarse-step
 * granularity plus a stale sentence_offset); it means the PHC or the GNSS
 * reference moved out from under the acquisition — a PPS edge captured
 * during an EMAC restart window, a receiver power-cycle, or a garbage
 * coarse step. ACQUIRING has no other exit path, so servo_task restarts
 * acquisition from UNLOCKED after ACQ_RAIL_STRIKES consecutive
 * beyond-rail samples (a lone outlier is skipped, not punished). */
#define MAX_STEP_NS 10000000000LL /* 10 s */
#define ACQ_RAIL_STRIKES 3

/* Consecutive HARD_REJECTs in SERVO_LOCKED that force a full re-acquire.
 * Defined here (not inside servo_task) so render_screen_servo, which is
 * defined earlier in the file, can display the streak against this limit. */
#define REJECT_STREAK_REACQUIRE 45

/* ─── Servo offset filtering windows ───
 *
 * NOTE: the median filter described in the following paragraph is currently
 * NOT WIRED INTO THE SIGNAL PATH — the servo runs directly off the 32-sample
 * running-mean averager below (g_avg_ring). MEDIAN_WINDOW, g_offset_history[],
 * and median_filter_reset() are retained as dormant scaffolding for a possible
 * future first-stage filter; the reset calls scattered through servo_task are
 * effectively no-ops. The commentary is kept for context if the filter is
 * ever restored.
 *
 * Median filter window. 9 samples kills bursts of up to 4 consecutive bad
 * PPS edges (the median is only corrupted when 5+ of 9 samples are bad).
 * Lag is ~4.5 s in steady state — invisible to PTP slaves because they
 * see the filtered PHC, not the raw PPS. Wider window beats fiddling
 * with PI gains for noisy-PPS hardware.
 *
 * Long-window running mean averager — the master servo's working signal.
 * PI control on a 5/9-sample median can't track a reference whose noise is
 * wider than the filter. The PPS source has wide RMS jitter; even a 9-sample
 * median rings on it. A 32-sample arithmetic mean cancels zero-mean noise
 * statistically (1/√32 ≈ 5.7× reduction) and yields a clean averaged-offset
 * signal. Trade-off: ~16 s lag on real motion, acceptable because PHC crystal
 * drift is slow, slaves see the disciplined PHC (not the lagged servo state),
 * and the slew-rate-limited output (ADJ_SLEW_PPB_PER_S) means the servo
 * physically cannot react to transients faster than the averager smooths
 * them — by design. With ~2 µs RMS PPS jitter under the new low-noise antenna
 * conditions, the 32-sample window gives ~0.35 µs RMS — adequate for sub-µs
 * lock. Memory: 256 bytes per averager. Cheap. */
#define MEDIAN_WINDOW 9
#define AVG_WINDOW 32

/* ─── Lock-quality tracking (OLED screen 2) ───
 * Ratio of raw PPS samples within ±2 µs of the averaged baseline. Operates
 * on the raw (un-averaged) offset so the displayed quality reflects what the
 * receiver is actually emitting, not the smoothed working signal — which is
 * always near zero by design.
 *
 * Calibration: in clean conditions raw is typically ±500 ns; on a poor
 * antenna with constellation churn it bursts to ±5-10 µs. ±2 µs is the
 * meaningful "is the receiver quiet right now" gate. */
#define LOCK_QUAL_WINDOW 64
#define LOCK_QUAL_GOOD_NS 2000 /* ±2 µs raw — was 1000 (and on avg signal) */

/* ─── GNSS signal monitoring (GSV/GSA) ───
 * SV_CHURN_PRN_MAX covers GPS(1-32) GLO(65-96) GAL(...) QZSS BeiDou; generous. */
#define SV_CHURN_PRN_MAX 192
#define GSV_MAX_SVS_PER_TALKER 32
#define GSV_TALKER_COUNT 6

/* ─── LED status indicator ─── */
#define LED_GPIO 2        // <-- set to your LED pin
#define LED_ACTIVE_HIGH 1 // 0 if LED is wired active-low
/* 3072 since 2026-10: 2048 left only ~250 B free on the bench (one log call could overflow) */
#define LED_TASK_STACK 3072
#define PPS_LED_TASK_STACK 3072 /* was 2048 inline: ~250 B free */
#define LED_TASK_PRIO 1 // low priority — never blocks anything
#define LED_TICK_MS 10  // pattern resolution

#define PPS_LED_GPIO 3        // <-- set to your second LED pin
#define PPS_LED_ACTIVE_HIGH 1 // 0 if active-low
#define PPS_LED_ON_MS 50      // how long the pulse stays lit (tunable)

/* ─── OLED (I2C SH1106 128x64) + screen-cycle button ─── */
#ifndef OLED_ENABLED
#define OLED_ENABLED 1 // Set to 0 for headless operation.
#endif

#define PIN_SDA 7
#define PIN_SCL 8

#define DISPLAY_BUTTON_GPIO 1       // <-- set to your button pin
#define DISPLAY_BUTTON_ACTIVE_LOW 1 // 1 if button shorts to GND with pull-up

#define DISPLAY_TASK_STACK 4096
#define DISPLAY_TASK_PRIO 1    // lowest meaningful priority
#define DISPLAY_REFRESH_MS 500 // 2 Hz refresh
#define DISPLAY_CYCLE_MS 5000  // Advance to the next page every 5 seconds.

#define BUTTON_TASK_STACK 3072 /* was 2048: ~250 B free */
#define BUTTON_TASK_PRIO 1
#define BUTTON_POLL_MS 20       // debounce poll interval
#define BUTTON_DEBOUNCE_TICKS 3 // 3 × 20ms = 60ms stable required

#define DISPLAY_NUM_SCREENS 5

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Type definitions
 * ═════════════════════════════════════════════════════════════════════════ */

/* ─── PTP wire-format structures (packed, on-the-wire layout) ─── */
#pragma pack(push, 1)
typedef struct
{
    uint8_t seconds_msb[2];
    uint8_t seconds_lsb[4];
    uint8_t nanoseconds[4];
} ptp_timestamp_t;

typedef struct
{
    uint8_t clock_identity[8];
    uint16_t port_number;
} ptp_port_id_t;

typedef struct
{
    uint8_t msg_type_transport;
    uint8_t version_ptp;
    uint16_t msg_length;
    uint8_t domain_number;
    uint8_t reserved1;
    uint16_t flags;
    int64_t correction_field;
    uint32_t reserved2;
    ptp_port_id_t source_port_id;
    uint16_t sequence_id;
    uint8_t control;
    int8_t log_msg_interval;
} ptp_header_t;

typedef struct
{
    ptp_header_t hdr;
    ptp_timestamp_t origin_timestamp;
} ptp_sync_msg_t;

typedef ptp_sync_msg_t ptp_delay_req_msg_t;

typedef struct
{
    ptp_header_t hdr;
    ptp_timestamp_t receive_timestamp;
    ptp_port_id_t requesting_port_id;
} ptp_delay_resp_msg_t;

typedef struct
{
    ptp_header_t hdr;
    ptp_timestamp_t origin_timestamp;
    int16_t current_utc_offset;
    uint8_t reserved;
    uint8_t grandmaster_priority1;
    uint8_t grandmaster_clock_class;
    uint8_t grandmaster_clock_accuracy;
    uint16_t grandmaster_clock_variance;
    uint8_t grandmaster_priority2;
    uint8_t grandmaster_identity[8];
    uint16_t steps_removed;
    uint8_t time_source;
} ptp_announce_msg_t;
#pragma pack(pop)

/* ─── BMCA dataset (Best Master Clock Algorithm comparison fields) ─── */
typedef struct
{
    uint8_t priority1;
    uint8_t clock_class;
    uint8_t accuracy;
    uint16_t variance;
    uint8_t priority2;
    uint8_t clock_id[8];
    uint16_t steps_removed; /* host order; 0 for the local (GM) dataset */
} bmca_dataset_t;

/* Which comparison step decided a BMCA outcome. Order mirrors bmca_compare(). */
typedef enum
{
    BMCA_FIELD_NONE = 0,
    BMCA_FIELD_STEPS_REMOVED, /* same GM identity: decided on stepsRemoved (Fig. 28) */
    BMCA_FIELD_PRIORITY1,
    BMCA_FIELD_CLOCK_CLASS,
    BMCA_FIELD_ACCURACY,
    BMCA_FIELD_VARIANCE,
    BMCA_FIELD_PRIORITY2,
    BMCA_FIELD_CLOCK_IDENTITY,
} bmca_field_t;

typedef enum
{
    BMCA_REASON_BETTER_ANNOUNCE = 1, /* MASTER -> PASSIVE: remote dataset beat ours      */
    BMCA_REASON_WORSE_ANNOUNCE,      /* PASSIVE -> MASTER: remote dataset no longer better */
    BMCA_REASON_ANNOUNCE_TIMEOUT,    /* PASSIVE -> MASTER: no Announce for > timeout      */
} bmca_reason_t;

#define BMCA_EVENT_RING 8

typedef struct
{
    int64_t t_ms;       /* uptime ms (esp_timer based, same base as g_boot_time_ms) */
    uint8_t to_master;  /* 1 = became MASTER, 0 = became PASSIVE */
    uint8_t reason;     /* bmca_reason_t */
    uint8_t decided_by; /* bmca_field_t (NONE for timeout) */
    uint8_t peer_valid; /* 0 for timeout */
    uint8_t peer_id[8];
} bmca_event_t;

/* Everything the web layer reports about BMCA. Written ONLY by ptp_rx_task,
 * read by httpd through the seqlock below. */
typedef struct
{
    bmca_dataset_t local; /* our dataset as used in the last evaluation */
    bool           local_valid;
    bmca_dataset_t peer; /* last remote dataset that passed the stability filter */
    bool           peer_valid;
    bool           peer_better; /* true => we are PASSIVE because of this peer */
    uint8_t        decided_by;  /* bmca_field_t of the last evaluation */
    uint8_t        cand_id[8];  /* stability-filter candidate (may differ from peer) */
    uint8_t        cand_count;  /* saturates at 255 */
    bool           cand_valid;
    int64_t        last_ann_rx_ms; /* uptime ms of last accepted Announce, 0 = never */
    uint32_t       role_changes;   /* lifetime count, not limited by the ring */
    bmca_event_t   ev[BMCA_EVENT_RING];
    uint8_t        ev_next;  /* index of next slot to write */
    uint8_t        ev_count; /* 0..BMCA_EVENT_RING */
} bmca_view_t;

/* Seqlock protecting g_bmca_view — single writer (ptp_rx_task), read by httpd.
 * "Uptime ms" everywhere in bmca_view_t means
 * esp_timer_get_time() / 1000 - g_boot_time_ms, the same base /api/status
 * uses for uptime_s. */
static bmca_view_t g_bmca_view;
static _Atomic uint32_t g_bmca_seq = 0;

/* Writer side — call ONLY from ptp_rx_task. Never nest begin/end. */
static inline void bmca_view_write_begin(void)
{
    uint32_t s = atomic_load_explicit(&g_bmca_seq, memory_order_relaxed);
    atomic_store_explicit(&g_bmca_seq, s + 1u, memory_order_relaxed); /* odd */
    atomic_thread_fence(memory_order_release);
}
static inline void bmca_view_write_end(void)
{
    uint32_t s = atomic_load_explicit(&g_bmca_seq, memory_order_relaxed);
    atomic_store_explicit(&g_bmca_seq, s + 1u, memory_order_release); /* even */
}

/* Reader side — httpd. Returns false if a consistent copy could not be taken.
 * No delay in the retry loop: the writer (ptp_rx_task, prio 7) cannot be
 * preempted by httpd (prio 5) on the same core, and its write sections are a
 * few hundred bytes of stores with no blocking calls, so an odd sequence
 * resolves within microseconds. If this still returns false, the caller must
 * respond 503 (never emit a torn object). */
static bool bmca_view_snapshot(bmca_view_t *out)
{
    for (int tries = 0; tries < 16; tries++)
    {
        uint32_t s1 = atomic_load_explicit(&g_bmca_seq, memory_order_acquire);
        if (s1 & 1u)
            continue; /* writer mid-update: retry */
        memcpy(out, (const void *)&g_bmca_view, sizeof(*out));
        atomic_thread_fence(memory_order_acquire);
        uint32_t s2 = atomic_load_explicit(&g_bmca_seq, memory_order_relaxed);
        if (s1 == s2)
            return true;
    }
    return false;
}

/* ─── Servo state machine ─── */
typedef enum
{
    SERVO_UNLOCKED = 0,
    SERVO_ACQUIRING,
    SERVO_LOCKED
} servo_state_t;

/* ─── Slave tracking entry ─── */
typedef struct
{
    uint8_t clock_id[8];
    int64_t last_seen_ms;
} slave_track_t;

/* ─── Delay_Resp work item ───
 * Carries the minimum needed to build a Delay_Resp off the receive thread:
 * the RX hardware timestamp (the value the slave actually needs), the
 * requesting port identity to echo back, and the sequenceId to echo. The
 * wall-clock instant we send the response is irrelevant to PTP math, so
 * deferring the send via this queue costs zero accuracy. */
typedef struct
{
    struct timespec rx_hw_ts;
    ptp_port_id_t req_port_id; /* echoed as requestingPortIdentity */
    uint16_t req_seq;          /* host order */
    int64_t req_correction;    /* Delay_Req correctionField, RAW network
                                * byte order — echoed verbatim into the
                                * Delay_Resp (IEEE 1588-2008 11.3.2 c).
                                * E2E transparent clocks in the path add
                                * their residence time here; dropping it
                                * (the old behavior: always 0) silently
                                * biased every slave's path delay. */
} delay_resp_job_t;

/* ─── LED status states ─── */
typedef enum
{
    LED_STATE_NO_LINK = 0, // Ethernet not up
    LED_STATE_ACQUIRING,   // link up, waiting for GNSS / servo not locked
    LED_STATE_LOCKED,      // servo locked, time is good
    LED_STATE_HOLDOVER,    // was locked, GNSS lost, drifting
    LED_STATE_FAULT,       // unrecoverable error
} led_state_t;

/* ─── GSV per-talker SNR accumulator ─── */
typedef struct
{
    /* Per-SV C/N₀ for the in-progress group (one entry per SV reported).
     * Cleared when a new sentence-1 arrives, accumulated as later
     * sentences arrive, snapshotted to globals on the final sentence. */
    uint8_t snr[GSV_MAX_SVS_PER_TALKER]; /* 0 = invalid / not reported */
    int count;                           /* last-seen sv_in_view field from the
                                          * GSV sentence header (i.e. what the
                                          * receiver claims for this group);
                                          * the true accumulated count is
                                          * derived by scanning snr[] in
                                          * gsv_publish_snapshot */
    int total_expected;                  /* from "sats in view" field */
} gsv_acc_t;

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Global state
 *
 * Grouped by subsystem. Each shared-across-tasks group keeps its protecting
 * spinlock declared right beside it.
 * ═════════════════════════════════════════════════════════════════════════ */

/* ─── Constants ─── */
static const char *TAG = "PTP_SERVER";
static const char *LED_TAG = "LED";
static uint8_t PTP_MCAST_MAC[6];

/* ─── Network / Ethernet ─── */
static esp_netif_t *g_eth_netif = NULL;
static SemaphoreHandle_t g_got_ip_sem = NULL;
static SemaphoreHandle_t g_link_down_sem = NULL; /* given by on_link_down, awaited by dhcp_fallback_task */
static volatile bool g_static_applied = false;
static int g_l2tap_fd = -1;
static esp_eth_handle_t g_eth_hndl = NULL;
static SemaphoreHandle_t g_eth_up_sem;
static _Atomic bool g_link_up = false;
static _Atomic bool g_l2tap_ready = false;
/* Timing-core readiness: the EMAC driver is started, the PHC is running, and
 * L2TAP is bound. This depends ONLY on the driver being started (esp_eth_start),
 * NOT on a peer being connected. The servo and pps tasks gate on this so the
 * clock disciplines to GNSS at power-on regardless of whether a slave/link is
 * present. PTP packet I/O (rx/tx tasks) gates on g_link_up instead, since that
 * genuinely needs a peer on the wire. */
static _Atomic bool g_phc_ready = false;
static _Atomic bool g_ptp_service_ready = false;
/* History omits the temporary startup slew, including base-rate verification. */
static _Atomic bool g_startup_phase_active = false;
static _Atomic bool g_recovery_phase_active = false;
/* Set true while emac_restart_preserve_phc() is tearing down / rebuilding the
 * MAC. servo_task must not issue esp_eth_ioctl PHC commands while this is set,
 * or it races the restart's PHC write on the other core. */
static _Atomic bool g_emac_restarting = false;

/* ─── OLED display ───
 * u8g2 is a non-static global: it's the display handle shared between
 * app_main (init), display_task, and every render_screen_* helper. */
u8g2_t u8g2;
static _Atomic uint8_t g_display_screen = 0; // 0..DISPLAY_NUM_SCREENS-1

/* ─── PTP identity / sequence counters ─── */
static uint8_t g_clock_id[8];
static uint8_t g_src_mac[6];

/* MAC-derived device identity.  Populated once in ethernet_init() and
 * installed on the netif immediately after esp_eth_start() in app_main.
 * Read-only after that, no locking needed.  Persists across cable
 * unplug/replug and DHCP restarts (netif property, not link property).
 * See components/mac_hostname/INTEGRATION.md for the full rationale.
 *
 *   g_hostname   - lower-dashed form given to DHCP/DNS/mDNS
 *                  (needs CONFIG_LWIP_MAX_HOSTNAME_LEN >= 64)
 *   g_host_line1 - "first-middle" (<= 20 chars) for the 21-col OLED
 *   g_host_line2 - "last"         (<= 12 chars) for the 21-col OLED    */
static char g_hostname[MAC_HOSTNAME_BUF_LEN];
static char g_host_line1[24];
static char g_host_line2[24];
static uint16_t g_sync_seq = 0;
static uint16_t g_announce_seq = 0;

/* ─── Sync-interval jitter instrumentation (read by web /api/health) ───
 * Records the spacing between consecutive Sync HW TX timestamps in a small
 * ring. The web layer computes min/max/mean/peak-to-peak on demand. Nominal
 * spacing is the Sync interval (1000 ms); spacing that widens or scatters
 * under load is the signature of ptp_tx_task being starved by the receive /
 * Delay_Resp path — the exact thing a flood test is looking for. */
#define SYNC_IVL_WIN 64
static int64_t g_sync_ivl_us[SYNC_IVL_WIN] = {0};
static uint32_t g_sync_ivl_head = 0;  /* next write index */
static uint32_t g_sync_ivl_count = 0; /* total intervals recorded (lifetime) */
static int64_t g_sync_prev_tx_ns = 0; /* previous Sync TX timestamp, ns */
static portMUX_TYPE g_sync_ivl_mux = portMUX_INITIALIZER_UNLOCKED;

/* Called once per Sync, with that Sync's HW TX timestamp. */
static void ptp_sync_jitter_note(const struct timespec *tx)
{
    int64_t now_ns = (int64_t)tx->tv_sec * 1000000000LL + tx->tv_nsec;
    portENTER_CRITICAL(&g_sync_ivl_mux);
    if (g_sync_prev_tx_ns != 0)
    {
        g_sync_ivl_us[g_sync_ivl_head] = (now_ns - g_sync_prev_tx_ns) / 1000;
        g_sync_ivl_head = (g_sync_ivl_head + 1) % SYNC_IVL_WIN;
        g_sync_ivl_count++;
    }
    g_sync_prev_tx_ns = now_ns;
    portEXIT_CRITICAL(&g_sync_ivl_mux);
}

/* Snapshot stats over the last min(count, SYNC_IVL_WIN) intervals (µs).
 * Returns lifetime interval count; *out_window is how many samples the
 * min/max/mean/last reflect. Called from the web layer (same TU). */
static uint32_t ptp_sync_jitter_stats(int64_t *out_min, int64_t *out_max,
                                      int64_t *out_mean, int64_t *out_last,
                                      uint32_t *out_window)
{
    int64_t local[SYNC_IVL_WIN];
    uint32_t count, head, n;
    portENTER_CRITICAL(&g_sync_ivl_mux);
    count = g_sync_ivl_count;
    head = g_sync_ivl_head;
    memcpy(local, g_sync_ivl_us, sizeof(local));
    portEXIT_CRITICAL(&g_sync_ivl_mux);

    n = (count < SYNC_IVL_WIN) ? count : SYNC_IVL_WIN;
    if (n == 0)
    {
        *out_min = *out_max = *out_mean = *out_last = 0;
        *out_window = 0;
        return 0;
    }
    int64_t mn = INT64_MAX, mx = INT64_MIN, sum = 0;
    for (uint32_t i = 0; i < n; i++)
    {
        int64_t v = local[(head + SYNC_IVL_WIN - 1 - i) % SYNC_IVL_WIN];
        if (v < mn)
            mn = v;
        if (v > mx)
            mx = v;
        sum += v;
    }
    *out_min = mn;
    *out_max = mx;
    *out_mean = sum / (int64_t)n;
    *out_last = local[(head + SYNC_IVL_WIN - 1) % SYNC_IVL_WIN];
    *out_window = n;
    return count;
}

/* ─── GNSS time + PPS edge state ─── */
static volatile uint64_t g_last_pps_phc_ns = 0;
static bool g_servo_sample_clean;
static int64_t g_servo_sample_us;
static uint64_t g_servo_raw_ns, g_servo_candidate_ns;
static time_t g_gnss_seconds = 0;
static int64_t g_gnss_sentence_rx_us = 0;
static const char *g_gnss_sentence_source = "none";
/* Set only by a fresh PPS-confirmed label, protected by g_gnss_spinlock. */
static int64_t g_gnss_trusted_utc, g_gnss_trusted_rx_us;
static portMUX_TYPE g_gnss_spinlock = portMUX_INITIALIZER_UNLOCKED;
/* Only mid-second epochs may label the next PPS. Keep a short queue so
 * messages parsed after an edge cannot hide the pre-edge candidate. */
typedef struct {
    time_t utc;
    int fraction_ms;
    int64_t rx_us;
} gnss_pps_label_t;
static gnss_pps_label_t g_pps_labels[8];
static unsigned g_pps_label_write;
static bool g_gnss_valid = false;

/* UART-task-owned diagnostics: preserve both sources before logging anomalies. */
typedef struct {
    char last_line[128];
    bool last_checksum, last_parsed, rejecting;
    uint32_t checksum_failures, bad_total, bad_event;
    int64_t first_bad_us, last_log_us;
} gnss_date_diag_t;
static gnss_date_diag_t g_gnss_date_diag[2]; /* RMC, ZDA */
typedef struct {
    int64_t rx_us;
    char time_field[16];
    char source[4];
    bool checksum_ok, parsed, fix_valid;
    uint32_t buffered_bytes;
} midsecond_rx_debug_t;
static midsecond_rx_debug_t g_midsecond_rx[16];
static uint32_t g_midsecond_rx_count, g_midsecond_queue_overwrites;
typedef struct {
    bool pending;
    uint32_t seq, rx_count, queue_overwrites, replaced;
    int64_t edge_us;
    gnss_pps_label_t queue[8];
    midsecond_rx_debug_t rx[16];
} midsecond_dump_t;
static midsecond_dump_t g_midsecond_dump;
static portMUX_TYPE g_midsecond_dump_lock = portMUX_INITIALIZER_UNLOCKED;

static void midsecond_report_dump(void)
{
    static midsecond_dump_t dump; /* low-priority report task only */
    portENTER_CRITICAL(&g_midsecond_dump_lock);
    dump = g_midsecond_dump;
    g_midsecond_dump.pending = false;
    portEXIT_CRITICAL(&g_midsecond_dump_lock);
    if (!dump.pending) return;
    ESP_LOGW("MID_DEBUG", "missing label seq=%lu edge_us=%lld rx_total=%lu queue_overwrites=%lu snapshots_suppressed=%lu",
             (unsigned long)dump.seq, (long long)dump.edge_us, (unsigned long)dump.rx_count,
             (unsigned long)dump.queue_overwrites, (unsigned long)dump.replaced);
    for (unsigned i = 0; i < 8; ++i) {
        gnss_pps_label_t q = dump.queue[i];
        if (q.rx_us)
            ESP_LOGI("MID_DEBUG", "queue slot=%u utc=%lld frac=%d age_us=%lld",
                     i, (long long)q.utc, q.fraction_ms, (long long)(dump.edge_us - q.rx_us));
    }
    unsigned n = dump.rx_count < 16 ? dump.rx_count : 16;
    for (unsigned i = 0; i < n; ++i) {
        midsecond_rx_debug_t r = dump.rx[(dump.rx_count - n + i) % 16];
        ESP_LOGI("MID_DEBUG", "%s time=%s rx_us=%lld age_us=%lld checksum=%d parsed=%d fix=%d buffered=%lu",
                 r.source, r.time_field, (long long)r.rx_us, (long long)(dump.edge_us - r.rx_us),
                 r.checksum_ok, r.parsed, r.fix_valid, (unsigned long)r.buffered_bytes);
    }
}

/* UART-task diagnostics only. Keep the last time-bearing sentences, including
 * bad checksums and parser failures, without logging every 5 Hz message. */
static void midsecond_record_rx(const char *line, int64_t rx_us, bool checksum_ok,
                                bool parsed, size_t buffered_bytes)
{
    if (strlen(line) < 7 || line[0] != '$' ||
        (memcmp(line + 3, "RMC", 3) && memcmp(line + 3, "ZDA", 3))) return;
    gnss_date_diag_t *date = &g_gnss_date_diag[memcmp(line + 3, "RMC", 3) ? 1 : 0];
    snprintf(date->last_line, sizeof(date->last_line), "%s", line);
    date->last_checksum = checksum_ok;
    date->last_parsed = parsed;
    if (!checksum_ok) date->checksum_failures++;
    midsecond_rx_debug_t entry = {.rx_us = rx_us, .checksum_ok = checksum_ok,
        .parsed = parsed, .buffered_bytes = buffered_bytes};
    memcpy(entry.source, line + 3, 3);
    const char *start = strchr(line, ',');
    if (start) {
        ++start;
        size_t n = strcspn(start, ",\r\n");
        if (n >= sizeof(entry.time_field)) n = sizeof(entry.time_field) - 1;
        memcpy(entry.time_field, start, n);
    }
    taskENTER_CRITICAL(&g_gnss_spinlock);
    entry.fix_valid = g_gnss_valid;
    g_midsecond_rx[g_midsecond_rx_count++ % 16] = entry;
    taskEXIT_CRITICAL(&g_gnss_spinlock);
}

static void gnss_queue_pps_label(const char *line, time_t utc, int64_t rx_us)
{
    const char *field = strchr(line, ',');
    if (!field || strlen(++field) < 7 || field[6] != '.')
        return;
    int ms = 0;
    int scale = 100;
    const char *p = field + 7;
    if (*p < '0' || *p > '9')
        return;
    while (*p >= '0' && *p <= '9')
    {
        if (scale)
        {
            ms += (*p - '0') * scale;
            scale /= 10;
        }
        ++p;
    }
    if (*p != ',' || ms < 400 || ms > 600)
        return;
    taskENTER_CRITICAL(&g_gnss_spinlock);
    if (g_pps_labels[g_pps_label_write % 8].rx_us)
        g_midsecond_queue_overwrites++;
    g_pps_labels[g_pps_label_write++ % 8] =
        (gnss_pps_label_t){.utc = utc, .fraction_ms = ms, .rx_us = rx_us};
    taskEXIT_CRITICAL(&g_gnss_spinlock);
}
static int g_utc_offset = 37; // TAI - UTC (update if leap second changes)

/* ISR-captured PPS PHC timestamp (sampled inside the PPS ISR).
 * Written by pps_isr_handler, read by pps_task. On the dual-core P4 these can
 * run on different cores simultaneously; g_pps_capture_lock serializes the
 * 64-bit ns value with its sequence counter so the read cannot tear. */
static portMUX_TYPE g_pps_capture_lock = portMUX_INITIALIZER_UNLOCKED;
static uint64_t g_pps_capture_ns = 0;
static uint32_t g_pps_capture_seq = 0;
/* Cadence state is PPS-task-owned; reporting reads a protected copy. */
static pps_gate_t g_pps_gate, g_pps_gate_report;
static _Atomic uint32_t g_pps_calibrated_hz = PPS_CAPTURE_RESOLUTION_HZ;
/* Protected by g_pps_capture_lock; drained by the 30-second report. */
static uint32_t g_pps_rejected_edges = 0;

static gptimer_handle_t g_pps_timer;
static uint32_t g_pps_timer_hz;
static timg_dev_t *g_pps_timer_hw;
static unsigned g_pps_timer_id;
#define PPS_RAW_QUEUE_SIZE 32U
_Static_assert(ATOMIC_INT_LOCK_FREE == 2, "Capture queue requires lock-free indices");
typedef struct {
    uint64_t edge, entry, before, after;
    int64_t observed_us;
    uint32_t seconds_before, subsecond, seconds_after, ctrl_before, ctrl_after;
    unsigned attempts;
} pps_raw_capture_t;
static pps_raw_capture_t g_pps_raw[PPS_RAW_QUEUE_SIZE];
static _Atomic unsigned g_pps_raw_head, g_pps_raw_tail, g_pps_raw_dropped;
typedef struct {
    uint64_t edge_ticks, entry_ticks, before_ticks, after_ticks;
    uint64_t phc_ns;
    uint64_t corrected_ns;
    uint64_t delay_ns, read_window_ns;
    int64_t isr_observed_us;
    uint64_t ioctl_window_ns;
    int64_t ioctl_difference_ns;
    bool ioctl_compare_valid;
    unsigned snapshot_attempts;
    unsigned ioctl_retries;
    bool valid;
} pps_capture_diag_t;
/* Published together with g_pps_capture_ns under g_pps_capture_lock. */
static pps_capture_diag_t g_pps_diag;

typedef enum {
    LABEL_OK, LABEL_NO_FIX, LABEL_CAPTURE_INVALID, LABEL_NO_MIDSECOND,
    LABEL_TOO_OLD, LABEL_TOO_CLOSE, LABEL_POST_EDGE, LABEL_WARMUP,
    LABEL_UTC_SEQUENCE, LABEL_PPS_INTERVAL, LABEL_COAST, LABEL_REASON_COUNT
} pps_label_reason_t;
static const char *const label_reason_names[LABEL_REASON_COUNT] = {
    "ok", "no_fix", "capture_invalid", "no_midsecond", "too_old",
    "too_close", "post_edge", "warmup", "utc_sequence", "pps_interval", "coast"
};
typedef struct {
    uint32_t reasons[LABEL_REASON_COUNT];
    uint32_t windows[6], retry_windows[6], window_missing, quality_rejects;
    uint32_t retry_samples, retry_reads, direct_retry_samples;
    uint32_t paired_count;
    uint64_t max_window_ns;
    int64_t raw_sum_ns, candidate_sum_ns;
} pps_timing_stats_t;
static pps_timing_stats_t g_timing_stats;
static portMUX_TYPE g_timing_stats_lock = portMUX_INITIALIZER_UNLOCKED;

typedef struct {
    int64_t sample_us, raw_ns, avg_ns;
    int32_t adj_ppb;
    double p_ppb, i_ppb, d_ppb;
} servo_tuning_sample_t;
#define SERVO_TUNING_QUEUE_SIZE 64U
static servo_tuning_sample_t g_servo_tuning_queue[SERVO_TUNING_QUEUE_SIZE];
static _Atomic unsigned g_servo_tuning_head, g_servo_tuning_tail, g_servo_tuning_drops;

/* One producer (servo), one consumer (low-priority diagnostics). */
static void servo_tuning_record(servo_tuning_sample_t sample)
{
    if (!SERVO_TUNING_LOG_ENABLED) return;
    unsigned head = atomic_load_explicit(&g_servo_tuning_head, memory_order_relaxed);
    if (head - atomic_load_explicit(&g_servo_tuning_tail, memory_order_acquire) == SERVO_TUNING_QUEUE_SIZE) {
        atomic_fetch_add(&g_servo_tuning_drops, 1);
        return;
    }
    g_servo_tuning_queue[head % SERVO_TUNING_QUEUE_SIZE] = sample;
    atomic_store_explicit(&g_servo_tuning_head, head + 1, memory_order_release);
}

static void servo_tuning_report(void)
{
    if (!SERVO_TUNING_LOG_ENABLED) return;
    /* Snapshot the head: never chase a producer indefinitely. */
    unsigned end = atomic_load_explicit(&g_servo_tuning_head, memory_order_acquire);
    unsigned tail = atomic_load_explicit(&g_servo_tuning_tail, memory_order_relaxed);
    while (tail != end) {
        servo_tuning_sample_t s = g_servo_tuning_queue[tail % SERVO_TUNING_QUEUE_SIZE];
        atomic_store_explicit(&g_servo_tuning_tail, ++tail, memory_order_release);
        ESP_LOGI("SERVO_TUNE", "sample_us=%lld raw_ns=%lld avg_ns=%lld adj_ppb=%ld "
                 "p_ppb=%.3f i_ppb=%.3f d_ppb=%.3f",
                 (long long)s.sample_us, (long long)s.raw_ns, (long long)s.avg_ns,
                 (long)s.adj_ppb, s.p_ppb, s.i_ppb, s.d_ppb);
    }
    ESP_LOGI("SERVO_TUNE_STATS", "trial=%d kp=%.6f ki=%.6f kd=%.6f avg_window=%u dropped=%u",
             SERVO_TUNING_TRIAL, (double)SERVO_KP_SLOW, (double)SERVO_KI_SLOW,
             SERVO_KD_ENABLE ? (double)SERVO_KD_SLOW : 0.0, AVG_WINDOW,
             atomic_load(&g_servo_tuning_drops));
}

/* Called by the low-priority report task, regardless of GSV freshness. */
static void pps_report_timing_stats(void)
{
    servo_tuning_report();
    pps_timing_stats_t s;
    pps_gate_t gate;
    portENTER_CRITICAL(&g_pps_capture_lock);
    gate = g_pps_gate_report;
    portEXIT_CRITICAL(&g_pps_capture_lock);
    uint32_t scale_hz = atomic_load(&g_pps_calibrated_hz);
    ESP_LOGI("PPS_QUEUE", "capacity=%u dropped=%u",
             PPS_RAW_QUEUE_SIZE, atomic_load(&g_pps_raw_dropped));
    ESP_LOGI("PPS_GATE", "calibrated=%d ticks_per_second=%lu scale_hz=%lu gate_us=%u "
             "accepted=%lu rejected=%lu missed_slots=%lu reacquired=%lu error_ticks=%lld max_error_ticks=%llu",
             gate.calibrated, (unsigned long)gate.period, (unsigned long)scale_hz,
             PPS_CADENCE_GATE_US, (unsigned long)gate.accepted, (unsigned long)gate.rejected,
             (unsigned long)gate.missed, (unsigned long)gate.reacquired,
             (long long)gate.last_error, (unsigned long long)gate.max_error);
    portENTER_CRITICAL(&g_timing_stats_lock);
    s = g_timing_stats;
    memset(&g_timing_stats, 0, sizeof(g_timing_stats));
    portEXIT_CRITICAL(&g_timing_stats_lock);
    ESP_LOGI("TIMING_STATS",
             "read_ns bins[<=4000,<=5000,<=8000,<=12000,<=20000,>20000]="
             "%lu,%lu,%lu,%lu,%lu,%lu unavailable=%lu max=%llu "
             "quality_rejects=%lu ioctl_retry_samples=%lu extra_reads=%lu direct_retry_samples=%lu",
             (unsigned long)s.windows[0], (unsigned long)s.windows[1],
             (unsigned long)s.windows[2], (unsigned long)s.windows[3],
             (unsigned long)s.windows[4], (unsigned long)s.windows[5],
             (unsigned long)s.window_missing, (unsigned long long)s.max_window_ns,
             (unsigned long)s.quality_rejects, (unsigned long)s.retry_samples,
             (unsigned long)s.retry_reads, (unsigned long)s.direct_retry_samples);
    ESP_LOGI("TIMING_STATS", "ioctl_retry_bins=%lu,%lu,%lu,%lu,%lu,%lu (same read_ns boundaries)",
             (unsigned long)s.retry_windows[0], (unsigned long)s.retry_windows[1],
             (unsigned long)s.retry_windows[2], (unsigned long)s.retry_windows[3],
             (unsigned long)s.retry_windows[4], (unsigned long)s.retry_windows[5]);
    ESP_LOGI("TIMING_STATS",
             "labels ok=%lu no_fix=%lu capture_invalid=%lu no_midsecond=%lu "
             "too_old=%lu too_close=%lu post_edge=%lu warmup=%lu utc_sequence=%lu pps_interval=%lu coast=%lu",
             (unsigned long)s.reasons[0], (unsigned long)s.reasons[1],
             (unsigned long)s.reasons[2], (unsigned long)s.reasons[3],
             (unsigned long)s.reasons[4], (unsigned long)s.reasons[5],
             (unsigned long)s.reasons[6], (unsigned long)s.reasons[7],
             (unsigned long)s.reasons[8], (unsigned long)s.reasons[9],
             (unsigned long)s.reasons[LABEL_COAST]);
    if (s.paired_count)
        ESP_LOGI("TIMING_STATS", "clean_pairs=%lu raw_mean=%lld ns candidate_mean=%lld ns",
                 (unsigned long)s.paired_count,
                 (long long)(s.raw_sum_ns / s.paired_count),
                 (long long)(s.candidate_sum_ns / s.paired_count));
}

static uint64_t pps_ticks_to_ns(uint64_t ticks)
{
    uint32_t hz = atomic_load(&g_pps_calibrated_hz);
    /* Split the conversion to avoid overflow for the free-running counter. */
    return (ticks / hz) * 1000000000ULL +
           (ticks % hz) * 1000000000ULL / hz;
}


/* ─── Servo working state ───
 * 64-bit values shared between pps_task and servo_task are guarded by
 * g_servo_spinlock. */
static portMUX_TYPE g_servo_spinlock = portMUX_INITIALIZER_UNLOCKED;
static double g_integral = 0;
static double g_freq_ppb = 0;
/* Last frequency adjustment ACTUALLY WRITTEN to the PHC, in ppb. Lock-free
 * mirror for emac_restart_preserve_phc (watchdog task): g_freq_ppb is a
 * software double (two 32-bit stores on RV32) written by servo_task WITHOUT
 * any lock, so a cross-core reader can tear it — and what the restart needs
 * to re-apply is precisely the int32 the hardware last received, not the
 * servo's internal double. Updated only when the ADJ ioctl actually went
 * through (servo_phc_ioctl returned true). Deliberately NOT reset on
 * re-acquire: the hardware keeps its last adjustment until the next ADJ
 * write, and this mirror tracks the hardware. */
static _Atomic int32_t g_freq_ppb_hw = 0;
static _Atomic int32_t g_frequency_learned_ppb = 0;
static _Atomic bool g_frequency_save_eligible = false;
static _Atomic uint32_t g_frequency_save_epoch = 0;
static bool g_frequency_nvs_ready;
static bool g_frequency_saved_valid;
static int32_t g_frequency_saved_ppb;

typedef struct {
    uint32_t magic, version;
    int32_t ppb;
    uint8_t mac[6], reserved[2];
} frequency_record_t;

static void frequency_seed_load(void)
{
    esp_err_t err = nvs_flash_init();
    if (err != ESP_OK) {
        ESP_LOGW("FREQ_NVS", "NVS unavailable (%s); using unseeded acquisition (no erase)", esp_err_to_name(err));
        return;
    }
    g_frequency_nvs_ready = true;
    nvs_handle_t handle;
    err = nvs_open("ptp_freq", NVS_READONLY, &handle);
    if (err != ESP_OK) {
        ESP_LOGI("FREQ_NVS", "No saved frequency available (%s); learning from PPS", esp_err_to_name(err));
        return;
    }
    frequency_record_t record = {0};
    size_t size = sizeof(record);
    err = nvs_get_blob(handle, "learned", &record, &size);
    nvs_close(handle);
    if (err != ESP_OK || size != sizeof(record) || record.magic != 0x50545046 ||
        record.version != 1 || llabs((long long)record.ppb) > 100000 ||
        memcmp(record.mac, g_src_mac, sizeof(record.mac))) {
        ESP_LOGI("FREQ_NVS", "No valid device frequency seed; learning from PPS");
        return;
    }
    int32_t ppb = record.ppb;
    err = esp_eth_ioctl(g_eth_hndl, ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &ppb);
    if (err == ESP_OK) {
        g_freq_ppb = ppb;
        atomic_store(&g_freq_ppb_hw, ppb);
        g_frequency_saved_ppb = ppb;
        g_frequency_saved_valid = true;
        ESP_LOGI("FREQ_NVS", "Applied saved seed %ld ppb; PPS verification still required", (long)ppb);
    } else ESP_LOGW("FREQ_NVS", "Seed apply failed: %s", esp_err_to_name(err));
}

/* Low-priority flash writes only after ten minutes of eligible steady lock.
 * The saved term excludes proportional/derivative phase corrections. */
static void frequency_save_task(void *arg)
{
    (void)arg;
    if (!FREQUENCY_PERSIST_WRITES_ENABLED)
        ESP_LOGI("FREQ_NVS", "Calibration writes paused for capture comparison; saved seed loading remains enabled");
    int64_t sum = 0, last_write_us = 0;
    int32_t low = INT32_MAX, high = INT32_MIN;
    unsigned samples = 0;
    uint32_t epoch = 0;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(30000));
        uint32_t current_epoch = atomic_load(&g_frequency_save_epoch);
        if (current_epoch != epoch) {
            epoch = current_epoch;
            samples = 0; sum = 0; low = INT32_MAX; high = INT32_MIN;
        }
        if (!FREQUENCY_PERSIST_WRITES_ENABLED || !g_frequency_nvs_ready || !atomic_load(&g_frequency_save_eligible)) {
            samples = 0; sum = 0; low = INT32_MAX; high = INT32_MIN;
            continue;
        }
        int32_t ppb = atomic_load(&g_frequency_learned_ppb);
        if (ppb < low) low = ppb;
        if (ppb > high) high = ppb;
        sum += ppb;
        if (++samples < FREQUENCY_SAVE_SAMPLES) continue;
        int32_t mean = (int32_t)(sum / samples);
        bool stable = high - low <= FREQUENCY_SAVE_SPREAD_PPB && llabs((long long)mean) <= 100000;
        samples = 0; sum = 0; low = INT32_MAX; high = INT32_MIN;
        int64_t now_us = esp_timer_get_time();
        if (!stable || (last_write_us && now_us - last_write_us < FREQUENCY_SAVE_INTERVAL_US) ||
            (g_frequency_saved_valid && llabs((long long)mean - g_frequency_saved_ppb) < FREQUENCY_SAVE_CHANGE_PPB)) continue;
        frequency_record_t record = {.magic = 0x50545046, .version = 1, .ppb = mean};
        memcpy(record.mac, g_src_mac, sizeof(record.mac));
        if (!g_settings_mutex) continue;
        xSemaphoreTake(g_settings_mutex, portMAX_DELAY);
        if (atomic_load(&g_seed_clear_pending)) {
            xSemaphoreGive(g_settings_mutex);
            continue;
        }
        nvs_handle_t handle;
        esp_err_t err = nvs_open("ptp_freq", NVS_READWRITE, &handle);
        if (err == ESP_OK) {
            err = nvs_set_blob(handle, "learned", &record, sizeof(record));
            if (err == ESP_OK) err = nvs_commit(handle);
            nvs_close(handle);
        }
        xSemaphoreGive(g_settings_mutex);
        if (err == ESP_OK) {
            g_frequency_saved_ppb = mean; g_frequency_saved_valid = true;
            last_write_us = now_us;
            ESP_LOGI("FREQ_NVS", "Saved stable frequency %ld ppb", (long)mean);
        } else ESP_LOGW("FREQ_NVS", "Save failed: %s", esp_err_to_name(err));
    }
}
static volatile int64_t g_last_offset = 0;
static volatile uint32_t g_pps_edge_count = 0;
/* PPS edges that no-fix coasting in pps_task did NOT label as a plain "+1 s"
 * (lifetime, never reset). Written only by pps_task inside g_servo_spinlock;
 * read by httpd as single aligned 32-bit loads. Diagnostic only: nothing
 * reads them back into the timing core.
 *   g_pps_coast_extra   - edges labelled with the same (or an earlier) second
 *                         than the previous edge: extra / glitch pulses.
 *   g_pps_coast_missing - whole seconds skipped between two labelled edges:
 *                         missing pulses.
 * Glitches while the fix is valid are handled by the GNSS path and are not
 * counted here. */
static volatile uint32_t g_pps_coast_extra = 0;
static volatile uint32_t g_pps_coast_missing = 0;
/* True when the most recently processed PPS edge is TRUSTED for deciding
 * which second is which: it arrived ~1 s (+/- PPS_REGULAR_TOL_US, monotonic
 * esp_timer, immune to PHC steps) after the previous edge, AND the GNSS time
 * seen at it is valid and exactly 1 s later than at the previous edge. Written
 * by pps_task inside g_servo_spinlock; servo_task snapshots it together with
 * g_last_pps_phc_ns. The coarse step and the sentence-offset derivation only
 * use trusted edges, so neither a glitch pulse nor a single bad-time sentence
 * can fix the PHC on the wrong second for the rest of the uptime. */
#define PPS_REGULAR_TOL_US 10000

/* Lifetime count of rejected PPS samples since boot. Persistent diagnostic
 * shown on OLED screen 2: lets you tell at a glance whether the board has
 * rejected anything (e.g. during an unattended holdover recovery) even after
 * the streak self-healed back to zero. Never reset on re-acquire — boot only. */
static volatile uint32_t g_total_rejects = 0;

/* The hardware clock is compared with an independently confirmed GNSS epoch.
 * Absolute PHC writes are restricted to acquisition before PTP service opens. */
static volatile bool g_phc_stepped = false;
static volatile uint64_t g_gnss_pps_ns = 0;
static volatile bool g_gnss_pps_valid = false;
static volatile int g_sentence_offset = -1;

/* Diagnostics compare the independently confirmed GNSS epoch with the PHC.
 * A persistent disagreement degrades the advertised class; online recovery
 * never steps the serving clock. See UPSTREAM_REVIEW.md for this policy choice. */
static volatile bool g_seconds_agree = false;
static volatile int32_t g_seconds_diff = 0;
static volatile uint32_t g_seconds_disagree_n = 0;
static volatile int64_t g_phc_offset_ns = 0; /* measured steady-state offset */

/* Live reject-streak counter for OLED screen 2. Mirrors servo_task's
 * consecutive HARD_REJECT count so the display can warn before a wedge would
 * force re-acquire. Written by servo_task, read by render_screen_servo. */
static volatile uint32_t g_consecutive_rejects = 0;

/* Servo offset median filter (sliding window). */
static int64_t g_offset_history[MEDIAN_WINDOW] = {0};
static int g_offset_history_count = 0;
static int g_offset_history_idx = 0;

/* Long-window running-mean averager (the servo's working signal). */
static int64_t g_avg_ring[AVG_WINDOW] = {0};
static int64_t g_avg_sum = 0;
static int g_avg_count = 0;
static int g_avg_idx = 0;

/* Derivative-term state: ring buffer of recent averaged offsets. The D term
 * is the slope of avg over the last SERVO_D_WINDOW samples. Smoothing the
 * derivative this way is the standard way to avoid the "D amplifies noise"
 * problem in PID controllers. (Paired with the averager — see avg_reset.) */
static int64_t g_d_ring[SERVO_D_WINDOW] = {0};
static int g_d_count = 0;
static int g_d_idx = 0;

/* ─── Lock-quality + raw-spread tracking (OLED screen 2) ─── */
static uint8_t g_lock_qual_ring[LOCK_QUAL_WINDOW] = {0};
static uint8_t g_lock_qual_idx = 0;
static uint8_t g_lock_qual_count = 0;
/* Recent raw-offset range, updated alongside the quality ring. Used by
 * screen 2 to show "PPS jitter span" without needing another data structure. */
static int64_t g_qual_raw_min = INT64_MAX;
static int64_t g_qual_raw_max = INT64_MIN;
static uint8_t g_qual_raw_samples = 0; /* counter so we reset bounds periodically */

/* ─── Holdover / post-holdover settling ─── */
static time_t g_last_gnss_update = 0;
/* esp_timer ms of the last RMC that carried a valid fix (written with
 * g_gnss_seconds under g_gnss_spinlock). pps_task treats the GNSS time as
 * invalid once it is older than GNSS_FRESH_MS: g_gnss_valid alone never
 * expires, so a silent NMEA stream (UART fault, receiver hang) with PPS still
 * running used to feed a frozen second into the reference. One RMC per
 * second puts the age at a PPS edge near 0.8 s; 1.5 s also coasts through a
 * single dropped sentence instead of labelling that edge a second late. */
#define GNSS_FRESH_MS 1500
static volatile int64_t g_last_rmc_ms = 0;
static bool g_holdover = true;
/* Servo owns the history; only compact atomic results cross task boundaries. */
static clock_quality_t g_clock_quality;
static _Atomic uint16_t g_quality_variance = 0xffff;
// Packed last successfully transmitted Announce quality; zero means none sent.
static _Atomic uint32_t g_announced_quality = 0;
static _Atomic uint32_t g_quality_error_ns = 0xffffffffU;
static _Atomic uint32_t g_quality_history_minutes;
static _Atomic uint32_t g_quality_holdover_60s_ns, g_quality_holdover_1h_ns;
static volatile int64_t g_lock_acquired_ms = 0; /* esp_timer ms when SERVO_LOCKED entered */
static volatile bool g_settled_after_holdover = false;
/* Phase convergence as judged by servo_task (single writer; bools so other
 * tasks never read a torn 64-bit offset). clockClass 6 is only (re)declared
 * once the averaged phase is inside CLASS6_MAX_OFFSET_NS with a full averager
 * and no rejects, and is withdrawn while it is beyond CLASS6_DEMOTE_NS or the
 * servo is rejecting samples: a timer alone let the box advertise class 6
 * while 100-300 us off after a holdover. */
#define CLASS6_MAX_OFFSET_NS 10000LL
#define CLASS6_DEMOTE_NS 50000LL
#define CLASS6_DEMOTE_REJECTS 5
static volatile bool g_phase_converged = false;
static volatile bool g_phase_degraded = false;

/* Latches true the first time the servo reaches SERVO_LOCKED with valid GNSS
 * time since boot. Until then the PHC has never held real time, so we must
 * advertise clockClass 248 (never-synchronized) rather than 7 (holdover).
 * Once latched it stays true for the rest of this power cycle: a clock that
 * was once locked and is now coasting IS legitimately in holdover. Not reset
 * on re-acquire or holdover entry — those are coasting on a known-good clock. */
static volatile bool g_ever_locked = false;

/* ─── BMCA ─── */
static bmca_dataset_t g_best_master = {0};
/* Boots NOT master (PTP LISTENING): nothing is transmitted until either a
 * better master has been heard (stay PASSIVE) or no Announce has been heard
 * for ANNOUNCE_TIMEOUT_SEC since the link came up (bmca_timeout_check ->
 * MASTER). Booting as MASTER made every reboot transmit Sync with a PHC still
 * at 1970 until three Announces from the other grandmaster had been heard. */
static bool g_i_am_master = false;
static bmca_dataset_t g_candidate_master = {0};
static int g_candidate_count = 0;
static time_t g_last_announce_rx = 0;
static unsigned g_announce_timeout_sec = ANNOUNCE_TIMEOUT_SEC;

/* Runtime-settable priority1/priority2 (POST /api/bmca/priority). RAM-only,
 * NOT persisted to NVS: a reboot restores the defaults. Deliberate — NVS
 * writes stall both cores' caches (rule 1.2.2 of the BMCA instrumentation
 * handover), and NVS is not even initialised in this firmware. */
#define PTP_PRIORITY1_DEFAULT 128
#define PTP_PRIORITY2_DEFAULT 128
static _Atomic uint8_t g_priority1 = PTP_PRIORITY1_DEFAULT;
static _Atomic uint8_t g_priority2 = PTP_PRIORITY2_DEFAULT;

/* Packed copy of the dataset last placed on the wire by send_announce():
 * clock_class | accuracy<<8 | priority1<<16 | priority2<<24. Lets httpd
 * report bmca.local while MASTER without calling build_local_dataset() (see
 * the no-side-effects rule on advertised_clock_class()). 0 until the first
 * Announce is successfully sent after startup phase verification. */
static _Atomic uint32_t g_local_ds_packed = 0;
static uint16_t g_local_ds_variance = 0xffff;
static portMUX_TYPE g_local_ds_lock = portMUX_INITIALIZER_UNLOCKED;

/* Set (if ever enabled) at the commented-out ETH_CMD_S_PROMISCUOUS site in
 * app_main. Real state for the JSON "promiscuous" field. */
static bool g_promiscuous = false;

/* ─── Slave tracking ─── */
static slave_track_t g_slaves[SLAVE_TRACK_MAX] = {0};
static portMUX_TYPE g_slaves_spinlock = portMUX_INITIALIZER_UNLOCKED;

/* ─── Delay_Resp producer/consumer + L2TAP TX serialization ───
 * g_delay_resp_q decouples Delay_Req receipt (ptp_rx_task) from Delay_Resp
 * transmission (delay_resp_task), so a Delay_Req flood can't stall the
 * receive loop or starve Sync/Announce. g_l2tap_tx_mtx serializes writes to
 * the shared g_l2tap_fd now that two tasks (delay_resp_task and ptp_tx_task)
 * transmit concurrently on the dual-core P4. g_delay_resp_drops counts items
 * dropped when the queue is full (graceful: the slave just loses one sample). */
static QueueHandle_t g_delay_resp_q = NULL;
static SemaphoreHandle_t g_l2tap_tx_mtx = NULL;
static _Atomic uint32_t g_delay_resp_drops = 0;
#define DELAY_RESP_Q_DEPTH 64

/* ─── LED status ─── */
/* Single shared state — written by app code, read by LED task. _Atomic
 * gives lock-free safe reads/writes on a 32-bit value. */
static _Atomic led_state_t s_led_state = LED_STATE_NO_LINK;

/* ─── Display / uptime bookkeeping ─── */
static volatile int64_t g_lock_start_ms = 0; /* when servo entered LOCKED (lock-duration display) */
static volatile int64_t g_boot_time_ms = 0;  /* boot time (uptime display) */

/* ─── GNSS signal-quality public state ───
 * Read by OLED screen 3 and gnss_signal_task; populated by parse_gsv /
 * parse_gsa / gsv_publish_snapshot. */
static portMUX_TYPE g_gnss_sig_lock = portMUX_INITIALIZER_UNLOCKED;
static uint8_t g_gnss_snr_avg = 0;
static uint8_t g_gnss_snr_min = 0;
static uint8_t g_gnss_snr_max = 0;
static uint8_t g_gnss_sv_in_view = 0;
static uint8_t g_gnss_sv_used = 0;
static int64_t g_gnss_sig_last_update_ms = 0;

/* One GSV SNR accumulator per talker (see talker_index for the mapping). */
static gsv_acc_t g_gsv_acc[GSV_TALKER_COUNT];

/* Bounded, per-PRN sky view. Multiple signal bands update the same SV.
 * Protected by g_gnss_sig_lock; stale entries are omitted by the web API. */
typedef struct {
    int64_t seen_ms;
    uint16_t prn;
    int16_t elevation, azimuth, cn0; /* -1 means not reported */
} web_satellite_t;
static web_satellite_t g_web_sats[GSV_TALKER_COUNT][GSV_MAX_SVS_PER_TALKER];
typedef struct {
    int64_t seen_ms;
    uint32_t message_seconds[10];
    uint16_t message_counts[10];
    uint8_t visible;
    uint8_t pending_visible;
    int expected, next_sentence;
    int64_t started_ms, completed_ms;
    int count;
    float low, average, high;
    int16_t cn0[GSV_MAX_SVS_PER_TALKER];
} web_gsv_band_t;
static web_gsv_band_t g_web_bands[GSV_TALKER_COUNT][16];
static struct { int expected, next; int64_t started_ms; } g_web_gsv_cycle[GSV_TALKER_COUNT];

/* Latest receiver-reported GSV total for each talker.
 *
 * If a fresh $GNGSV combined report exists, it takes precedence over the
 * individual GP/GL/GA/GB reports so satellites are not counted twice.
 */
#define GSV_COUNT_FRESH_MS 2500

static uint8_t g_gsv_view_by_talker[GSV_TALKER_COUNT] = {0};
static int64_t g_gsv_view_seen_ms[GSV_TALKER_COUNT] = {0};

/* Used to prevent an old GGA count remaining displayed if GGA stops. */
static int64_t g_gga_last_update_ms = 0;
/* Web-only observations; protected by g_gnss_sig_lock, never read in ISR. */
static gnss_ui_navigation_t g_web_navigation;
static uint8_t g_web_used_prns[4][32];
static int64_t g_web_used_seen_ms[4];
static int64_t g_web_used_cycle_ms[4];

/* PPS edge-to-edge jitter tracking. Captures measured PPS interval
 * noise BEFORE the servo processes it. pps_task pushes one sample per edge;
 * gnss_signal_task reads and zeroes the accumulators every 30 s.
 *
 * The sample is (interval_ns - 1,000,000,000): zero = perfect 1 Hz cadence,
 * non-zero includes receiver timing noise, ISR latency variation, and PHC
 * frequency error or time steps. It does not isolate receiver quality.
 *
 * Tracked as min/max/sum_of_abs/count rather than a ring buffer so we don't
 * burn 480 bytes of RAM and stddev arithmetic for each report. */
static portMUX_TYPE g_pps_jit_lock = portMUX_INITIALIZER_UNLOCKED;
static int64_t g_pps_jit_min_ns = INT64_MAX;
static int64_t g_pps_jit_max_ns = INT64_MIN;
static int64_t g_pps_jit_sum_abs_ns = 0; /* sum of |interval-1e9| for mean-abs */
static uint32_t g_pps_jit_count = 0;
static uint32_t g_pps_jit_outliers = 0; /* samples beyond ±100 µs */

/* SV churn — set of PRNs currently used in the fix, plus enter/exit counters
 * over the report window. Updated by parse_gsa. */
static portMUX_TYPE g_sv_churn_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t g_sv_entries = 0;  /* PRNs newly added to fix this window */
static uint32_t g_sv_exits = 0;    /* PRNs newly removed from fix this window */
static uint32_t g_sv_gsa_seen = 0; /* GSA sentences observed this window */

/* Per-talker active-SV bitmap, for churn detection. Same talker indexing as
 * g_gsv_acc (talker_index). PRNs above SV_CHURN_PRN_MAX are silently dropped
 * — covers all current civilian GNSS signals. */
static uint8_t g_sv_active_per_talker[GSV_TALKER_COUNT][SV_CHURN_PRN_MAX / 8];

/* ─── Health monitoring / watchdog progress tracking ─── */
static volatile uint64_t g_last_progress_phc_s = 0;
static volatile uint64_t g_last_progress_check_ms = 0;
static volatile uint32_t g_emac_restart_count = 0;

/* Heap baseline for the JSON heap_leak field — promoted out of
 * heap_monitor_task's local so status_handler can read it. 0 = not yet
 * measured (the task waits 10 s after boot before taking it). */
static _Atomic uint32_t g_heap_baseline_free = 0;

/* ─── Watchdog health, for the JSON "wdt" object ───
 * Written only by watchdog_task, read by httpd. last_alert_uptime_s is
 * uptime in whole SECONDS (not ms): _Atomic int64_t is not lock-free on this
 * 32-bit RISC-V core, and a torn 64-bit read here would show a garbage
 * "last alert" age on the dashboard. */
typedef enum
{
    WDT_ARMING = 0,
    WDT_OK,
    WDT_PHC_FROZEN,
    WDT_HEAP_CRITICAL,
    WDT_RESTART_LIMIT
} wdt_state_t;
static _Atomic uint8_t g_wdt_state = WDT_ARMING;
static _Atomic uint32_t g_wdt_alerts = 0;         /* count of checks that found a problem */
static _Atomic uint32_t g_wdt_last_alert_s = 0;   /* uptime seconds, 0 = never */

/* ─── Task handle ─── */
static TaskHandle_t servo_task_handle = NULL;

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Forward declarations
 * ═════════════════════════════════════════════════════════════════════════ */
static int bmca_compare(const bmca_dataset_t *a, const bmca_dataset_t *b, bmca_field_t *field);
static void announce_to_dataset(const ptp_announce_msg_t *ann, bmca_dataset_t *ds);
static void bmca_update(const bmca_dataset_t *remote);
static void handle_announce(const uint8_t *payload, size_t len);
static const char *bmca_field_str(uint8_t f);
static const char *bmca_reason_str(uint8_t r);
static void emac_get_time(struct timespec *ts);
static void pps_isr_handler(void *arg);
static time_t my_timegm(struct tm *tm);
static void median_filter_reset(void);
static esp_err_t l2tap_init(void);
static bool phc_start_blocking(void);
static bool timing_core_bringup(void);
static void apply_static_ip(esp_netif_t *netif);

static void display_task(void *arg);
static void button_task(void *arg);
static void render_screen_main(void);
static void render_screen_servo(void);
static void render_screen_gnss(void);
static void render_screen_network(void);
static void render_screen_timing_cfg(void);
static void slave_track_seen(const uint8_t *mac);
static int slave_active_count(void);
static void enqueue_delay_req(const uint8_t *ptp_payload, size_t len,
                              const struct timespec *rx_hw_ts);
static void delay_resp_task(void *arg);

/* LED status API (public, non-static) — defined in the LED section, which
 * appears after the servo/timing core that calls led_set_state. */
void led_set_state(led_state_t new_state);
void led_start(void);

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Task stack registry
 *
 * uxTaskGetSystemState()/TaskStatus_t exposes each task's high-water mark
 * but NOT the stack size it was created with, so the JSON "stack_bytes"
 * field (used by the dashboard to compute % stack used) has to come from
 * somewhere else. task_create_tracked() is a drop-in xTaskCreate() that also
 * records the requested stack size here; status_handler looks it up by name.
 * Tasks this file doesn't create itself ("main", "httpd") are registered
 * directly with task_reg_add(). Unknown names resolve to JSON null — never
 * an invented number.
 * ═════════════════════════════════════════════════════════════════════════ */
#define TASK_REG_MAX 24
typedef struct
{
    char name[configMAX_TASK_NAME_LEN];
    uint32_t stack_bytes;
} task_reg_t;
static task_reg_t g_task_reg[TASK_REG_MAX];
static _Atomic uint32_t g_task_reg_n = 0;

static void task_reg_add(const char *name, uint32_t stack_bytes)
{
    uint32_t i = atomic_load(&g_task_reg_n);
    if (i >= TASK_REG_MAX)
        return;
    strlcpy(g_task_reg[i].name, name, sizeof(g_task_reg[i].name));
    g_task_reg[i].stack_bytes = stack_bytes;
    atomic_store(&g_task_reg_n, i + 1); /* publish after the entry is written */
}

static BaseType_t task_create_tracked(TaskFunction_t fn, const char *name,
                                      uint32_t stack_bytes, void *arg,
                                      UBaseType_t prio, TaskHandle_t *out)
{
    task_reg_add(name, stack_bytes);
    return xTaskCreate(fn, name, stack_bytes, arg, prio, out);
}

static long task_reg_lookup(const char *name) /* -1 => unknown => JSON null */
{
    uint32_t n = atomic_load(&g_task_reg_n);
    for (uint32_t i = 0; i < n; i++)
        if (strcmp(g_task_reg[i].name, name) == 0)
            return (long)g_task_reg[i].stack_bytes;
    return -1;
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Small helpers
 *
 * Self-contained utilities used across the file: UTC time conversion, servo
 * filter resets, and the holdover-advertise / local-BMCA-dataset builders.
 * ═════════════════════════════════════════════════════════════════════════ */

static time_t my_timegm(struct tm *tm)
{
    /* Pure-arithmetic UTC conversion. No heap allocation, no newlib env
     * or timezone bookkeeping (which leaks small bytes per setenv/tzset
     * cycle in ESP-IDF's newlib build).
     *
     * Computes seconds since 1970-01-01 00:00:00 UTC from a struct tm
     * already expressed in UTC. Same semantics as the old function. */
    static const int days_in_month[12] = {
        31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};

    int year = tm->tm_year + 1900;
    int mon = tm->tm_mon;   /* 0-11 */
    int mday = tm->tm_mday; /* 1-31 */

    /* Defensive: never index days_in_month[] out of range, no matter what a
     * caller passes. A bad month means a bad sentence; clamp rather than read
     * out of bounds. Callers are expected to range-check first (see parse_rmc
     * / parse_zda), this is belt-and-suspenders. */
    if (mon < 0)
        mon = 0;
    else if (mon > 11)
        mon = 11;
    int hour = tm->tm_hour;
    int min = tm->tm_min;
    int sec = tm->tm_sec;

    /* Days from 1970-01-01 to Jan 1 of `year` */
    long days = 0;
    for (int y = 1970; y < year; y++)
    {
        days += 365;
        if ((y % 4 == 0 && y % 100 != 0) || (y % 400 == 0))
            days += 1; /* leap year */
    }

    /* Days from Jan 1 to start of `mon` in `year` */
    for (int m = 0; m < mon; m++)
    {
        days += days_in_month[m];
        if (m == 1 &&
            ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0)))
            days += 1; /* February in leap year */
    }

    /* Add day of month (1-based) */
    days += mday - 1;

    /* Convert to seconds since epoch */
    return (time_t)days * 86400 + hour * 3600 + min * 60 + sec;
}

/* CURRENTLY UNUSED: the median filter arrays are never written or read
 * outside this reset (grep for g_offset_history). Kept in place — along
 * with the calls scattered through servo_task — as dormant scaffolding
 * for a possible future first-stage filter. See the "Servo offset
 * filtering windows" comment block in the configuration section. */
static void median_filter_reset(void)
{
    g_offset_history_count = 0;
    g_offset_history_idx = 0;
    for (int i = 0; i < MEDIAN_WINDOW; i++)
        g_offset_history[i] = 0;
}

static inline void avg_reset(void)
{
    for (int i = 0; i < AVG_WINDOW; i++)
        g_avg_ring[i] = 0;
    g_avg_sum = 0;
    g_avg_count = 0;
    g_avg_idx = 0;
    /* Reset D state too — they're conceptually paired (both derived
     * from the running mean). */
    for (int i = 0; i < SERVO_D_WINDOW; i++)
        g_d_ring[i] = 0;
    g_d_count = 0;
    g_d_idx = 0;
    g_phase_converged = false;
    g_phase_degraded = false;
}

static inline bool holdover_advert_ro(bool *can_latch)
{
    if (can_latch) *can_latch = false;
    if (g_holdover || atomic_load(&g_recovery_phase_active) || !g_seconds_agree)
        return true;
    if (!g_settled_after_holdover)
    {
        int64_t now_ms = esp_timer_get_time() / 1000;
        if (g_lock_acquired_ms == 0 || now_ms - g_lock_acquired_ms < POST_HOLDOVER_SETTLE_MS ||
            !g_phase_converged)
            return true;
        if (can_latch) *can_latch = true;
        return false;
    }
    return g_phase_degraded;
}

static inline bool advertise_as_holdover(void)
{
    bool latch = false;
    bool h = holdover_advert_ro(&latch);
    if (latch)
        g_settled_after_holdover = true;
    return h;
}

/* PTP clockClass selection (IEEE 1588-2008 Table 5):
 *   248 — DEFAULT: clock has never synchronized to its primary reference.
 *           Slaves treat this as unsynchronized / lowest-trust.
 *     7 — HOLDOVER: WAS locked to GNSS, now coasting within holdover spec.
 *     6 — LOCKED:   actively disciplined to GNSS.
 * The 248 state is mutually exclusive with 6/7 and takes precedence: a clock
 * that has never been correct cannot be "in holdover". */
static inline uint8_t advertised_clock_class(void)
{
    if (!g_ever_locked)
        return 248;
    if (!advertise_as_holdover()) return 6;
    return atomic_load(&g_quality_error_ns) > CQ_HOLDOVER_SPEC_NS ? 187 : 7;
}

static void build_local_dataset(bmca_dataset_t *ds)
{
    ds->priority1 = atomic_load(&g_priority1);

    // Dynamic depending on GNSS lock + post-holdover settling + never-locked
    uint8_t cc = advertised_clock_class();
    ds->clock_class = cc;
    /* Measured phase allowance or modeled holdover error; unknown -> 0xFE. */
    uint32_t error_ns = atomic_load(&g_quality_error_ns);
    ds->accuracy = cc == 248 || error_ns == UINT32_MAX ? 0xFE : cq_accuracy(error_ns);

    ds->variance = cc == 6 ? atomic_load(&g_quality_variance) : 0xffff;
    ds->priority2 = atomic_load(&g_priority2);
    memcpy(ds->clock_id, g_clock_id, 8);
    ds->steps_removed = 0; /* we ARE the grandmaster of this dataset */
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: EMAC PHC + PTP wire helpers
 *
 * Reading the hardware PHC clock and (de)serializing PTP wire structures.
 * emac_get_time is a task-side helper. The PPS ISR reads registers directly.
 * l2tap_send_ptp wraps
 * a PTP payload in an Ethernet frame and transmits it via the L2TAP fd,
 * optionally returning the hardware TX timestamp.
 * ═════════════════════════════════════════════════════════════════════════ */

static IRAM_ATTR unsigned emac_read_time(struct timespec *ts)
{
    eth_mac_time_t t1 = {0}, t2 = {0};

    /*
     * Detect torn reads across the second-boundary register update.
     * The hardware updates the seconds register a few ns after the
     * nanoseconds counter rolls over to 0, so reading tv_nsec=N
     * (large) with tv_sec=M can race against tv_nsec=0 with tv_sec=M
     * (when the hardware really meant tv_sec=M+1).
     *
     * This legacy double-read helper is now task-only. PPS capture uses
     * one bracketed subsecond register read with task-side validation.
     */
    esp_eth_ioctl(g_eth_hndl, ETH_MAC_ESP_CMD_G_PTP_TIME, &t1);
    esp_eth_ioctl(g_eth_hndl, ETH_MAC_ESP_CMD_G_PTP_TIME, &t2);

    if (t2.seconds < t1.seconds ||
        (t2.seconds == t1.seconds && t2.nanoseconds < t1.nanoseconds))
    {
        eth_mac_time_t t3 = {0};
        esp_eth_ioctl(g_eth_hndl, ETH_MAC_ESP_CMD_G_PTP_TIME, &t3);
        ts->tv_sec = t3.seconds;
        ts->tv_nsec = t3.nanoseconds;
        return 1; /* One extra ioctl read after the initial pair. */
    }

    ts->tv_sec = t2.seconds;
    ts->tv_nsec = t2.nanoseconds;
    return 0;
}

static IRAM_ATTR void emac_get_time(struct timespec *ts)
{
    (void)emac_read_time(ts);
}

static void encode_ptp_timestamp(ptp_timestamp_t *dst, const struct timespec *src)
{
    uint64_t sec = (uint64_t)src->tv_sec;
    uint32_t ns = (uint32_t)src->tv_nsec;
    dst->seconds_msb[0] = (sec >> 40) & 0xFF;
    dst->seconds_msb[1] = (sec >> 32) & 0xFF;
    dst->seconds_lsb[0] = (sec >> 24) & 0xFF;
    dst->seconds_lsb[1] = (sec >> 16) & 0xFF;
    dst->seconds_lsb[2] = (sec >> 8) & 0xFF;
    dst->seconds_lsb[3] = (sec >> 0) & 0xFF;
    dst->nanoseconds[0] = (ns >> 24) & 0xFF;
    dst->nanoseconds[1] = (ns >> 16) & 0xFF;
    dst->nanoseconds[2] = (ns >> 8) & 0xFF;
    dst->nanoseconds[3] = (ns >> 0) & 0xFF;
}

static void build_ptp_header(ptp_header_t *h, uint8_t msg_type, uint16_t msg_len,
                             uint16_t seq_id, uint16_t flags,
                             int8_t log_interval, uint8_t control)
{
    memset(h, 0, sizeof(*h));
    h->msg_type_transport = (msg_type & 0x0F);
    h->version_ptp = 0x02;
    h->msg_length = htons(msg_len);
    h->domain_number = PTP_DOMAIN;
    h->flags = htons(flags);
    memcpy(h->source_port_id.clock_identity, g_clock_id, 8);
    h->source_port_id.port_number = htons(1);
    h->sequence_id = htons(seq_id);
    h->control = control;
    h->log_msg_interval = log_interval;
}

/* ─────────────────────────────────────────────────────────────────────────
 * L2TAP Extended Buffer Send
 * ───────────────────────────────────────────────────────────────────────── */
static int l2tap_send_ptp(const void *ptp_payload, size_t ptp_len, struct timespec *tx_ts)
{
    /* Fast-reject while emac_restart_preserve_phc() is mid-restart. Mirrors
     * the servo_phc_ioctl pattern (same atomic-flag fast-reject): a write
     * through the L2TAP fd to a stopped EMAC is at best lost and at worst
     * races the driver's internal descriptor teardown. The restart function
     * ALSO takes g_l2tap_tx_mtx around its esp_eth_stop / esp_eth_start
     * window, so a caller that passed this atomic check just before the
     * restart began will drain its in-flight write() before stop() is
     * called. */
    if (atomic_load(&g_emac_restarting))
        return -1;

    size_t frame_len = 14 + (g_settings.udp ? 28 : 0) + ptp_len;

    /* No heap on the hot path; reserve room for the transport headers and
     * up to 96 bytes of PTP payload (Announce currently needs 64). */
    uint8_t frame[14 + 28 + 96] = {0};
    if (frame_len > sizeof(frame))
        return -1;
    memcpy(frame, PTP_MCAST_MAC, 6);
    memcpy(frame + 6, g_src_mac, 6);
    if (g_settings.udp) {
        esp_netif_ip_info_t ip;
        if (esp_netif_get_ip_info(g_eth_netif, &ip) != ESP_OK || !ip.ip.addr) return -1;
        ptp_ipv4_build(frame, ptp_payload, ptp_len, ip.ip.addr);
    } else {
        frame[12] = (ETH_TYPE_PTP >> 8) & 0xFF;
        frame[13] = ETH_TYPE_PTP & 0xFF;
        memcpy(frame + 14, ptp_payload, ptp_len);
    }

    // Stack-allocated IREC buffer (as per official example)
    union
    {
        uint8_t buf[L2TAP_IREC_SPACE(sizeof(struct timespec))];
        l2tap_irec_hdr_t align;
    } irec_u;
    memset(&irec_u, 0, sizeof(irec_u));

    l2tap_irec_hdr_t *irec = (l2tap_irec_hdr_t *)irec_u.buf;
    irec->type = L2TAP_IREC_TIME_STAMP;
    irec->len = L2TAP_IREC_LEN(sizeof(struct timespec));

    l2tap_extended_buff_t ext = {
        .info_recs_len = sizeof(irec_u.buf),
        .info_recs_buff = irec_u.buf,
        .buff_len = frame_len,
        .buff = frame,
    };

    /* Serialize the shared g_l2tap_fd: delay_resp_task and ptp_tx_task can
     * both reach here concurrently on the dual-core P4, and emac_restart_preserve_phc
     * also takes this mutex around its stop/start. The fd is O_NONBLOCK,
     * so write() returns immediately (EAGAIN if EMAC TX descriptors are full),
     * keeping the hold time tiny. The TX timestamp returns in irec for THIS
     * call's frame, so it must be read while still holding the lock. */
    int ret;
    if (g_l2tap_tx_mtx)
        xSemaphoreTake(g_l2tap_tx_mtx, portMAX_DELAY);

    // TX timestamp is returned synchronously in irec after write()
    ret = write(g_l2tap_fd, &ext, 0);

    // ret > 0 means success AND timestamp is valid
    if (ret > 0 && tx_ts != NULL && irec->type == L2TAP_IREC_TIME_STAMP)
    {
        memcpy(tx_ts, irec->data, sizeof(struct timespec));
        // ESP_LOGI("PTP_TX", "TX timestamp: %llds %09ldns",
        //          (long long)tx_ts->tv_sec, (long)tx_ts->tv_nsec);
    }
    else if (ret < 0)
    {
        // ESP_LOGE(TAG, "l2tap write FAILED errno=%d (%s)", errno, strerror(errno));
    }

    if (g_l2tap_tx_mtx)
        xSemaphoreGive(g_l2tap_tx_mtx);

    return ret;
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: BMCA (Best Master Clock Algorithm)
 *
 * bmca_better is the dataset comparator. announce_to_dataset unpacks a
 * received Announce into a comparison dataset. bmca_update runs the
 * master-vs-remote decision. handle_announce applies a stability filter
 * (require BMCA_STABILITY_THRESHOLD consistent observations of the same
 * clock identity) before letting a remote dataset influence the decision.
 * ═════════════════════════════════════════════════════════════════════════ */

/* Returns <0 if a is better than b, >0 if b is better, 0 if neither is better
 * (same grandmaster AND same stepsRemoved). *field (optional) receives the
 * comparison step that decided the result. Semantics are EXACTLY those of
 * the previous bmca_better(): see the Figure 27/28 commentary below. */
static int bmca_compare(const bmca_dataset_t *a, const bmca_dataset_t *b,
                        bmca_field_t *field)
{
    /* IEEE 1588-2008 data set comparison. When both datasets name the SAME
     * grandmaster ("part 2", Figure 28), every GM-quality field is by
     * definition equal and the decision falls to stepsRemoved — the path
     * with fewer hops to that GM wins. This doubles as the anti-loop
     * guard: an Announce relaying OUR OWN clock as grandmaster (a boundary
     * clock echoing us back) carries stepsRemoved >= 1 and can never beat
     * the local dataset's 0, so we keep mastership instead of going
     * passive to our own reflection. (The full Figure 28 additionally
     * tiebreaks on sender/receiver port identity when stepsRemoved are
     * within 1 of each other; with a single port and no foreign-master
     * table, "not better" — keep the current state — is the safe
     * resolution of that tie.)
     *
     * With DIFFERENT grandmasters ("part 1", Figure 27), stepsRemoved is
     * deliberately NOT compared: the standard decides purely on GM quality
     * — priority1, class, accuracy, variance, priority2, then identity. */
    bmca_field_t f = BMCA_FIELD_NONE;
    int r = 0;

    if (memcmp(a->clock_id, b->clock_id, 8) == 0)
    {
        f = BMCA_FIELD_STEPS_REMOVED;
        if (a->steps_removed != b->steps_removed)
            r = (a->steps_removed < b->steps_removed) ? -1 : 1;
        /* equal stepsRemoved: r = 0 ("not better" — keep current state) */
    }
    else if (a->priority1 != b->priority1)     { f = BMCA_FIELD_PRIORITY1;    r = (a->priority1   < b->priority1)   ? -1 : 1; }
    else if (a->clock_class != b->clock_class) { f = BMCA_FIELD_CLOCK_CLASS;  r = (a->clock_class < b->clock_class) ? -1 : 1; }
    else if (a->accuracy != b->accuracy)       { f = BMCA_FIELD_ACCURACY;     r = (a->accuracy    < b->accuracy)    ? -1 : 1; }
    else if (a->variance != b->variance)       { f = BMCA_FIELD_VARIANCE;     r = (a->variance    < b->variance)    ? -1 : 1; }
    else if (a->priority2 != b->priority2)     { f = BMCA_FIELD_PRIORITY2;    r = (a->priority2   < b->priority2)   ? -1 : 1; }
    else
    {
        f = BMCA_FIELD_CLOCK_IDENTITY;
        r = (memcmp(a->clock_id, b->clock_id, 8) < 0) ? -1 : 1; /* ids differ here */
    }

    if (field)
        *field = f;
    return r;
}

static void announce_to_dataset(const ptp_announce_msg_t *ann, bmca_dataset_t *ds)
{
    ds->priority1 = ann->grandmaster_priority1;
    ds->clock_class = ann->grandmaster_clock_class;
    ds->accuracy = ann->grandmaster_clock_accuracy;
    ds->variance = ntohs(ann->grandmaster_clock_variance);
    ds->priority2 = ann->grandmaster_priority2;
    memcpy(ds->clock_id, ann->grandmaster_identity, 8);
    ds->steps_removed = ntohs(ann->steps_removed);
}

/* Single choke point for every write to g_i_am_master from ptp_rx_task's call
 * tree (bmca_update() and the announce-timeout reclaim). Records a BMCA
 * event into the ring + lifetime counter through the seqlock; a no-op role
 * write (to_master == current) records nothing. No logging here — this runs
 * on the receive hot path (rule 1.2.1); bmca_log_task drains the ring. */
static void bmca_set_role(bool to_master, bmca_reason_t why,
                          const uint8_t *peer_id, bmca_field_t decided_by)
{
    if (g_i_am_master == to_master)
        return; /* not a change: record nothing */

    g_i_am_master = to_master;

    int64_t now_ms = esp_timer_get_time() / 1000 - g_boot_time_ms;

    bmca_view_write_begin();
    bmca_event_t *e = &g_bmca_view.ev[g_bmca_view.ev_next];
    e->t_ms = now_ms;
    e->to_master = to_master ? 1 : 0;
    e->reason = (uint8_t)why;
    e->decided_by = (uint8_t)decided_by;
    e->peer_valid = (peer_id != NULL);
    if (peer_id)
        memcpy(e->peer_id, peer_id, 8);
    else
        memset(e->peer_id, 0, 8);
    g_bmca_view.ev_next = (uint8_t)((g_bmca_view.ev_next + 1) % BMCA_EVENT_RING);
    if (g_bmca_view.ev_count < BMCA_EVENT_RING)
        g_bmca_view.ev_count++;
    g_bmca_view.role_changes++;
    bmca_view_write_end();
}

static void bmca_update(const bmca_dataset_t *remote)
{
    bmca_dataset_t local;
    build_local_dataset(&local);

    bmca_field_t field;
    bool remote_better = (bmca_compare(remote, &local, &field) < 0);

    bmca_view_write_begin();
    g_bmca_view.local = local;
    g_bmca_view.local_valid = true;
    g_bmca_view.peer = *remote;
    g_bmca_view.peer_valid = true;
    g_bmca_view.peer_better = remote_better;
    g_bmca_view.decided_by = (uint8_t)field;
    bmca_view_write_end();

    if (remote_better)
    {
        memcpy(&g_best_master, remote, sizeof(bmca_dataset_t));
        bmca_set_role(false, BMCA_REASON_BETTER_ANNOUNCE, remote->clock_id, field);
    }
    else
    {
        memcpy(&g_best_master, &local, sizeof(bmca_dataset_t));
        bmca_set_role(true, BMCA_REASON_WORSE_ANNOUNCE, remote->clock_id, field);
    }
}

static void handle_announce(const uint8_t *payload, size_t len)
{
    if (len < sizeof(ptp_announce_msg_t))
        return;

    const ptp_announce_msg_t *ann = (const ptp_announce_msg_t *)payload;

    bmca_dataset_t remote;
    announce_to_dataset(ann, &remote);

    g_last_announce_rx = time(NULL);
    /* Honor the received cadence instead of assuming every peer sends at 2 s. */
    int log = ann->hdr.log_msg_interval;
    if (log >= -3 && log <= 4)
        g_announce_timeout_sec = (3 * settings_interval_ms(log) + 999) / 1000;
    else
        g_announce_timeout_sec = ANNOUNCE_TIMEOUT_SEC;

    // ─────────────────────────────────────────────
    // Stability filter (clock identity based)
    // ─────────────────────────────────────────────
    if (memcmp(remote.clock_id, g_candidate_master.clock_id, 8) == 0)
    {
        g_candidate_count++;
    }
    else
    {
        memcpy(&g_candidate_master, &remote, sizeof(bmca_dataset_t));
        g_candidate_count = 1;
    }

    bmca_view_write_begin();
    memcpy(g_bmca_view.cand_id, g_candidate_master.clock_id, 8);
    g_bmca_view.cand_count = (g_candidate_count > 255) ? 255 : (uint8_t)g_candidate_count;
    g_bmca_view.cand_valid = true;
    g_bmca_view.last_ann_rx_ms = esp_timer_get_time() / 1000 - g_boot_time_ms;
    bmca_view_write_end();

    // Apply BMCA only after stability threshold
    if (g_candidate_count >= BMCA_STABILITY_THRESHOLD)
    {
        bmca_update(&remote);
    }

    // ESP_LOGI(TAG,
    //          "Announce RX: GM=%02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X class=%u acc=0x%02X count=%d",
    //          remote.clock_id[0], remote.clock_id[1], remote.clock_id[2], remote.clock_id[3],
    //          remote.clock_id[4], remote.clock_id[5], remote.clock_id[6], remote.clock_id[7],
    //          remote.clock_class,
    //          remote.accuracy,
    //          g_candidate_count);
}

/* String tables shared by the /api/bmca JSON writer (web_server.h) and
 * bmca_log_task below. NULL means "emit JSON null" / "NONE". */
static const char *bmca_field_str(uint8_t f)
{
    switch ((bmca_field_t)f)
    {
    case BMCA_FIELD_STEPS_REMOVED:  return "steps_removed";
    case BMCA_FIELD_PRIORITY1:      return "priority1";
    case BMCA_FIELD_CLOCK_CLASS:    return "clock_class";
    case BMCA_FIELD_ACCURACY:       return "accuracy";
    case BMCA_FIELD_VARIANCE:       return "variance";
    case BMCA_FIELD_PRIORITY2:      return "priority2";
    case BMCA_FIELD_CLOCK_IDENTITY: return "clock_identity";
    case BMCA_FIELD_NONE:
    default:                        return NULL;
    }
}

static const char *bmca_reason_str(uint8_t r)
{
    switch ((bmca_reason_t)r)
    {
    case BMCA_REASON_BETTER_ANNOUNCE:  return "better_announce";
    case BMCA_REASON_WORSE_ANNOUNCE:   return "worse_announce";
    case BMCA_REASON_ANNOUNCE_TIMEOUT: return "announce_timeout";
    default:                           return NULL;
    }
}

/* Role-change logging, off the receive hot path (rule 1.2.1: no ESP_LOG* in
 * ptp_rx_task or anything it calls). Polls the seqlock every 500 ms and
 * prints any ring events not yet printed. If more than BMCA_EVENT_RING
 * changes happened within one 500 ms window, the oldest of that burst are
 * not printed (they are still counted in role_changes). */
static void bmca_log_task(void *arg)
{
    uint32_t printed = 0;
    bmca_view_t v;
    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(500));
        if (!bmca_view_snapshot(&v) || v.role_changes == printed)
            continue;
        uint32_t missed = v.role_changes - printed;
        uint32_t n = missed > v.ev_count ? v.ev_count : missed;
        for (uint32_t k = n; k > 0; k--) /* oldest first */
        {
            int idx = ((int)v.ev_next - (int)k + BMCA_EVENT_RING) % BMCA_EVENT_RING;
            const bmca_event_t *e = &v.ev[idx];
            const char *reason = bmca_reason_str(e->reason);
            const char *field = bmca_field_str(e->decided_by);
            ESP_LOGW("BMCA", "t=%lld ms -> %s reason=%s decided_by=%s peer=%02X%02X..%02X%02X",
                     (long long)e->t_ms, e->to_master ? "MASTER" : "PASSIVE",
                     reason ? reason : "?", field ? field : "none",
                     e->peer_id[0], e->peer_id[1], e->peer_id[6], e->peer_id[7]);
        }
        printed = v.role_changes;
    }
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Slave tracking
 *
 * Tracks distinct slave clock IDs seen via Delay_Req in the last
 * SLAVE_TIMEOUT_MS, for the OLED's active-slave counter. slave_track_seen
 * records/refreshes a slave; slave_active_count returns the live count.
 * ═════════════════════════════════════════════════════════════════════════ */

/* Record a Delay_Req from this slave clock_id. */
static void slave_track_seen(const uint8_t *clock_id)
{
    int64_t now_ms = esp_timer_get_time() / 1000;

    portENTER_CRITICAL(&g_slaves_spinlock);

    int free_slot = -1;
    int oldest_slot = 0;
    int64_t oldest_time = INT64_MAX;

    for (int i = 0; i < SLAVE_TRACK_MAX; i++)
    {
        if (g_slaves[i].last_seen_ms != 0 &&
            memcmp(g_slaves[i].clock_id, clock_id, 8) == 0)
        {
            /* Existing slave — refresh */
            g_slaves[i].last_seen_ms = now_ms;
            portEXIT_CRITICAL(&g_slaves_spinlock);
            return;
        }
        if (g_slaves[i].last_seen_ms == 0 && free_slot < 0)
        {
            free_slot = i;
        }
        if (g_slaves[i].last_seen_ms < oldest_time)
        {
            oldest_time = g_slaves[i].last_seen_ms;
            oldest_slot = i;
        }
    }

    /* New slave — use free slot, or evict oldest if full */
    int slot = (free_slot >= 0) ? free_slot : oldest_slot;
    memcpy(g_slaves[slot].clock_id, clock_id, 8);
    g_slaves[slot].last_seen_ms = now_ms;

    portEXIT_CRITICAL(&g_slaves_spinlock);
}

/* Count slaves seen in the last SLAVE_TIMEOUT_MS. */
static int slave_active_count(void)
{
    int64_t now_ms = esp_timer_get_time() / 1000;
    int count = 0;

    portENTER_CRITICAL(&g_slaves_spinlock);
    for (int i = 0; i < SLAVE_TRACK_MAX; i++)
    {
        if (g_slaves[i].last_seen_ms != 0 &&
            (now_ms - g_slaves[i].last_seen_ms) < SLAVE_TIMEOUT_MS)
        {
            count++;
        }
    }
    portEXIT_CRITICAL(&g_slaves_spinlock);

    return count;
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: PTP message handlers
 *
 * enqueue_delay_req copies the incoming Delay_Req's RX hardware timestamp and
 * identity onto g_delay_resp_q (called from the receive thread, does no I/O);
 * delay_resp_task drains the queue and builds + sends the Delay_Resp off the
 * receive thread. send_sync_and_followup emits the two-step Sync + Follow_Up
 * pair (Follow_Up carries the Sync's HW TX timestamp). send_announce emits the
 * Announce with current clock-quality fields.
 * ═════════════════════════════════════════════════════════════════════════ */

/* Receive-thread half: validate, snapshot, enqueue. No logging, no send, no
 * heap — keep the receive loop free to take the next frame (including Sync /
 * Announce, which must not be starved by a Delay_Req flood). */
static void enqueue_delay_req(const uint8_t *ptp_payload, size_t len,
                              const struct timespec *rx_hw_ts)
{
    if (len < sizeof(ptp_delay_req_msg_t))
        return;
    const ptp_delay_req_msg_t *req = (const ptp_delay_req_msg_t *)ptp_payload;

    delay_resp_job_t job;
    job.rx_hw_ts = *rx_hw_ts;
    job.req_port_id = req->hdr.source_port_id; /* packed-struct copy */
    job.req_seq = ntohs(req->hdr.sequence_id);
    job.req_correction = req->hdr.correction_field; /* raw, echoed verbatim */

    /* Timeout 0: under flood, drop rather than block the receive loop. A
     * dropped Delay_Resp costs the slave one delay sample — it simply tries
     * again at its next logMinDelayReqInterval. Count drops for diagnostics. */
    if (g_delay_resp_q == NULL ||
        xQueueSend(g_delay_resp_q, &job, 0) != pdTRUE)
        atomic_fetch_add(&g_delay_resp_drops, 1);
}

/* Worker-thread half: build and transmit the Delay_Resp. Also owns slave
 * tracking now (display-only, so it belongs off the receive hot path). */
static void delay_resp_task(void *arg)
{
    (void)arg;
    delay_resp_job_t job;

#if LOG_LOCAL_LEVEL >= ESP_LOG_INFO
    /* Heartbeat throttle: aggregate Delay_Req counts and emit one INFO line
     * per configured interval (one minute by default). The throttle is wrapped in
     *   #if LOG_LOCAL_LEVEL >= ESP_LOG_INFO
     * so when INFO is disabled at compile time the function is identical
     * to its pre-heartbeat form — no timer read, no counter, no log call,
     * nothing. ESP_LOGI itself already short-circuits at runtime when the
     * tag's level has been lowered via esp_log_level_set, so we don't need
     * to repeat that check here; we only need to gate the counter+timer
     * work, which happens BEFORE the macro and can't be elided by it. */
    uint32_t since_last_log = 0;
    int64_t last_log_ms = esp_timer_get_time() / 1000;
#endif

    for (;;)
    {
        if (xQueueReceive(g_delay_resp_q, &job, portMAX_DELAY) != pdTRUE)
            continue;
        if (!atomic_load(&g_ptp_service_ready)) continue;

#if LOG_LOCAL_LEVEL >= ESP_LOG_INFO
        since_last_log++;
        int64_t now_ms = esp_timer_get_time() / 1000;
        if (now_ms - last_log_ms >= PTP_RX_LOG_INTERVAL_MS)
        {
            ESP_LOGI("PTP_RX", "Delay_Req: %lu in last %lld ms",
                     (unsigned long)since_last_log,
                     (long long)(now_ms - last_log_ms));
            since_last_log = 0;
            last_log_ms = now_ms;
        }
#endif

        /* Track this slave for the OLED screen-1 counter */
        slave_track_seen(job.req_port_id.clock_identity);

        ptp_delay_resp_msg_t resp = {0};

        /* CRITICAL: DELAY_RESP must echo the DELAY_REQ sequence ID. */
        build_ptp_header(&resp.hdr, PTP_MSG_DELAY_RESP, sizeof(ptp_delay_resp_msg_t),
                         job.req_seq, 0, 0, 0x03);

        /* IEEE 1588-2008 11.3.2 c): the Delay_Resp carries the Delay_Req's
         * correctionField (TC residence times accumulated on the request
         * path). Both sides are on-wire big-endian and never interpreted
         * here, so the raw copy IS the correct echo. build_ptp_header
         * memset it to 0 just above — set it after. */
        resp.hdr.correction_field = job.req_correction;

        encode_ptp_timestamp(&resp.receive_timestamp, &job.rx_hw_ts);
        resp.requesting_port_id = job.req_port_id;

        int ret = l2tap_send_ptp(&resp, sizeof(resp), NULL);
        if (ret <= 0)
            ESP_LOGW("PTP_TX", "DELAY_RESP send failed: ret=%d errno=%d", ret, errno);
    }
}

static void send_sync_and_followup(void)
{
    if (!atomic_load(&g_ptp_service_ready)) return;
    uint16_t seq = g_sync_seq++;
    struct timespec t1 = {0};

    ptp_sync_msg_t sync = {0};
    build_ptp_header(&sync.hdr, PTP_MSG_SYNC, sizeof(ptp_sync_msg_t),
                     seq, PTP_FLAG_TWO_STEP, g_settings.sync_log, 0x00);

    /* TX timestamp comes back synchronously in t1. ret <= 0 covers both the
     * explicit failure (-1) and the 0-bytes-accepted case: either way the
     * Sync never hit the wire, and a Follow_Up for it would be an orphan
     * carrying a fabricated timestamp. */
    int ret = l2tap_send_ptp(&sync, sizeof(sync), &t1);
    if (ret <= 0)
        return;

    bool used_fallback = false;
    if (t1.tv_sec == 0 && t1.tv_nsec == 0)
    {
        if (g_settings.udp) {
            ESP_LOGW("PTP_TX", "Sync seq=%u: no HW TX timestamp; suppressing Follow_Up", seq);
            return;
        } else {
            /* HW TX timestamp not delivered by the EMAC. Once PHC is at
             * year-2026 wall-clock this should never legitimately happen;
             * warn so a silent SW-fallback regression is visible. */
            ESP_LOGW("PTP_TX", "Sync seq=%u: HW TX timestamp unavailable, using SW fallback",
                     seq);
            emac_get_time(&t1);
            used_fallback = true;
        }
    }

    /* NOTE: a TX_TS diagnostic log used to live here. Removed: it ran
     * between the Sync TX and the FollowUp TX, delaying the FollowUp by
     * 100s of µs and occasionally 10+ ms when the UART buffer flushed.
     * This widened FU latency seen by slaves and added timing jitter.
     * Use ESP_LOGD if you need it back during bring-up. */
    (void)used_fallback;

    /* Record on-wire Sync spacing for the web /api/health dashboard. */
    ptp_sync_jitter_note(&t1);

    ptp_sync_msg_t fu = {0};
    build_ptp_header(&fu.hdr, PTP_MSG_FOLLOW_UP, sizeof(ptp_sync_msg_t),
                     seq, 0, g_settings.sync_log, 0x02);
    encode_ptp_timestamp(&fu.origin_timestamp, &t1);
    l2tap_send_ptp(&fu, sizeof(fu), NULL);
}

static void send_announce(void)
{
    if (!atomic_load(&g_ptp_service_ready)) return;
    ptp_announce_msg_t ann = {0};

    uint8_t cc = advertised_clock_class();
    bool locked_or_holdover = (cc != 248);

    // ✅ Build proper TimeProperties flags
    uint16_t flags = 0;

    /* Only assert PTP timescale + traceability once we've actually held real
     * time. A never-synchronized clock (clockClass 248) must not claim a
     * traceable PTP timescale — otherwise a slave that ignores clockClass
     * would still adopt the bogus free-running epoch. TIME/FREQ_TRACEABLE are
     * asserted only when fully LOCKED (cc==6), never in holdover (cc==7).
     *
     * currentUtcOffsetValid rides the same gate: announcing "UTC offset
     * valid" alongside an ARB timescale on a free-running epoch is
     * contradictory (IEEE 1588-2008 8.2.4) — the 37 s constant means
     * nothing until the timescale is real. LEAP59/61 are never asserted:
     * leap-second scheduling is not available from this NMEA stream, and
     * g_utc_offset is maintained manually (see its declaration). */
    if (locked_or_holdover || atomic_load(&g_ptp_service_ready))
    {
        flags |= PTP_FLAG_UTC_OFFSET_VALID;
        flags |= PTP_FLAG_PTP_TIMESCALE;
        if (cc == 6)
        {
            flags |= PTP_FLAG_TIME_TRACEABLE;
            flags |= PTP_FLAG_FREQ_TRACEABLE;
        }
    }

    build_ptp_header(&ann.hdr,
                     PTP_MSG_ANNOUNCE,
                     sizeof(ptp_announce_msg_t),
                     g_announce_seq++,
                     flags,
                     g_settings.announce_log,
                     0x05);

    struct timespec now;
    emac_get_time(&now);

    encode_ptp_timestamp(&ann.origin_timestamp, &now);

    // Dynamic quality: 248 = never locked, 7 = in-budget, 187 = degraded, 6 = locked.
    ann.grandmaster_clock_class = cc;
    uint32_t error_ns = atomic_load(&g_quality_error_ns);
    ann.grandmaster_clock_accuracy = cc == 248 || error_ns == UINT32_MAX ? 0xFE : cq_accuracy(error_ns);
    /* time_source: GNSS (0x20) only when fully locked; INTERNAL_OSCILLATOR
     * (0xA0) in holdover and while never-synchronized. */
    ann.time_source = (cc == 6) ? 0x20 : 0xA0;

    // ✅ REQUIRED for ptp4l
    ann.current_utc_offset = htons(g_utc_offset);

    uint8_t p1 = atomic_load(&g_priority1);
    uint8_t p2 = atomic_load(&g_priority2);
    ann.grandmaster_priority1 = p1;
    ann.grandmaster_clock_variance = htons(cc == 6 ? atomic_load(&g_quality_variance) : 0xffff);
    ann.grandmaster_priority2 = p2;

    memcpy(ann.grandmaster_identity, g_clock_id, 8);

    if (l2tap_send_ptp(&ann, sizeof(ann), NULL) > 0) {
        atomic_store(&g_announced_quality, 0x10000U | ((uint32_t)cc << 8) |
                     ann.grandmaster_clock_accuracy);
        uint32_t packed = (uint32_t)cc | ((uint32_t)ann.grandmaster_clock_accuracy << 8) |
                          ((uint32_t)p1 << 16) | ((uint32_t)p2 << 24);
        portENTER_CRITICAL(&g_local_ds_lock);
        atomic_store(&g_local_ds_packed, packed);
        g_local_ds_variance = ntohs(ann.grandmaster_clock_variance);
        portEXIT_CRITICAL(&g_local_ds_lock);
    }
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: NMEA parsers
 *
 * parse_zda / parse_rmc extract UTC time and fix validity from the
 * time-bearing sentences (RMC owns fix validity; ZDA only updates time when
 * RMC has confirmed a valid fix).
 *
 * GNSS signal-quality monitoring (GSV/GSA):
 * Parses NMEA $xxGSV (satellites in view) and $xxGSA (active satellites)
 * sentences to track signal-to-noise per SV across all constellations
 * (GPS / GLONASS / Galileo / BeiDou). Useful for diagnosing antenna or
 * sky-view problems on a stationary timing receiver.
 *
 * Each constellation emits its own GSV group; a group is N sentences
 * (sentence 1 of N, 2 of N, ...) each containing up to 4 SVs. We accumulate
 * per-talker into a per-talker buffer (g_gsv_acc), then emit a combined
 * snapshot when sentence == total.
 *
 * Data exposed to gnss_signal_task (declared in the global-state section):
 *   g_gnss_snr_avg     — avg C/N₀ across all SVs in view (dB-Hz)
 *   g_gnss_snr_min     — worst SV C/N₀
 *   g_gnss_snr_max     — best SV C/N₀
 *   g_gnss_sv_in_view  — count of SVs reported by any constellation
 *   g_gnss_sv_used     — count of SVs used in the position-fix solution (GSA)
 * ═════════════════════════════════════════════════════════════════════════ */

/* ─────────────────────────────────────────────────────────────────────────
 * NMEA line hygiene helpers
 * ───────────────────────────────────────────────────────────────────────── */

static int hexval(char c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    return -1;
}

/* Validate the "*XX" NMEA checksum (XOR of every byte between '$' and '*').
 * Rejects lines with no '$', no '*', a malformed hex field, or a mismatch.
 * Without this gate, a UART glitch that lands inside a digit passes every
 * downstream range check and is consumed as truth — worst at COARSE STEP
 * time, where a corrupted seconds value steps the PHC to the wrong second.
 * The TAU1201's binary protocol frames and partial boot-time lines also
 * flow through gnss_task's line assembler; they fail here and are dropped
 * silently on purpose (logging would spam for the whole configurator run). */
static bool nmea_checksum_ok(const char *line)
{
    if (line[0] != '$')
        return false;
    uint8_t sum = 0;
    const char *p = line + 1;
    while (*p && *p != '*')
        sum ^= (uint8_t)*p++;
    if (*p != '*')
        return false;
    int hi = hexval(p[1]);
    int lo = (hi >= 0) ? hexval(p[2]) : -1; /* p[2] only read when p[1] is a hex digit */
    if (lo < 0)
        return false;
    return sum == (uint8_t)((hi << 4) | lo);
}

/* Split a NUL-terminated NMEA sentence on commas, PRESERVING empty fields.
 * strtok_r collapses ",," — silently renumbering every later field — and
 * empty fields are routine in NMEA: unused GSA PRN slots, untracked GSV
 * SNRs, empty RMC course on a stationary receiver. Modifies buf in place
 * (each ',' becomes NUL) and stores up to max_fields pointers. Returns the
 * number of fields stored (clamped to max_fields). */
static int nmea_split(char *buf, char *fields[], int max_fields)
{
    if (max_fields <= 0)
        return 0;
    int n = 0;
    fields[n++] = buf;
    for (char *p = buf; *p && n < max_fields; p++)
    {
        if (*p == ',')
        {
            *p = '\0';
            fields[n++] = p + 1;
        }
    }
    return n;
}

/* ─────────────────────────────────────────────────────────────────────────
 * gnss_task helpers — protect g_gnss_seconds writes
 * ───────────────────────────────────────────────────────────────────────── */
/* rx_us is when the UART chunk containing the newline was read, before
 * configurator work or logging. It includes UART buffering/scheduling delay;
 * it is not the electrical UART arrival time. Raw NMEA preserves fractions. */
static void gnss_log_time_sentence(const char *source, const char *line,
                                   time_t utc, int64_t rx_us, bool used)
{
    if (!GNSS_TIME_ASSOC_LOG)
        return;
    portENTER_CRITICAL(&g_pps_capture_lock);
    uint32_t seq = g_pps_capture_seq;
    pps_capture_diag_t diag = g_pps_diag;
    portEXIT_CRITICAL(&g_pps_capture_lock);
    ESP_LOGI("GNSS_ASSOC",
             "%s rx_us=%lld utc=%lld used=%d snapshot_pps_seq=%lu "
             "pps_isr_us=%lld rx_minus_pps_isr_us=%lld hw_edge=%llu sentence=%s",
             source, (long long)rx_us, (long long)utc, used,
             (unsigned long)seq, (long long)diag.isr_observed_us,
             (long long)(seq ? rx_us - diag.isr_observed_us : 0),
             (unsigned long long)diag.edge_ticks, line);
}

/* Called only for checksum-verified time sentences, before publishing any
 * date or PPS label. Logging is UART-task-side and throttled per source. */
static bool gnss_check_date(const char *source, const char *line, time_t utc, int64_t rx_us)
{
    taskENTER_CRITICAL(&g_gnss_spinlock);
    int64_t anchor_utc = g_gnss_trusted_utc, anchor_us = g_gnss_trusted_rx_us;
    taskEXIT_CRITICAL(&g_gnss_spinlock);
    int64_t expected, delta;
    bool good = gnss_epoch_consistent((int64_t)utc, rx_us, anchor_utc, anchor_us, &expected, &delta);
    gnss_date_diag_t *d = &g_gnss_date_diag[source[0] == 'R' ? 0 : 1];
    if (!good) {
        bool first = !d->rejecting;
        if (first) { d->rejecting = true; d->bad_event = 0; d->first_bad_us = rx_us; }
        d->bad_event++;
        d->bad_total++;
        if (first || rx_us - d->last_log_us >= 10000000LL) {
            d->last_log_us = rx_us;
            ESP_LOGE("GNSS_DATE", "%s REJECT checksum=1 utc=%lld expected=%lld delta_s=%lld "
                     "whole_weeks=%lld remainder_s=%lld rx_us=%lld anchor_utc=%lld anchor_rx_us=%lld "
                     "bad_event=%lu bad_total=%lu checksum_failures=%lu",
                     source, (long long)utc, (long long)expected, (long long)delta,
                     (long long)(delta / 604800), (long long)(delta % 604800),
                     (long long)rx_us, (long long)anchor_utc, (long long)anchor_us,
                     (unsigned long)d->bad_event, (unsigned long)d->bad_total,
                     (unsigned long)d->checksum_failures);
            if (first) {
                for (unsigned i = 0; i < 2; ++i) {
                    const gnss_date_diag_t *prev = &g_gnss_date_diag[i];
                    if (prev->last_line[0])
                        ESP_LOGW("GNSS_DATE", "previous %s checksum=%d parsed=%d raw=%s",
                                 i ? "ZDA" : "RMC", prev->last_checksum, prev->last_parsed, prev->last_line);
                }
            }
            ESP_LOGE("GNSS_DATE", "%s rejected raw=%s", source, line);
        }
        return false;
    }
    if (d->rejecting) {
        ESP_LOGW("GNSS_DATE", "%s RECOVER utc=%lld expected=%lld delta_s=%lld "
                 "duration_ms=%lld rejected_sentences=%lu bad_total=%lu checksum_failures=%lu raw=%s",
                 source, (long long)utc, (long long)expected, (long long)delta,
                 (long long)((rx_us - d->first_bad_us) / 1000),
                 (unsigned long)d->bad_event, (unsigned long)d->bad_total,
                 (unsigned long)d->checksum_failures, line);
        d->rejecting = false;
    }
    return true;
}

static bool parse_zda(const char *line, int64_t rx_us)
{
    int hh, mm, ss, day, mon, year;

    /* Split fields so both hhmmss and hhmmss.fff are accepted. The previous
     * format expected a comma immediately after integer seconds and silently
     * rejected the TAU1201's fractional-second ZDA format. */
    char buf[128];
    snprintf(buf, sizeof buf, "%s", line);
    char *fields[8];
    int nf = nmea_split(buf, fields, 8);
    if (nf < 5 || sscanf(fields[1], "%2d%2d%2d", &hh, &mm, &ss) != 3 ||
        sscanf(fields[2], "%2d", &day) != 1 ||
        sscanf(fields[3], "%2d", &mon) != 1 ||
        sscanf(fields[4], "%4d", &year) != 1)
        return false;

    /* Range-check before building tm (mirrors parse_rmc). ZDA carries a
     * 4-digit year. ss==60 permitted for leap second. */
    if (mon < 1 || mon > 12 || day < 1 || day > 31 ||
        hh > 23 || mm > 59 || ss > 60 || year < 2000 || year > 2100)
        return false;

    struct tm t = {0};
    t.tm_year = year - 1900;
    t.tm_mon = mon - 1;
    t.tm_mday = day;
    t.tm_hour = hh;
    t.tm_min = mm;
    t.tm_sec = ss;

    time_t utc = my_timegm(&t);

    if (!gnss_check_date("ZDA", line, utc, rx_us)) return false;

    /* Update GNSS time only if RMC has confirmed fix is valid.
     * ZDA alone does not indicate fix status (NMEA spec) — many modules
     * continue emitting ZDA after fix loss with stale or coasting time. */
    taskENTER_CRITICAL(&g_gnss_spinlock);
    bool fix_ok = g_gnss_valid; /* set/cleared by parse_rmc only */
    if (fix_ok)
    {
        g_gnss_seconds = utc;
        g_gnss_sentence_rx_us = rx_us;
        g_gnss_sentence_source = "ZDA";
    }
    taskEXIT_CRITICAL(&g_gnss_spinlock);

    if (fix_ok)
        g_last_gnss_update = time(NULL);
    if (fix_ok)
        gnss_queue_pps_label(line, utc, rx_us);

    gnss_log_time_sentence("ZDA", line, utc, rx_us, fix_ok);

    return true;
}

static bool parse_rmc(const char *line, int64_t rx_us)
{
    char buf[128];
    strncpy(buf, line, sizeof(buf));
    buf[sizeof(buf) - 1] = 0;

    /* strip checksum after '*' (already verified by nmea_checksum_ok) */
    char *star = strchr(buf, '*');
    if (star)
        *star = 0;

    /* Positional split that PRESERVES empty fields (see nmea_split). RMC:
     *   0=$xxRMC 1=time 2=status 3=lat 4=N/S 5=lon 6=E/W 7=speed 8=course
     *   9=date 10=magvar 11=magvar-E/W 12=mode
     * course (8) and magvar (10/11) are routinely empty on a stationary
     * timing receiver; the old strtok_r walk shifted the date into the
     * wrong slot whenever any earlier field was empty. */
    char *f[16];
    int nf = nmea_split(buf, f, 16);

    if (nf < 3)
        return false;

    if (f[2][0] != 'A')
    {
        /* Fix lost — clear validity flag */
        taskENTER_CRITICAL(&g_gnss_spinlock);
        g_gnss_valid = false;
        taskEXIT_CRITICAL(&g_gnss_spinlock);
        return false;
    }

    if (nf < 10)
        return false;

    int hh = 0, mm = 0, ss = 0;
    int day = 0, mon = 0, year = 0;
    if (sscanf(f[1], "%2d%2d%2d", &hh, &mm, &ss) != 3 ||
        sscanf(f[9], "%2d%2d%2d", &day, &mon, &year) != 3)
    {
        /* Malformed time/date on a sentence claiming a valid fix: keep the
         * previous valid time rather than poisoning g_gnss_seconds. */
        return false;
    }

    if (year < 80)
        year += 100;

    /* Range-check before building tm. Feeding mon=0 (-> tm_mon=-1) to
     * my_timegm would index days_in_month[-1]. On a range failure, keep the
     * previous valid time rather than poisoning g_gnss_seconds.
     * (ss==60 permitted for leap second.) */
    if (mon < 1 || mon > 12 || day < 1 || day > 31 ||
        hh > 23 || mm > 59 || ss > 60 || year < 80 || year > 200)
    {
        return false;
    }

    struct tm t = {0};
    t.tm_year = year;
    t.tm_mon = mon - 1;
    t.tm_mday = day;
    t.tm_hour = hh;
    t.tm_min = mm;
    t.tm_sec = ss;

    time_t utc = my_timegm(&t);

    if (!gnss_check_date("RMC", line, utc, rx_us)) return false;

    taskENTER_CRITICAL(&g_gnss_spinlock);
    g_gnss_seconds = utc;
    g_gnss_valid = true;
    g_gnss_sentence_rx_us = rx_us;
    g_gnss_sentence_source = "RMC";
    taskEXIT_CRITICAL(&g_gnss_spinlock);

    g_last_gnss_update = time(NULL);
    gnss_queue_pps_label(line, utc, rx_us);
    gnss_log_time_sentence("RMC", line, utc, rx_us, true);
    return true;
}

static bool parse_gga(const char *line)
{
    if (line == NULL || line[0] != '$' || strlen(line) < 10)
        return false;

    char buf[160];
    strncpy(buf, line, sizeof(buf));
    buf[sizeof(buf) - 1] = 0;

    /* Checksum has already been verified by gnss_task(). */
    char *star = strchr(buf, '*');
    if (star)
        *star = 0;

    char *f[20];
    int nf = nmea_split(buf, f, 20);

    if (nf < 8)
        return false;

    int fix_quality = atoi(f[6]);
    int used = atoi(f[7]);

    if (used < 0)
        used = 0;
    if (used > 255)
        used = 255;

    /* Do not retain a stale count when GGA says no solution. Allystar may
     * report fix quality 3 for a PPS/timing fix, so every non-zero quality
     * is accepted here. */
    if (fix_quality == 0)
        used = 0;

    int64_t now_ms = esp_timer_get_time() / 1000;

    double lat = fix_quality ? gnss_ui_coordinate(f[2], f[3], 1) : NAN;
    double lon = fix_quality ? gnss_ui_coordinate(f[4], f[5], 0) : NAN;
    double altitude = fix_quality && nf > 10 && !strcmp(f[10], "M") ? gnss_ui_number(f[9]) : NAN;
    double hdop = nf > 8 ? gnss_ui_number(f[8]) : NAN;
    portENTER_CRITICAL(&g_gnss_sig_lock);
    g_gnss_sv_used = (uint8_t)used;
    g_gga_last_update_ms = now_ms;
    g_web_navigation.latitude = lat;
    g_web_navigation.longitude = lon;
    g_web_navigation.altitude_m = altitude;
    g_web_navigation.hdop_gga = hdop >= 0 ? hdop : NAN;
    g_web_navigation.quality = fix_quality;
    g_web_navigation.gga_ms = now_ms;
    portEXIT_CRITICAL(&g_gnss_sig_lock);

    return true;
}

/* Talker index mapping:
 *   0 = GP (GPS), 1 = GL (GLONASS), 2 = GA (Galileo),
 *   3 = GB/BD (BeiDou), 4 = GN (multi-constellation summary), 5 = other
 * Indexes both g_gsv_acc[] and g_sv_active_per_talker[]. */
static int talker_index(const char *talker /* 2 chars, e.g. "GP" */)
{
    if (talker[0] == 'G' && talker[1] == 'P')
        return 0;
    if (talker[0] == 'G' && talker[1] == 'L')
        return 1;
    if (talker[0] == 'G' && talker[1] == 'A')
        return 2;
    if (talker[0] == 'G' && talker[1] == 'B')
        return 3;
    if (talker[0] == 'B' && talker[1] == 'D')
        return 3;
    if (talker[0] == 'G' && talker[1] == 'N')
        return 4;
    return 5;
}

static uint8_t gsv_compute_total_visible(int64_t now_ms)
{
    /* Index 4 is GN: a combined multi-constellation report. If it is fresh,
     * use it alone; adding GP/GL/GA/GB would double-count the satellites. */
    if (g_gsv_view_seen_ms[4] != 0 &&
        now_ms - g_gsv_view_seen_ms[4] <= GSV_COUNT_FRESH_MS)
    {
        return g_gsv_view_by_talker[4];
    }

    /* No fresh combined GN report: sum the latest fresh constellation-
     * specific totals. The total is repeated in every sentence belonging
     * to a GSV group, so each talker is stored once rather than added for
     * every sentence. */
    uint16_t total = 0;

    for (int t = 0; t < GSV_TALKER_COUNT; t++)
    {
        if (t == 4)
            continue; /* skip GN combined slot */

        if (g_gsv_view_seen_ms[t] != 0 &&
            now_ms - g_gsv_view_seen_ms[t] <= GSV_COUNT_FRESH_MS)
        {
            total += g_gsv_view_by_talker[t];
        }
    }

    return (total > 255) ? 255 : (uint8_t)total;
}

/* Publish signal-strength statistics.
 *
 * Important: this function no longer derives "satellites in view" from
 * non-zero SNR entries. A visible satellite can legitimately have an empty
 * SNR field. The visible count is now obtained from the GSV header inside
 * parse_gsv().
 */
static void gsv_publish_snapshot(void)
{
    uint16_t sum = 0;
    uint8_t cnt = 0;
    uint8_t mn = 255;
    uint8_t mx = 0;

    for (int t = 0; t < GSV_TALKER_COUNT; t++)
    {
        for (int i = 0; i < GSV_MAX_SVS_PER_TALKER; i++)
        {
            uint8_t s = g_gsv_acc[t].snr[i];

            if (s > 0)
            {
                sum += s;
                cnt++;

                if (s < mn)
                    mn = s;
                if (s > mx)
                    mx = s;
            }
        }
    }

    uint8_t avg = (cnt > 0) ? (uint8_t)(sum / cnt) : 0;

    if (cnt == 0)
    {
        mn = 0;
        mx = 0;
    }

    portENTER_CRITICAL(&g_gnss_sig_lock);
    g_gnss_snr_avg = avg;
    g_gnss_snr_min = mn;
    g_gnss_snr_max = mx;

    /* Do not assign g_gnss_sv_in_view here. An SNR count is not the same
     * thing as the receiver-reported number of satellites in view. */

    g_gnss_sig_last_update_ms = esp_timer_get_time() / 1000;
    portEXIT_CRITICAL(&g_gnss_sig_lock);
}

static bool parse_gsv(const char *line)
{
    /* GSV:
     *   field 0 = $xxGSV
     *   field 1 = total number of sentences in this group
     *   field 2 = current sentence number
     *   field 3 = total satellites in view for this talker/group
     *   fields 4 onward = PRN,elevation,azimuth,SNR groups
     */
    if (line == NULL || line[0] != '$' || strlen(line) < 8)
        return false;

    char talker[3] = {line[1], line[2], 0};
    int t = talker_index(talker);

    if (t < 0 || t >= GSV_TALKER_COUNT)
        return false;

    char buf[160];
    strncpy(buf, line, sizeof(buf));
    buf[sizeof(buf) - 1] = 0;

    char *star = strchr(buf, '*');
    if (star)
        *star = 0;

    char *f[24];
    int nf = nmea_split(buf, f, 24);

    if (nf < 4)
        return false;

    int total_sentences = atoi(f[1]);
    int sentence_number = atoi(f[2]);
    int satellites_in_view = atoi(f[3]);

    if (total_sentences <= 0 ||
        sentence_number <= 0 ||
        sentence_number > total_sentences)
    {
        return false;
    }

    if (satellites_in_view < 0)
        satellites_in_view = 0;
    if (satellites_in_view > 255)
        satellites_in_view = 255;

    /* Sentence 1 begins a new GSV group for this talker. */
    if (sentence_number == 1)
        memset(&g_gsv_acc[t], 0, sizeof(g_gsv_acc[t]));

    g_gsv_acc[t].total_expected = total_sentences;
    g_gsv_acc[t].count = satellites_in_view;

    int64_t sky_now_ms = esp_timer_get_time() / 1000;
    portENTER_CRITICAL(&g_gnss_sig_lock);
    int signal_id = gnss_ui_gsv_signal(f, nf);
    web_gsv_band_t *band = &g_web_bands[t][signal_id];
    band->seen_ms = sky_now_ms;
    /* One-second buckets bound memory while keeping a rolling ~10 s count. */
    uint32_t message_second = (uint32_t)(sky_now_ms / 1000);
    unsigned message_slot = message_second % 10;
    if (band->message_seconds[message_slot] != message_second) {
        band->message_seconds[message_slot] = message_second;
        band->message_counts[message_slot] = 0;
    }
    if (band->message_counts[message_slot] != UINT16_MAX) band->message_counts[message_slot]++;
    if (sentence_number == 1) {
        g_web_gsv_cycle[t].expected = total_sentences;
        g_web_gsv_cycle[t].next = 1;
        g_web_gsv_cycle[t].started_ms = sky_now_ms;
        for (int id = 0; id < 16; id++) g_web_bands[t][id].next_sentence = 0;
    }
    if (g_web_gsv_cycle[t].next == sentence_number && g_web_gsv_cycle[t].expected == total_sentences &&
        sky_now_ms - g_web_gsv_cycle[t].started_ms <= 2500) {
        if (!band->next_sentence) {
            for (int i = 0; i < GSV_MAX_SVS_PER_TALKER; i++) band->cn0[i] = -1;
            band->next_sentence = 1;
            band->pending_visible = satellites_in_view;
        }
        for (int k = 0; k < 4 && 7 + 4 * k < nf; k++) {
            int slot = (sentence_number - 1) * 4 + k;
            int cn = f[7 + 4*k][0] ? atoi(f[7 + 4*k]) : -1;
            if (slot >= 0 && slot < GSV_MAX_SVS_PER_TALKER)
                band->cn0[slot] = atoi(f[4 + 4*k]) > 0 && cn >= 0 && cn <= 99 ? cn : -1;
        }
        g_web_gsv_cycle[t].next++;
        if (sentence_number == total_sentences) {
          for (int id = 0; id < 16; id++) {
            band = &g_web_bands[t][id];
            if (!band->next_sentence) continue;
            int count = 0, sum = 0, low = 100, high = 0;
            for (int i = 0; i < GSV_MAX_SVS_PER_TALKER; i++) {
                int cn = band->cn0[i];
                if (cn <= 0) continue;
                count++; sum += cn;
                if (cn < low) low = cn;
                if (cn > high) high = cn;
            }
            if (count) {
                float alpha = !band->completed_ms || !band->count || sky_now_ms - band->completed_ms > 10000
                    ? 1.0f : 1.0f - expf(-(sky_now_ms - band->completed_ms) / 10000.0f);
                band->low += alpha * (low - band->low);
                band->average += alpha * ((float)sum / count - band->average);
                band->high += alpha * (high - band->high);
            }
            band->count = count;
            band->visible = band->pending_visible;
            band->completed_ms = sky_now_ms;
            band->next_sentence = 0;
          }
          g_web_gsv_cycle[t].next = 0;
        }
    } else {
        g_web_gsv_cycle[t].next = 0; /* Discard missing, duplicated or reordered parts. */
    }
    for (int k = 0; k < 4 && 7 + 4 * k < nf; k++) {
        int base = 4 + 4 * k;
        int prn = atoi(f[base]);
        if (prn <= 0 || prn > 999) continue;
        int slot = -1;
        for (int i = 0; i < GSV_MAX_SVS_PER_TALKER; i++) {
            if (g_web_sats[t][i].prn == prn) { slot = i; break; }
            if (slot < 0 && (!g_web_sats[t][i].seen_ms ||
                sky_now_ms - g_web_sats[t][i].seen_ms > 10000)) slot = i;
        }
        if (slot < 0) continue;
        int el = f[base+1][0] ? atoi(f[base+1]) : -1;
        int az = f[base+2][0] ? atoi(f[base+2]) : -1;
        int cn = f[base+3][0] ? atoi(f[base+3]) : -1;
        g_web_sats[t][slot] = (web_satellite_t){
            .seen_ms = sky_now_ms, .prn = prn,
            .elevation = el >= 0 && el <= 90 ? el : -1,
            .azimuth = az >= 0 && az <= 359 ? az : -1,
            .cn0 = cn >= 0 && cn <= 99 ? cn : -1};
    }
    portEXIT_CRITICAL(&g_gnss_sig_lock);

    /* Collect SNR values for the existing min/avg/max diagnostics.
     * Empty SNR fields remain zero and are excluded from SNR statistics,
     * but they do not reduce the visible count taken from field 3. */
    for (int k = 0; 7 + 4 * k < nf; k++)
    {
        const char *snr_field = f[7 + 4 * k];

        int snr_value = (snr_field[0] == 0)
                            ? 0
                            : atoi(snr_field);

        uint8_t snr = (snr_value >= 10 && snr_value <= 55)
                          ? (uint8_t)snr_value
                          : 0;

        int slot = (sentence_number - 1) * 4 + k;

        if (slot >= 0 && slot < GSV_MAX_SVS_PER_TALKER)
            g_gsv_acc[t].snr[slot] = snr;
    }

    int64_t now_ms = esp_timer_get_time() / 1000;

    /* Store this talker's reported total. Do not add it once per GSV
     * sentence because field 3 is repeated throughout the group. */
    g_gsv_view_by_talker[t] = (uint8_t)satellites_in_view;
    g_gsv_view_seen_ms[t] = now_ms;

    uint8_t total_visible = gsv_compute_total_visible(now_ms);

    portENTER_CRITICAL(&g_gnss_sig_lock);
    g_gnss_sv_in_view = total_visible;
    g_gnss_sig_last_update_ms = now_ms;

    /* If GGA has disappeared, do not indefinitely display its last known
     * satellites-used count while GSV continues updating. */
    if (g_gga_last_update_ms == 0 ||
        now_ms - g_gga_last_update_ms > GSV_COUNT_FRESH_MS)
    {
        g_gnss_sv_used = 0;
    }

    portEXIT_CRITICAL(&g_gnss_sig_lock);

    /* Publish SNR statistics after receiving the last sentence in the group. */
    if (sentence_number == total_sentences)
        gsv_publish_snapshot();

    return true;
}

static inline bool prn_bit(const uint8_t *bitmap, int prn)
{
    if (prn < 0 || prn >= SV_CHURN_PRN_MAX)
        return false;
    return (bitmap[prn / 8] >> (prn % 8)) & 1;
}
static inline void prn_set(uint8_t *bitmap, int prn)
{
    if (prn < 0 || prn >= SV_CHURN_PRN_MAX)
        return;
    bitmap[prn / 8] |= (uint8_t)(1u << (prn % 8));
}

/* GSA: lists PRNs used in the current position fix.
 *   Format: $xxGSA,M,3,prn1,prn2,...prn12,pdop,hdop,vdop*xx
 *   Mode M = M/A (manual/auto), fix-mode 1/2/3 (no/2D/3D),
 *   then up to 12 PRN fields (empty for unused slots).
 * We just want the count of non-empty PRN slots = SVs contributing to fix. */
static bool parse_gsa(const char *line)
{
    if (line[0] != '$' || strlen(line) < 8)
        return false;

    char talker[3] = {line[1], line[2], 0};
    int t = talker_index(talker);

    char buf[160];
    strncpy(buf, line, sizeof(buf));
    buf[sizeof(buf) - 1] = 0;
    char *star = strchr(buf, '*');
    if (star)
        *star = 0;

    /* Build the new active-set for this talker from fields 3..14. Positional
     * split (nmea_split): unused PRN slots are EMPTY fields, and the old
     * strtok_r walk collapsed them — sliding PDOP/HDOP/VDOP left into the
     * PRN window, where atoi("2.5") == 2 minted phantom SVs and corrupted
     * the churn statistics and the sv_used count. */
    uint8_t new_set[SV_CHURN_PRN_MAX / 8] = {0};
    int used = 0;

    char *f[20]; /* $xxGSA has 18 fields; NMEA 4.10 appends a system ID */
    int nf = nmea_split(buf, f, 20);
    /* Preserve per-system GSA membership separately from churn coalescing. */
    int system_id = nf > 18 ? atoi(f[18]) : -1;
    int system = gnss_ui_system(t, system_id);
    int64_t ui_now_ms = esp_timer_get_time() / 1000;
    uint8_t ui_used[32] = {0};
    int fix_type = nf > 2 ? atoi(f[2]) : 0;
    if (system >= 0 && fix_type >= 2 && fix_type <= 3) {
        for (int i = 3; i <= 14 && i < nf; ++i) {
            double value = gnss_ui_number(f[i]);
            if (!isfinite(value) || value < 1 || value > 999 || value != (int)value) continue;
            int prn = gnss_ui_prn(system, (int)value);
            if (prn > 0) ui_used[prn / 8] |= (uint8_t)(1U << (prn % 8));
        }
    }
    double pdop = nf > 15 ? gnss_ui_number(f[15]) : NAN;
    double hdop = nf > 16 ? gnss_ui_number(f[16]) : NAN;
    double vdop = nf > 17 ? gnss_ui_number(f[17]) : NAN;
    portENTER_CRITICAL(&g_gnss_sig_lock);
    g_web_navigation.fix_type = fix_type >= 1 && fix_type <= 3 ? fix_type : 0;
    g_web_navigation.pdop = pdop >= 0 ? pdop : NAN;
    g_web_navigation.hdop = hdop >= 0 ? hdop : NAN;
    g_web_navigation.vdop = vdop >= 0 ? vdop : NAN;
    g_web_navigation.gsa_ms = ui_now_ms;
    if (system >= 0) {
        if (!g_web_used_cycle_ms[system] || ui_now_ms - g_web_used_cycle_ms[system] >= 150 || fix_type == 1) {
            memcpy(g_web_used_prns[system], ui_used, sizeof(ui_used));
            g_web_used_cycle_ms[system] = ui_now_ms;
        } else {
            for (unsigned i = 0; i < sizeof(ui_used); ++i) g_web_used_prns[system][i] |= ui_used[i];
        }
        g_web_used_seen_ms[system] = ui_now_ms;
    }
    portEXIT_CRITICAL(&g_gnss_sig_lock);
    for (int i = 3; i <= 14 && i < nf; i++)
    {
        if (f[i][0] == 0)
            continue;
        int prn = atoi(f[i]);
        if (prn > 0 && prn < SV_CHURN_PRN_MAX)
        {
            prn_set(new_set, prn);
            used++;
        }
    }

    /* Diff new_set against this talker's previous set; tally entries/exits.
     *
     * IMPORTANT: GNSS receivers can emit GSA in two patterns:
     *
     *   Pattern A: one $GPGSA + one $GLGSA + ... per cycle, each containing
     *              only that constellation's PRNs. $GNGSA (if emitted)
     *              contains the union of all.
     *
     *   Pattern B: multiple $GNGSA per cycle, each containing one
     *              constellation's PRNs. No per-constellation talkers.
     *
     * In pattern B, treating each $GNGSA arrival as one "set update" of
     * the GN slot makes successive $GNGSA emissions look like enormous
     * churn — each constellation's PRN set appears to "replace" the
     * previous one, so a steady 4-constellation receiver would report
     * ~4× |SVs| entries and exits per second. */
    uint32_t entries = 0, exits = 0;

    if (t == 4) /* GN: special handling — coalesce within a cycle */
    {
        static int64_t gn_window_start_ms = 0;
        static uint8_t gn_window_accum[SV_CHURN_PRN_MAX / 8];
        int64_t now_ms = esp_timer_get_time() / 1000;

        if (now_ms - gn_window_start_ms > 1200)
        {
            /* New cycle began — diff the just-finished accumulation
             * against the previous one, then start fresh. */
            for (int i = 0; i < SV_CHURN_PRN_MAX; i++)
            {
                bool was = prn_bit(g_sv_active_per_talker[t], i);
                bool now = prn_bit(gn_window_accum, i);
                if (now && !was)
                    entries++;
                else if (was && !now)
                    exits++;
            }
            memcpy(g_sv_active_per_talker[t], gn_window_accum, sizeof(gn_window_accum));
            memset(gn_window_accum, 0, sizeof(gn_window_accum));
            gn_window_start_ms = now_ms;
        }
        /* Add this sentence's PRNs to the in-progress accumulation. */
        for (int i = 0; i < SV_CHURN_PRN_MAX / 8; i++)
            gn_window_accum[i] |= new_set[i];
    }
    else /* per-constellation talker: straightforward diff */
    {
        for (int i = 0; i < SV_CHURN_PRN_MAX; i++)
        {
            bool was = prn_bit(g_sv_active_per_talker[t], i);
            bool now = prn_bit(new_set, i);
            if (now && !was)
                entries++;
            else if (was && !now)
                exits++;
        }
        memcpy(g_sv_active_per_talker[t], new_set, sizeof(new_set));
    }

    portENTER_CRITICAL(&g_sv_churn_lock);
    g_sv_entries += entries;
    g_sv_exits += exits;
    g_sv_gsa_seen++;
    portEXIT_CRITICAL(&g_sv_churn_lock);

    /* GSA remains responsible for PRN-set/churn diagnostics. Do not update
    * g_gnss_sv_used here: each GSA may describe only one constellation.
    * GGA provides the total used by the complete solution. */
    return true;
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: PPS ISR + servo (the timing core)
 *
 * pps_isr_handler captures the PHC timestamp inside the GPIO ISR — as close
 * to the PPS edge as possible — to eliminate scheduling jitter from the
 * servo offset measurement. pps_task turns each captured edge into a GNSS
 * time target (handling sentence_offset bootstrapping, holdover coasting,
 * and PPS edge-to-edge jitter accounting). servo_task is the PI(D) control
 * loop that disciplines the PHC frequency to GNSS, including lock acquisition,
 * holdover, and the self-healing reject-wedge watchdog.
 * ═════════════════════════════════════════════════════════════════════════ */

/* The GPTimer is exclusively sampled by this ISR after initialization.
 * No driver calls (which acquire spinlocks) may sample it elsewhere. */
static inline __attribute__((always_inline)) uint64_t pps_raw_timer_now(void)
{
    timer_ll_trigger_soft_capture(g_pps_timer_hw, g_pps_timer_id);
    return timer_ll_get_counter_value(g_pps_timer_hw, g_pps_timer_id);
}

static inline __attribute__((always_inline)) void pps_raw_phc_snapshot(pps_raw_capture_t *raw)
{
    raw->ctrl_before = EMAC_PTP.timestamp_ctrl.val;
    raw->seconds_before = EMAC_PTP.sys_seconds.ts_second;
    raw->before = pps_raw_timer_now();
    raw->subsecond = EMAC_PTP.sys_nanosec.ts_sub_seconds;
    raw->after = pps_raw_timer_now();
    raw->seconds_after = EMAC_PTP.sys_seconds.ts_second;
    raw->ctrl_after = EMAC_PTP.timestamp_ctrl.val;
}

static void IRAM_ATTR pps_isr_handler(void *arg)
{
    if (atomic_load_explicit(&g_emac_restarting, memory_order_relaxed)) return;
    unsigned head = atomic_load_explicit(&g_pps_raw_head, memory_order_relaxed);
    unsigned tail = atomic_load_explicit(&g_pps_raw_tail, memory_order_acquire);
    if (head - tail == PPS_RAW_QUEUE_SIZE) {
        /* One producer: a store avoids an ISR read-modify-write loop. */
        atomic_store_explicit(&g_pps_raw_dropped,
            atomic_load_explicit(&g_pps_raw_dropped, memory_order_relaxed) + 1,
            memory_order_relaxed);
        return;
    }
    pps_raw_capture_t *raw = &g_pps_raw[head % PPS_RAW_QUEUE_SIZE];
    /* Save the ETM latch before software capture overwrites it. */
    raw->edge = timer_ll_get_counter_value(g_pps_timer_hw, g_pps_timer_id);
    raw->entry = pps_raw_timer_now();
    raw->observed_us = esp_timer_get_time();
    pps_raw_phc_snapshot(raw);
    raw->attempts = 1;
    typeof(EMAC_PTP.timestamp_ctrl) ctrl = {.val = raw->ctrl_before};
    /* A PPS-disciplined clock inevitably moves the sampling instant across
     * rollover. Preserve the guard against staggered register updates, but
     * move one replacement sample clear of it instead of freezing the servo.
     * Binary-mode thresholds conservatively cover the same +/-1 us band. */
    uint32_t lower = ctrl.ts_digit_bin_roll_ctrl ? 1000U : 2148U;
    uint32_t upper = ctrl.ts_digit_bin_roll_ctrl ? 999999000U : 2147481500U;
    if (raw->seconds_before != raw->seconds_after ||
        raw->subsecond < lower || raw->subsecond >= upper) {
        esp_rom_delay_us(3); /* Bounded, only near rollover; outside the bracket. */
        pps_raw_phc_snapshot(raw);
        raw->attempts = 2;
    }
    /* Publish payload first, index last. Task releases slots only after copy. */
    atomic_store_explicit(&g_pps_raw_head, head + 1, memory_order_release);
}

static bool pps_raw_pop(pps_raw_capture_t *raw)
{
    unsigned tail = atomic_load_explicit(&g_pps_raw_tail, memory_order_relaxed);
    if (tail == atomic_load_explicit(&g_pps_raw_head, memory_order_acquire)) return false;
    *raw = g_pps_raw[tail % PPS_RAW_QUEUE_SIZE];
    atomic_store_explicit(&g_pps_raw_tail, tail + 1, memory_order_release);
    return true;
}

/* All validation, calibration, arithmetic and shared diagnostic publication
 * run here in task context, never in the capture interrupt. */
static bool pps_prepare_capture(const pps_raw_capture_t *raw, pps_capture_diag_t *out)
{
    pps_capture_diag_t diag = {0};
    diag.edge_ticks = raw->edge;
    diag.entry_ticks = raw->entry;
    diag.before_ticks = raw->before;
    diag.after_ticks = raw->after;
    diag.isr_observed_us = raw->observed_us;
    diag.snapshot_attempts = raw->attempts;
    bool plausible = raw->edge && raw->entry >= raw->edge &&
                     raw->entry - raw->edge < g_pps_timer_hz / 10;
    bool accepted = plausible && pps_gate_accept(&g_pps_gate, raw->edge, PPS_CADENCE_GATE_US);
    portENTER_CRITICAL(&g_pps_capture_lock);
    g_pps_gate_report = g_pps_gate;
    if (!accepted) g_pps_rejected_edges++;
    portEXIT_CRITICAL(&g_pps_capture_lock);
    if (!accepted) return false;
    if (g_pps_gate.calibrated) atomic_store(&g_pps_calibrated_hz, g_pps_gate.period);

    /* Decode the raw control values in task context. */
    typeof(EMAC_PTP.timestamp_ctrl) ctrl_before = {.val = raw->ctrl_before};
    typeof(EMAC_PTP.timestamp_ctrl) ctrl_after = {.val = raw->ctrl_after};
    bool digital = ctrl_before.ts_digit_bin_roll_ctrl;
    uint32_t ns = digital ? raw->subsecond :
        (uint32_t)(((uint64_t)raw->subsecond * 1000000000ULL) >> 31);
    diag.phc_ns = (uint64_t)raw->seconds_after * 1000000000ULL + ns;
    diag.corrected_ns = diag.phc_ns;
    bool phc_ok = !ctrl_before.ts_initialize && !ctrl_before.ts_update &&
        !ctrl_after.ts_initialize && !ctrl_after.ts_update &&
        digital == (bool)ctrl_after.ts_digit_bin_roll_ctrl &&
        raw->seconds_before == raw->seconds_after && ns >= 1000 && ns < 999999000UL;
    if (raw->edge <= raw->entry && raw->entry <= raw->before && raw->before <= raw->after) {
        uint64_t midpoint = raw->before + (raw->after - raw->before) / 2;
        diag.delay_ns = pps_ticks_to_ns(midpoint - raw->edge);
        diag.read_window_ns = pps_ticks_to_ns(raw->after - raw->before);
        diag.valid = phc_ok && diag.delay_ns <= PPS_CAPTURE_MAX_DELAY_NS &&
            diag.read_window_ns <= PPS_CAPTURE_MAX_READ_WINDOW_NS && diag.phc_ns >= diag.delay_ns;
        if (diag.valid) diag.corrected_ns -= diag.delay_ns;
    }
    *out = diag;
    return true;
}

static void pps_task(void *arg)
{
    /* Gate on timing-core readiness (PHC started + L2TAP bound), NOT on link.
     * GNSS disciplining must begin at power-on even with no peer connected. */
    while (!atomic_load(&g_phc_ready))
    {
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    /* Ignore pre-ready snapshots; only the consumer advances the tail. */
    atomic_store_explicit(&g_pps_raw_tail,
        atomic_load_explicit(&g_pps_raw_head, memory_order_acquire), memory_order_release);

    while (1)
    {
        pps_raw_capture_t raw;
        if (!pps_raw_pop(&raw)) {
            vTaskDelay(1); /* 10 ms at current tick rate; no ISR scheduler calls. */
            continue;
        }
        {
            pps_capture_diag_t diag;
            if (!pps_prepare_capture(&raw, &diag)) continue;
            uint64_t phc_ns = PPS_CAPTURE_APPLY_CORRECTION && diag.valid
                ? diag.corrected_ns : diag.phc_ns;
            portENTER_CRITICAL(&g_pps_capture_lock);
            uint32_t seq = ++g_pps_capture_seq;
            g_pps_diag = diag;
            g_pps_capture_ns = phc_ns;
            portEXIT_CRITICAL(&g_pps_capture_lock);
            uint64_t phc_s = phc_ns / 1000000000ULL;

            /* Observation runs outside the ISR. Cross-clock rate is diagnostic
             * only: PHC steps and changing servo frequency invalidate a fixed
             * mapping. Use a fresh local bracket for every candidate correction. */
            static uint64_t previous_mid_ticks, previous_phc_ns;
            uint64_t mid_ticks = diag.before_ticks +
                                 (diag.after_ticks - diag.before_ticks) / 2;
            int64_t rate_ppb = 0;
            bool rate_valid = false;
            if (diag.valid && previous_mid_ticks && mid_ticks > previous_mid_ticks &&
                diag.phc_ns > previous_phc_ns)
            {
                uint64_t elapsed_ns = pps_ticks_to_ns(mid_ticks - previous_mid_ticks);
                int64_t phc_elapsed = (int64_t)(diag.phc_ns - previous_phc_ns);
                if (elapsed_ns > 500000000ULL && elapsed_ns < 2000000000ULL &&
                    phc_elapsed < 2000000000LL &&
                    llabs(phc_elapsed - (int64_t)elapsed_ns) < 2000000LL)
                {
                    rate_ppb = (phc_elapsed - (int64_t)elapsed_ns) * 1000000000LL /
                               (int64_t)elapsed_ns;
                    rate_valid = llabs(rate_ppb) < 1000000LL;
                }
            }
            previous_mid_ticks = diag.valid ? mid_ticks : 0;
            previous_phc_ns = diag.phc_ns;
            if (seq % TIMING_LOG_INTERVAL == 0)
            ESP_LOGI("PPS_CAPTURE",
                     "seq=%lu edge=%llu entry=%llu before=%llu after=%llu "
                     "phc=%llu candidate=%llu entry_delay=%llu ns correction=%llu ns "
                     "read_window=%llu ns rate=%lld ppb rate_valid=%d valid=%d applied=%d "
                     "direct=%d tries=%u ioctl_window=%llu ns ioctl_delta=%lld ns compare_valid=%d ioctl_retries=%u",
                     (unsigned long)seq, (unsigned long long)diag.edge_ticks,
                     (unsigned long long)diag.entry_ticks,
                     (unsigned long long)diag.before_ticks,
                     (unsigned long long)diag.after_ticks,
                     (unsigned long long)diag.phc_ns,
                     (unsigned long long)diag.corrected_ns,
                     (unsigned long long)(diag.entry_ticks >= diag.edge_ticks
                         ? pps_ticks_to_ns(diag.entry_ticks - diag.edge_ticks) : 0),
                     (unsigned long long)diag.delay_ns,
                     (unsigned long long)diag.read_window_ns,
                     (long long)rate_ppb, rate_valid, diag.valid,
                     PPS_CAPTURE_APPLY_CORRECTION && diag.valid,
                     PPS_CAPTURE_DIRECT_PHC, diag.snapshot_attempts,
                     (unsigned long long)diag.ioctl_window_ns,
                     (long long)diag.ioctl_difference_ns, diag.ioctl_compare_valid, diag.ioctl_retries);

            /* ── PPS edge-to-edge measured interval variation ──
             * Skip the first edge (no prev) and any edge after a long gap
             * (e.g. holdover or initial bring-up); only accumulate when
             * the previous edge is from the immediately previous second.
             * "Plausible" = interval within ±100 ms of 1 s; anything wider
             * is a gap, not jitter. */
            static uint64_t prev_phc_ns_for_jitter = 0;
            if (diag.valid && prev_phc_ns_for_jitter != 0)
            {
                int64_t interval = (int64_t)phc_ns - (int64_t)prev_phc_ns_for_jitter;
                int64_t jitter = interval - 1000000000LL;
                if (llabs(jitter) < 100000000LL)
                {
                    portENTER_CRITICAL(&g_pps_jit_lock);
                    if (jitter < g_pps_jit_min_ns)
                        g_pps_jit_min_ns = jitter;
                    if (jitter > g_pps_jit_max_ns)
                        g_pps_jit_max_ns = jitter;
                    g_pps_jit_sum_abs_ns += llabs(jitter);
                    g_pps_jit_count++;
                    if (llabs(jitter) > 100000LL) /* >100 µs = clearly bad edge */
                        g_pps_jit_outliers++;
                    portEXIT_CRITICAL(&g_pps_jit_lock);
                }
                /* else: gap event — don't account, but still update prev */
            }
            prev_phc_ns_for_jitter = diag.valid ? phc_ns : 0;
            /* ── end jitter accumulation ── */

            taskENTER_CRITICAL(&g_gnss_spinlock);
            time_t gnss_sec = g_gnss_seconds;
            bool gnss_valid = g_gnss_valid;
            int64_t sentence_rx_us = g_gnss_sentence_rx_us;
            const char *sentence_source = g_gnss_sentence_source;
            gnss_pps_label_t label = {0};
            static gnss_pps_label_t debug_queue[8];
            memcpy(debug_queue, g_pps_labels, sizeof(debug_queue));
            bool label_old = false, label_close = false, label_future = false;
            for (unsigned i = 0; i < 8; ++i)
            {
                gnss_pps_label_t candidate = g_pps_labels[i];
                int64_t age_us = diag.isr_observed_us - candidate.rx_us;
                if (candidate.rx_us) {
                    label_old |= age_us > 650000;
                    label_close |= age_us >= 0 && age_us < 50000;
                    label_future |= age_us < 0;
                }
                if (candidate.rx_us && age_us >= 50000 && age_us <= 650000 &&
                    candidate.rx_us > label.rx_us)
                    label = candidate;
                /* Consume old messages, retaining any parsed after this edge. */
                if (candidate.rx_us <= diag.isr_observed_us)
                    g_pps_labels[i].rx_us = 0;
            }
            if (!label.rx_us) {
                /* Preserve the first missing-label event until the low-priority
                 * reporter prints it. Never dump serial text from pps_task. */
                portENTER_CRITICAL(&g_midsecond_dump_lock);
                if (!g_midsecond_dump.pending) {
                    g_midsecond_dump.pending = true;
                    g_midsecond_dump.seq = seq;
                    g_midsecond_dump.edge_us = diag.isr_observed_us;
                    g_midsecond_dump.rx_count = g_midsecond_rx_count;
                    g_midsecond_dump.queue_overwrites = g_midsecond_queue_overwrites;
                    g_midsecond_dump.replaced = 0;
                    memcpy(g_midsecond_dump.queue, debug_queue, sizeof(debug_queue));
                    memcpy(g_midsecond_dump.rx, g_midsecond_rx, sizeof(g_midsecond_rx));
                } else g_midsecond_dump.replaced++;
                portEXIT_CRITICAL(&g_midsecond_dump_lock);
            }
            taskEXIT_CRITICAL(&g_gnss_spinlock);

            if (GNSS_TIME_ASSOC_LOG)
                ESP_LOGI("GNSS_ASSOC",
                         "PPS seq=%lu isr_us=%lld hw_edge=%llu phc_ns=%llu "
                         "latest_utc=%lld source=%s rx_us=%lld "
                         "pps_isr_minus_rx_us=%lld gnss_valid=%d sentence_offset=%d",
                         (unsigned long)seq, (long long)diag.isr_observed_us,
                         (unsigned long long)diag.edge_ticks,
                         (unsigned long long)diag.phc_ns,
                         (long long)gnss_sec, sentence_source,
                         (long long)sentence_rx_us,
                         (long long)(sentence_rx_us ? diag.isr_observed_us - sentence_rx_us : 0),
                         gnss_valid, g_sentence_offset);

            ESP_LOGD("PPS_DIAG",
                     "phc_s=%llu gnss_sec=%lld so=%d",
                     (unsigned long long)phc_s,
                     (long long)gnss_sec,
                     g_sentence_offset);

            /* Establish the epoch with two labels; bridge short label gaps
             * only through continuous, calibrated hardware PPS captures.
             * Never infer UTC from the PHC's acquiring absolute time. */
            static time_t previous_label_utc;
            static int64_t previous_label_edge_us;
            static uint64_t previous_label_ticks;
            static bool epoch_confirmed;
            static unsigned coast_seconds;
            pps_gate_t cadence;
            portENTER_CRITICAL(&g_pps_capture_lock);
            cadence = g_pps_gate_report;
            portEXIT_CRITICAL(&g_pps_capture_lock);
            int64_t elapsed_us = diag.isr_observed_us - previous_label_edge_us;
            unsigned cadence_slots = pps_epoch_slots(previous_label_ticks, diag.edge_ticks,
                cadence.period, PPS_CADENCE_GATE_US, cadence.calibrated, elapsed_us);
            /* Bootstrap still needs adjacent labels. Only an established epoch
             * can bridge missing pulses using the calibrated capture clock. */
            unsigned elapsed_slots = epoch_confirmed && cadence_slots ? cadence_slots : 1;
            bool label_available = gnss_valid && diag.valid && label.rx_us;
            bool label_confirmed = label_available &&
                pps_epoch_label_matches(previous_label_utc, label.utc, elapsed_slots, elapsed_us);
            /* Once confirmed, also require hardware continuity when a fresh
             * label arrives. A mismatch must never be concealed by coasting. */
            if (!cadence.calibrated || (epoch_confirmed && !cadence_slots)) label_confirmed = false;
            bool coast = epoch_confirmed && cadence_slots && gnss_valid && diag.valid &&
                !label.rx_us && coast_seconds + cadence_slots <= PPS_LABEL_MAX_COAST_SECONDS;
            bool was_coasting = coast_seconds != 0;
            pps_label_reason_t label_reason = LABEL_OK;
            if (!gnss_valid) label_reason = LABEL_NO_FIX;
            else if (!diag.valid) label_reason = LABEL_CAPTURE_INVALID;
            else if (!label.rx_us) label_reason = label_old ? LABEL_TOO_OLD :
                label_close ? LABEL_TOO_CLOSE : label_future ? LABEL_POST_EDGE : LABEL_NO_MIDSECOND;
            else if (!previous_label_utc) label_reason = LABEL_WARMUP;
            else if (label.utc != previous_label_utc + elapsed_slots) label_reason = LABEL_UTC_SEQUENCE;
            else if (!label_confirmed) label_reason = LABEL_PPS_INTERVAL;
            if (coast) {
                label.utc = previous_label_utc + cadence_slots;
                label_confirmed = true;
                label_reason = LABEL_COAST;
                coast_seconds += cadence_slots;
            } else {
                coast_seconds = 0;
            }
            if (epoch_confirmed && label_confirmed && cadence_slots > 1)
                ESP_LOGW("PPS_EPOCH", "bridged %u missing PPS slot(s); elapsed=%u s utc=%lld source=%s",
                         cadence_slots - 1, cadence_slots, (long long)label.utc,
                         coast ? "bounded coast" : "fresh label");
            if ((epoch_confirmed && !label_confirmed) || coast || was_coasting ||
                (label_confirmed && coast_seconds == 0 && !epoch_confirmed))
                ESP_LOGI("PPS_EPOCH", "seq=%lu confirmed=%d coast=%u/%u reason=%s",
                         (unsigned long)seq, label_confirmed, coast_seconds,
                         PPS_LABEL_MAX_COAST_SECONDS, label_reason_names[label_reason]);
            epoch_confirmed = label_confirmed;
            previous_label_utc = (label_available || coast) ? label.utc : 0;
            previous_label_edge_us = diag.isr_observed_us;
            previous_label_ticks = diag.edge_ticks;
            uint64_t target_ns = label_confirmed ?
                ((uint64_t)label.utc + 1ULL + (uint64_t)g_utc_offset) * 1000000000ULL : 0;

            if (label_confirmed && !coast) {
                taskENTER_CRITICAL(&g_gnss_spinlock);
                g_gnss_trusted_utc = (int64_t)label.utc;
                g_gnss_trusted_rx_us = label.rx_us;
                taskEXIT_CRITICAL(&g_gnss_spinlock);
            }

            taskENTER_CRITICAL(&g_servo_spinlock);
            g_last_pps_phc_ns = phc_ns;
            g_servo_sample_clean = diag.valid && diag.read_window_ns <= SERVO_MAX_READ_WINDOW_NS;
            g_servo_sample_us = diag.isr_observed_us;
            g_servo_raw_ns = diag.phc_ns;
            g_servo_candidate_ns = diag.corrected_ns;
            g_pps_edge_count++;
            g_gnss_pps_valid = label_confirmed;
            g_pps_coast_extra = cadence.rejected;
            g_pps_coast_missing = cadence.missed;
            int32_t second_diff = label_confirmed
                ? (int32_t)llround((double)((int64_t)target_ns - (int64_t)phc_ns) / 1e9) : 0;
            if (label_confirmed && second_diff != 0)
                g_seconds_disagree_n = second_diff == g_seconds_diff ? g_seconds_disagree_n + 1 : 1;
            else
                g_seconds_disagree_n = 0;
            g_seconds_diff = second_diff;
            g_seconds_agree = label_confirmed && second_diff == 0;
            g_sentence_offset = label_confirmed ? 1 : -1;
            if (label_confirmed)
            {
                g_gnss_pps_ns = target_ns;
                g_phc_offset_ns = (int64_t)phc_ns - (int64_t)target_ns;
            }
            taskEXIT_CRITICAL(&g_servo_spinlock);

            /* Accumulate outside the ISR; only a bounded counter update is
             * shared with the periodic reporter. One primary reason per PPS. */
            static const uint32_t window_bounds[] = {4000, 5000, 8000, 12000, 20000};
            unsigned bucket = 0;
            while (bucket < 5 && diag.read_window_ns > window_bounds[bucket]) bucket++;
            bool clean = diag.valid && diag.read_window_ns <= SERVO_MAX_READ_WINDOW_NS;
            int64_t raw_error = label_confirmed ? (int64_t)diag.phc_ns - (int64_t)target_ns : 0;
            int64_t candidate_error = label_confirmed ? (int64_t)diag.corrected_ns - (int64_t)target_ns : 0;
            portENTER_CRITICAL(&g_timing_stats_lock);
            g_timing_stats.reasons[label_reason]++;
            if (diag.read_window_ns) g_timing_stats.windows[bucket]++;
            else g_timing_stats.window_missing++;
            if (diag.read_window_ns && diag.ioctl_retries)
                g_timing_stats.retry_windows[bucket]++;
            if (diag.read_window_ns > g_timing_stats.max_window_ns)
                g_timing_stats.max_window_ns = diag.read_window_ns;
            g_timing_stats.quality_rejects += !clean;
            g_timing_stats.retry_samples += diag.ioctl_retries != 0;
            g_timing_stats.retry_reads += diag.ioctl_retries;
            g_timing_stats.direct_retry_samples += diag.snapshot_attempts > 1;
            if (clean && label_confirmed && llabs(raw_error) < 100000000LL &&
                llabs(candidate_error) < 100000000LL) {
                g_timing_stats.paired_count++;
                g_timing_stats.raw_sum_ns += raw_error;
                g_timing_stats.candidate_sum_ns += candidate_error;
            }
            portEXIT_CRITICAL(&g_timing_stats_lock);

            if (seq % TIMING_LOG_INTERVAL == 0 || !label_confirmed)
            ESP_LOGI("PPS_LABEL",
                     "seq=%lu utc=%lld fraction_ms=%d age_us=%lld confirmed=%d target_tai=%llu "
                     "raw_offset=%lld ns candidate_offset=%lld ns reason=%s",
                     (unsigned long)seq, (long long)label.utc, label.fraction_ms,
                     (long long)(label.rx_us ? diag.isr_observed_us - label.rx_us : 0),
                     label_confirmed, (unsigned long long)(target_ns / 1000000000ULL),
                     (long long)(label_confirmed ? (int64_t)diag.phc_ns - (int64_t)target_ns : 0),
                     (long long)(label_confirmed ? (int64_t)diag.corrected_ns - (int64_t)target_ns : 0),
                     label_reason_names[label_reason]);
            if (servo_task_handle != NULL)
                xTaskNotifyGive(servo_task_handle);
        }
        // ESP_LOGW("PPS", "PPS Running: so=%d",
        //          sentence_offset);
    }
}

static inline bool servo_phc_ioctl(uint32_t cmd, void *arg)
{
    if (atomic_load(&g_emac_restarting))
        return false;
    return esp_eth_ioctl(g_eth_hndl, cmd, arg) == ESP_OK;
}

static void servo_task(void *arg)
{
    /* Wait for the timing core to be ready: EMAC driver started, PHC running,
     * L2TAP bound. This is set at init right after esp_eth_start — it does NOT
     * wait for a peer/link. The servo therefore acquires GNSS lock at power-on
     * whether or not a slave is connected. (Previously this gated on
     * g_l2tap_ready set inside on_link_up, which stalled the entire timing core
     * until a link appeared — the root cause of the "master before slave"
     * cold-acquire failure.) */
    while (!atomic_load(&g_phc_ready))
    {
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    uint64_t last_pps = 0;
    bool prev_holdover = false;

    static servo_state_t state = SERVO_UNLOCKED;
    static int acq_rail_streak = 0;  /* consecutive ACQUIRING samples beyond MAX_STEP_NS */
    static pps_fit_t acq_fit;
    static pps_fit_t candidate_fit;
    static pps_fit_t raw_fit;
    static unsigned fit_good_windows, quality_rejects;
    static int64_t last_clean_us;
    int64_t quality_last_good_us = 0;
    int64_t quality_last_log_us = 0;
    static int acq_sample_count = 0; /* accepted ACQUIRING samples since last transition */
    static startup_slew_t startup_slew;
    static bool startup_restore_pending;
    static bool startup_seed_fit_attempted; /* One short attempt per boot. */
    static bool startup_seed_validated;
    static bool startup_short_verify_disabled;
    static recovery_slew_t recovery;
    static bool recovery_pending;
    static bool recovery_restore_pending;

#define SERVO_INTEGRAL_LIMIT 2000000000.0

    while (1)
    {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000));

        taskENTER_CRITICAL(&g_gnss_spinlock);
        time_t cur_gnss_sec = g_gnss_seconds;
        bool cur_gnss_valid = g_gnss_valid;
        taskEXIT_CRITICAL(&g_gnss_spinlock);

        taskENTER_CRITICAL(&g_servo_spinlock);
        uint64_t pps = g_last_pps_phc_ns;
        uint64_t gnss_pps_snap = g_gnss_pps_ns;
        bool gnss_pps_valid_snap = g_gnss_pps_valid;
        bool sample_clean = g_servo_sample_clean;
        int64_t sample_us = g_servo_sample_us;
        uint64_t raw_ns = g_servo_raw_ns;
        uint64_t candidate_ns = g_servo_candidate_ns;
        taskEXIT_CRITICAL(&g_servo_spinlock);

        bool new_pps = (pps != last_pps);
        if (new_pps)
            last_pps = pps;

        if (sample_clean) last_clean_us = sample_us;
        g_holdover = (last_clean_us && esp_timer_get_time() - last_clean_us > 5000000LL) || (time(NULL) - g_last_gnss_update > HOLDOVER_TIMEOUT_SEC) ||
                     !cur_gnss_valid || !gnss_pps_valid_snap;

        if (g_holdover) {
            acq_fit.n = 0;
            fit_good_windows = 0;
            if (startup_seed_validated) startup_short_verify_disabled = true;
        }
        if (g_holdover || atomic_load(&g_recovery_phase_active) || state != SERVO_LOCKED || !sample_clean) {
            cq_gap(&g_clock_quality);
            atomic_store(&g_quality_variance, 0xffff);
        }
        if ((g_holdover || atomic_load(&g_recovery_phase_active) || state != SERVO_LOCKED) && quality_last_good_us) {
            double age = (esp_timer_get_time() - quality_last_good_us) / 1e6;
            double error = cq_error_ns(&g_clock_quality, age);
            atomic_store(&g_quality_error_ns, (uint32_t)fmin(error, 4294967295.0));
        }
        bool save_eligible = FREQUENCY_PERSIST_WRITES_ENABLED && state == SERVO_LOCKED && !g_holdover &&
                             !atomic_load(&g_recovery_phase_active) && llabs(g_last_offset) < 5000;
        if (atomic_exchange(&g_frequency_save_eligible, save_eligible) && !save_eligible)
            atomic_fetch_add(&g_frequency_save_epoch, 1);
        if (g_holdover && !prev_holdover)
        {
            /* Before the first GNSS lock there is nothing to hold over — the PHC
             * has never held real time. Show ACQUIRING (link up, waiting for
             * GNSS), not HOLDOVER, so the LED's "degrading" heartbeat doesn't
             * imply a once-good clock is decaying. Only a clock that has locked
             * at least once (g_ever_locked) can legitimately be in holdover. */
            if (g_ever_locked)
            {
                ESP_LOGW("SERVO", "Entering HOLDOVER mode");
                led_set_state(LED_STATE_HOLDOVER);
            }
            else
            {
                ESP_LOGW("SERVO", "GNSS not yet acquired — ACQUIRING (no holdover before first fix)");
                led_set_state(LED_STATE_ACQUIRING);
            }
            g_lock_start_ms = 0;

            g_settled_after_holdover = false;
            g_lock_acquired_ms = 0;
            if (state == SERVO_LOCKED) {
                recovery_pending = true;
                atomic_store(&g_recovery_phase_active, true);
            }
        }

        if (!g_holdover && prev_holdover) {
            if (state == SERVO_LOCKED) {
                recovery_pending = true;
                atomic_store(&g_recovery_phase_active, true);
                ESP_LOGI("RECOVERY_PHASE", "reference restored with calibrated cadence; phase recovery pending");
            } else led_set_state(LED_STATE_ACQUIRING);
        }

        prev_holdover = g_holdover;

        /* Do not leave the startup speed boost running across lost/dirty PPS,
         * holdover or a MAC restart. Retry restoring base if ioctl is deferred. */
        if (startup_slew.active && (g_holdover || state != SERVO_ACQUIRING ||
            atomic_load(&g_emac_restarting) || (new_pps && !sample_clean) ||
            esp_timer_get_time() - startup_slew.last_us > 1500000LL))
            startup_restore_pending = true;
        if (startup_restore_pending) {
            startup_short_verify_disabled = true;
            int32_t base = startup_slew.base_ppb;
            if (servo_phc_ioctl(ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &base)) {
                g_freq_ppb = base;
                atomic_store(&g_freq_ppb_hw, base);
                startup_slew.active = false;
                atomic_store(&g_startup_phase_active, false);
                startup_restore_pending = false;
                acq_fit.n = 0;
                fit_good_windows = 0;
                ESP_LOGW("STARTUP_PHASE", "aborted; restored base=%ld ppb; PTP remains disabled",
                         (long)base);
            }
            continue;
        }

        /* An interrupted online slew must restore the learned base before
         * waiting for a new reference. Never leave its temporary rate running. */
        if (recovery.active && (g_holdover || (new_pps && !sample_clean) ||
            atomic_load(&g_emac_restarting) ||
            esp_timer_get_time() - recovery.last_us > 1500000LL))
            recovery_restore_pending = true;
        if (recovery_restore_pending) {
            int32_t base = recovery.base;
            if (servo_phc_ioctl(ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &base)) {
                atomic_store(&g_freq_ppb_hw, base);
                g_freq_ppb = base;
                recovery.active = false;
                recovery_restore_pending = false;
                recovery_pending = true;
                ESP_LOGW("RECOVERY_PHASE", "interrupted; base=%ld ppb restored, awaiting clean reference",
                         (long)base);
            }
            continue;
        }
        if (state == SERVO_LOCKED && !g_holdover && new_pps && sample_clean &&
            (recovery_pending || recovery.active)) {
            int64_t phase = (int64_t)pps - (int64_t)gnss_pps_snap;
            if (!recovery.active) {
                int32_t base = (int32_t)(-SERVO_KI_SLOW * g_integral);
                recovery_slew_begin(&recovery, base, atomic_load(&g_freq_ppb_hw), sample_us - 1000000);
                recovery_pending = false;
                avg_reset();
                median_filter_reset();
                g_consecutive_rejects = 0;
                memset(g_lock_qual_ring, 0, sizeof(g_lock_qual_ring));
                g_lock_qual_idx = g_lock_qual_count = 0;
                g_qual_raw_min = INT64_MAX;
                g_qual_raw_max = INT64_MIN;
                g_qual_raw_samples = 0;
                led_set_state(LED_STATE_ACQUIRING);
                ESP_LOGI("RECOVERY_PHASE", "begin phase=%lld ns learned_base=%ld ppb; PI frozen, PTP remains enabled",
                         (long long)phase, (long)base);
            }
            recovery_slew_t next = recovery;
            int32_t command;
            recovery_result_t result = recovery_slew_step(&next, phase, sample_us, &command);
            if (result == RECOVERY_ABORT ||
                !servo_phc_ioctl(ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &command)) {
                recovery_restore_pending = true;
                continue;
            }
            recovery = next;
            g_freq_ppb = command;
            atomic_store(&g_freq_ppb_hw, command);
            g_last_offset = phase;
            /* Recovery observations do not train frequency/holdover statistics.
             * Still advertise at least the measured residual phase allowance. */
            uint32_t allowance = (uint32_t)fmin(fmax(5000.0, fabs((double)phase)), 4294967294.0);
            if (allowance > atomic_load(&g_quality_error_ns))
                atomic_store(&g_quality_error_ns, allowance);
            ESP_LOGI("RECOVERY_PHASE", "phase=%lld ns base=%ld extra=%ld applied=%ld ppb verify=%u/3",
                     (long long)phase, (long)next.base, (long)next.extra, (long)command, next.good);
            if (result == RECOVERY_DONE) {
                avg_reset();
                median_filter_reset();
                atomic_store(&g_recovery_phase_active, false);
                g_lock_acquired_ms = esp_timer_get_time() / 1000;
                g_lock_start_ms = g_lock_acquired_ms;
                g_settled_after_holdover = false;
                led_set_state(LED_STATE_LOCKED);
                ESP_LOGI("RECOVERY_PHASE", "complete at base rate; PI resumes, 30 s quality settling starts");
            }
            continue; /* No recovery samples enter the normal PI integrator. */
        }

        if (g_holdover || !new_pps)
            continue;

        /* No confirmed epoch (fresh label or bounded PPS coast): freeze the servo. */
        if (!gnss_pps_valid_snap)
            continue;

        if (!sample_clean)
        {
            quality_rejects++;
            if (quality_rejects % 10 == 1)
                ESP_LOGW("SERVO", "Read-quality sample rejected (total=%u); holding frequency", quality_rejects);
            continue;
        }
        switch (state)
        {
        case SERVO_UNLOCKED:
        {
            atomic_store(&g_ptp_service_ready, false);
            if (!cur_gnss_valid || cur_gnss_sec < 1577836800LL)
            {
                ESP_LOGW("SERVO", "Waiting for valid GNSS time (gnss_sec=%lld)",
                         (long long)cur_gnss_sec);
                continue;
            }

            ESP_LOGW("SERVO", "UNLOCKED → ACQUIRING");
            led_set_state(LED_STATE_ACQUIRING);

            acq_fit.n = 0;
            fit_good_windows = 0;
            state = SERVO_ACQUIRING;
            /* Fit residual drift relative to the adjustment actually applied,
             * including when reacquiring after a previous lock. */
            g_freq_ppb = (double)atomic_load(&g_freq_ppb_hw);
            acq_rail_streak = 0;

            acq_sample_count = 0;
            g_integral = 0;

            g_lock_acquired_ms = 0;
            g_settled_after_holdover = false;

            /* Step using a current PHC read so task/logging delay since PPS
             * is preserved rather than setting the edge's time at write time. */
            struct timespec now_phc;
            emac_get_time(&now_phc);
            int64_t now_ns = (int64_t)now_phc.tv_sec * 1000000000LL + now_phc.tv_nsec;
            int64_t corrected_now = now_ns - (int64_t)pps + (int64_t)gnss_pps_snap;
            eth_mac_time_t t = {
                .seconds = (uint32_t)(corrected_now / 1000000000LL),
                .nanoseconds = (uint32_t)(corrected_now % 1000000000LL),
            };
            bool coarse_ok = servo_phc_ioctl(ETH_MAC_ESP_CMD_S_PTP_TIME, &t);
            ESP_LOGW("SERVO", "COARSE STEP -> TAI=%lu s (elapsed time preserved, applied=%d)",
                     (unsigned long)t.seconds, coarse_ok);
            if (!coarse_ok) {
                state = SERVO_UNLOCKED;
                continue;
            }

            /* Publish PHC acquisition state separately from PPS labeling. */
            taskENTER_CRITICAL(&g_servo_spinlock);
            g_phc_stepped = true;
            taskEXIT_CRITICAL(&g_servo_spinlock);

            continue;
        }

        case SERVO_ACQUIRING:
        {
            /* Reference-valid gate. pps_task only bootstraps g_gnss_pps_ns
             * while the GNSS fix is valid, but it notifies this task on
             * every edge regardless. If the fix flapped invalid between the
             * COARSE STEP and this tick, the reference is still 0: an offset
             * computed against it (~1.7e18 ns) would feed ACQUIRE-A a
             * garbage average and step the PHC to the 1970 epoch — with no
             * exit from ACQUIRING to ever recover. Skip edges until the
             * reference exists. */
            if (!gnss_pps_valid_snap)
            {
                static uint32_t ref_skip_count = 0;
                if ((ref_skip_count++ & 0x1F) == 0) /* ~1 line per 32 s of flap */
                    ESP_LOGW("SERVO",
                             "ACQUIRING: GNSS PPS reference not bootstrapped "
                             "(fix not valid) — skipping edge");
                continue;
            }

            int64_t offset = (int64_t)pps - (int64_t)gnss_pps_snap;

            if (startup_slew.active) {
                startup_slew_t next = startup_slew;
                int32_t command;
                startup_slew_result_t result = startup_slew_step(&next, offset, sample_us, &command);
                if (result == STARTUP_SLEW_ABORT) {
                    startup_restore_pending = true;
                    state = SERVO_UNLOCKED;
                    ESP_LOGW("STARTUP_PHASE", "guard/timeout: phase=%lld ns; restoring base",
                             (long long)offset);
                    continue;
                }
                if (!servo_phc_ioctl(ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &command)) {
                    startup_restore_pending = true;
                    continue;
                }
                if (next.base_ppb != startup_slew.base_ppb)
                    ESP_LOGI("STARTUP_PHASE", "refined base %ld -> %ld ppb from fixed-rate phase drift; attempt=%u/4; PTP disabled",
                             (long)startup_slew.base_ppb, (long)next.base_ppb, next.refinements);
                startup_slew = next;
                g_freq_ppb = command;
                atomic_store(&g_freq_ppb_hw, command);
                g_last_offset = offset;
                ESP_LOGI("STARTUP_PHASE", "phase=%lld ns base=%ld extra=%ld applied=%ld ppb verify=%u/%u",
                         (long long)offset, (long)next.base_ppb,
                         (long)(command - next.base_ppb), (long)command,
                         next.good, STARTUP_SLEW_VERIFY_SAMPLES);
                if (result == STARTUP_SLEW_DONE) {
                    atomic_store(&g_startup_phase_active, false);
                    acq_fit.n = raw_fit.n = candidate_fit.n = 0;
                    fit_good_windows = 0;
                    avg_reset();
                    median_filter_reset();
                    atomic_store(&g_ptp_service_ready, true);
                    ESP_LOGI("SERVO", "PTP service enabled after startup phase verification: "
                             "phase=%lld ns base=%ld ppb; frequency lock pending",
                             (long long)offset, (long)next.base_ppb);
                }
                continue; /* Never mix varying-rate startup samples into fits. */
            }

            /* Sanity rail (MAX_STEP_NS). Never feed a beyond-rail sample to
             * ACQUIRE-A/B: a lone outlier (e.g. a PPS edge captured during
             * an EMAC restart window reads the PHC as ~0) is skipped, and a
             * persistent divergence — which the slew-limited servo could
             * never walk out and ACQUIRE-A would "fix" by stepping the PHC
             * to garbage — forces a clean restart of the acquisition. */
            if (llabs(offset) > MAX_STEP_NS)
            {
                acq_rail_streak++;
                ESP_LOGE("SERVO",
                         "ACQUIRING: offset %lld ns beyond sanity rail (strike %d/%d)",
                         (long long)offset, acq_rail_streak, ACQ_RAIL_STRIKES);
                if (acq_rail_streak >= ACQ_RAIL_STRIKES)
                {
                    ESP_LOGE("SERVO",
                             "ACQUIRING: PHC/reference divergence is persistent "
                             "— restarting acquisition from UNLOCKED");
                    acq_rail_streak = 0;
                    state = SERVO_UNLOCKED;
                    g_integral = 0;
                    g_freq_ppb = 0;
                    median_filter_reset();
                    avg_reset();
                    g_last_offset = 0;
                }
                continue;
            }
            acq_rail_streak = 0;

            /* ACQUIRING deliberately has NO convergence timeout. On noisy
             * PPS the lock gates (5 µs phase / 2 µs freq delta, 9
             * consecutive samples) can legitimately take many minutes, and
             * during all of it the fast-gain servo is actively disciplining
             * — a forced re-step would only throw that progress away and
             * step the PHC under any slave already following. The inputs
             * that used to wedge this state are all gated upstream now
             * (reference-valid gate + sanity rail above, NMEA checksum,
             * ISR restart gate), so a long acquisition means signal
             * quality is the limit. Surface that instead of "fixing" it:
             * warn every ~5 minutes of continuous acquisition. */
            if (++acq_sample_count % 300 == 0)
                ESP_LOGW("SERVO",
                         "ACQUIRING for ~%d min without lock — PPS jitter or "
                         "inspect ACQUIRE-FIT spread, sample availability and drift",
                         acq_sample_count / 60);

            /* Hold the actuator fixed while fitting. A validated loaded seed
             * also permits two shorter, independent post-service checks.
             * Median long-baseline slopes resist isolated phase spikes. */
            double sample_t = sample_us / 1000000.0;
            bool seed_fit = g_frequency_saved_valid && !startup_seed_fit_attempted &&
                            !g_ever_locked && !atomic_load(&g_ptp_service_ready);
            bool short_verify = startup_seed_validated && !startup_short_verify_disabled &&
                                !g_ever_locked && atomic_load(&g_ptp_service_ready);
            if (acq_fit.n && sample_t - acq_fit.t[0] > 40.0) {
                acq_fit.n = 0;
                fit_good_windows = 0;
                startup_short_verify_disabled = true;
                short_verify = false;
            }
            bool short_window = seed_fit || short_verify;
            if (acq_fit.n < PPS_FIT_CAPACITY)
            {
                acq_fit.t[acq_fit.n] = sample_t;
                raw_fit.t[acq_fit.n] = sample_t;
                raw_fit.y[acq_fit.n] = (double)((int64_t)raw_ns - (int64_t)gnss_pps_snap);
                candidate_fit.t[acq_fit.n] = sample_t;
                candidate_fit.y[acq_fit.n] = (double)((int64_t)candidate_ns - (int64_t)gnss_pps_snap);
                acq_fit.y[acq_fit.n++] = (double)offset;
                candidate_fit.n = acq_fit.n;
                raw_fit.n = acq_fit.n;
            }
            if (acq_fit.n < (short_window ? STARTUP_SEED_FIT_SAMPLES : PPS_FIT_CAPACITY) &&
                sample_t - acq_fit.t[0] < (short_window ? 16.0 : 32.0))
                continue;

            pps_fit_result_t fit;
            unsigned fit_samples = acq_fit.n;
            bool usable = short_window ? pps_fit_evaluate_seed(&acq_fit, &fit) :
                                     pps_fit_evaluate(&acq_fit, &fit);
            if (seed_fit) {
                startup_seed_fit_attempted = true;
                bool trusted = usable && fit.p90 <= STARTUP_SEED_MAX_P90_NS &&
                    fit.inliers * 5 >= fit_samples * 4 &&
                    fabs(fit.slope) <= STARTUP_SEED_MAX_DRIFT_PPB &&
                    fabs(g_freq_ppb - g_frequency_saved_ppb) <= 1.0 &&
                    fabs(fit.phase) <= STARTUP_SLEW_MAX_PHASE_NS;
                ESP_LOGI("STARTUP_SEED", "%s samples=%u span=%.1f s drift=%.1f ppb p90=%.0f ns",
                         trusted ? "validated" : "fallback to full fit",
                         fit_samples, acq_fit.t[fit_samples - 1] - acq_fit.t[0],
                         usable ? fit.slope : 0.0, usable ? fit.p90 : -1.0);
                if (!trusted) continue; /* Keep existing samples and base rate. */
                startup_seed_validated = true;
            }
            if (short_verify) {
                bool trusted = usable && pps_fit_short_verify_ok(&fit, fit_samples);
                ESP_LOGI("STARTUP_VERIFY", "%s samples=%u phase=%.0f ns drift=%.1f ppb p90=%.0f ns",
                         trusted ? "short accepted" : "fallback to full windows",
                         fit_samples, usable ? fit.phase : 0.0,
                         usable ? fit.slope : 0.0, usable ? fit.p90 : -1.0);
                if (!trusted) {
                    startup_short_verify_disabled = true;
                    fit_good_windows = 0;
                    continue; /* Retain samples; do not change rate until full fit. */
                }
            }
            if (PPS_COMPARE_FITS)
            {
                pps_fit_result_t corrected;
                pps_fit_result_t raw;
                bool raw_usable = short_window ? pps_fit_evaluate_seed(&raw_fit, &raw) :
                                            pps_fit_evaluate(&raw_fit, &raw);
                bool candidate_usable = short_window ? pps_fit_evaluate_seed(&candidate_fit, &corrected) :
                                                  pps_fit_evaluate(&candidate_fit, &corrected);
                if (raw_usable && candidate_usable)
                {
                    double delay_sum = 0, delay_min = 1e30, delay_max = -1e30;
                    for (unsigned i = 0; i < fit_samples; ++i) {
                        double delay = raw_fit.y[i] - candidate_fit.y[i];
                        delay_sum += delay;
                        if (delay < delay_min) delay_min = delay;
                        if (delay > delay_max) delay_max = delay;
                    }
                    ESP_LOGI("PPS_FIT_COMPARE",
                             "samples=%u span=%.1f s raw[phase=%.0f ns drift=%.1f ppb p90=%.0f ns inliers=%u] "
                             "candidate[phase=%.0f ns drift=%.1f ppb p90=%.0f ns inliers=%u] "
                             "delay[mean=%.0f min=%.0f max=%.0f ns] control=%s",
                             fit_samples, acq_fit.t[fit_samples - 1] - acq_fit.t[0],
                             raw.phase, raw.slope, raw.p90, raw.inliers,
                             corrected.phase, corrected.slope, corrected.p90, corrected.inliers,
                             delay_sum / fit_samples, delay_min, delay_max,
                             PPS_CAPTURE_APPLY_CORRECTION ? "corrected" : "raw");
                }
                else ESP_LOGI("PPS_FIT_COMPARE", "samples=%u raw_usable=%d candidate_usable=%d control=%s",
                              fit_samples, raw_usable, candidate_usable,
                              PPS_CAPTURE_APPLY_CORRECTION ? "corrected" : "raw");
            }
            acq_fit.n = 0;
            if (!usable)
            {
                fit_good_windows = 0;
                ESP_LOGW("SERVO", "ACQUIRE-FIT: insufficient clean samples (%u); holding frequency", fit_samples);
                continue;
            }
            bool spread_ok = fit.p90 <= 5000.0 && fit.inliers * 5 >= fit_samples * 4;
            if (!spread_ok)
            {
                fit_good_windows = 0;
                ESP_LOGW("SERVO", "ACQUIRE-FIT: noisy window p90=%.0f ns; holding frequency", fit.p90);
                continue;
            }
            /* Estimate base frequency once before startup phase recovery.
             * Normal residuals need only the fine slew, avoiding another
             * PHC rewrite and its read-to-write latency. */
            if (!atomic_load(&g_ptp_service_ready) && !g_ever_locked)
            {
                double initial = g_freq_ppb - fit.slope;
                if (initial > SERVO_FREQ_LIMIT_PPB) initial = SERVO_FREQ_LIMIT_PPB;
                if (initial < -SERVO_FREQ_LIMIT_PPB) initial = -SERVO_FREQ_LIMIT_PPB;
                int32_t initial_ppb = (int32_t)initial;
                if (!servo_phc_ioctl(ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &initial_ppb)) continue;
                g_freq_ppb = initial_ppb;
                atomic_store(&g_freq_ppb_hw, initial_ppb);
                /* A missing/very poor seed can accumulate milliseconds while
                 * the full fit runs. Keep the bounded fine slew for small
                 * errors: coarse-align large errors only with service closed,
                 * then let fresh PPS measurements remove write latency. */
                if (fabs(fit.phase) > STARTUP_SLEW_MAX_PHASE_NS) {
                    struct timespec now;
                    emac_get_time(&now);
                    int64_t aligned_ns = (int64_t)now.tv_sec * 1000000000LL +
                                         now.tv_nsec - (int64_t)fit.phase;
                    if (aligned_ns < 0) continue;
                    eth_mac_time_t aligned = {
                        .seconds = (uint32_t)(aligned_ns / 1000000000LL),
                        .nanoseconds = (uint32_t)(aligned_ns % 1000000000LL),
                    };
                    if (!servo_phc_ioctl(ETH_MAC_ESP_CMD_S_PTP_TIME, &aligned)) continue;
                    ESP_LOGW("STARTUP_PHASE", "coarse-aligned large phase %.0f ns before fine slew; PTP disabled",
                             fit.phase);
                }
                atomic_store(&g_startup_phase_active, true);
                startup_slew_begin(&startup_slew, initial_ppb, sample_us);
                fit_good_windows = 0;
                ESP_LOGI("STARTUP_PHASE", "begin after initial fit: drift=%.1f ppb phase=%.0f ns "
                         "base=%ld ppb limit=%d ppb; PTP disabled",
                         fit.slope, fit.phase, (long)initial_ppb, STARTUP_SLEW_LIMIT_PPB);
                continue;
            }
            /* ns/s == ppb. Slow phase recovery (120 s) plus measured drift.
             * No per-sample integrator: a single spike cannot kick the clock. */
            double change = -0.7 * fit.slope - fit.phase / 120.0;
            if (change > 100000.0) change = 100000.0;
            if (change < -100000.0) change = -100000.0;
            double requested = g_freq_ppb + change;
            if (requested > SERVO_FREQ_LIMIT_PPB) requested = SERVO_FREQ_LIMIT_PPB;
            if (requested < -SERVO_FREQ_LIMIT_PPB) requested = -SERVO_FREQ_LIMIT_PPB;
            int32_t adj_acq_ppb = (int32_t)requested;
            if (!servo_phc_ioctl(ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &adj_acq_ppb))
            {
                fit_good_windows = 0;
                startup_short_verify_disabled = true;
                continue;
            }
            g_freq_ppb = adj_acq_ppb;
            atomic_store(&g_freq_ppb_hw, adj_acq_ppb);
            offset = (int64_t)fit.phase;
            g_last_offset = offset;
            bool phase_ok = fabs(fit.phase) < LOCK_OFFSET_NS;
            bool freq_ok = fabs(fit.slope) < 100.0;
            if (phase_ok && freq_ok) fit_good_windows++;
            else fit_good_windows = 0;
            ESP_LOGI("SERVO",
                     "ACQUIRE-FIT: phase=%.0f ns drift=%.1f ppb p90=%.0f ns samples=%u good_windows=%u/2 adj=%ld ppb rejects=%u",
                     fit.phase, fit.slope, fit.p90, fit_samples, fit_good_windows,
                     (long)adj_acq_ppb, quality_rejects);
            if (phase_ok && freq_ok)
            {
                if (fit_good_windows >= 2)
                {
                    ESP_LOGW("SERVO",
                             "LOCKED (offset=%lld ns, phase+freq converged %d windows, adj=%ld ppb)",
                             (long long)offset, (int)fit_good_windows, (long)adj_acq_ppb);
                    state = SERVO_LOCKED;
                    atomic_store(&g_ptp_service_ready, true);
                    acq_sample_count = 0;

                    g_integral = -(double)g_freq_ppb / SERVO_KI_SLOW;
                    if (g_integral > SERVO_INTEGRAL_LIMIT)
                        g_integral = SERVO_INTEGRAL_LIMIT;
                    if (g_integral < -SERVO_INTEGRAL_LIMIT)
                        g_integral = -SERVO_INTEGRAL_LIMIT;
                    ESP_LOGI("SERVO",
                             "integrator rescaled for slow servo: integ=%.0f (target adj=%ld ppb)",
                             g_integral, (long)(int32_t)g_freq_ppb);

                    g_last_offset = offset;
                    median_filter_reset();
                    avg_reset();
                    led_set_state(LED_STATE_LOCKED);
                    g_lock_start_ms = esp_timer_get_time() / 1000;

                    memset(g_lock_qual_ring, 0, sizeof(g_lock_qual_ring));
                    g_lock_qual_idx = 0;
                    g_lock_qual_count = 0;

                    g_lock_acquired_ms = esp_timer_get_time() / 1000;
                    g_settled_after_holdover = false;

                    /* The COARSE STEP (SERVO_UNLOCKED) already set the PHC to
                     * GNSS-derived TAI before we could reach this state, so the
                     * PHC genuinely holds real time now. Latch it: from here on
                     * holdover (clockClass 7) is a legitimate claim. */
                    g_ever_locked = true;
                }
            }
            continue;
        }

        case SERVO_LOCKED:
        {
            int64_t raw_offset = (int64_t)pps - (int64_t)gnss_pps_snap;
            /* A locked clock cannot legitimately jump an entire second.
             * Apply this before warm-up bypasses the normal outlier gate:
             * otherwise huge epochs overflow the average and poison I/D. */
            if (raw_offset < -1000000000LL || raw_offset > 1000000000LL) {
                static int64_t last_epoch_reject_us;
                int64_t now_us = esp_timer_get_time();
                if (!last_epoch_reject_us || now_us - last_epoch_reject_us >= 10000000LL) {
                    ESP_LOGE("SERVO", "Epoch sanity reject: offset=%lld ns; preserving frequency and filters",
                             (long long)raw_offset);
                    last_epoch_reject_us = now_us;
                }
                g_total_rejects++;
                continue;
            }

#define HARD_REJECT_NS 100000LL /* 100 µs */
            int64_t reference = (g_avg_count > 0)
                                    ? g_avg_sum / (int64_t)g_avg_count
                                    : raw_offset;

            /* Only apply the reject gate once the averager has enough samples
             * for a stable reference. 8 is roughly a quarter of AVG_WINDOW (32);
             * below that the running mean is dominated by whichever handful of
             * early samples we happen to have, and rejecting against it would
             * throw away good samples during warm-up. Once we cross 8, the
             * reference is statistically representative enough to distinguish
             * a real 100 µs outlier from ordinary PPS noise. */
            if (g_avg_count >= 8 && llabs(raw_offset - reference) > HARD_REJECT_NS)
            {
                g_total_rejects++;
                g_consecutive_rejects++; /* visible on OLED screen 2 */
                g_phase_converged = false;
                if (g_consecutive_rejects >= CLASS6_DEMOTE_REJECTS)
                    g_phase_degraded = true;
                if ((g_total_rejects & 0x07) == 1)
                {
                    ESP_LOGW("SERVO",
                             "Rejected impossible jump: raw=%lld vs avg=%lld "
                             "(delta=%lld), total rejects=%lu streak=%lu",
                             (long long)raw_offset,
                             (long long)reference,
                             (long long)(raw_offset - reference),
                             (unsigned long)g_total_rejects,
                             (unsigned long)g_consecutive_rejects);
                }

                /* Self-heal watchdog. A rejection happens BEFORE the averager
                 * is updated, so a stale reference can never correct itself by
                 * normal operation: every sample is rejected, the average stays
                 * frozen, the gate never moves, adj/integrator freeze, the PHC
                 * free-runs, and raw_offset diverges further every second —
                 * forever. The LOCK_LOSS_AVG detector below is also bypassed by
                 * the early continue, so it cannot recover on its own. If we
                 * reject REJECT_STREAK_REACQUIRE samples in a row (~45 s), treat
                 * it as a wedge and force a full re-acquire. A few rejects in a
                 * row is normal PPS noise; tens in a row is a stuck reference. */
                if (g_consecutive_rejects >= REJECT_STREAK_REACQUIRE)
                {
                    ESP_LOGE("SERVO",
                             "REJECT WEDGE: %lu consecutive rejects (avg stuck at "
                             "%lld, raw now %lld). Forcing full re-acquire.",
                             (unsigned long)g_consecutive_rejects,
                             (long long)reference,
                             (long long)raw_offset);
                    state = SERVO_UNLOCKED;
                    g_integral = 0;
                    g_freq_ppb = 0;
                    median_filter_reset();
                    avg_reset();
                    g_last_offset = 0;
                    /* g_total_rejects is lifetime — NOT reset on re-acquire. */
                    g_consecutive_rejects = 0;
                    led_set_state(LED_STATE_ACQUIRING);
                    g_lock_start_ms = 0;
                    g_lock_acquired_ms = 0;
                    g_settled_after_holdover = false;
                }
                continue;
            }

            g_consecutive_rejects = 0; /* accepted sample breaks the streak */

            if (!g_holdover) {
                cq_sample(&g_clock_quality, (int64_t)(gnss_pps_snap / 1000000000ULL),
                          (double)raw_offset, atomic_load(&g_freq_ppb_hw));
                quality_last_good_us = sample_us;
                atomic_store(&g_quality_variance, g_clock_quality.variance);
                atomic_store(&g_quality_error_ns, (uint32_t)fmin(
                    g_clock_quality.initial_error, 4294967295.0));
                atomic_store(&g_quality_history_minutes, g_clock_quality.count);
                atomic_store(&g_quality_holdover_60s_ns, (uint32_t)fmin(
                    cq_error_ns(&g_clock_quality, 60), 4294967295.0));
                atomic_store(&g_quality_holdover_1h_ns, (uint32_t)fmin(
                    cq_error_ns(&g_clock_quality, 3600), 4294967295.0));
                if (sample_us - quality_last_log_us >= 60000000LL) {
                    quality_last_log_us = sample_us;
                    ESP_LOGI("CLOCK_QUALITY", "variance=0x%04x samples=%u history_minutes=%u "
                             "trials[60,300,900,3600]=%u,%u,%u,%u holdover_60s=%.0f ns holdover_1h=%.0f ns",
                             g_clock_quality.variance, g_clock_quality.variance_count,
                             g_clock_quality.count, g_clock_quality.trials[0],
                             g_clock_quality.trials[1], g_clock_quality.trials[2],
                             g_clock_quality.trials[3], cq_error_ns(&g_clock_quality, 60),
                             cq_error_ns(&g_clock_quality, 3600));
                }
            }

            int64_t evicted = (g_avg_count == AVG_WINDOW)
                                  ? g_avg_ring[g_avg_idx]
                                  : 0;
            g_avg_ring[g_avg_idx] = raw_offset;
            g_avg_idx = (g_avg_idx + 1) % AVG_WINDOW;
            if (g_avg_count < AVG_WINDOW)
            {
                g_avg_sum += raw_offset;
                g_avg_count++;
            }
            else
            {
                g_avg_sum += raw_offset - evicted;
            }
            int64_t offset = g_avg_sum / (int64_t)g_avg_count;

            int64_t d_evicted = (g_d_count == SERVO_D_WINDOW)
                                    ? g_d_ring[g_d_idx]
                                    : 0;
            g_d_ring[g_d_idx] = offset;
            g_d_idx = (g_d_idx + 1) % SERVO_D_WINDOW;
            if (g_d_count < SERVO_D_WINDOW)
                g_d_count++;

            double d_term = 0.0;
            if (g_d_count >= SERVO_D_WINDOW)
            {
                d_term = ((double)offset - (double)d_evicted) / (double)SERVO_D_WINDOW;
            }

            if (!g_holdover)
                g_integral += (double)offset;

            if (g_integral > SERVO_INTEGRAL_LIMIT)
                g_integral = SERVO_INTEGRAL_LIMIT;
            if (g_integral < -SERVO_INTEGRAL_LIMIT)
                g_integral = -SERVO_INTEGRAL_LIMIT;

            double desired_freq_ppb = -(SERVO_KP_SLOW * (double)offset + SERVO_KI_SLOW * g_integral + (SERVO_KD_ENABLE ? SERVO_KD_SLOW : 0.0) * d_term);

            double delta_ppb = desired_freq_ppb - g_freq_ppb;
            if (delta_ppb > ADJ_SLEW_PPB_PER_S)
                delta_ppb = ADJ_SLEW_PPB_PER_S;
            if (delta_ppb < -ADJ_SLEW_PPB_PER_S)
                delta_ppb = -ADJ_SLEW_PPB_PER_S;
            g_freq_ppb += delta_ppb;

            if (g_freq_ppb > SERVO_FREQ_LIMIT_PPB)
                g_freq_ppb = SERVO_FREQ_LIMIT_PPB;
            if (g_freq_ppb < -SERVO_FREQ_LIMIT_PPB)
                g_freq_ppb = -SERVO_FREQ_LIMIT_PPB;

            int32_t adj_ppb = (int32_t)g_freq_ppb;
            if (servo_phc_ioctl(ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &adj_ppb))
                atomic_store(&g_freq_ppb_hw, adj_ppb);

            g_last_offset = offset;
            g_phase_converged = g_avg_count >= AVG_WINDOW && llabs(offset) < CLASS6_MAX_OFFSET_NS;
            g_phase_degraded = llabs(offset) > CLASS6_DEMOTE_NS;

#define LOCK_LOSS_AVG_NS 1000000LL
            /* Integral-only term estimates oscillator frequency, excluding
             * the proportional and derivative phase correction terms. */
            atomic_store(&g_frequency_learned_ppb, (int32_t)(-SERVO_KI_SLOW * g_integral));
            servo_tuning_record((servo_tuning_sample_t){
                .sample_us = sample_us, .raw_ns = raw_offset, .avg_ns = offset,
                .adj_ppb = atomic_load(&g_freq_ppb_hw),
                .p_ppb = -SERVO_KP_SLOW * (double)offset,
                .i_ppb = -SERVO_KI_SLOW * g_integral,
                .d_ppb = -(SERVO_KD_ENABLE ? SERVO_KD_SLOW : 0.0) * d_term,
            });
#define LOCK_LOSS_AVG_COUNT 60
            static int avg_bad_count = 0;

            if (g_avg_count >= AVG_WINDOW && llabs(offset) > LOCK_LOSS_AVG_NS)
            {
                avg_bad_count++;
                if (avg_bad_count >= LOCK_LOSS_AVG_COUNT)
                {
                    ESP_LOGE("SERVO",
                             "LOCK LOST: averaged offset >%lld ns for %d s. "
                             "Full re-acquire.",
                             (long long)LOCK_LOSS_AVG_NS, avg_bad_count);
                    state = SERVO_UNLOCKED;
                    g_integral = 0;
                    g_freq_ppb = 0;
                    median_filter_reset();
                    avg_reset();
                    g_last_offset = 0;
                    avg_bad_count = 0;
                    /* g_total_rejects is lifetime — NOT reset on re-acquire. */
                    g_consecutive_rejects = 0;
                    led_set_state(LED_STATE_ACQUIRING);
                    g_lock_start_ms = 0;
                    g_lock_acquired_ms = 0;
                    g_settled_after_holdover = false;
                    continue;
                }
            }
            else
            {
                avg_bad_count = 0;
            }

            /* Update lock quality ring buffer (screen 2 OLED display).
             * Uses RAW offset relative to the averaged baseline — this is
             * "how noisy is the receiver right now", not "how well are we
             * tracking the average" (which is trivially always ~0 because
             * we're averaging across 32 samples). */
            int64_t raw_dev = llabs(raw_offset - offset);
            g_lock_qual_ring[g_lock_qual_idx] = (raw_dev < LOCK_QUAL_GOOD_NS) ? 1 : 0;
            g_lock_qual_idx = (g_lock_qual_idx + 1) % LOCK_QUAL_WINDOW;
            if (g_lock_qual_count < LOCK_QUAL_WINDOW)
                g_lock_qual_count++;

            /* Track recent raw spread for display. Reset every full window
             * so the displayed min/max reflects "recent" behavior, not the
             * lifetime extreme of one cosmic-ray outlier. */
            if (raw_offset < g_qual_raw_min)
                g_qual_raw_min = raw_offset;
            if (raw_offset > g_qual_raw_max)
                g_qual_raw_max = raw_offset;
            if (++g_qual_raw_samples >= LOCK_QUAL_WINDOW)
            {
                g_qual_raw_samples = 0;
                /* Decay bounds toward current sample rather than hard reset —
                 * keeps display from flickering between extremes. */
                g_qual_raw_min = raw_offset;
                g_qual_raw_max = raw_offset;
            }

            if ((uint64_t)(sample_us / 1000000LL) % TIMING_LOG_INTERVAL == 0)
            ESP_LOGI("SERVO",
                     "state=%d raw=%lld avg=%lld d=%.0f integ=%.0f adj=%ld ppb",
                     state,
                     (long long)raw_offset,
                     (long long)offset,
                     d_term,
                     g_integral,
                     (long)adj_ppb);

            continue;
        }
        }
    }
}

static void gnss_task(void *arg)
{
    static char line[128];
    int idx = 0;

    /* Chunked UART reads: one driver call per up-to-64-byte burst instead
     * of one per byte (~1-2k mutex/ringbuffer round-trips per second at
     * full NMEA rate). The timeout is deliberately SHORT (1 tick = 10 ms):
     * it only matters for the tail bytes of each 1 Hz burst, and it bounds
     * the added parse latency of the burst's final sentence to one tick.
     * That bound is load-bearing — the pps_task sentence_offset heuristic
     * depends on time-bearing sentences landing consistently on the same
     * side of the PPS edge, and a longer timeout (e.g. 100 ms) would eat
     * visibly into that sentence-to-edge margin. Idle cost of the short
     * timeout is ~100 empty wakeups/s at priority 5 — negligible. */
    static uint8_t chunk[64];

    while (1)
    {
        int len = uart_read_bytes(GNSS_UART_NUM, chunk, sizeof(chunk),
                                  pdMS_TO_TICKS(10));
        int64_t chunk_rx_us = esp_timer_get_time();

        if (len <= 0)
            continue;
        size_t uart_pending = 0;
        if (uart_get_buffered_data_len(GNSS_UART_NUM, &uart_pending) != ESP_OK)
            uart_pending = UINT32_MAX;

        /* Fork the whole chunk into the TAU1201 timing-mode configurator
         * while it's still running — this batch call is the interface
         * feed_data was designed for. Once the sequence has finished
         * (success OR failure), skip the call entirely; the direct
         * flag-check avoids the function call across the translation-unit
         * boundary. */
        if (!initialization_sequence_done)
        {
            allystar_timing_feed_data(chunk, (size_t)len);
        }

        for (int ci = 0; ci < len; ci++)
        {
            uint8_t c = chunk[ci];

            /* Resynchronize NMEA after binary replies; still verify checksums. */
            if (c == 36) idx = 0;
            // NMEA line termination
            if (c == '\n')
            {
                line[idx] = 0;

                /* Checksum gate: only sentences whose "*XX" verifies get
                 * parsed. Binary Allystar frames and boot-time partial
                 * lines land here too and are dropped without logging
                 * (see nmea_checksum_ok). */
                bool checksum_ok = nmea_checksum_ok(line);
                bool time_parsed = false;
                if (checksum_ok)
                {
                    allystar_timing_observe_nmea(line, chunk_rx_us);
                    if (strstr(line, "ZDA"))
                    {
                        time_parsed = parse_zda(line, chunk_rx_us);
                    }
                    else if (strstr(line, "RMC"))
                    {
                        time_parsed = parse_rmc(line, chunk_rx_us);
                    }
                    else if (strstr(line, "GGA"))
                    {
                        parse_gga(line);
                    }
                    else if (strstr(line, "GSV"))
                    {
                        parse_gsv(line);
                    }
                    else if (strstr(line, "GSA"))
                    {
                        parse_gsa(line);
                    }
                }

                midsecond_record_rx(line, chunk_rx_us, checksum_ok, time_parsed, uart_pending);
                idx = 0;
            }
            else if (c != '\r')
            {
                if (idx < sizeof(line) - 1)
                {
                    line[idx++] = (char)c;
                }
                else
                {
                    idx = 0;
                }
            }
        }
    }
}

/* Periodic signal-quality report — runs once every 30 seconds. */
static void gnss_signal_task(void *arg)
{
    /* Let things stabilize before first report */
    vTaskDelay(pdMS_TO_TICKS(15000));

    while (1)
    {
        uint8_t avg, mn, mx, sv_view, sv_used;
        int64_t last_ms;

        portENTER_CRITICAL(&g_gnss_sig_lock);
        avg = g_gnss_snr_avg;
        mn = g_gnss_snr_min;
        mx = g_gnss_snr_max;
        sv_view = g_gnss_sv_in_view;
        sv_used = g_gnss_sv_used;
        last_ms = g_gnss_sig_last_update_ms;
        portEXIT_CRITICAL(&g_gnss_sig_lock);

        int64_t age_ms = (esp_timer_get_time() / 1000) - last_ms;

        pps_report_timing_stats();
        midsecond_report_dump();

        if (last_ms == 0)
        {
            ESP_LOGW("GNSS_SIG", "no GSV data received yet — receiver module may not be emitting it");
        }
        else if (age_ms > 5000)
        {
            ESP_LOGW("GNSS_SIG", "GSV stale (last update %lld ms ago)", (long long)age_ms);
        }
        else
        {
            const char *verdict;
            if (avg >= 40)
                verdict = "excellent";
            else if (avg >= 35)
                verdict = "good";
            else if (avg >= 30)
                verdict = "fair";
            else if (avg >= 25)
                verdict = "weak";
            else
                verdict = "noisy";

            ESP_LOGI("GNSS_SIG",
                     "SNR: avg=%u min=%u max=%u dB-Hz | SVs: view=%u used=%u | %s",
                     avg, mn, mx, sv_view, sv_used, verdict);

            if (sv_used < 4 && sv_used > 0)
                ESP_LOGW("GNSS_SIG",
                         "Only %u SVs in fix — receiver may degrade to time-only solution",
                         sv_used);

            /* Measured PPS intervals include capture latency and PHC changes;
             * these statistics cannot identify the electrical cause. */
            uint32_t rejected_edges;
            portENTER_CRITICAL(&g_pps_capture_lock);
            rejected_edges = g_pps_rejected_edges;
            g_pps_rejected_edges = 0;
            portEXIT_CRITICAL(&g_pps_capture_lock);
            ESP_LOGI("GNSS_SIG", "PPS edges rejected (cadence/capture gate, last 30s): %lu",
                     (unsigned long)rejected_edges);
            int64_t jit_min, jit_max, jit_sum_abs;
            uint32_t jit_count, jit_outliers;
            portENTER_CRITICAL(&g_pps_jit_lock);
            jit_min = g_pps_jit_min_ns;
            jit_max = g_pps_jit_max_ns;
            jit_sum_abs = g_pps_jit_sum_abs_ns;
            jit_count = g_pps_jit_count;
            jit_outliers = g_pps_jit_outliers;
            g_pps_jit_min_ns = INT64_MAX;
            g_pps_jit_max_ns = INT64_MIN;
            g_pps_jit_sum_abs_ns = 0;
            g_pps_jit_count = 0;
            g_pps_jit_outliers = 0;
            portEXIT_CRITICAL(&g_pps_jit_lock);

            if (jit_count > 0)
            {
                int64_t mean_abs = jit_sum_abs / (int64_t)jit_count;
                ESP_LOGI("GNSS_SIG",
                         "PPS jitter (last %lus): mean|j|=%lld ns min=%+lld max=%+lld "
                         "outliers>100us=%lu / %lu samples",
                         30UL, (long long)mean_abs,
                         (long long)jit_min, (long long)jit_max,
                         (unsigned long)jit_outliers, (unsigned long)jit_count);
                /* Warn only when the *measured* jitter is actually high — not on
                 * SNR alone. A weak constellation with a clean PPS edge (e.g.
                 * mean|j| < 1 us) is still perfectly usable for the servo. */
                if (mean_abs > 5000)
                {
                    ESP_LOGW("GNSS_SIG",
                             "Measured PPS interval variation exceeds 5 us mean; "
                             "possible causes include input glitches, capture latency, "
                             "PHC adjustments, or receiver timing noise");
                }
            }
            else
            {
                if (avg < 30)
                    ESP_LOGW("GNSS_SIG",
                             "Weak signal (SNR avg=%u dB-Hz) and no PPS edges measured this window.", avg);
                else
                    ESP_LOGW("GNSS_SIG", "PPS jitter: no edges measured (PHC not stepped yet, or PPS disconnected?)");
            }

            /* ── SV churn (snapshot + reset) ──
             * Per-talker entries+exits over the window. A churn rate of
             * a few SVs per minute is normal as low-elevation satellites
             * cross the horizon. Dozens per minute = the receiver is
             * struggling to maintain lock and constantly cycling which
             * SVs are in the position-fix solution. That's exactly the
             * pattern that produces time-solution jumps even at constant
             * SV count. */
            uint32_t entries, exits, gsa_seen;
            portENTER_CRITICAL(&g_sv_churn_lock);
            entries = g_sv_entries;
            exits = g_sv_exits;
            gsa_seen = g_sv_gsa_seen;
            g_sv_entries = 0;
            g_sv_exits = 0;
            g_sv_gsa_seen = 0;
            portEXIT_CRITICAL(&g_sv_churn_lock);

            ESP_LOGI("GNSS_SIG",
                     "SV churn (last %lus): %lu entries, %lu exits across %lu GSA sentences",
                     30UL,
                     (unsigned long)entries,
                     (unsigned long)exits,
                     (unsigned long)gsa_seen);
            if (entries + exits > 30)
                ESP_LOGW("GNSS_SIG",
                         "→ High SV churn (%lu changes in 30 s) — constellation in fix is unstable, "
                         "expect time-solution jumps",
                         (unsigned long)(entries + exits));
        }

        vTaskDelay(pdMS_TO_TICKS(30000));
    }
}

/* ─────────────────────────────────────────────────────────────────────────
 * Tasks
 * ───────────────────────────────────────────────────────────────────────── */
/* BMCA announce-timeout reclaim (moved out of ptp_rx_task unchanged, plus the
 * listening rule): while not master, take the master role when no Announce
 * has been heard for ANNOUNCE_TIMEOUT_SEC. While the link is down nothing can
 * be heard, so the window restarts: after boot or a link drop the box listens
 * for a full timeout on a live link before it may transmit. Only ptp_rx_task
 * calls this (single writer of g_i_am_master). */
static void bmca_timeout_check(void)
{
    if (g_i_am_master)
        return;
    time_t now = time(NULL);
    if (!atomic_load(&g_link_up))
    {
        g_last_announce_rx = now; /* listening restarts at link-up */
        return;
    }
    if ((now - g_last_announce_rx) > g_announce_timeout_sec)
    {
        bmca_view_write_begin();
        g_bmca_view.peer_valid = false; /* the peer is gone */
        g_bmca_view.peer_better = false;
        g_bmca_view.decided_by = BMCA_FIELD_NONE;
        bmca_view_write_end();
        bmca_set_role(true, BMCA_REASON_ANNOUNCE_TIMEOUT, NULL, BMCA_FIELD_NONE);
    }
}

static void ptp_rx_task(void *arg)
{
    /* Wait for L2TAP to be ready (set by timing_core_bringup at init, before
     * any link is required — see the timing-core decoupling). */
    while (!atomic_load(&g_l2tap_ready))
    {
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    g_last_announce_rx = time(NULL); /* LISTENING starts now (see g_i_am_master) */

    // ESP_LOGI(TAG, "ptp_rx_task started");

    size_t irec_space = L2TAP_IREC_SPACE(sizeof(struct timespec));

    union
    {
        uint8_t buf[L2TAP_IREC_SPACE(sizeof(struct timespec))];
        l2tap_irec_hdr_t align;
    } irec_u;

    /* Allocate RX scratch buffer once for the lifetime of this task.
     * Never freed because this task never exits. Explicit check rather
     * than assert(): under a production profile with assertions silenced
     * or disabled, assert() compiles away and a boot-time allocation
     * failure would surface later as a NULL dereference inside read().
     * PTP receive cannot run without this buffer — flag FAULT and park. */
    uint8_t *frame_buf = calloc(1, 1536);
    if (frame_buf == NULL)
    {
        ESP_LOGE(TAG, "ptp_rx: RX buffer allocation failed — PTP receive disabled");
        led_set_state(LED_STATE_FAULT);
        vTaskDelete(NULL);
        return;
    }

    while (1)
    {
        struct timeval tv = {.tv_sec = 0, .tv_usec = 5000};

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(g_l2tap_fd, &rfds);

        int sel = select(g_l2tap_fd + 1, &rfds, NULL, NULL, &tv);
        if (sel < 0)
        {
            // ESP_LOGE(TAG, "select error: %s", strerror(errno));
            vTaskDelay(1);
            continue;
        }

        // Timeout -> still need to check Announce timeout
        if (sel == 0)
        {
            goto timeout_check;
        }

        memset(&irec_u, 0, sizeof(irec_u));

        l2tap_irec_hdr_t *irec = (l2tap_irec_hdr_t *)irec_u.buf;
        irec->type = L2TAP_IREC_TIME_STAMP;
        irec->len = L2TAP_IREC_LEN(sizeof(struct timespec));

        l2tap_extended_buff_t ext = {
            .info_recs_len = irec_space,
            .info_recs_buff = irec_u.buf,
            .buff_len = 1536,
            .buff = frame_buf,
        };

        ssize_t n = read(g_l2tap_fd, &ext, 0);
        if (n <= 0)
        {
            vTaskDelay(1);
            continue;
        }

        // Extract RX hardware timestamp
        struct timespec hw_ts = {0};
        if (irec->type == L2TAP_IREC_TIME_STAMP)
        {
            memcpy(&hw_ts, irec->data, sizeof(struct timespec));
        }

        uint8_t *eth_frame = ext.buff;
        size_t eth_len = ext.buff_len;

        if (eth_len < 14 + sizeof(ptp_header_t))
            goto timeout_check;

        size_t offset = 14, payload_len = eth_len - 14;
        if (g_settings.udp) {
            if (!ptp_ipv4_parse(eth_frame, eth_len, &offset, &payload_len)) goto timeout_check;
        }
        if (payload_len < sizeof(ptp_header_t)) goto timeout_check;
        const ptp_header_t *rx_hdr = (const ptp_header_t *)(eth_frame + offset);
        size_t message_len = ntohs(rx_hdr->msg_length);
        if (message_len < sizeof(ptp_header_t) || message_len > payload_len) goto timeout_check;
        payload_len = message_len;

        /* Accept only PTPv2 frames in OUR domain. versionPTP is the low
         * nibble of its byte (majorVersion); the high nibble is v2.1's
         * minorVersion and is deliberately ignored for compatibility.
         * Without this gate, a Delay_Req from a neighboring domain was
         * answered with a domain-0 response (cross-domain corruption), and
         * foreign-domain or v1 Announces fed our BMCA. */
        if ((rx_hdr->version_ptp & 0x0F) != 2 ||
            rx_hdr->domain_number != PTP_DOMAIN)
            goto timeout_check;

        uint8_t msg_type = eth_frame[offset] & 0x0F;

        // ESP_LOGD("PTP_RX", "Type 0x%X @ %lld.%09ld",
        //          msg_type,
        //          (long long)hw_ts.tv_sec,
        //          (long)hw_ts.tv_nsec);

        switch (msg_type)
        {
        case PTP_MSG_DELAY_REQ:
            /* Only the ACTING master answers Delay_Req. When BMCA has
             * ceded mastership (g_i_am_master == false) we must stay
             * silent: the multicast request is addressed to the winning
             * master, and a second Delay_Resp carrying OUR (different)
             * receiveTimestamp would corrupt every slave's path-delay
             * math. Mirrors the g_i_am_master gate ptp_tx_task applies to
             * Sync/Announce. (g_i_am_master is only ever written by this
             * task — handle_announce and the reclaim below — so the read
             * is race-free.)
             * Snapshot + enqueue only; delay_resp_task builds and sends.
             * No logging on the receive hot path. */
            if (g_i_am_master && atomic_load(&g_ptp_service_ready))
            {
                if (hw_ts.tv_sec || hw_ts.tv_nsec)
                    enqueue_delay_req(eth_frame + offset, payload_len, &hw_ts);
            }
            break;

        case PTP_MSG_ANNOUNCE:
            handle_announce(eth_frame + offset, payload_len);
            break;

        default:
            break;
        }

    timeout_check:
        /* BMCA announce-timeout reclaim: if we're currently acting as a slave
         * and haven't heard an Announce from our best master for longer than
         * ANNOUNCE_TIMEOUT_SEC, reclaim the master role. */
        bmca_timeout_check();

        // ESP_LOGW("PTP_RX_TASK", "PTP RX task is working");
    } /* end of while(1) */
} /* end of ptp_rx_task */

static void ptp_tx_task(void *arg)
{
    TickType_t wake = xTaskGetTickCount();
    unsigned fractional_ticks = 0;

    while (1)
    {
        if (atomic_load(&g_link_up) &&
            atomic_load(&g_l2tap_ready) &&
            atomic_load(&g_ptp_service_ready) &&
            g_i_am_master)
        {
            /* The service gate opens after startup phase verification.
             * Acquisition quality remains class 248 until full lock. */
            send_sync_and_followup();

            static int announce_div = 0;
            if (++announce_div >= PTP_ANNOUNCE_DIV)
            {
                send_announce();
                announce_div = 0;
            }
        }

        /* At 100 Hz, 125 ms is 12.5 ticks. Alternate 12/13 ticks so the
         * mean cadence matches the announced interval instead of 120 ms. */
        unsigned tick_millis = PTP_SYNC_INTERVAL_MS * configTICK_RATE_HZ;
        fractional_ticks += tick_millis % 1000;
        TickType_t delay_ticks = tick_millis / 1000 + fractional_ticks / 1000;
        fractional_ticks %= 1000;
        vTaskDelayUntil(&wake, delay_ticks ? delay_ticks : 1);
        // ESP_LOGW("PTP_TX_TASK", "PTP TX task is working");
    }
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Health monitoring
 *
 * heap_monitor_task — logs free/min/largest internal heap every 60 s.
 *                     Watch for monotonically decreasing free heap → leak.
 *
 * emac_restart_preserve_phc — restarts the EMAC driver without losing PTP
 *                     time sync, by snapshotting and extrapolating the PHC
 *                     across the dead window.
 *
 * watchdog_task     — checks every 30 s that the PHC seconds counter is
 *                     advancing. Logs a warning after >30 s of freeze and
 *                     attempts an EMAC restart after >60 s of freeze (bounded
 *                     by g_emac_restart_count < 10). Provides self-healing for
 *                     slow RX descriptor exhaustion. (Progress-tracking globals
 *                     are in the global-state section: g_last_progress_phc_s,
 *                     g_last_progress_check_ms, g_emac_restart_count.)
 * ═════════════════════════════════════════════════════════════════════════ */

static void heap_monitor_task(void *arg)
{
    /* Wait a bit for system to settle before first measurement */
    vTaskDelay(pdMS_TO_TICKS(10000));

    size_t baseline_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    ESP_LOGI("HEAP", "Baseline free internal heap: %u bytes",
             (unsigned)baseline_free);
    /* Published for status_handler's heap_leak field. baseline_free is never
     * 0 in practice (there's always some internal heap free), so 0 stays a
     * safe "not yet measured" sentinel for the reader side. */
    atomic_store(&g_heap_baseline_free, (uint32_t)baseline_free);

    int sample_count = 0;

    while (1)
    {
        size_t free_internal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
        size_t min_internal = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
        size_t lfb_internal = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);

        /* Compute drift from baseline (negative = leak) */
        int32_t drift = (int32_t)free_internal - (int32_t)baseline_free;

        ESP_LOGI("HEAP",
                 "free=%u min=%u largest=%u drift=%+ld restart_cnt=%lu",
                 (unsigned)free_internal,
                 (unsigned)min_internal,
                 (unsigned)lfb_internal,
                 (long)drift,
                 (unsigned long)g_emac_restart_count);

        /* If we've lost more than 32 KB since boot, warn loudly */
        if (drift < -32768)
        {
            ESP_LOGW("HEAP", "Possible leak: %ld bytes lost since boot",
                     (long)-drift);
        }

        /* Every 5 samples (5 minutes), dump detailed heap stats.
         * This tells us whether the leak manifests as growing block count
         * (real leak) or just fragmentation. */
        if (++sample_count >= 5)
        {
            sample_count = 0;
            ESP_LOGI("HEAP", "===== Detailed heap dump (5-min interval) =====");
            heap_caps_print_heap_info(MALLOC_CAP_INTERNAL);
            ESP_LOGI("HEAP", "==============================================");
        }

        vTaskDelay(pdMS_TO_TICKS(HEAP_MON_INTERVAL_MS));
        // ESP_LOGW("HEAP", "HEAP MONITOR WORKING - free=%u bytes", (unsigned)free_internal);
    }
}

/* ─────────────────────────────────────────────────────────────────────────
 * emac_restart_preserve_phc
 *
 * Restart the EMAC driver without losing PTP time synchronization.
 *
 * The naive esp_eth_stop()/esp_eth_start() cycle resets the PHC counter
 * to zero, which destroys time sync. Instead we:
 *   1. Snapshot PHC + esp_timer simultaneously
 *   2. Stop driver
 *   3. Start driver
 *   4. Re-enable PTP
 *   5. Compute extrapolated PHC time using esp_timer + servo's freq
 *      adjustment, write to PHC immediately
 *   6. Re-apply frequency adjustment
 *
 * Expected residual offset after restart: < 1µs (dominated by the time
 * between sampling esp_timer and the EMAC actually starting to count
 * after ETH_MAC_ESP_CMD_S_PTP_TIME). The servo will pull this back in
 * a few seconds.
 *
 * NOTE: This still loses PTP packet flow during the ~120ms dead window.
 * Slaves locked to this master will see one missed Sync interval.
 * ───────────────────────────────────────────────────────────────────────── */
static void emac_restart_preserve_phc(void)
{
    ESP_LOGW("WDT", "Attempting EMAC restart with PHC preservation (count=%lu)",
             (unsigned long)(g_emac_restart_count + 1));

    /* Two-stage gating against in-flight L2TAP TX:
     *   (1) Set g_emac_restarting so new l2tap_send_ptp / servo_phc_ioctl
     *       callers fast-reject (return -1 / false) instead of touching the
     *       EMAC while we're stopping it.
     *   (2) Take g_l2tap_tx_mtx so any caller already past the atomic check
     *       on the other core — i.e. mid-write() right now — completes
     *       before we call esp_eth_stop(). Released in the cleanup block
     *       below; every fail path inside the do/while(0) uses `break` so
     *       the mutex never leaks. */
    atomic_store(&g_emac_restarting, true);
    if (g_l2tap_tx_mtx)
        xSemaphoreTake(g_l2tap_tx_mtx, portMAX_DELAY);

    /* Single-iteration "break loop" so every fail path exits to the
     * cleanup below without goto and without repeating cleanup code. */
    do
    {
        /* ── Step 1: Snapshot PHC and esp_timer simultaneously ──
         * Read PHC first, then esp_timer immediately. Keep these two
         * statements adjacent — any code between them adds capture error.
         * Disable interrupts to ensure no preemption between samples. */
        struct timespec ts_before;
        int64_t mono_before_us;

        /* The critical section's real job is LOCAL: it pins the PHC read
         * and the esp_timer read back-to-back with no preemption or
         * interrupt between them on this core — that adjacency is what
         * bounds the snapshot's capture error. It does NOT serialize
         * servo_task's PHC ioctls on the other core (servo never takes
         * this mux around them); cross-core exclusion comes from
         * g_emac_restarting, set above, which fast-rejects every servo
         * PHC write and every PPS-ISR capture for the whole restart
         * window. */
        taskENTER_CRITICAL(&g_servo_spinlock);
        emac_get_time(&ts_before);
        mono_before_us = esp_timer_get_time();
        taskEXIT_CRITICAL(&g_servo_spinlock);

        int64_t phc_ns_before = (int64_t)ts_before.tv_sec * 1000000000LL +
                                (int64_t)ts_before.tv_nsec;

        /* Snapshot the frequency adjustment to re-apply after the restart.
         * Read the lock-free g_freq_ppb_hw mirror — the int32 the hardware
         * last received — NOT g_freq_ppb: that double is written by
         * servo_task without any lock (a spinlocked read here never
         * serialized anything), and a torn cross-core double read would
         * extrapolate the dead window with garbage and re-step the PHC
         * arbitrarily wrong. The mirror is stable for the whole window:
         * g_emac_restarting (set above) blocks new ADJ writes, and a write
         * in flight at flag-set time was applied to hardware either way. */
        int32_t saved_freq_ppb = atomic_load(&g_freq_ppb_hw);

        ESP_LOGI("WDT", "PHC snapshot: %lld.%09ld (mono=%lld us, freq_ppb=%ld)",
                 (long long)ts_before.tv_sec,
                 (long)ts_before.tv_nsec,
                 (long long)mono_before_us,
                 (long)saved_freq_ppb);

        /* ── Step 2: Stop driver ── */
        esp_err_t err = esp_eth_stop(g_eth_hndl);
        if (err != ESP_OK)
        {
            ESP_LOGE("WDT", "esp_eth_stop failed: %s", esp_err_to_name(err));
            break;
        }

        vTaskDelay(pdMS_TO_TICKS(100));

        /* ── Step 3: Restart driver ── */
        err = esp_eth_start(g_eth_hndl);
        if (err != ESP_OK)
        {
            ESP_LOGE("WDT", "esp_eth_start failed: %s", esp_err_to_name(err));
            break;
        }

        /* ── Step 4: Re-enable PTP ── */
        bool ptp_en = true;
        esp_eth_ioctl(g_eth_hndl, ETH_MAC_ESP_CMD_PTP_ENABLE, &ptp_en);
        if (g_settings.udp) {
            EMAC_PTP.timestamp_ctrl.en_proc_ptp_ipv4_udp = 1;
        }

        /* Brief delay to let PHC start ticking */
        vTaskDelay(pdMS_TO_TICKS(20));

        /* ── Step 5: Compute extrapolated time and write to PHC ──
         * We want to set PHC to "what it would have been if it never stopped."
         *
         * Elapsed monotonic time across the dead window:
         *   dt_us = mono_now - mono_before_us
         *
         * Apply the servo's frequency adjustment so PHC advances at the
         * same rate it WOULD have if it had been running:
         *   PHC_advance_ns = dt_us × 1000 × (1 + freq_ppb × 1e-9)
         *
         * For a 120ms dead window with freq_ppb = -47000:
         *   freq correction = -47000 × 1e-9 × 120e6 ns = -5640 ns
         * Without this correction, we'd be off by ~5.6µs.
         *
         * Read esp_timer as late as possible — right before the ioctl
         * write — to minimize gap between our extrapolation and the write
         * taking effect. */
        int64_t mono_after_us = esp_timer_get_time();
        int64_t dt_us = mono_after_us - mono_before_us;
        int64_t dt_ns = dt_us * 1000LL;

        /* Apply frequency correction. saved_freq_ppb is in ppb (1e-9 units). */
        int64_t freq_correction_ns = (int64_t)((double)dt_ns * (double)saved_freq_ppb * 1e-9);
        int64_t target_ns = phc_ns_before + dt_ns + freq_correction_ns;

        if (target_ns < 0)
        {
            ESP_LOGE("WDT", "Computed negative target time, aborting");
            break;
        }

        eth_mac_time_t t = {
            .seconds = (uint32_t)(target_ns / 1000000000LL),
            .nanoseconds = (uint32_t)(target_ns % 1000000000LL),
        };

        esp_err_t set_err = esp_eth_ioctl(g_eth_hndl,
                                          ETH_MAC_ESP_CMD_S_PTP_TIME,
                                          &t);
        if (set_err != ESP_OK)
        {
            ESP_LOGE("WDT", "S_PTP_TIME failed: %s", esp_err_to_name(set_err));
            break;
        }

        /* ── Step 6: Re-apply frequency adjustment ── */
        int32_t adj_ppb = saved_freq_ppb;
        esp_eth_ioctl(g_eth_hndl, ETH_MAC_ESP_CMD_ADJ_PTP_TIME, &adj_ppb);

        g_emac_restart_count++;

        ESP_LOGW("WDT",
                 "EMAC restart complete: dt=%lld us, freq_corr=%lld ns, target=%u.%09u",
                 (long long)dt_us,
                 (long long)freq_correction_ns,
                 t.seconds, t.nanoseconds);
    } while (0);

    /* Cleanup (runs on every exit, success or failure).
     * Reverse of the entry order: release the TX mutex first (any callers
     * blocked on it can now wake), then clear the atomic flag so new
     * callers can pass the fast-reject check. Both orderings are race-free;
     * this one matches the conventional acquire/release nesting. */
    if (g_l2tap_tx_mtx)
        xSemaphoreGive(g_l2tap_tx_mtx);
    atomic_store(&g_emac_restarting, false);
}

/* Read the PHC's live seconds counter — the watchdog's progress signal.
 * The PHC ticks in hardware whenever the EMAC PTP block is alive, through
 * holdover, link loss and GNSS removal alike, so "not advancing" really
 * does mean the EMAC needs help (unlike the PPS capture, which merely
 * means the GNSS stopped pulsing — see the Check 1 comment below). */
static uint64_t watchdog_phc_seconds(void)
{
    struct timespec ts = {0};
    emac_get_time(&ts);
    return (uint64_t)ts.tv_sec;
}

static void watchdog_task(void *arg)
{
    /* Wait 60 s for system to fully come up before arming */
    vTaskDelay(pdMS_TO_TICKS(60000));

    g_last_progress_phc_s = watchdog_phc_seconds();
    g_last_progress_check_ms = esp_timer_get_time() / 1000;

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(30000));

        uint64_t now_ms = esp_timer_get_time() / 1000;

        /* For the JSON "wdt" object: exactly one alert increment per pass
         * that found a problem (not per condition), decided after both
         * checks below have run. */
        bool wdt_problem = false;
        wdt_state_t wdt_new_state = WDT_OK;

        /* ───── Check 1: PHC freeze ─────
         * Monitor the PHC ITSELF (hardware seconds counter, read via
         * emac_get_time), NOT g_pps_capture_ns. The PPS capture only
         * advances when GNSS PPS edges arrive, so sampling it here
         * conflated "PPS stopped" (holdover, antenna unplugged, no GNSS
         * module fitted — exactly when clock stability matters most, and
         * nothing an EMAC restart can fix) with "EMAC PTP block wedged"
         * (the one condition the restart IS for). The old form restarted
         * the EMAC up to 10 times — bouncing the link, re-running DHCP
         * and re-stepping the PHC each time — on every PPS outage longer
         * than a minute.
         *
         * Gated on g_phc_ready: before timing_core_bringup() succeeds the
         * PHC is legitimately not counting, and if bring-up FAILED the box
         * is already in LED FAULT, where 10 EMAC restarts would not help.
         * g_phc_ready reaches its final value during app_main, long before
         * this task arms, so the gate is effectively static: either the
         * arming baseline above was a live PHC read, or this branch never
         * runs. */
        if (atomic_load(&g_phc_ready))
        {
            uint64_t cur_phc_s = watchdog_phc_seconds();
            bool phc_frozen = (cur_phc_s == g_last_progress_phc_s);
            uint64_t elapsed = now_ms - g_last_progress_check_ms;

            if (phc_frozen && elapsed > 30000)
            {
                wdt_problem = true;
                wdt_new_state = WDT_PHC_FROZEN;

                ESP_LOGW("WDT",
                         "PHC frozen for %llu ms (phc_s=%llu) — health degraded",
                         (unsigned long long)elapsed,
                         (unsigned long long)cur_phc_s);

                /* Only attempt recovery after >60s freeze AND <10 prior restarts */
                if (elapsed > 60000 && g_emac_restart_count < 10)
                {
                    emac_restart_preserve_phc();

                    /* After restart, give system a moment to recover before next check */
                    vTaskDelay(pdMS_TO_TICKS(5000));
                    g_last_progress_phc_s = watchdog_phc_seconds();
                    g_last_progress_check_ms = esp_timer_get_time() / 1000;
                }
                else if (g_emac_restart_count >= 10)
                {
                    wdt_new_state = WDT_RESTART_LIMIT;
                    ESP_LOGE("WDT",
                             "EMAC restart limit reached — system needs reboot");
                }
            }
            else if (!phc_frozen)
            {
                g_last_progress_phc_s = cur_phc_s;
                g_last_progress_check_ms = now_ms;
            }
        }

        /* ───── Check 2: Heap pressure ─────
         * Now that the my_timegm leak is fixed, this should never trigger
         * under normal operation. If it does, there's a secondary leak we
         * missed — try a restart anyway in case it clears lwIP buffers.
         * This is a hail-mary: pressure caused by something other than the
         * EMAC/lwIP pools (httpd, OTA) won't be helped by it, so the
         * attempt is rate-limited to one per 5 minutes — sustained low
         * heap must not burn the whole 10-restart budget (shared with
         * Check 1) in five consecutive 30 s polls. The ESP_LOGE fires on
         * every poll regardless, so the condition stays loudly visible. */
        size_t free_now = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);

        if (free_now < 50000)
        {
            static uint64_t last_heap_restart_ms = 0;

            wdt_problem = true;
            if (wdt_new_state == WDT_OK)
                wdt_new_state = WDT_HEAP_CRITICAL;

            ESP_LOGE("WDT",
                     "Critical heap pressure (%u bytes free) — attempting recovery",
                     (unsigned)free_now);

            if (g_emac_restart_count < 10 &&
                (last_heap_restart_ms == 0 ||
                 now_ms - last_heap_restart_ms >= 300000))
            {
                last_heap_restart_ms = now_ms;
                emac_restart_preserve_phc();
                vTaskDelay(pdMS_TO_TICKS(5000));
            }
        }
        // ESP_LOGW("WDT", "Watchdog check complete: PHC %s, free heap %u bytes, restart count %lu",
        //          phc_frozen ? "FROZEN" : "OK",
        //          (unsigned)free_now,
        //          (unsigned long)g_emac_restart_count);

        atomic_store(&g_wdt_state, (uint8_t)wdt_new_state);
        if (wdt_problem)
        {
            atomic_fetch_add(&g_wdt_alerts, 1);
            atomic_store(&g_wdt_last_alert_s,
                        (uint32_t)((now_ms - (uint64_t)g_boot_time_ms) / 1000));
        }
    }
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: LED status indicator
 *
 * Single GPIO status LED, low-priority task, drives blink patterns from the
 * servo state. A second GPIO LED pulses once per PPS edge.
 *
 * Status-LED patterns:
 *   Solid off  : no Ethernet link (cable unplugged, PHY down)
 *   Slow blink : link up, but not yet locked (no GNSS, or servo acquiring)
 *   Solid on   : LOCKED — time output is trustworthy
 *   Heartbeat  : HOLDOVER — was locked, lost GNSS, still serving (degrading)
 *   Fast blink : FAULT — something broken, check logs
 *
 * The task reads a shared atomic state variable. It never blocks the servo,
 * PPS handler, or RX/TX paths. A 10 ms tick gives clean pattern timing
 * without measurable CPU cost.
 * ═════════════════════════════════════════════════════════════════════════ */

// Public API: any task/ISR-safe context can call this.
void led_set_state(led_state_t new_state)
{
    atomic_store(&s_led_state, new_state);
}

static void led_write(bool on)
{
    gpio_set_level(LED_GPIO, LED_ACTIVE_HIGH ? on : !on);
}

static void led_task(void *arg)
{
    // Configure pin
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    led_write(false);

    ESP_LOGI(LED_TAG, "LED task started on GPIO %d", LED_GPIO);

    // Tick counter wraps every 100 ticks = 1 second at 10 ms tick
    uint32_t tick = 0;
    const TickType_t period = pdMS_TO_TICKS(LED_TICK_MS);
    TickType_t last_wake = xTaskGetTickCount();

    while (1)
    {
        led_state_t state = atomic_load(&s_led_state);
        bool on = false;

        switch (state)
        {
        case LED_STATE_NO_LINK:
            // Always off
            on = false;
            break;

        case LED_STATE_ACQUIRING:
            // 1 Hz, 50% duty: 500 ms on, 500 ms off
            on = (tick % 100) < 50;
            break;

        case LED_STATE_LOCKED:
            // Solid on
            on = true;
            break;

        case LED_STATE_HOLDOVER:
            // Heartbeat: two short flashes per second
            // Pattern over 100 ticks (1 s):
            //   on  for ticks  0..7   (80 ms)
            //   off for ticks  8..19  (120 ms)
            //   on  for ticks 20..27  (80 ms)
            //   off for ticks 28..99  (720 ms)
            {
                uint32_t t = tick % 100;
                on = (t < 8) || (t >= 20 && t < 28);
            }
            break;

        case LED_STATE_FAULT:
            // 5 Hz, 50% duty: 100 ms on, 100 ms off
            on = (tick % 20) < 10;
            break;

        default:
            on = false;
            break;
        }

        led_write(on);
        tick++;
        vTaskDelayUntil(&last_wake, period);
    }
}

void led_start(void)
{
    task_create_tracked(led_task, "led", LED_TASK_STACK, NULL, LED_TASK_PRIO, NULL);
}

static void pps_led_task(void *arg)
{
    /* Configure pin */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PPS_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(PPS_LED_GPIO, PPS_LED_ACTIVE_HIGH ? 0 : 1); /* off */

    ESP_LOGI("PPS_LED", "task started on GPIO %d (pulse=%d ms)",
             PPS_LED_GPIO, PPS_LED_ON_MS);

    uint32_t last_seen_seq = 0;

    while (1)
    {
        uint32_t now_seq = g_pps_capture_seq;

        if (now_seq != last_seen_seq)
        {
            // ESP_LOGI("PPS_IRS", "Current g_pps_capture_seq=%lu", (unsigned long)g_pps_capture_seq);
            last_seen_seq = now_seq;

            /* Pulse on */
            gpio_set_level(PPS_LED_GPIO, PPS_LED_ACTIVE_HIGH ? 1 : 0);
            vTaskDelay(pdMS_TO_TICKS(PPS_LED_ON_MS));
            gpio_set_level(PPS_LED_GPIO, PPS_LED_ACTIVE_HIGH ? 0 : 1);
        }

        /* Poll at 10 ms — fast enough to make the pulse appear synchronous
         * with the edge to a human eye (10 ms is below perception threshold). */
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: OLED display + button
 *
 * 128x64 monochrome OLED driven via u8g2, with five screens the operator
 * cycles using the front-panel button:
 *
 *   Screen 1 (main)        — lock state, UTC, offset, GNSS, slave count
 *   Screen 2 (servo)       — servo internals, lock duration, ppb, integrator
 *   Screen 3 (gnss)         — GNSS signal quality and SV counts
 *   Screen 4 (network)     — link, IP, uptime, heap
 *   Screen 5 (timing cfg)  — TAU1201 timing-mode configuration status
 *
 * button_task debounces the screen-change button; display_task is the render
 * loop; the render_screen_* helpers each draw one screen. The display
 * auto-jumps to the timing-config screen on first failure so the operator
 * sees it without scrolling.
 * ═════════════════════════════════════════════════════════════════════════ */

static void button_task(void *arg)
{
    /* Configure button pin */
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << DISPLAY_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = DISPLAY_BUTTON_ACTIVE_LOW ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = DISPLAY_BUTTON_ACTIVE_LOW ? GPIO_PULLDOWN_DISABLE : GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    ESP_LOGI("BTN", "Display button task on GPIO %d", DISPLAY_BUTTON_GPIO);

    int stable_count = 0;
    bool last_stable_state = false; // false = released
    bool prev_raw_state = false;

    while (1)
    {
        bool raw = (gpio_get_level(DISPLAY_BUTTON_GPIO) ==
                    (DISPLAY_BUTTON_ACTIVE_LOW ? 0 : 1));

        if (raw == prev_raw_state)
        {
            /* Reading is stable — count up to debounce threshold */
            if (stable_count < BUTTON_DEBOUNCE_TICKS)
            {
                stable_count++;
                if (stable_count == BUTTON_DEBOUNCE_TICKS && raw != last_stable_state)
                {
                    /* New stable state confirmed */
                    last_stable_state = raw;
                    /* Trigger only on press edge (released → pressed) */
                    if (raw == true)
                    {
                        uint8_t cur = atomic_load(&g_display_screen);
                        cur = (cur + 1) % DISPLAY_NUM_SCREENS;
                        atomic_store(&g_display_screen, cur);
                        ESP_LOGI("BTN", "Screen → %u", (unsigned)cur);
                    }
                }
            }
        }
        else
        {
            /* Bouncing or change — reset counter */
            stable_count = 0;
            prev_raw_state = raw;
        }

        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
}

static void display_task(void *arg)
{
    /* Wait a bit for everything to come up */
    vTaskDelay(pdMS_TO_TICKS(2000));

    /* Wake display from sleep — InitDisplay leaves it sleeping */
    u8g2_SetPowerSave(&u8g2, 0);
    u8g2_ClearBuffer(&u8g2);
    u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
    u8g2_DrawStr(&u8g2, 0, 12, "PTP Grandmaster");

    /* Device name on two rows (worst case 20 + 12 chars, always fits
     * the 21-column budget).  Falls back to "ESP32-P4" only if the OLED
     * task ever beats ethernet_init to the buffer (it can't in the
     * current app_main ordering, but the guard costs nothing). */
    u8g2_DrawStr(&u8g2, 0, 24, g_host_line1[0] ? g_host_line1 : "ESP32-P4");
    if (g_host_line2[0])
        u8g2_DrawStr(&u8g2, 0, 36, g_host_line2);

    /* Firmware version from version.txt (via the app descriptor). Shown on the
     * boot splash so the running image is identifiable before any network or
     * GNSS is up. Guard against a NULL descriptor just in case. */
    {
        const esp_app_desc_t *app = esp_app_get_description();
        char vbuf[36]; /* "fw " + up to 31-char version + NUL */
        snprintf(vbuf, sizeof(vbuf), "fw %s",
                 (app && app->version[0]) ? app->version : "?");
        u8g2_DrawStr(&u8g2, 0, 48, vbuf);
    }

    u8g2_DrawStr(&u8g2, 0, 60, "Booting...");
    u8g2_SendBuffer(&u8g2);

    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI("OLED", "Display task running, %d screens", DISPLAY_NUM_SCREENS);

    /* A button press or the first configuration failure starts a fresh
     * five-second interval before automatic cycling resumes. */
    bool auto_jumped = false;
    uint8_t last_screen = atomic_load(&g_display_screen);
    int64_t screen_changed_us = esp_timer_get_time();

    while (1)
    {
        int64_t now_us = esp_timer_get_time();
        if (!auto_jumped && g_timing_error_step != NULL)
        {
            atomic_store(&g_display_screen, 4);
            auto_jumped = true;
            screen_changed_us = now_us;
        }

        uint8_t screen = atomic_load(&g_display_screen);
        if (screen != last_screen)
        {
            screen_changed_us = now_us;
        }
        else if (now_us - screen_changed_us >= DISPLAY_CYCLE_MS * 1000LL)
        {
            uint8_t next = (screen + 1) % DISPLAY_NUM_SCREENS;
            /* Preserve a concurrent button press instead of overwriting it. */
            if (atomic_compare_exchange_strong(&g_display_screen, &screen, next))
                screen = next;
            screen_changed_us = now_us;
        }
        last_screen = screen;

        u8g2_ClearBuffer(&u8g2);

        switch (screen)
        {
        case 0:
            render_screen_main();
            break;
        case 1:
            render_screen_servo();
            break;
        case 2:
            render_screen_gnss();
            break;
        case 3:
            render_screen_network();
            break;
        case 4:
            render_screen_timing_cfg();
            break;
        default:
            render_screen_main();
            break;
        }

        /* Tiny screen-number indicator in bottom-right corner */
        u8g2_SetFont(&u8g2, u8g2_font_4x6_tf);
        char idx[8];
        snprintf(idx, sizeof(idx), "%u/%u", (unsigned)(screen + 1),
                 (unsigned)DISPLAY_NUM_SCREENS);
        u8g2_DrawStr(&u8g2, 128 - 16, 64, idx);

        u8g2_SendBuffer(&u8g2);

        vTaskDelay(pdMS_TO_TICKS(DISPLAY_REFRESH_MS));
    }
}

/* ──────────────────────────────────────────────────────────────────────────────────
 * Screen 1: Main status — what users glance at most
 *   - Lock state (big)
 *   - UTC time
 *   - Current offset
 *   - GNSS lock indicator
 *   - TAI offset + active slave count
 * ─────────────────────────────────────────────────────────────────────────────────── */
static void render_screen_main(void)
{
    /* Snapshot state */
    led_state_t state = atomic_load(&s_led_state);
    int64_t offset = g_last_offset;
    bool gnss_valid = g_gnss_valid;
    time_t gnss_sec = g_gnss_seconds;

    /* Read-only mirror of advertise_as_holdover()'s settle condition. We do NOT
     * call that function from the display task: it has the side effect of
     * setting g_settled_after_holdover (see the assignment inside
     * advertise_as_holdover), and racing the servo task to write that flag
     * would make PTP holdover-advertisement depend on screen refresh timing.
     * So we recompute the same predicate here without writing anything.
     * "Settling" = genuinely locked (not in holdover) but still inside the
     * POST_HOLDOVER_SETTLE_MS window after the phase reference was last
     * re-seated, which is exactly the window where PTP still advertises
     * holdover while the box is operationally LOCKED. */
    bool settling = (!g_holdover && g_ever_locked && holdover_advert_ro(NULL));

    char buf[32];

    /* Line 1: Lock state, big font */
    u8g2_SetFont(&u8g2, u8g2_font_7x14B_tf);
    const char *state_str = "?";
    switch (state)
    {
    case LED_STATE_NO_LINK:
        state_str = "NO LINK";
        break;
    case LED_STATE_ACQUIRING:
        /* Distinguish "never had a fix since boot" from "lost lock, working
         * back". Before the first lock the PHC holds no real time at all, so
         * "WAIT GNSS" is the honest label; after that, a drop back to ACQUIRING
         * is a genuine re-acquisition of a clock that was once correct. */
        state_str = g_ever_locked ? "ACQUIRING" : "WAIT GNSS";
        break;
    case LED_STATE_LOCKED:
        state_str = settling ? "LOCKED (settling)" : "LOCKED";
        break;
    case LED_STATE_HOLDOVER:
        state_str = "HOLDOVER";
        break;
    case LED_STATE_FAULT:
        state_str = "FAULT";
        break;
    }
    u8g2_DrawStr(&u8g2, 0, 12, state_str);

    /* Separator line */
    u8g2_DrawHLine(&u8g2, 0, 16, 128);

    /* UTC time (line 2) */
    u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
    if (gnss_valid && gnss_sec > 1577836800LL)
    {
        struct tm tm_utc;
        time_t t = gnss_sec;
        gmtime_r(&t, &tm_utc);
        snprintf(buf, sizeof(buf), "UTC %02d:%02d:%02d",
                 tm_utc.tm_hour, tm_utc.tm_min, tm_utc.tm_sec);
    }
    else
    {
        snprintf(buf, sizeof(buf), "UTC --:--:--");
    }
    u8g2_DrawStr(&u8g2, 0, 28, buf);

    /* Offset (line 3) */
    if (state == LED_STATE_LOCKED || state == LED_STATE_HOLDOVER)
    {
        snprintf(buf, sizeof(buf), "Offset: %+lld ns", (long long)offset);
    }
    else
    {
        snprintf(buf, sizeof(buf), "Offset: ---");
    }
    u8g2_DrawStr(&u8g2, 0, 40, buf);

    /* GNSS sat indicator (line 4) — sentinel: GNSS recently updated? */
    time_t now = time(NULL);
    bool gnss_fresh = (now - g_last_gnss_update) < 3;
    snprintf(buf, sizeof(buf), "GNSS: %s", gnss_fresh ? "OK" : "no fix");
    u8g2_DrawStr(&u8g2, 0, 52, buf);

    /* Bottom line: TAI offset + active slave count */
    int slaves = slave_active_count();
    snprintf(buf, sizeof(buf), "TAI+%ds   Sla:%d", g_utc_offset, slaves);
    u8g2_DrawStr(&u8g2, 0, 63, buf);
}

/* ─────────────────────────────────────────────────────────────────────────
 * Screen 2: Servo internals — engineer's view of timing health
 *   - Advertised PTP clockClass (cc:6/7/248), right-aligned on title row
 *   - Lock duration / holdover age
 *   - Quality % + recent raw-offset peak span + lifetime reject total,
 *     OR reject-streak warning "REJ n/45 !" when a streak is active
 *   - Frequency adjustment (ppb)
 *   - Integrator value + PPS edge counter (compacted with k/M suffixes)
 * ───────────────────────────────────────────────────────────────────────── */
static void render_screen_servo(void)
{
    led_state_t state = atomic_load(&s_led_state);
    double freq_ppb = g_freq_ppb;
    double integ = g_integral;
    uint32_t pps_count = g_pps_capture_seq;
    int64_t lock_start = g_lock_start_ms;
    int64_t now_ms = esp_timer_get_time() / 1000;
    uint32_t rej_streak = g_consecutive_rejects; /* reject-streak watchdog */
    uint32_t rej_total = g_total_rejects;        /* lifetime reject count */

    char buf[32];

    /* Live advertised PTP clockClass, recomputed READ-ONLY for display. We do
     * NOT call advertised_clock_class() here: it routes through
     * advertise_as_holdover(), which has the side effect of latching
     * g_settled_after_holdover. Racing servo_task to write that flag would make
     * PTP holdover-advertisement depend on screen-refresh timing (same reason
     * screen 1 recomputes 'settling' inline). So we mirror the predicate here
     * with no writes. This is exactly what's going out on the Announce wire:
     *   248 = never synchronized since boot (PHC holds no real time)
     *     7 = holdover (was locked, coasting)
     *     6 = locked to GNSS
     * Lets you confirm wire state and the screen-1 label agree at a glance. */
    uint8_t disp_cc;
    if (!g_ever_locked)
        disp_cc = 248;
    else if (holdover_advert_ro(NULL))
        disp_cc = atomic_load(&g_quality_error_ns) > CQ_HOLDOVER_SPEC_NS ? 187 : 7;
    else
        disp_cc = 6;

    u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
    u8g2_DrawStr(&u8g2, 0, 10, "SERVO");

    /* Right-align "cc:NNN" on the title row. This font (u8g2_font_6x10_tf) is
     * a fixed 6px/glyph, so position arithmetically — consistent with the rest
     * of this file, which hard-codes pixel offsets rather than measuring. */
    char ccbuf[12];
    int cc_len = snprintf(ccbuf, sizeof(ccbuf), "cc:%u", (unsigned)disp_cc);
    int cc_x = 128 - (cc_len * 6);
    if (cc_x < 0)
        cc_x = 0;
    u8g2_DrawStr(&u8g2, cc_x, 10, ccbuf);

    u8g2_DrawHLine(&u8g2, 0, 12, 128);

    /* Lock duration / holdover age */
    if (state == LED_STATE_LOCKED && lock_start > 0)
    {
        int64_t dur_s = (now_ms - lock_start) / 1000;
        if (dur_s < 60)
            snprintf(buf, sizeof(buf), "Lock: %llds", (long long)dur_s);
        else if (dur_s < 3600)
            snprintf(buf, sizeof(buf), "Lock: %lldm%llds",
                     (long long)(dur_s / 60), (long long)(dur_s % 60));
        else
            snprintf(buf, sizeof(buf), "Lock: %lldh%lldm",
                     (long long)(dur_s / 3600), (long long)((dur_s % 3600) / 60));
    }
    else if (state == LED_STATE_HOLDOVER)
    {
        time_t age = time(NULL) - g_last_gnss_update;
        snprintf(buf, sizeof(buf), "Holdover: %llds", (long long)age);
    }
    else
    {
        snprintf(buf, sizeof(buf), "(not locked)");
    }
    u8g2_DrawStr(&u8g2, 0, 22, buf);

    /* Line: quality + recent raw spread + lifetime reject total — OR, when a
     * streak is active, a prominent reject-streak warning.
     *
     * When the servo is rejecting samples (raw offset >100µs from the running
     * average), the streak is non-zero. A persistent non-zero streak is the
     * early signature of the stale-reference wedge: the averager has frozen
     * and every sample is being thrown away. servo_task forces a full
     * re-acquire at REJECT_STREAK_REACQUIRE. Surfacing the live count here
     * means you see "REJ n/45" climbing on the OLED *before* it trips, instead
     * of discovering a frozen Adj/Offset hours later.
     *
     * The streak takes priority over the quality readout because if we're
     * rejecting, the Q/peak numbers are stale (the averager isn't updating).
     *
     * When NOT actively rejecting, the quality line carries a persistent
     * lifetime reject total "R:n" (count since boot, never reset on re-acquire).
     * R:0 means the board has not rejected a single sample since power-up; any
     * non-zero value tells you — at a glance, after an unattended period — that
     * a reject event occurred and self-healed, even though the streak is back
     * to zero now. */
    if (rej_streak > 0)
    {
        snprintf(buf, sizeof(buf), "REJ %lu/%d !",
                 (unsigned long)rej_streak, REJECT_STREAK_REACQUIRE);
    }
    else if (state == LED_STATE_LOCKED && g_lock_qual_count > 0)
    {
        int good = 0;
        for (int i = 0; i < g_lock_qual_count; i++)
            good += g_lock_qual_ring[i];
        int pct = (good * 100) / g_lock_qual_count;

        int64_t span_us = 0;
        if (g_qual_raw_min != INT64_MAX && g_qual_raw_max != INT64_MIN)
        {
            int64_t a = llabs(g_qual_raw_min);
            int64_t b = llabs(g_qual_raw_max);
            span_us = ((a > b) ? a : b) / 1000;
        }
        /* Cap displayed peak at 3 digits (>=999u shows "999+") and bound the
         * reject total to a fixed-width field so the line never exceeds the
         * ~21-char OLED width: <10000 shown as-is, larger shown as "Nk", and
         * anything implausibly large clamped to "99k+". */
        char rstr[8];
        if (rej_total <= 9999)
            snprintf(rstr, sizeof(rstr), "%lu", (unsigned long)rej_total);
        else if (rej_total <= 99999)
            snprintf(rstr, sizeof(rstr), "%luk", (unsigned long)(rej_total / 1000));
        else
            snprintf(rstr, sizeof(rstr), "99k+");

        if (span_us > 999)
            snprintf(buf, sizeof(buf), "Q:%d%% pk999+ R:%s", pct, rstr);
        else
            snprintf(buf, sizeof(buf), "Q:%d%% pk%lldu R:%s",
                     pct, (long long)span_us, rstr);
    }
    else
    {
        snprintf(buf, sizeof(buf), "Q: -- R:%lu", (unsigned long)rej_total);
    }
    u8g2_DrawStr(&u8g2, 0, 33, buf);

    /* Frequency adjustment */
    snprintf(buf, sizeof(buf), "Adj: %+d ppb", (int)freq_ppb);
    u8g2_DrawStr(&u8g2, 0, 44, buf);

    /* Integrator + PPS count, both compacted to <=6 chars to stay within
     * screen-2's 21-char budget (6px font). g_integral is clamped to +/-2e9,
     * so its magnitude fits in uint32 — same width the compiler can prove for
     * pps_count, which is what keeps -Wformat-truncation happy. */
    char istr[12], pstr[12];
    int64_t iv = (int64_t)integ;
    uint32_t im = (uint32_t)llabs(iv);
    char isign = (iv < 0) ? '-' : '+';
    if (im < 100000UL)
        snprintf(istr, sizeof(istr), "%c%lu", isign, (unsigned long)im);
    else if (im < 10000000UL)
        snprintf(istr, sizeof(istr), "%c%luk", isign, (unsigned long)(im / 1000UL));
    else
        snprintf(istr, sizeof(istr), "%c%luM", isign, (unsigned long)(im / 1000000UL));

    if (pps_count < 100000UL)
        snprintf(pstr, sizeof(pstr), "%lu", (unsigned long)pps_count);
    else if (pps_count < 10000000UL)
        snprintf(pstr, sizeof(pstr), "%luk", (unsigned long)(pps_count / 1000UL));
    else
        snprintf(pstr, sizeof(pstr), "%luM", (unsigned long)(pps_count / 1000000UL));

    snprintf(buf, sizeof(buf), "I:%s PPS:%s", istr, pstr);
    u8g2_DrawStr(&u8g2, 0, 55, buf);
}

/* ─────────────────────────────────────────────────────────────────────────
 * Screen 3: GNSS signal quality — antenna/sky-view diagnosis
 *   - Verdict (EXCELLENT / GOOD / FAIR / WEAK / NOISY)
 *   - Average SNR with min/max range
 *   - Satellites in view vs used in fix
 *   - Fix quality hint
 *
 * Updated by parse_gsv / parse_gsa from NMEA sentences. Refresh rate is
 * driven by the receiver module (typically 1 Hz). If "No GSV data" appears,
 * the module isn't emitting GSV; check NMEA sentence configuration.
 *
 * Constellations covered: GPS, GLONASS, Galileo, BeiDou, multi-GNSS (GN),
 * plus a catch-all "other" slot for any additional talkers (see talker_index).
 * ───────────────────────────────────────────────────────────────────────── */
static void render_screen_gnss(void)
{
    portENTER_CRITICAL(&g_gnss_sig_lock);
    uint8_t avg = g_gnss_snr_avg;
    uint8_t mn = g_gnss_snr_min;
    uint8_t mx = g_gnss_snr_max;
    uint8_t sv_view = g_gnss_sv_in_view;
    uint8_t sv_used = g_gnss_sv_used;
    int64_t last_ms = g_gnss_sig_last_update_ms;
    portEXIT_CRITICAL(&g_gnss_sig_lock);

    int64_t now_ms = esp_timer_get_time() / 1000;
    int64_t age_ms = now_ms - last_ms;

    char buf[32];

    u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
    u8g2_DrawStr(&u8g2, 0, 10, "GNSS SIGNAL");
    u8g2_DrawHLine(&u8g2, 0, 12, 128);

    if (last_ms == 0)
    {
        u8g2_DrawStr(&u8g2, 0, 28, "No GSV data");
        u8g2_DrawStr(&u8g2, 0, 40, "(check NMEA cfg)");
        return;
    }

    if (age_ms > 5000)
    {
        u8g2_DrawStr(&u8g2, 0, 28, "GSV stale");
        snprintf(buf, sizeof(buf), "Last: %llds ago", (long long)(age_ms / 1000));
        u8g2_DrawStr(&u8g2, 0, 40, buf);
        return;
    }

    /* Verdict describes signal *quality*, which maps roughly to expected
     * PPS jitter — not whether the device "works". A locked servo is
     * possible even with NOISY signal; the verdict just tells you whether
     * the antenna/sky-view is the limiting factor. */
    const char *verdict;
    if (avg >= 40)
        verdict = "EXCELLENT";
    else if (avg >= 35)
        verdict = "GOOD";
    else if (avg >= 30)
        verdict = "FAIR";
    else if (avg >= 25)
        verdict = "WEAK";
    else
        verdict = "NOISY";

    u8g2_SetFont(&u8g2, u8g2_font_7x14B_tf);
    u8g2_DrawStr(&u8g2, 0, 26, verdict);

    /* Small subtitle clarifying what the verdict means */
    u8g2_SetFont(&u8g2, u8g2_font_4x6_tf);
    u8g2_DrawStr(&u8g2, 0, 33, "(signal/antenna quality)");

    /* SNR detail */
    u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
    snprintf(buf, sizeof(buf), "SNR:%u (%u-%u) dB", avg, mn, mx);
    u8g2_DrawStr(&u8g2, 0, 45, buf);

    /* SV counts */
    snprintf(buf, sizeof(buf), "SVs:%u view /%u used", sv_view, sv_used);
    u8g2_DrawStr(&u8g2, 0, 55, buf);

    /* Fix-quality hint */
    const char *fix_hint;
    if (sv_used >= 5)
        fix_hint = "Fix: solid";
    else if (sv_used == 4)
        fix_hint = "Fix: minimal 3D";
    else if (sv_used == 3)
        fix_hint = "Fix: 2D only";
    else if (sv_used > 0)
        fix_hint = "Fix: degraded";
    else
        fix_hint = "Fix: none";
    u8g2_SetFont(&u8g2, u8g2_font_4x6_tf);
    u8g2_DrawStr(&u8g2, 0, 63, fix_hint);
}

/* ─────────────────────────────────────────────────────────────────────────
 * Screen 4: Network / system — connectivity and uptime
 *   - Link state (+ L2TAP-ready indicator)
 *   - IP address
 *   - Uptime
 *   - Free heap
 * ───────────────────────────────────────────────────────────────────────── */
static void render_screen_network(void)
{
    bool link_up = atomic_load(&g_link_up);
    bool l2tap_ready = atomic_load(&g_l2tap_ready);
    int64_t now_ms = esp_timer_get_time() / 1000;
    int64_t boot_ms = g_boot_time_ms;
    size_t free_heap = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);

    char buf[32];

    u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
    u8g2_DrawStr(&u8g2, 0, 10, "NETWORK");
    u8g2_DrawHLine(&u8g2, 0, 12, 128);

    /* Row 1: link + IP together.  "UP 192.168.100.243" is <= 18 chars.
     * A '!' after UP flags link-up-but-L2TAP-not-ready.  Freed rows go
     * to the hostname below -- the identity this page exists to answer. */
    if (link_up && g_eth_netif)
    {
        esp_netif_ip_info_t ip;
        if (esp_netif_get_ip_info(g_eth_netif, &ip) == ESP_OK && ip.ip.addr != 0)
            snprintf(buf, sizeof(buf), "UP%s " IPSTR,
                     l2tap_ready ? "" : "!", IP2STR(&ip.ip));
        else
            snprintf(buf, sizeof(buf), "UP%s (no IP)", l2tap_ready ? "" : "!");
    }
    else
    {
        snprintf(buf, sizeof(buf), "DOWN (no link)");
    }
    u8g2_DrawStr(&u8g2, 0, 24, buf);

    /* Rows 2-3: hostname the DHCP server sees.  Reverse-lookup with
     * hostname_to_mac.py, or mac_hostname_to_mac() on-device. */
    u8g2_DrawStr(&u8g2, 0, 35, g_host_line1[0] ? g_host_line1 : "(no hostname)");
    if (g_host_line2[0])
        u8g2_DrawStr(&u8g2, 0, 46, g_host_line2);

    /* Row 4: uptime + free heap combined.  "Up 12d03h H:412K". */
    int64_t up_s = (now_ms - boot_ms) / 1000;
    int days = (int)(up_s / 86400);
    int hrs = (int)((up_s % 86400) / 3600);
    int mins = (int)((up_s % 3600) / 60);
    if (days > 0)
        snprintf(buf, sizeof(buf), "Up %dd%02dh H:%uK",
                 days, hrs, (unsigned)(free_heap / 1024));
    else
        snprintf(buf, sizeof(buf), "Up %02d:%02d H:%uK",
                 hrs, mins, (unsigned)(free_heap / 1024));
    u8g2_DrawStr(&u8g2, 0, 57, buf);
}

/* ───────────────────────────────────────────────────────────────────────────────────
 * Screen 5: TAU1201 timing-mode configuration status
 *   - Whether the configurator is still running, succeeded, or failed
 *   - Which step failed (if any)
 *
 * Auto-jumped to on first failure (see display_task) so it cannot be missed.
 * ─────────────────────────────────────────────────────────────────────────────────── */
static void render_screen_timing_cfg(void)
{
    char buf[32];

    u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
    u8g2_DrawStr(&u8g2, 0, 10, "TIMING CFG");
    u8g2_DrawHLine(&u8g2, 0, 12, 128);

    const char *err = g_timing_error_step;
    bool done = initialization_sequence_done;
    bool ok = g_timing_config_ok;

    if (err != NULL)
    {
        u8g2_SetFont(&u8g2, u8g2_font_7x14B_tf);
        u8g2_DrawStr(&u8g2, 0, 30, "FAILED");

        u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
        snprintf(buf, sizeof(buf), "Step: %s", err);
        u8g2_DrawStr(&u8g2, 0, 46, buf);
        u8g2_DrawStr(&u8g2, 0, 58, "(see log)");
    }
    else if (ok && done)
    {
        u8g2_SetFont(&u8g2, u8g2_font_7x14B_tf);
        u8g2_DrawStr(&u8g2, 0, 30, "READY");
        u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
        u8g2_DrawStr(&u8g2, 0, 46, "Survey complete");
        u8g2_DrawStr(&u8g2, 0, 58, "Module in RAM mode");
    }
    else
    {
        u8g2_SetFont(&u8g2, u8g2_font_7x14B_tf);
        u8g2_DrawStr(&u8g2, 0, 30, "RUNNING");
        u8g2_SetFont(&u8g2, u8g2_font_6x10_tf);
        u8g2_DrawStr(&u8g2, 0, 46, "Configuring TAU1201");

        /* Format the configured survey duration sensibly: minutes if it's a
         * whole number of minutes, otherwise mm:ss. */
        unsigned secs = ALLYSTAR_SURVEY_MAX_SECONDS;
        if (secs % 60 == 0)
        {
            snprintf(buf, sizeof(buf), "Survey ~%u min", secs / 60);
        }
        else if (secs >= 60)
        {
            snprintf(buf, sizeof(buf), "Survey ~%u:%02u", secs / 60, secs % 60);
        }
        else
        {
            snprintf(buf, sizeof(buf), "Survey ~%u sec", secs);
        }
        u8g2_DrawStr(&u8g2, 0, 58, buf);
    }
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Network initialization
 *
 * Ethernet/IP bring-up, DHCP-with-static-fallback, L2TAP setup, and the
 * link up/down handlers. Since the timing-core decoupling, on_link_up only
 * handles link/PTP-serving concerns (multicast filter refresh, atomics,
 * LED update) — the one-shot L2TAP + PHC start is done at init in
 * timing_core_bringup() and does NOT depend on a link.
 * ═════════════════════════════════════════════════════════════════════════ */

static void ptp_udp_join(const esp_netif_ip_info_t *ip)
{
    /* Retain IGMP membership for multicast snooping switches. */
    static int fd = -1;
    if (fd >= 0) close(fd);
    fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    struct ip_mreq membership = {0};
    membership.imr_multiaddr.s_addr = inet_addr("224.0.1.129");
    membership.imr_interface.s_addr = ip->ip.addr;
    if (fd < 0 || setsockopt(fd, IPPROTO_IP, IP_ADD_MEMBERSHIP,
                            &membership, sizeof(membership)) != 0)
        ESP_LOGE(TAG, "PTP multicast join failed: errno=%d", errno);
}

static esp_err_t ptp_udp_input(esp_eth_handle_t eth, uint8_t *buffer,
                               uint32_t length, void *priv, void *info)
{
    size_t offset, payload_len;
    if (ptp_ipv4_parse(buffer, length, &offset, &payload_len)) {
        if (atomic_load(&g_l2tap_ready)) {
            size_t remaining = length;
            esp_err_t err = esp_vfs_l2tap_eth_filter_frame(eth, buffer, &remaining, info);
            if (!remaining) return err; /* L2TAP owns the buffer. */
        }
        free(buffer);
        return ESP_OK;
    }
    return esp_netif_receive((esp_netif_t *)priv, buffer, length, NULL);
}

static void ip_event_handler(void *arg, esp_event_base_t base,
                             int32_t id, void *data)
{
    if (id == IP_EVENT_ETH_GOT_IP)
    {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        if (g_settings.udp) {
            ptp_udp_join(&event->ip_info);
        }
        const char *source = g_static_applied ? "Static" : "DHCP";
        ESP_LOGI("IP", "%s got IP: " IPSTR ", GW: " IPSTR ", Mask: " IPSTR,
                 source,
                 IP2STR(&event->ip_info.ip),
                 IP2STR(&event->ip_info.gw),
                 IP2STR(&event->ip_info.netmask));
        if (g_got_ip_sem && !g_static_applied)
            xSemaphoreGive(g_got_ip_sem);
    }
    else if (id == IP_EVENT_ETH_LOST_IP)
    {
        ESP_LOGW("IP", "Lost IP");
    }
}

static void apply_static_ip(esp_netif_t *netif)
{
    ESP_LOGW("IP", "DHCP timeout — applying static IP fallback");
    g_static_applied = true; /* mark before triggering event */

    esp_err_t err = esp_netif_dhcpc_stop(netif);
    if (err != ESP_OK && err != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STOPPED)
    {
        ESP_LOGW("IP", "dhcpc_stop returned %s", esp_err_to_name(err));
    }

    esp_netif_ip_info_t ip = {
        .ip.addr = inet_addr(g_settings.ip),
        .netmask.addr = inet_addr(g_settings.netmask),
        .gw.addr = inet_addr(g_settings.gateway),
    };

    err = esp_netif_set_ip_info(netif, &ip);
    if (err != ESP_OK)
    {
        ESP_LOGE("IP", "set_ip_info failed: %s", esp_err_to_name(err));
        return;
    }

    ESP_LOGI("IP", "Static IP applied: " IPSTR " / " IPSTR " GW " IPSTR,
             IP2STR(&ip.ip), IP2STR(&ip.netmask), IP2STR(&ip.gw));
}

/* ─────────────────────────────────────────────────────────────────────────
 * Initialization
 * ───────────────────────────────────────────────────────────────────────── */
static void dhcp_fallback_task(void *arg)
{
    /* Runs for the lifetime of the device. On EVERY link-up edge it retries
     * DHCP from scratch and only falls back to the static IP if DHCP does not
     * answer within the timeout THIS cycle. This fixes the latch bug where a
     * unit that fell back to static (because no DHCP server was present at
     * first boot) kept the static IP forever, even after being replugged into
     * a network that does have DHCP.
     *
     * Per cycle:
     *   0. Arm for the cycle: clear the static latch, drain stale GOT_IP.
     *   1. Wait for the link to be up.
     *   2. (Re)start the DHCP client. apply_static_ip() stops it on fallback,
     *      so it must be restarted explicitly here, not just on first boot.
     *   3. Wait up to DHCP_FALLBACK_TIMEOUT_MS for IP_EVENT_ETH_GOT_IP.
     *   4. On timeout, apply the static fallback for this cycle.
     *   5. Block until the link drops, then loop to handle the next plug-in.
     */
    for (;;)
    {
        /* Prepare for the next link cycle BEFORE the link can come up, so the
         * GOT_IP handler is fully armed before any IP for this cycle arrives:
         *   - clear the static-applied latch so ip_event_handler will signal
         *     GOT_IP again (it suppresses the give while g_static_applied);
         *   - drain any stale GOT_IP give from a *previous* cycle. Draining here
         *     (not after link-up) can't discard a current-cycle give, because a
         *     current-cycle GOT_IP can only arrive after the link is up. */
        g_static_applied = false;
        xSemaphoreTake(g_got_ip_sem, 0);

        /* 1. Wait for link up */
        while (!atomic_load(&g_link_up))
        {
            vTaskDelay(pdMS_TO_TICKS(500));
        }

        if (g_settings.network_mode == 1) {
            apply_static_ip(g_eth_netif);
            xSemaphoreTake(g_link_down_sem, portMAX_DELAY);
            continue;
        }
        /* 2. (Re)start DHCP. If it was never stopped this returns ALREADY_STARTED,
         *    which is fine. If a previous cycle fell back to static, this is what
         *    actually re-enables DHCP — the whole point of the fix. */
        esp_err_t derr = esp_netif_dhcpc_start(g_eth_netif);
        if (derr != ESP_OK && derr != ESP_ERR_ESP_NETIF_DHCP_ALREADY_STARTED)
        {
            ESP_LOGW("IP", "dhcpc_start returned %s", esp_err_to_name(derr));
        }
        else
        {
            ESP_LOGI("IP", "Link up — requesting IP via DHCP");
        }

        /* 3. Wait for DHCP, 4. fall back to static if it doesn't reply */
        if (xSemaphoreTake(g_got_ip_sem,
                           pdMS_TO_TICKS(DHCP_FALLBACK_TIMEOUT_MS)) == pdTRUE)
        {
            ESP_LOGI("IP", "Using DHCP-assigned IP");
        }
        else
        {
            if (g_settings.network_mode == 0) apply_static_ip(g_eth_netif);
        }

        /* 5. Block until the link drops — zero CPU between link events (no
         *    polling). on_link_down gives g_link_down_sem. If the link already
         *    dropped during the DHCP wait above, a give is pending and this
         *    returns immediately. A spurious/early wake is harmless: we loop and
         *    step 1 re-checks g_link_up before doing anything. */
        xSemaphoreTake(g_link_down_sem, portMAX_DELAY);
        ESP_LOGI("IP", "Link down — will retry DHCP on next link-up");
    }
}

/* Bring up the timing core. Depends ONLY on the EMAC driver being started
 * (esp_eth_start), not on a link/peer. Called once from app_main after
 * esp_eth_start and before the timing tasks are launched.
 *
 * Steps, all link-independent:
 *   1. Read the MAC address and derive the PTP clock identity. ETH_CMD_G_MAC_ADDR
 *      works as soon as the driver is started; no peer required. Doing it here
 *      means the BMCA dataset is correct from the first servo tick, not only
 *      after first link-up.
 *   2. Initialize + bind L2TAP to the driver handle. Binding (and timestamp
 *      enable) only needs the driver; frames simply won't arrive until a link
 *      exists, which is fine.
 *   3. Start the PHC (PTP clock). phc_start_blocking only toggles PTP_ENABLE and
 *      reads the PHC counter — no link needed.
 *
 * Returns true on success. On failure the LED is set to FAULT and the timing
 * tasks remain parked on g_phc_ready (never set), which is the safe outcome.
 */
static bool timing_core_bringup(void)
{
    /* 1. MAC + clock identity (driver-only, no link) */
    esp_eth_ioctl(g_eth_hndl, ETH_CMD_G_MAC_ADDR, g_src_mac);
    memcpy(g_clock_id, g_src_mac, 3);
    g_clock_id[3] = 0xFF;
    g_clock_id[4] = 0xFE;
    memcpy(g_clock_id + 5, g_src_mac + 3, 3);
    ESP_LOGI("INIT", "Clock identity set, MAC: %02x:%02x:%02x:%02x:%02x:%02x",
             g_src_mac[0], g_src_mac[1], g_src_mac[2],
             g_src_mac[3], g_src_mac[4], g_src_mac[5]);

    /* 2. L2TAP init + bind (driver-only, no link) */
    if (l2tap_init() != ESP_OK)
    {
        ESP_LOGE("INIT", "L2TAP init failed");
        led_set_state(LED_STATE_FAULT);
        return false;
    }
    atomic_store(&g_l2tap_ready, true);

    /* 3. Start the PHC (driver-only, no link) */
    if (!phc_start_blocking())
    {
        ESP_LOGE("INIT", "PHC start failed");
        led_set_state(LED_STATE_FAULT);
        return false;
    }

    frequency_seed_load();

    /* Timing core is live: servo + pps may now run and discipline to GNSS,
     * independent of any peer. */
    atomic_store(&g_phc_ready, true);
    ESP_LOGI("INIT", "Timing core ready (PHC running, L2TAP bound) — "
                     "GNSS disciplining may begin without a link");
    return true;
}

/* Called from eth_event_handler on every link-up event.
 * Idempotent — safe to call multiple times.
 *
 * This is now strictly about LINK / PTP-serving concerns. The one-shot timing
 * core bring-up (L2TAP + PHC) has moved to timing_core_bringup(), run at init.
 * A link going up no longer has any bearing on whether the clock disciplines
 * to GNSS — only on whether PTP packets flow. */
static void on_link_up(void)
{
    /* Refresh the PTP multicast filter on every link-up. The driver de-dupes
     * internally, so this is idempotent. (MAC/clock_id were already set at init
     * in timing_core_bringup and don't change across link cycles on this HW.) */
    ESP_LOGI("ETH", "Link is UP, MAC: %02x:%02x:%02x:%02x:%02x:%02x",
             g_src_mac[0], g_src_mac[1], g_src_mac[2],
             g_src_mac[3], g_src_mac[4], g_src_mac[5]);

    uint8_t ptp_mcast_all[6];
    memcpy(ptp_mcast_all, PTP_MCAST_MAC, sizeof(ptp_mcast_all));
    esp_err_t ferr = esp_eth_ioctl(g_eth_hndl, ETH_CMD_ADD_MAC_FILTER, ptp_mcast_all);
    if (ferr == ESP_OK)
        ESP_LOGI(TAG, "PTP multicast filter added");
    else
        ESP_LOGW(TAG, "PTP multicast filter add: %s", esp_err_to_name(ferr));

    atomic_store(&g_link_up, true);

    /* Only update LED if it was reflecting "no link" — don't overwrite a real
     * timing state (LOCKED, HOLDOVER, ACQUIRING) just because a peer connected.
     * Note: with the decoupling, the servo may already be LOCKED before any
     * link ever comes up, so this branch will usually NOT fire. */
    if (atomic_load(&s_led_state) == LED_STATE_NO_LINK)
    {
        led_set_state(LED_STATE_ACQUIRING);
    }

    xSemaphoreGive(g_eth_up_sem); /* unblocks any one-shot waiters */
}

static void on_link_down(void)
{
    ESP_LOGW("ETH", "Link is DOWN");
    atomic_store(&g_link_up, false);
    /* Wake dhcp_fallback_task so it can re-arm DHCP on the next link-up.
     * Binary semaphore: if the task hasn't consumed a prior give yet, this is
     * a harmless no-op (give on an already-full binary sem just fails). */
    if (g_link_down_sem)
        xSemaphoreGive(g_link_down_sem);
    /* Don't touch LED state — Ethernet link != GNSS lock.
     * If servo was LOCKED, it stays LOCKED. The OLED's screen 3 reflects
     * link state separately. */
}

static void eth_event_handler(void *arg, esp_event_base_t base,
                              int32_t id, void *data)
{
    switch (id)
    {
    case ETHERNET_EVENT_CONNECTED:
        on_link_up();
        break;
    case ETHERNET_EVENT_DISCONNECTED:
        on_link_down();
        break;
    default:
        break;
    }
}

static esp_err_t ethernet_init(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID,
                                               eth_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID,
                                               ip_event_handler, NULL));

    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac_cfg.smi_gpio.mdc_num = ETH_MDC_GPIO;
    emac_cfg.smi_gpio.mdio_num = ETH_MDIO_GPIO;

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    mac_cfg.rx_task_stack_size = 4096; // increase from default 2048
    // Note: descriptor counts are typically Kconfig-only

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);

    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = ETH_PHY_ADDR;
    phy_cfg.reset_gpio_num = ETH_PHY_RST_GPIO;
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_cfg);

    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    ESP_ERROR_CHECK(esp_eth_driver_install(&eth_cfg, &g_eth_hndl));

    bool ptp_en = true;
    esp_eth_ioctl(g_eth_hndl, ETH_MAC_ESP_CMD_PTP_ENABLE, &ptp_en);
    if (g_settings.udp) {
        EMAC_PTP.timestamp_ctrl.en_proc_ptp_ipv4_udp = 1;
    }

    /* Netif glue is required so L2TAP RX path is wired up. */
    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    g_eth_netif = esp_netif_new(&netif_cfg);
    ESP_ERROR_CHECK(esp_netif_attach(g_eth_netif, esp_eth_new_netif_glue(g_eth_hndl)));
    if (g_settings.udp) {
        ESP_ERROR_CHECK(esp_eth_update_input_path_info(g_eth_hndl, ptp_udp_input, g_eth_netif));
    }
    /* DHCP client is started automatically by ESP_NETIF_DEFAULT_ETH. */

    /* Select the configured identity before the OLED starts. The netif
     * hostname is applied after esp_eth_start() in app_main. */
    if (g_settings.hostname[0])
    {
        snprintf(g_hostname, sizeof g_hostname, "%s", g_settings.hostname);
        /* The display fits 21 characters per row. Split arbitrary custom
         * names without requiring the generated four-token format. */
        snprintf(g_host_line1, sizeof g_host_line1, "%.21s", g_hostname);
        snprintf(g_host_line2, sizeof g_host_line2, "%s",
                 strlen(g_hostname) > 21 ? g_hostname + 21 : "");
    }
    else
    {
        esp_err_t hostname_err =
            mac_hostname_get(g_hostname, sizeof g_hostname, MAC_HOSTNAME_DASHED);
        if (hostname_err != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to derive hostname from MAC: %s",
                     esp_err_to_name(hostname_err));
            return hostname_err;
        }
        if (mac_hostname_display_lines(g_hostname,
                                       g_host_line1, sizeof g_host_line1,
                                       g_host_line2, sizeof g_host_line2) != 0)
        {
            ESP_LOGE(TAG, "Failed to format hostname for OLED: %s", g_hostname);
            return ESP_FAIL;
        }
    }
    ESP_LOGI(TAG, "Device hostname: %s", g_hostname);
    ESP_LOGI(TAG, "OLED hostname line 1: %s", g_host_line1);
    ESP_LOGI(TAG, "OLED hostname line 2: %s", g_host_line2);

    return ESP_OK;
}

static esp_err_t l2tap_init(void)
{
    ESP_ERROR_CHECK(esp_vfs_l2tap_intf_register(NULL));

    g_l2tap_fd = open("/dev/net/tap", O_RDWR);
    if (g_l2tap_fd < 0)
    {
        ESP_LOGE(TAG, "Failed to open L2TAP: %s", strerror(errno));
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "L2TAP fd=%d", g_l2tap_fd);

    // Set non-blocking via fcntl
    int flags = fcntl(g_l2tap_fd, F_GETFL, 0);
    fcntl(g_l2tap_fd, F_SETFL, flags | O_NONBLOCK);

    if (ioctl(g_l2tap_fd, L2TAP_S_DEVICE_DRV_HNDL, g_eth_hndl) < 0)
    {
        ESP_LOGE(TAG, "L2TAP_S_DEVICE_DRV_HNDL failed: %s", strerror(errno));
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Bound to eth handle: %p", g_eth_hndl);

    bool ts_en = true;
    if (ioctl(g_l2tap_fd, L2TAP_S_TIMESTAMP_EN, &ts_en) < 0)
    {
        ESP_LOGW(TAG, "L2TAP_S_TIMESTAMP_EN failed: %s", strerror(errno));
    }
    else
    {
        ESP_LOGI(TAG, "Timestamp EN: OK");
    }

    uint16_t eth_type = g_settings.udp ? 0x0800 : ETH_TYPE_PTP;
    if (ioctl(g_l2tap_fd, L2TAP_S_RCV_FILTER, &eth_type) < 0)
    {
        ESP_LOGE(TAG, "L2TAP_S_RCV_FILTER failed: %s", strerror(errno));
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "RCV filter set to 0x%04X", eth_type);
    ESP_LOGI(TAG, "PTP transport: %s",
             g_settings.udp ? "UDP/IPv4 multicast E2E (224.0.1.129)" : "Layer-2 Ethernet E2E");

    return ESP_OK;
}

static bool phc_start_blocking(void)
{
    for (int i = 0; i < 5; i++)
    {
        ESP_LOGW("INIT", "PHC start attempt %d", i);

        bool en = false;
        esp_eth_ioctl(g_eth_hndl, ETH_MAC_ESP_CMD_PTP_ENABLE, &en);
        esp_rom_delay_us(10);

        en = true;
        esp_eth_ioctl(g_eth_hndl, ETH_MAC_ESP_CMD_PTP_ENABLE, &en);
        if (g_settings.udp) {
            EMAC_PTP.timestamp_ctrl.en_proc_ptp_ipv4_udp = 1;
        }
        vTaskDelay(pdMS_TO_TICKS(20));

        struct timespec t1, t2;
        emac_get_time(&t1);
        vTaskDelay(pdMS_TO_TICKS(50));
        emac_get_time(&t2);

        int64_t delta =
            ((int64_t)t2.tv_sec * 1000000000LL + t2.tv_nsec) -
            ((int64_t)t1.tv_sec * 1000000000LL + t1.tv_nsec);

        if (delta > 1000000)
        {
            ESP_LOGI("INIT", "PHC started (delta=%lld ns)", (long long)delta);
            // REMOVED: don't set time here. Servo will COARSE STEP it.
            return true;
        }

        ESP_LOGW("INIT", "PHC start retry (%d), delta=%lld", i, (long long)delta);
    }

    ESP_LOGE("INIT", "PHC FAILED TO START after retries");
    return false;
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Hardware initialization
 *
 * GNSS UART + PPS GPIO setup, and the TAU1201 timing-mode configuration
 * error callback (surfaced on OLED screen 5).
 * ═════════════════════════════════════════════════════════════════════════ */

/* -----------------------------------------------------------------------
 * GNSS Grandmaster Code
 * ----------------------------------------------------------------------- */
static void gnss_uart_init(void)
{
    uart_config_t cfg = {
        .baud_rate = GNSS_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };

    uart_driver_install(GNSS_UART_NUM, 2048, 0, 0, NULL, 0);
    uart_param_config(GNSS_UART_NUM, &cfg);
    uart_set_pin(GNSS_UART_NUM, GNSS_TX_PIN, GNSS_RX_PIN,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}

static void pps_init(void)
{
    /* ETM and timer objects live for the lifetime of the firmware. Fail boot
     * explicitly if allocation/configuration fails; never silently claim HW
     * capture while running the old path. The driver holds the PLL clock's
     * power-management lock while the timer is enabled. */
    gptimer_config_t timer_config = {
        .clk_src = GPTIMER_CLK_SRC_PLL_F80M,
        .direction = GPTIMER_COUNT_UP,
        .resolution_hz = PPS_CAPTURE_RESOLUTION_HZ,
    };
    ESP_ERROR_CHECK(gptimer_new_timer(&timer_config, &g_pps_timer));
    ESP_ERROR_CHECK(gptimer_get_resolution(g_pps_timer, &g_pps_timer_hz));
    pps_gate_init(&g_pps_gate, g_pps_timer_hz);
    atomic_store(&g_pps_calibrated_hz, g_pps_timer_hz);
    esp_etm_event_handle_t edge_event;
    gpio_etm_event_config_t edge_config = {.edge = GPIO_ETM_EVENT_EDGE_POS};
    ESP_ERROR_CHECK(gpio_new_etm_event(&edge_config, &edge_event));
    ESP_ERROR_CHECK(gpio_etm_event_bind_gpio(edge_event, PPS_GPIO));
    esp_etm_task_handle_t capture_task;
    gptimer_etm_task_config_t capture_config = {.task_type = GPTIMER_ETM_TASK_CAPTURE};
    ESP_ERROR_CHECK(gptimer_new_etm_task(g_pps_timer, &capture_config, &capture_task));
    /* Resolve the allocated timer from its ETM ID, rather than assuming
     * the driver always allocates group 0/timer 0. IDF-private interface is
     * used only at boot; the ISR only sees the resulting register address. */
    for (unsigned group = 0; group < 2; ++group) {
        for (unsigned timer = 0; timer < 2; ++timer) {
            if (capture_task->task_id == TIMER_LL_ETM_TASK_TABLE(group, timer, GPTIMER_ETM_TASK_CAPTURE)) {
                g_pps_timer_hw = TIMER_LL_GET_HW(group);
                g_pps_timer_id = timer;
            }
        }
    }
    ESP_ERROR_CHECK(g_pps_timer_hw ? ESP_OK : ESP_ERR_NOT_SUPPORTED);
    esp_etm_channel_handle_t capture_channel;
    esp_etm_channel_config_t channel_config = {0};
    ESP_ERROR_CHECK(esp_etm_new_channel(&channel_config, &capture_channel));
    ESP_ERROR_CHECK(esp_etm_channel_connect(capture_channel, edge_event, capture_task));
    ESP_ERROR_CHECK(gptimer_enable(g_pps_timer));
    ESP_ERROR_CHECK(gptimer_start(g_pps_timer));
    ESP_ERROR_CHECK(esp_etm_channel_enable(capture_channel));
    ESP_LOGI("PPS_CAPTURE", "GPIO %d -> ETM -> GPTimer: %lu Hz, correction=%d",
             PPS_GPIO, (unsigned long)g_pps_timer_hz, PPS_CAPTURE_APPLY_CORRECTION);
    /* Keep the disconnected PPS input defined (idle low). The ETM latch
     * and raw queue must be initialized before enabling its GPIO interrupt. */
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PPS_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_POSEDGE,
    };

    gpio_config(&io_conf);

    /* Keep cache-off deferral unchanged for this experiment. The ISR itself
     * is in IRAM; enabling an IRAM interrupt also requires auditing the GPIO
     * dispatch and every called helper/data object. No driver calls remain. */
    gpio_install_isr_service(0);
    gpio_isr_handler_add(PPS_GPIO, pps_isr_handler, NULL);
}

static void timing_config_error_cb(const char *failed_step_name)
{
    ESP_LOGE("MAIN", "Timing-mode config failed at step: [%s]",
             failed_step_name ? failed_step_name : "?");
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: Boot-time static facts + config JSON
 *
 * Everything here is either a hardware constant (flash size/mode, heap
 * capability totals, CPU MHz) or a compile-time #define. Both classes are
 * read/formatted exactly ONCE, at boot, from app_main — never on the httpd
 * hot path (rule 1.2.2: no flash access at runtime). g_config_json holds the
 * pre-rendered "config":{...} JSON fragment; status_handler appends it
 * verbatim.
 * ═════════════════════════════════════════════════════════════════════════ */
typedef struct
{
    uint32_t cpu_mhz;
    uint32_t flash_bytes;
    char flash_mode[8]; /* e.g. "dio" */
    uint32_t flash_mhz;
    size_t heap_internal_total;
    long rtc_heap_total; /* -1 => emit null */
    long tcm_heap_total; /* -1 => emit null */
} boot_facts_t;
static boot_facts_t g_boot_facts;

static void boot_facts_collect(void)
{
    g_boot_facts.cpu_mhz = esp_rom_get_cpu_ticks_per_us();

    uint32_t flash_sz = 0;
    esp_flash_get_size(NULL, &flash_sz);
    g_boot_facts.flash_bytes = flash_sz;

    strlcpy(g_boot_facts.flash_mode, CONFIG_ESPTOOLPY_FLASHMODE,
           sizeof(g_boot_facts.flash_mode));
    g_boot_facts.flash_mhz = CONFIG_ESPTOOLPY_FLASHFREQ_VAL;

    g_boot_facts.heap_internal_total = heap_caps_get_total_size(MALLOC_CAP_INTERNAL);

    /* Heap-MANAGED totals (what the allocator owns for this capability), not
     * physical region sizes — the dashboard's Memory-card labels say so. */
#ifdef MALLOC_CAP_RTCRAM
    {
        size_t t = heap_caps_get_total_size(MALLOC_CAP_RTCRAM);
        g_boot_facts.rtc_heap_total = (t > 0) ? (long)t : -1;
    }
#else
    g_boot_facts.rtc_heap_total = -1;
#endif

#ifdef MALLOC_CAP_TCM
    {
        size_t t = heap_caps_get_total_size(MALLOC_CAP_TCM);
        g_boot_facts.tcm_heap_total = (t > 0) ? (long)t : -1;
    }
#else
    g_boot_facts.tcm_heap_total = -1;
#endif
}

/* Pre-formatted "config":{...} JSON fragment, built once at boot. Every
 * value comes from the #define the code actually uses at its real call
 * site — never retyped. Transport and intervals use the boot settings.
 * Delay mechanism is E2E; every Sync is sent
 * with PTP_FLAG_TWO_STEP in send_sync_and_followup(), so two_step is always
 * true — there is no on/off macro to derive it from, just that literal
 * flag). Priorities are runtime state, not config — they're reported in
 * bmca.local instead (see web_append_bmca in web_server.h). */
static char g_config_json[1024];

static void config_json_build(void)
{
    snprintf(g_config_json, sizeof(g_config_json),
        "\"config\":{"
        "\"ptp\":{\"domain\":%d,\"transport\":\"%s\",\"delay_mechanism\":\"E2E\",\"two_step\":true,"
                 "\"sync_interval_ms\":%d,\"announce_interval_ms\":%d,"
                 "\"announce_timeout_s\":%d,\"bmca_stability_threshold\":%d},"
        "\"servo\":{\"acq_kp\":%g,\"acq_ki\":%g,"
                   "\"lock_kp\":%g,\"lock_ki\":%g,\"lock_kd\":%g,\"lock_kd_enabled\":%s,"
                   "\"avg_window\":%d,\"lock_qual_window\":%d,\"lock_qual_good_ns\":%d,"
                   "\"reject_reacquire_at\":%d,\"holdover_timeout_s\":%d,\"post_holdover_settle_ms\":%d},"
        "\"hw\":{\"pps_gpio\":%d,\"pps_led_gpio\":%d,\"pps_led_on_ms\":%d,\"button_gpio\":%d,"
               "\"gnss_uart\":%d,\"gnss_baud\":%d,\"display_screens\":%d},"
        "\"net\":{\"dhcp_fallback_timeout_ms\":%d,\"slaves_max\":%d,\"slave_timeout_ms\":%d},"
        "\"mon\":{\"heap_mon_interval_ms\":%d}"
        "}",
        (int)PTP_DOMAIN, g_settings.udp ? "UDP/IPv4" : "L2",
        (int)PTP_SYNC_INTERVAL_MS, (int)PTP_ANNOUNCE_INTERVAL_MS,
        (int)ANNOUNCE_TIMEOUT_SEC, (int)BMCA_STABILITY_THRESHOLD,
        (double)SERVO_KP, (double)SERVO_KI,
        (double)SERVO_KP_SLOW, (double)SERVO_KI_SLOW, (double)SERVO_KD_SLOW,
        SERVO_KD_ENABLE ? "true" : "false",
        (int)AVG_WINDOW, (int)LOCK_QUAL_WINDOW, (int)LOCK_QUAL_GOOD_NS,
        (int)REJECT_STREAK_REACQUIRE, (int)HOLDOVER_TIMEOUT_SEC, (int)POST_HOLDOVER_SETTLE_MS,
        (int)PPS_GPIO, (int)PPS_LED_GPIO, (int)PPS_LED_ON_MS, (int)DISPLAY_BUTTON_GPIO,
        (int)GNSS_UART_NUM, (int)GNSS_UART_BAUD, (int)DISPLAY_NUM_SCREENS,
        (int)DHCP_FALLBACK_TIMEOUT_MS, (int)SLAVE_TRACK_MAX, (int)SLAVE_TIMEOUT_MS,
        (int)HEAP_MON_INTERVAL_MS);
}

/* ═════════════════════════════════════════════════════════════════════════
 * SECTION: app_main
 *
 * Brings up the OLED, records boot time, launches the button/display tasks,
 * starts Ethernet + LED + PPS, initializes the GNSS UART and the TAU1201
 * timing-mode configurator, then launches all worker tasks (they self-gate
 * on g_phc_ready for the timing core, and on g_link_up / g_l2tap_ready for
 * PTP packet I/O) and finally the web server.
 *
 * NOTE: web_server.h is included here, immediately before app_main, exactly
 * as in the original — keep this placement.
 * ═════════════════════════════════════════════════════════════════════════ */
#include "web_server.h"

void app_main(void)
{
    settings_load();
    atomic_store(&g_priority1, g_settings.priority1);
    atomic_store(&g_priority2, g_settings.priority2);
    const uint8_t l2_mac[6] = {1, 0x1b, 0x19, 0, 0, 0};
    const uint8_t udp_mac[6] = {1, 0, 0x5e, 0, 1, 0x81};
    memcpy(PTP_MCAST_MAC, g_settings.udp ? udp_mac : l2_mac, 6);
    // If your loggin is not working (nothing is being produced at serial output), look at sdkconfig.defaults to know why
    // and re-enable it, if desired
    esp_log_level_set("*", ESP_LOG_INFO);
    // esp_log_level_set("*", ESP_LOG_WARN);
    //  esp_log_level_set("PTP_SERVER", ESP_LOG_INFO);

    if (OLED_ENABLED) {
        u8g2_esp32_hal_t u8g2_esp32_hal = U8G2_ESP32_HAL_DEFAULT;
        u8g2_esp32_hal.bus.i2c.sda = PIN_SDA;
        u8g2_esp32_hal.bus.i2c.scl = PIN_SCL;
        u8g2_esp32_hal_init(u8g2_esp32_hal);

        u8g2_Setup_sh1106_i2c_128x64_noname_f(&u8g2, U8G2_R0,
                                          // u8x8_byte_sw_i2c,
                                          u8g2_esp32_i2c_byte_cb,
                                          u8g2_esp32_gpio_and_delay_cb); // init u8g2 structure

        u8x8_SetI2CAddress(&u8g2.u8x8, 0x78);
        // u8x8_SetI2CAddress(&u8g2.u8x8, 0x3C << 1);

        ESP_LOGI(TAG, "u8g2_InitDisplay");
        u8g2_InitDisplay(&u8g2); // send init sequence to the display, display is in
                             // sleep mode after this,
    } else {
        ESP_LOGI(TAG, "OLED disabled (headless mode)");
    }

    /* Record boot time for uptime display */
    g_boot_time_ms = esp_timer_get_time() / 1000;

    /* Launch button + display tasks (low priority — never block timing-critical work) */
    task_create_tracked(button_task, "btn", BUTTON_TASK_STACK, NULL, BUTTON_TASK_PRIO, NULL);
    if (OLED_ENABLED) {
        task_create_tracked(display_task, "display", DISPLAY_TASK_STACK, NULL, DISPLAY_TASK_PRIO, NULL);
    }

    /* Initialize Ethernet and capture resources before arming PPS. The raw
     * queue is static; the capture ISR no longer depends on a semaphore. */

    g_eth_up_sem = xSemaphoreCreateBinary();

    /* Serializes the shared L2TAP fd across delay_resp_task + ptp_tx_task.
     * Must exist before any l2tap_send_ptp call (the PTP tasks below). */
    g_l2tap_tx_mtx = xSemaphoreCreateMutex();

    /* DHCP-fallback machinery — created BEFORE esp_eth_start so IP_EVENT_
     * ETH_GOT_IP can never fire while g_got_ip_sem is still NULL (the
     * handler NULL-guards, but a silently dropped give would look like
     * "DHCP never answered" and push a perfectly good lease onto the
     * static fallback 30 s later). The task starts now too, so its
     * first-cycle drain runs before any link can possibly come up and a
     * genuinely early GOT_IP can't be mistaken for a stale one from a
     * previous cycle. Until link-up the task only polls g_link_up at
     * 500 ms — it touches no netif state before ethernet_init sets it. */
    g_got_ip_sem = xSemaphoreCreateBinary();
    g_link_down_sem = xSemaphoreCreateBinary();
    task_create_tracked(dhcp_fallback_task, "dhcp_fb", 3072, NULL, 2, NULL);

    /* Ethernet driver init + start. Will not block waiting for link.
     * Fatal driver/netif failures abort inside ethernet_init via
     * ESP_ERROR_CHECK; a non-OK return here means only the OPTIONAL
     * hostname derivation failed — the device remains a fully functional
     * grandmaster, it just appears under the default lwIP name (and
     * g_hostname stays empty, which every consumer already guards). */
    esp_err_t eth_init_err = ethernet_init();
    if (eth_init_err != ESP_OK)
        ESP_LOGW("MAIN",
                 "ethernet_init: hostname derivation failed (%s) — "
                 "continuing with default hostname",
                 esp_err_to_name(eth_init_err));
    ESP_ERROR_CHECK(esp_eth_start(g_eth_hndl));
    ESP_LOGI("ETH", "Ethernet started (link state will be reported on connect)");

    /* Install the hostname NOW -- after esp_eth_start() so lwIP has
     * fully wired the netif, and before the first DHCP DISCOVER so the
     * unit appears under its stable name in leases from the first
     * transaction.  The hostname persists on the netif for the whole
     * app lifetime -- surviving cable unplug/replug and DHCP restarts
     * without any per-event re-application.  Logging (success and the
     * specific CONFIG_LWIP_MAX_HOSTNAME_LEN hint on failure) is owned
     * by the component. */
    if (g_hostname[0])
        mac_hostname_apply(g_eth_netif, g_hostname);

    /* Arm capture only after Ethernet initialization. */
    pps_init();

    /* Start the LED subsystem BEFORE timing_core_bringup, so that if bring-up
     * fails it can surface LED_STATE_FAULT to a running LED task. Initial state
     * is NO_LINK (no peer yet); the servo will move it to ACQUIRING/LOCKED as it
     * disciplines to GNSS, independent of link. */
    led_start();
    led_set_state(LED_STATE_NO_LINK);
    task_create_tracked(pps_led_task, "pps_led", PPS_LED_TASK_STACK, NULL, 1, NULL);

    /* Bring up the timing core NOW — driver is started, so the PHC and L2TAP
     * can come up without waiting for a peer/link. This is the architectural
     * decoupling: GNSS disciplining begins at power-on, and PTP serving begins
     * later, whenever a link appears, finding the clock already locked.
     *
     * On failure, timing_core_bringup sets LED_STATE_FAULT and returns false;
     * g_phc_ready stays false so the timing tasks remain safely parked. We do
     * NOT abort app_main — OLED/LED/web diagnostics still run so the failure is
     * visible. */
    if (!timing_core_bringup())
    {
        ESP_LOGE("MAIN", "Timing core bring-up FAILED — clock will not discipline");
    }

    /*
     * NOTE: Promiscuous mode REMOVED.
     *
     * The original code enabled promiscuous mode to debug Linux interop.
     * For normal operation, the EMAC accepts:
     *   - Frames addressed to its unicast MAC (e.g., DHCP responses)
     *   - Frames to known multicast groups (PTP MCAST 01:1B:19:00:00:00 is
     *     accepted via the multicast filter set up by L2TAP)
     *   - Broadcasts (DHCP, ARP)
     *
     * Disabling promiscuous mode roughly halves RX load on a busy network
     * and substantially reduces pressure on the EMAC RX descriptor pool —
     * which was the cause of the "no mem for receive buffer" errors after
     * extended uptime.
     *
     * If you ever need to re-enable for debugging, uncomment:
     *
     *   bool promisc = true;
     *   esp_eth_ioctl(g_eth_hndl, ETH_CMD_S_PROMISCUOUS, &promisc);
     *   g_promiscuous = true;
     *   ESP_LOGI("ETH", "Promiscuous mode: ON");
     */

    /* GNSS UART can come up immediately — independent of network */
    gnss_uart_init();
    uart_flush(GNSS_UART_NUM);

    /* Kick off the TAU1201 timing-mode configurator. Runs as its own task,
     * shares the GNSS UART RX stream via allystar_timing_feed_data() which is
     * called from gnss_task. Fails are reported via the callback and the
     * OLED auto-jumps to screen 5. */
    initialize_allystar_timing_service(timing_config_error_cb);

    /* (DHCP-fallback semaphores + task were created earlier, before
     * esp_eth_start — see the ordering comment there.) */

    /* Launch all tasks now. They self-gate on g_phc_ready (timing core:
     * servo, pps) and on g_link_up / g_l2tap_ready (PTP packet I/O). */

    /* Delay_Resp producer/consumer: create the queue and worker BEFORE the RX
     * task, so enqueue_delay_req always has a valid queue. Worker priority 6
     * sits below the RX receive loop (7) and at/above the Sync/Announce TX
     * task (5), so receiving and Sync cadence both win over Delay_Resp under
     * flood. */
    g_delay_resp_q = xQueueCreate(DELAY_RESP_Q_DEPTH, sizeof(delay_resp_job_t));
    task_create_tracked(delay_resp_task, "dresp", 4096, NULL, 6, NULL);

    task_create_tracked(ptp_rx_task, "ptp_rx", 8192, NULL, 7, NULL);
    task_create_tracked(ptp_tx_task, "ptp_tx", 8192, NULL, 5, NULL);

    /* Role-change logging, off the receive hot path — see bmca_set_role /
     * bmca_log_task. Low priority: it only drains a ring buffer every
     * 500 ms, never anything time-critical.
     *
     * 4096 bytes, not the 2048 the original instrumentation plan called for:
     * bench-tested on real hardware, a genuine role change (a second PTP
     * master on the LAN) triggers the event log's ESP_LOGI call — 8 args
     * incl. %lld/%s/%02X — and newlib's vfprintf on this toolchain needs
     * more headroom than that. Confirmed by a hardware stack-guard fault
     * (Core panic, "Stack protection fault") inside
     * xQueueTakeMutexRecursive/vfprintf with the 2048-byte size. Matches
     * every other task in this file that logs multi-argument lines
     * (heap_mon/dhcp_fb=3072, wdt=4096) — only the trivial single-%d
     * loggers (led, btn) get away with 2048. */
    task_create_tracked(bmca_log_task, "bmca_log", 4096, NULL, 1, NULL);

    task_create_tracked(gnss_task, "gnss", 6144, NULL, 5, NULL);
    task_create_tracked(gnss_signal_task, "gnss_sig", 3072, NULL, 1, NULL);
    task_create_tracked(servo_task, "servo", 6144, NULL, 6, &servo_task_handle);
    task_create_tracked(pps_task, "pps_task", 4096, NULL, 7, NULL);

    task_create_tracked(heap_monitor_task, "heap_mon", 3072, NULL, 1, NULL);

    task_create_tracked(watchdog_task, "wdt", 4096, NULL, 1, NULL);

    /* This task ("main") and the httpd task started below never go through
     * task_create_tracked — register their stack sizes directly so the
     * dashboard's task table doesn't show them with a null stack. */
    task_reg_add("main", CONFIG_ESP_MAIN_TASK_STACK_SIZE);

    task_create_tracked(frequency_save_task, "freq_save", 4096, NULL, 1, NULL);

    ESP_LOGI("MAIN", "All tasks launched. Waiting for Ethernet link...");

    /* Boot-time facts (flash size/mode, heap capability totals, CPU MHz) and
     * the derived "config" JSON fragment: both are constant for the life of
     * the process, so collect/format them once here, before the httpd task
     * (which reads them on every /api/status request) starts. */
    boot_facts_collect();
    config_json_build();

    /* Optional: also kick off DHCP-fallback watcher so it runs in background
     * once link comes up. The IP event handler already handles this. */
    web_server_start();
}
