/**
 * positioning.c — UWB positioning (EKF + NMEA generation)
 *
 * Data flow:
 *   range callback → anchor bookkeeping (online/pending) →
 *   periodic process → EKF step (≥3 pending) → NMEA output (5 Hz)
 */
#include "positioning.h"
#include "uwb_ekf.h"
#include "uwb_nmea.h"
#include "position_config.h"
#include "nmea_uart.h"
#include <math.h>     /* sinf, cosf */
#include <stddef.h>
#include <string.h>

static anchor_state_t anchors;
static struct UWB_EKF ekf;
static struct NMEA_Generator nmea;
static uint32_t last_nmea_ms = 0;

/* Pre-computed heading rotation */
static float heading_sin = 0.0f;
static float heading_cos = 1.0f;

/* ==========================================================================
 * Initialisation
 * ========================================================================== */

void positioning_init(void)
{
    memset(&anchors, 0, sizeof(anchors));
    uwb_ekf_init(&ekf, ANCHOR_POSITIONS, ANCHOR_COUNT);
    uwb_ekf_set_fixed_z(&ekf, DEFAULT_HEIGHT);
    nmea_gen_init(&nmea);
    nmea_uart_init();

    float rad = HEADING_OFFSET_DEG * DEG_TO_RAD;
    heading_sin = sinf(rad);
    heading_cos = cosf(rad);

    last_nmea_ms = 0;
}

/* ==========================================================================
 * Range callback — O(1) store only, must not block
 * ========================================================================== */

void positioning_on_range(uint8_t anchor_id, float distance_m,
                           uint32_t timestamp_ms, bool valid)
{
    if (anchor_id < 1 || anchor_id > ANCHOR_COUNT) return;
    uint8_t idx = anchor_id - 1;

    /* Reject NaN/Inf */
    if (distance_m != distance_m || (distance_m * 0.0f) != 0.0f) {
        valid = false;
    }
    if (valid && distance_m <= 0.0f) valid = false;
    if (valid && distance_m >= 50.0f) valid = false;

    anchors.distances[idx]      = valid ? distance_m : 0.0f;
    anchors.last_update_ms[idx] = timestamp_ms;
    anchors.valid[idx]          = valid;
    anchors.pending[idx]        = true;
    anchors.has_sample[idx]     = true;
}

/* ==========================================================================
 * Periodic processing — separate online count from pending feed
 * ========================================================================== */

static int count_online(uint32_t now_ms)
{
    int online = 0;
    for (int i = 0; i < ANCHOR_COUNT; i++) {
        if (anchors.has_sample[i]) {
            uint32_t elapsed = (uint32_t)(now_ms - anchors.last_update_ms[i]);
            if (elapsed < DIST_TIMEOUT_MS) {
                online++;
            } else {
                /* Expired: clear everything so EKF won't see stale data */
                anchors.valid[i]    = false;
                anchors.pending[i]  = false;
                anchors.has_sample[i] = false;
                anchors.distances[i] = 0.0f;
            }
        }
    }
    return online;
}

static int feed_pending_to_ekf(float *dists, uint32_t *times, uint32_t now_ms)
{
    int fed = 0;
    for (int i = 0; i < ANCHOR_COUNT; i++) {
        if (anchors.pending[i] && anchors.valid[i]) {
            uint32_t elapsed = (uint32_t)(now_ms - anchors.last_update_ms[i]);
            if (elapsed < DIST_TIMEOUT_MS) {
                dists[i] = anchors.distances[i];
                times[i] = anchors.last_update_ms[i];
                anchors.pending[i] = false;  /* consumed */
                fed++;
            } else {
                anchors.valid[i]    = false;
                anchors.pending[i]  = false;
                anchors.distances[i] = 0.0f;
            }
        } else if (anchors.pending[i] && !anchors.valid[i]) {
            /* Invalid sample — consume it so EKF sees the invalidation */
            anchors.pending[i] = false;
        }
    }
    return fed;
}

void positioning_process(uint32_t now_ms)
{
    float    dists[ANCHOR_COUNT];
    uint32_t times[ANCHOR_COUNT];
    memset(dists, 0, sizeof(dists));
    memset(times, 0, sizeof(times));

    int online = count_online(now_ms);
    int fed    = feed_pending_to_ekf(dists, times, now_ms);

    /* Feed EKF if we have pending new measurements AND ≥3 online anchors */
    if (fed > 0 && online >= MIN_ONLINE_ANCHORS_FOR_FIX) {
        (void)uwb_ekf_step(&ekf, dists, times, now_ms);
    }

    /* Generate NMEA at configured rate */
    if ((uint32_t)(now_ms - last_nmea_ms) >= (uint32_t)(1000u / (uint32_t)NMEA_RATE_HZ)) {
        last_nmea_ms = now_ms;

        float x, y, z, vx, vy, vz;
        uwb_ekf_get(&ekf, now_ms, &x, &y, &z, &vx, &vy, &vz);

        /* Apply heading rotation */
        float x_rot = x * heading_cos - y * heading_sin;
        float y_rot = x * heading_sin + y * heading_cos;
        float vx_rot = vx * heading_cos - vy * heading_sin;
        float vy_rot = vx * heading_sin + vy * heading_cos;

        /* Velocity smoothing */
        static float vx_smooth = 0.0f, vy_smooth = 0.0f;
        vx_smooth = VEL_ALPHA * vx_rot + (1.0f - VEL_ALPHA) * vx_smooth;
        vy_smooth = VEL_ALPHA * vy_rot + (1.0f - VEL_ALPHA) * vy_smooth;

        int fix_ok, sats; float hdop;
        uwb_ekf_health(&ekf, now_ms, &fix_ok, &sats, &hdop);

        nmea_gen_generate(&nmea, x_rot, y_rot, z, vx_smooth, vy_smooth,
                          GPS_ORIGIN_LAT, GPS_ORIGIN_LON, GPS_ORIGIN_ALT,
                          now_ms / 1000, fix_ok, sats, hdop);

        /* DMA chain: GGA -> RMC -> VTG -> GSA */
        nmea_uart_send_all(nmea_gen_ggpa(&nmea),
                           nmea_gen_rmc(&nmea),
                           nmea_gen_vtg(&nmea),
                           nmea_gen_gsa(&nmea));
    }
}
