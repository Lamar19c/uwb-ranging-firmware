/**
 * positioning.c — UWB positioning (EKF + NMEA generation)
 *
 * Receives distance samples via positioning_on_range() (called from the
 * TAG range callback), stores them, and periodically feeds the EKF.
 * NMEA output is generated at NMEA_RATE_HZ on USART1 (PA9).
 */
#include "positioning.h"
#include "uwb_ekf.h"
#include "uwb_nmea.h"
#include "position_config.h"
#include "nmea_uart.h"
#include <stddef.h>   /* NULL */
#include <string.h>   /* memset */

/* Anchor state */
static anchor_state_t anchors;

/* EKF instance */
static struct UWB_EKF ekf;

/* NMEA generator */
static struct NMEA_Generator nmea;

/* Last NMEA output tick */
static uint32_t last_nmea_ms = 0;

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
    last_nmea_ms = 0;
}

/* ==========================================================================
 * Range callback entry point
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

    /* Reject out-of-range distances */
    if (valid && distance_m <= 0.0f) valid = false;
    if (valid && distance_m >= 50.0f) valid = false;

    anchors.distances[idx]      = valid ? distance_m : 0.0f;
    anchors.last_update_ms[idx] = timestamp_ms;
    anchors.valid[idx]          = valid;
    anchors.fresh[idx]          = true;
}

/* ==========================================================================
 * Periodic processing
 * ========================================================================== */

static int collect_online(float *dists, uint32_t *times, uint32_t now_ms)
{
    int online = 0;
    for (int i = 0; i < ANCHOR_COUNT; i++) {
        if (anchors.fresh[i] && anchors.valid[i]) {
            uint32_t elapsed = (uint32_t)(now_ms - anchors.last_update_ms[i]);
            if (elapsed < DIST_TIMEOUT_MS) {
                dists[i] = anchors.distances[i];
                times[i] = anchors.last_update_ms[i];
                online++;
                anchors.fresh[i] = false;
            } else {
                anchors.valid[i] = false;
                anchors.fresh[i] = false;
            }
        } else if (anchors.valid[i]) {
            uint32_t elapsed = (uint32_t)(now_ms - anchors.last_update_ms[i]);
            if (elapsed >= DIST_TIMEOUT_MS) {
                anchors.valid[i] = false;
                anchors.distances[i] = 0.0f;
            }
        }
    }
    return online;
}

void positioning_process(uint32_t now_ms)
{
    float    dists[ANCHOR_COUNT];
    uint32_t times[ANCHOR_COUNT];
    memset(dists, 0, sizeof(dists));
    memset(times, 0, sizeof(times));

    int online = collect_online(dists, times, now_ms);

    /* Feed EKF if enough anchors */
    if (online >= MIN_ONLINE_ANCHORS_FOR_FIX) {
        (void)uwb_ekf_step(&ekf, dists, times, now_ms);
    }

    /* Generate NMEA at configured rate — use wrap-safe elapsed */
    if ((uint32_t)(now_ms - last_nmea_ms) >= (uint32_t)(1000u / (uint32_t)NMEA_RATE_HZ)) {
        last_nmea_ms = now_ms;

        float x, y, z, vx, vy, vz;
        uwb_ekf_get(&ekf, now_ms, &x, &y, &z, &vx, &vy, &vz);

        int fix_ok, sats; float hdop;
        uwb_ekf_health(&ekf, now_ms, &fix_ok, &sats, &hdop);

        /* Velocity smoothing */
        static float vx_smooth = 0.0f, vy_smooth = 0.0f;
        vx_smooth = VEL_ALPHA * vx + (1.0f - VEL_ALPHA) * vx_smooth;
        vy_smooth = VEL_ALPHA * vy + (1.0f - VEL_ALPHA) * vy_smooth;

        nmea_gen_generate(&nmea, x, y, z, vx_smooth, vy_smooth,
                          GPS_ORIGIN_LAT, GPS_ORIGIN_LON, GPS_ORIGIN_ALT,
                          now_ms / 1000, fix_ok, sats, hdop);

        nmea_uart_send(nmea_gen_ggpa(&nmea));
        nmea_uart_send(nmea_gen_rmc(&nmea));
        nmea_uart_send(nmea_gen_vtg(&nmea));
        nmea_uart_send(nmea_gen_gsa(&nmea));
    }
}
