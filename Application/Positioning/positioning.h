/**
 * positioning.h — UWB positioning state machine (EKF + NMEA)
 *
 * Receives per-anchor ranging events via tag_range_callback_t,
 * feeds them to an EKF, and periodically generates NMEA sentences
 * for the flight controller on USART1 (PA9).
 */
#ifndef POSITIONING_H
#define POSITIONING_H

#include <stdint.h>
#include <stdbool.h>

/* Forward declarations for anchor measurement bookkeeping. */
struct UWB_EKF;
struct NMEA_Generator;

typedef struct {
    float    distances[4];        /* latest distance per anchor (0=invalid) */
    uint32_t last_update_ms[4];   /* tick when each anchor was last updated */
    bool     has_sample[4];       /* ever received at least one sample */
    bool     pending[4];          /* new sample not yet fed to EKF */
    bool     valid[4];            /* current sample is range-valid */
} anchor_state_t;

void positioning_init(void);
void positioning_process(uint32_t now_ms);

/* Internal — exposed for tests */
void positioning_on_range(uint8_t anchor_id, float distance_m,
                           uint32_t timestamp_ms, bool valid);

#endif /* POSITIONING_H */
