/**
 * @file    uwb_twr.h
 * @brief   DS-TWR (Double-Sided Two-Way Ranging) state machine interface.
 *
 * Provides the tag (initiator) and anchor (responder) finite state machines
 * that drive the ranging exchange: Poll -> Response -> Final -> Report.
 *
 * Tag responsibilities:
 *   - Initiate ranging with each anchor in round-robin order
 *   - Compute distance from the six collected timestamps
 *   - Output NMEA-style $DIST sentences over USART2
 *
 * Anchor responsibilities:
 *   - Listen for Poll or Final frames
 *   - Respond with timed Response and timestamp-carrying Report frames
 *
 * All state machines are strictly non-blocking and driven from the main loop
 * via the _process() entry points and from the IRQ dispatch via the _rx_handler()
 * and _tx_done_handler() callbacks.
 */

#ifndef UWB_TWR_H
#define UWB_TWR_H

#include "../../shared/shared_config.h"
#include "uwb_protocol.h"

/* ==========================================================================
 * Tag states
 * ========================================================================== */

typedef enum {
    TWR_IDLE,           /**< Ready to start next anchor exchange              */
    TWR_SEND_POLL,      /**< Send Poll frame to current anchor               */
    TWR_WAIT_RESP,      /**< Waiting for Response from anchor                */
    TWR_SEND_FINAL,     /**< Send Final frame with accumulated timestamps    */
    TWR_WAIT_REPORT,    /**< Waiting for Report (anchor's timestamps)        */
    TWR_COMPUTE,        /**< Compute distance and output $DIST               */
    TWR_TIMEOUT,        /**< Exchange timed out, output zero distance        */
} twr_tag_state_t;

/* ==========================================================================
 * Anchor states
 * ========================================================================== */

typedef enum {
    ANC_RX_WAIT,        /**< RX enabled, waiting for Poll or Final           */
    ANC_SEND_RESP,      /**< Send Response frame (delayed TX)                */
    ANC_SEND_REPORT,    /**< Send Report frame with 3 timestamps             */
} twr_anchor_state_t;

/* ==========================================================================
 * Ranging result
 * ========================================================================== */

typedef struct {
    uint8_t  anchor_id;     /**< Anchor index (1..ANCHOR_COUNT)                */
    float    distance_m;    /**< Computed distance in metres, -1.0 on error    */
    bool     valid;         /**< true if the measurement is trustworthy        */
    uint32_t timestamp_ms;  /**< HAL_GetTick() when the result was computed    */
} ranging_result_t;

/* ==========================================================================
 * Tag API
 * ========================================================================== */

/**
 * @brief  One-time initialisation (PAN-ID, short address, initial state).
 * @param  tag_addr  16-bit short address to assign to the tag radio.
 */
void tag_twr_init(uint16_t tag_addr);

/** Main-loop tick: advance the tag state machine. */
void tag_twr_process(void);

/**
 * @brief  Handle a received frame for the tag.
 * @param  rx_buf  Received frame buffer.
 * @param  rx_len  Received frame length in bytes.
 * @return true if the frame was consumed by the TWR FSM, false otherwise.
 */
bool tag_twr_rx_handler(const uint8_t *rx_buf, uint16_t rx_len);

/** Handle TX-complete event for the tag (save timestamp, advance state). */
void tag_twr_tx_done_handler(void);

/* ==========================================================================
 * Anchor API
 * ========================================================================== */

/**
 * @brief  One-time initialisation.
 * @param  anchor_id  Unique anchor identifier (1..ANCHOR_COUNT).
 *                    Used to derive the short address via ANCHOR_ADDR().
 */
void anchor_twr_init(uint8_t anchor_id);

/** Main-loop tick: advance the anchor state machine. */
void anchor_twr_process(void);

/**
 * @brief  Handle a received frame for the anchor.
 * @return true if the frame was consumed by the TWR FSM.
 */
bool anchor_twr_rx_handler(const uint8_t *rx_buf, uint16_t rx_len);

/** Handle TX-complete event for the anchor. */
void anchor_twr_tx_done_handler(void);

/** Notify the tag FSM of an RX error/timeout — triggers recovery. */
void tag_twr_error_handler(void);

/** Notify the anchor FSM of an RX error/timeout — triggers recovery. */
void anchor_twr_error_handler(void);

/**
 * @brief  Re-arm RX after a frame was rejected by the protocol layer.
 *
 * This is critical because the DW3000 driver ISR does NOT automatically
 * re-enable the receiver. Once a frame arrives (even if rejected), RX
 * stops.  Call this from uwb_cb_rx_ok() when the TWR handler returns false
 * and from uwb_cb_rx_error() to keep the receiver alive.
 *
 * @return true if RX was re-armed, false if not in an RX-wait state or
 *         the software deadline has expired.
 */
bool tag_twr_rearm_rx(void);
bool anchor_twr_rearm_rx(void);

/* ==========================================================================
 * Range callback — TAG only. Invoked on each ranging event.
 * ========================================================================== */

typedef void (*tag_range_callback_t)(
    uint8_t anchor_id, float distance_m, uint32_t timestamp_ms, bool valid, void *context);

void tag_twr_set_range_callback(tag_range_callback_t cb, void *context);

/* ==========================================================================
 * Shared distance computation
 * ========================================================================== */

/**
 * @brief  Compute the DS-TWR distance from six timestamps.
 *
 * Uses the symmetric double-sided two-way ranging formula:
 *
 *   ToF = (Ra * Rb - Da * Db) / (Ra + Rb + Da + Db)
 *
 * where:
 *   Ra = resp_rx - poll_tx    (tag round 1)
 *   Rb = final_rx - resp_tx   (anchor round 2)
 *   Da = final_tx - resp_rx   (tag round 2)
 *   Db = resp_tx - poll_rx    (anchor round 1)
 *
 * @param  poll_tx   Tag Poll-TX timestamp (DWT units).
 * @param  resp_rx   Tag Response-RX timestamp (DWT units).
 * @param  final_tx  Tag Final-TX timestamp (DWT units).
 * @param  poll_rx   Anchor Poll-RX timestamp (DWT units).
 * @param  resp_tx   Anchor Response-TX timestamp (DWT units).
 * @param  final_rx  Anchor Final-RX timestamp (DWT units).
 * @return Distance in metres, or -1.0f on computation error.
 */
float twr_compute_distance(uint32_t poll_tx, uint32_t resp_rx, uint32_t final_tx,
                            uint32_t poll_rx, uint32_t resp_tx, uint32_t final_rx);

#endif /* UWB_TWR_H */
