/**
 * @file    uwb_twr.c
 * @brief   DS-TWR ranging state machines (tag + anchor) and distance formula.
 *
 * Implements non-blocking finite-state machines that drive the ranging
 * exchange between a tag (initiator) and up to 4 anchors (responders).
 *
 * Tag flow:  IDLE -> SEND_POLL -> WAIT_RESP -> SEND_FINAL -> WAIT_REPORT
 *           -> COMPUTE -> IDLE (next anchor) ...
 *
 * Anchor flow:  RX_WAIT -> SEND_RESP -> RX_WAIT -> SEND_REPORT -> RX_WAIT ...
 *
 * All timing is derived from dw3000_port_tick_ms() (wraps HAL_GetTick).
 * No HAL_Delay() calls are used in state transitions — the machines are
 * fully poll-driven.
 */

#include "uwb_twr.h"
#include "deca_device_api.h"
#include "dw3000_port.h"
#include "../../Application/led_manager.h"

#ifdef ANCHOR_MODE
#include "../../anchor/anchor_config.h"
#endif

#include <stdio.h>
#include <string.h>

/* ==========================================================================
 * Local constants
 * ========================================================================== */

/** Microseconds-to-DWT-time conversion factor at 499.2 MHz x 128. */
#ifndef UUS_TO_DWT_TIME
#define UUS_TO_DWT_TIME  63840u
#endif

/** Anchor RX watchdog: force TRX-off + re-enable RX after this many ms. */
#define ANC_RX_WATCHDOG_MS    100u

/** Tag report-wait timeout (matches per-anchor deadline). */
#define TAG_REPORT_TIMEOUT_MS  ((uint32_t)PER_ANCHOR_DEADLINE_MS)

/** Tag response-wait timeout. */
#define TAG_RESP_TIMEOUT_MS    ((uint32_t)PER_ANCHOR_DEADLINE_MS)

/* ==========================================================================
 * Local helper — build a frame addressed to a specific 16-bit short addr
 * ========================================================================== */

/**
 * @brief  Build a minimal 12-byte frame with a configurable destination
 *         short address (instead of the hard-coded "WAVE" broadcast).
 *
 * The destination short address occupies bytes 5-6 (little-endian).
 * Bytes 7-8 are zero-padded.
 */
static uint8_t build_addressed_frame(uint8_t *buf, uint8_t seq, uint8_t func,
                                     uint16_t dst_addr)
{
    buf[0]  = 0x41;                            /* FC byte 0                    */
    buf[1]  = 0x88;                            /* FC byte 1                    */
    buf[2]  = seq;                             /* Sequence number              */
    buf[3]  = 0xCA;                            /* PAN ID low                   */
    buf[4]  = 0xDE;                            /* PAN ID high                  */
    buf[5]  = (uint8_t)(dst_addr & 0xFF);      /* Destination short addr low   */
    buf[6]  = (uint8_t)((dst_addr >> 8) & 0xFF); /* Destination short addr high */
    buf[7]  = 0;                               /* Padding                      */
    buf[8]  = 0;                               /* Padding                      */
    buf[9]  = func;                            /* Function code                */
    buf[10] = 0;                               /* Reserved                     */
    buf[11] = 0;                               /* Reserved                     */

    return FRAME_LEN_MIN;
}

/* ==========================================================================
 * Local helper — frame validation (lenient destination check)
 * ========================================================================== */

/**
 * @brief  Validate a received frame without checking destination bytes.
 *
 * uwb_frame_check() hard-codes 'W','A','V','E' as the expected destination
 * which prevents per-anchor addressing.  This local variant only checks
 * FC bytes, PAN-ID, and the function code.
 */
static bool validate_frame(const uint8_t *buf, uint16_t len, uint8_t expected_func)
{
    if (len < FRAME_LEN_MIN)      return false;
    if (buf[0] != 0x41)           return false;
    if (buf[1] != 0x88)           return false;
    if (buf[3] != 0xCA)           return false;
    if (buf[4] != 0xDE)           return false;
    if (buf[9] != expected_func)  return false;

    return true;
}

/* ==========================================================================
 * Shared — DS-TWR distance computation
 * ========================================================================== */

float twr_compute_distance(uint32_t poll_tx, uint32_t resp_rx, uint32_t final_tx,
                            uint32_t poll_rx, uint32_t resp_tx, uint32_t final_rx)
{
    int64_t Ra = (int64_t)resp_rx - (int64_t)poll_tx;
    int64_t Rb = (int64_t)final_rx - (int64_t)resp_tx;
    int64_t Da = (int64_t)final_tx - (int64_t)resp_rx;
    int64_t Db = (int64_t)resp_tx - (int64_t)poll_rx;
    int64_t denom = Ra + Rb + Da + Db;

    if (denom == 0) {
        return -1.0f;
    }

    int64_t tof_dtu = (Ra * Rb - Da * Db) / denom;

    /*
     * Convert time-of-flight in DWT time units to seconds, then metres.
     * DWT time unit ≈ 15.65 ps at 499.2 MHz x 128 clock.
     */
    double tof_s = (double)tof_dtu * 15.65e-12;
    return (float)(tof_s * 299792458.0);
}

/* ==========================================================================
 * TAG STATE MACHINE
 * ========================================================================== */

/** Anchor index being ranged (0-based, 0..ANCHOR_COUNT-1). */
static uint8_t  tag_curr_anchor = 0;

/** Current tag state. */
static twr_tag_state_t tag_state = TWR_IDLE;

/** Previous state — used to detect state entry in the process function. */
static twr_tag_state_t tag_last_state = TWR_IDLE;

/** Rolling sequence number for transmitted frames. */
static uint8_t  tag_seq = 0;

/* ---- Timestamps collected during the exchange (tag side) ---- */
static uint32_t tag_poll_tx_ts  = 0;
static uint32_t tag_resp_rx_ts  = 0;
static uint32_t tag_final_tx_ts = 0;

/* ---- Predicted Final-TX time (packed into the Final frame) ---- */
static uint32_t tag_final_tx_predicted = 0;

/* ---- Timestamps received from the anchor in the Report frame ---- */
static uint32_t tag_poll_rx_ts  = 0;
static uint32_t tag_resp_tx_ts  = 0;
static uint32_t tag_final_rx_ts = 0;

/* ---- Software timeout tracking ---- */
static uint32_t tag_timeout_start_ms = 0;

/* ---- Flag: RX has been enabled for the current wait state ---- */
static bool     tag_rx_enabled = false;

/* ==========================================================================
 * Tag — initialisation
 * ========================================================================== */

void tag_twr_init(void)
{
    dwt_setpanid(0xDECA);
    dwt_setaddress16(TAG_SHORT_ADDR);
    dwt_enableframefilter(DWT_FF_DATA_EN);
    dwt_setrxtimeout(RX_TIMEOUT_UUS);

    tag_curr_anchor = 0;
    tag_state       = TWR_IDLE;
    tag_last_state  = TWR_TIMEOUT;  /* force re-entry on 1st process call */
    tag_seq         = 0;
    tag_rx_enabled  = false;
}

/* ==========================================================================
 * Tag — process (called from main loop each iteration)
 * ========================================================================== */

void tag_twr_process(void)
{
    /* ---- Detect state entry (first call after a transition) ---- */
    bool state_changed = (tag_state != tag_last_state);
    tag_last_state = tag_state;

    if (state_changed) {
        tag_rx_enabled = false;  /* entry actions re-enable if needed */

        switch (tag_state) {

        case TWR_IDLE:
            /*
             * Range the current anchor, then advance the index for the
             * next exchange.  tag_curr_anchor is 0-based; ANCHOR_ADDR is
             * 1-based, so we add 1.
             */
            tag_state = TWR_SEND_POLL;
            tag_last_state = TWR_SEND_POLL;  /* prevents re-entry next call */
            {
                uint8_t  tx_buf[FRAME_LEN_MIN];
                uint16_t dst = ANCHOR_ADDR(tag_curr_anchor + 1);
                uint8_t  len = build_addressed_frame(tx_buf, tag_seq++, FC_POLL, dst);

                dwt_writetxdata(len, tx_buf, 0);
                dwt_writetxfctrl(len, 0, false);
                if (dwt_starttx(DWT_START_TX_IMMEDIATE) != 0) {
                    tag_twr_error_handler();
                }

                led_flash(LED_UWB, 1, 50);
            }
            break;

        case TWR_SEND_POLL:
            /* Entry action handled via TWR_IDLE fall-through above.
             * If we reach here as a clean transition (e.g. from elsewhere),
             * send the poll frame. */
            {
                uint8_t  tx_buf[FRAME_LEN_MIN];
                uint16_t dst = ANCHOR_ADDR(tag_curr_anchor + 1);
                uint8_t  len = build_addressed_frame(tx_buf, tag_seq++, FC_POLL, dst);

                dwt_writetxdata(len, tx_buf, 0);
                dwt_writetxfctrl(len, 0, false);
                if (dwt_starttx(DWT_START_TX_IMMEDIATE) != 0) {
                    tag_twr_error_handler();
                }

                led_flash(LED_UWB, 1, 50);
            }
            break;

        case TWR_WAIT_RESP:
            /* Enable RX and start the deadline timer. */
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
            tag_timeout_start_ms = dw3000_port_tick_ms();
            tag_rx_enabled = true;
            break;

        case TWR_SEND_FINAL:
            {
                /*
                 * Build Final frame with:
                 *   - poll_tx_ts  (offset 10)
                 *   - resp_rx_ts  (offset 14)
                 *   - predicted final_tx_ts (offset 18)
                 *
                 * Predicted final TX time = resp_rx_ts + delay.
                 */
                uint32_t delay_dtu = (uint32_t)RESP_RX_TO_FINAL_TX_DLY_UUS * UUS_TO_DWT_TIME;
                tag_final_tx_predicted = tag_resp_rx_ts + delay_dtu;

                uint8_t  tx_buf[FRAME_LEN_FULL];
                uint16_t dst = ANCHOR_ADDR(tag_curr_anchor + 1);
                (void)build_addressed_frame(tx_buf, tag_seq++, FC_FINAL, dst);

                uwb_pack_ts(tx_buf, TS_POLL_TX_IDX,  tag_poll_tx_ts);
                uwb_pack_ts(tx_buf, TS_RESP_RX_IDX,  tag_resp_rx_ts);
                uwb_pack_ts(tx_buf, TS_FINAL_TX_IDX, tag_final_tx_predicted);

                dwt_writetxdata(FRAME_LEN_FULL, tx_buf, 0);
                dwt_writetxfctrl(FRAME_LEN_FULL, 0, false);

                dwt_setdelayedtrxtime(tag_final_tx_predicted);
                if (dwt_starttx(DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED) != 0) {
                    tag_twr_error_handler();
                }

                led_flash(LED_UWB, 1, 50);
            }
            break;

        case TWR_WAIT_REPORT:
            /* RX should already be enabled from TX-done handler;
             * if not (unexpected path), enable it now. */
            if (!tag_rx_enabled) {
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
                tag_rx_enabled = true;
            }
            tag_timeout_start_ms = dw3000_port_tick_ms();
            break;

        case TWR_COMPUTE:
            {
                /* tag_curr_anchor still points to the anchor we just ranged */
                uint8_t anchor_num = tag_curr_anchor + 1;
                float dist = twr_compute_distance(
                    tag_poll_tx_ts,  tag_resp_rx_ts, tag_final_tx_ts,
                    tag_poll_rx_ts,  tag_resp_tx_ts, tag_final_rx_ts);

                printf("$DIST,M1,S%d,%.2f\r\n", anchor_num, (dist >= 0.0f) ? dist : 0.0f);

                led_flash(LED_UWB, 1, 50);

                /* Advance to next anchor, wrapping around */
                tag_curr_anchor++;
                if (tag_curr_anchor >= ANCHOR_COUNT) {
                    tag_curr_anchor = 0;
                    led_flash(LED_FIX, 1, 200);
                }

                tag_state = TWR_IDLE;
                tag_last_state = TWR_COMPUTE;
            }
            break;

        case TWR_TIMEOUT:
            {
                uint8_t anchor_num = tag_curr_anchor + 1;
                printf("$DIST,M1,S%d,0.00\r\n", anchor_num);

                dwt_forcetrxoff();

                /* Advance to next anchor */
                tag_curr_anchor++;
                if (tag_curr_anchor >= ANCHOR_COUNT) {
                    tag_curr_anchor = 0;
                    led_flash(LED_FIX, 1, 200);
                }

                tag_state = TWR_IDLE;
                tag_last_state = TWR_TIMEOUT;
            }
            break;

        default:
            break;
        }
    } /* end state_changed */

    /* ---- During-state actions (run every process call) ---- */
    switch (tag_state) {

    case TWR_WAIT_RESP:
        if (dw3000_port_tick_ms() - tag_timeout_start_ms >= TAG_RESP_TIMEOUT_MS) {
            tag_state = TWR_TIMEOUT;
            tag_last_state = TWR_WAIT_RESP;  /* force re-entry */
        }
        break;

    case TWR_WAIT_REPORT:
        if (dw3000_port_tick_ms() - tag_timeout_start_ms >= TAG_REPORT_TIMEOUT_MS) {
            tag_state = TWR_TIMEOUT;
            tag_last_state = TWR_WAIT_REPORT;  /* force re-entry */
        }
        break;

    default:
        /* No during-action for other states. */
        break;
    }
}

/* ==========================================================================
 * Tag — RX handler (called from uwb_radio_process_irq on RX-good)
 * ========================================================================== */

bool tag_twr_rx_handler(const uint8_t *rx_buf, uint16_t rx_len)
{
    if (!rx_buf || rx_len < FRAME_LEN_MIN) return false;
    uint8_t func = rx_buf[9];

    switch (tag_state) {

    case TWR_WAIT_RESP:
        if (!validate_frame(rx_buf, rx_len, FC_RESP)) {
            return false;
        }
        /* Save Response-RX timestamp */
        tag_resp_rx_ts = dwt_readrxtimestamplo32();
        tag_state      = TWR_SEND_FINAL;
        tag_last_state  = TWR_WAIT_RESP;  /* force re-entry */
        return true;

    case TWR_WAIT_REPORT:
        if (!validate_frame(rx_buf, rx_len, FC_REPORT)) {
            return false;
        }
        if (rx_len < FRAME_LEN_FULL) {
            return false;
        }
        /* Unpack anchor's 3 timestamps from Report frame */
        tag_poll_rx_ts  = uwb_unpack_ts(rx_buf, TS_POLL_RX_IDX);
        tag_resp_tx_ts  = uwb_unpack_ts(rx_buf, TS_RESP_TX_IDX);
        tag_final_rx_ts = uwb_unpack_ts(rx_buf, TS_FINAL_RX_IDX);

        tag_state      = TWR_COMPUTE;
        tag_last_state = TWR_WAIT_REPORT;  /* force re-entry */
        return true;

    default:
        /* Frame not expected in this state. */
        return false;
    }
}

/* ==========================================================================
 * Tag — TX-done handler (called from uwb_radio_process_irq on TX-complete)
 * ========================================================================== */

void tag_twr_tx_done_handler(void)
{
    switch (tag_state) {

    case TWR_SEND_POLL:
        tag_poll_tx_ts = dwt_readtxtimestamplo32();
        tag_state      = TWR_WAIT_RESP;
        tag_last_state = TWR_SEND_POLL;  /* force re-entry */
        break;

    case TWR_SEND_FINAL:
        tag_final_tx_ts = dwt_readtxtimestamplo32();
        /*
         * After sending Final, the tag needs to receive the Report.
         * If DWT_RESPONSE_EXPECTED was used, the RX is already on.
         * Otherwise, the process entry for WAIT_REPORT will enable it.
         */
        tag_rx_enabled = false;  /* let process entry do it */
        tag_state      = TWR_WAIT_REPORT;
        tag_last_state = TWR_SEND_FINAL;  /* force re-entry */
        break;

    default:
        /* TX-done in unexpected state — ignore. */
        break;
    }
}

/* ==========================================================================
 * ANCHOR STATE MACHINE
 * ========================================================================== */

/** Current anchor state. */
static twr_anchor_state_t anc_state = ANC_RX_WAIT;

/** Previous state — used to detect state entry. */
static twr_anchor_state_t anc_last_state = ANC_RX_WAIT;

/** Rolling sequence number. */
static uint8_t  anc_seq = 0;

/* ---- Timestamps (persist across Poll->Final exchange) ---- */
static uint32_t anc_poll_rx_ts  = 0;
static uint32_t anc_resp_tx_ts  = 0;
static uint32_t anc_final_rx_ts = 0;

/* ---- RX watchdog & exchange state ---- */
static uint32_t anc_rx_start_ms = 0;
static bool     anc_expecting_final = false;  /* only accept Final after valid Poll */

/* ==========================================================================
 * Anchor — initialisation
 * ========================================================================== */

void anchor_twr_init(void)
{
    /* Use compile-time ANCHOR_ID (defaults to 1) for short-address assignment. */
    uint16_t my_addr = ANCHOR_ADDR(ANCHOR_ID);

    dwt_setpanid(0xDECA);
    dwt_setaddress16(my_addr);
    dwt_enableframefilter(DWT_FF_DATA_EN);
    dwt_setrxtimeout(RX_TIMEOUT_UUS);

    anc_state      = ANC_RX_WAIT;
    anc_last_state = ANC_SEND_REPORT;  /* force re-entry on 1st process call */
    anc_seq        = 0;
}

/* ==========================================================================
 * Anchor — process (called from main loop each iteration)
 * ========================================================================== */

void anchor_twr_process(void)
{
    bool state_changed = (anc_state != anc_last_state);
    anc_last_state = anc_state;

    if (state_changed) {
        switch (anc_state) {

        case ANC_RX_WAIT:
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
            anc_rx_start_ms = dw3000_port_tick_ms();
            break;

        case ANC_SEND_RESP:
            {
                /*
                 * Build Response frame and send it after the configured
                 * turn-around delay (POLL_RX_TO_RESP_TX_DLY_UUS).
                 */
                uint32_t delay_dtu = (uint32_t)POLL_RX_TO_RESP_TX_DLY_UUS * UUS_TO_DWT_TIME;
                uint32_t tx_time   = anc_poll_rx_ts + delay_dtu;

                uint8_t tx_buf[FRAME_LEN_MIN];
                (void)build_addressed_frame(tx_buf, anc_seq++, FC_RESP, TAG_SHORT_ADDR);

                dwt_writetxdata(FRAME_LEN_MIN, tx_buf, 0);
                dwt_writetxfctrl(FRAME_LEN_MIN, 0, false);

                dwt_setdelayedtrxtime(tx_time);
                if (dwt_starttx(DWT_START_TX_DELAYED) != 0) {
                    anchor_twr_error_handler();
                }

                led_flash(LED_UWB, 1, 50);
            }
            break;

        case ANC_SEND_REPORT:
            {
                /*
                 * Build Report frame carrying all three anchor-side timestamps:
                 *   - poll_rx_ts   (offset 10)
                 *   - resp_tx_ts   (offset 14)
                 *   - final_rx_ts  (offset 18)
                 */
                uint32_t delay_dtu = (uint32_t)FINAL_RX_TO_REPORT_TX_DLY_UUS * UUS_TO_DWT_TIME;
                uint32_t tx_time   = anc_final_rx_ts + delay_dtu;

                uint8_t tx_buf[FRAME_LEN_FULL];
                (void)build_addressed_frame(tx_buf, anc_seq++, FC_REPORT, TAG_SHORT_ADDR);

                uwb_pack_ts(tx_buf, TS_POLL_RX_IDX,  anc_poll_rx_ts);
                uwb_pack_ts(tx_buf, TS_RESP_TX_IDX,  anc_resp_tx_ts);
                uwb_pack_ts(tx_buf, TS_FINAL_RX_IDX, anc_final_rx_ts);

                dwt_writetxdata(FRAME_LEN_FULL, tx_buf, 0);
                dwt_writetxfctrl(FRAME_LEN_FULL, 0, false);

                dwt_setdelayedtrxtime(tx_time);
                if (dwt_starttx(DWT_START_TX_DELAYED) != 0) {
                    anchor_twr_error_handler();
                }

                led_flash(LED_UWB, 1, 50);
            }
            break;

        default:
            break;
        }
    }

    /* ---- During-state actions ---- */

    switch (anc_state) {

    case ANC_RX_WAIT:
        /* RX watchdog: force TRX off + re-enable RX every 100 ms */
        if (dw3000_port_tick_ms() - anc_rx_start_ms >= ANC_RX_WATCHDOG_MS) {
            dwt_forcetrxoff();
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
            anc_rx_start_ms = dw3000_port_tick_ms();
        }
        break;

    default:
        break;
    }
}

/* ==========================================================================
 * Anchor — RX handler
 * ========================================================================== */

bool anchor_twr_rx_handler(const uint8_t *rx_buf, uint16_t rx_len)
{
    if (!rx_buf || rx_len < FRAME_LEN_MIN) return false;
    uint8_t func = rx_buf[9];

    switch (anc_state) {

    case ANC_RX_WAIT:
        if (func == FC_POLL && validate_frame(rx_buf, rx_len, FC_POLL)) {
            anc_poll_rx_ts = dwt_readrxtimestamplo32();
            anc_state      = ANC_SEND_RESP;
            anc_last_state = ANC_RX_WAIT;
            anc_expecting_final = true;  /* now ready to accept the Final */
            return true;

        } else if (func == FC_FINAL && anc_expecting_final
                   && validate_frame(rx_buf, rx_len, FC_FINAL)) {
            anc_final_rx_ts = dwt_readrxtimestamplo32();
            anc_state       = ANC_SEND_REPORT;
            anc_last_state  = ANC_RX_WAIT;
            anc_expecting_final = false;
            return true;
        }
        return false;

    default:
        return false;
    }
}

/* ==========================================================================
 * Anchor — TX-done handler
 * ========================================================================== */

void anchor_twr_tx_done_handler(void)
{
    switch (anc_state) {

    case ANC_SEND_RESP:
        anc_resp_tx_ts = dwt_readtxtimestamplo32();
        anc_state      = ANC_RX_WAIT;
        anc_last_state = ANC_SEND_RESP;
        break;

    case ANC_SEND_REPORT:
        anc_state      = ANC_RX_WAIT;
        anc_last_state = ANC_SEND_REPORT;
        break;

    default:
        break;
    }
}

/* ==========================================================================
 * Error handlers — called from uwb_radio_process_irq on RX error/timeout
 * ========================================================================== */

void tag_twr_error_handler(void)
{
    dwt_forcetrxoff();
    tag_state      = TWR_TIMEOUT;
    tag_last_state = TWR_WAIT_RESP;
}

void anchor_twr_error_handler(void)
{
    dwt_forcetrxoff();
    anc_state            = ANC_RX_WAIT;
    anc_last_state       = ANC_SEND_REPORT;
    anc_expecting_final  = false;
}
