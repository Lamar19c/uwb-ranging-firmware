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

/** Anchor final-wait deadline: max time from Poll accept to Final arrival. */
#define ANC_FINAL_DEADLINE_MS  50u

/** Tag report-wait timeout (matches per-anchor deadline). */
#define TAG_REPORT_TIMEOUT_MS  ((uint32_t)PER_ANCHOR_DEADLINE_MS)

/** Tag response-wait timeout. */
#define TAG_RESP_TIMEOUT_MS    ((uint32_t)PER_ANCHOR_DEADLINE_MS)

/* ==========================================================================
 * Local helper — wrap-safe RX enable with return-value check
 * ========================================================================== */

/**
 * @brief  Call dwt_rxenable(IMMEDIATE) and check the return value.
 * @return true on DWT_SUCCESS, false on failure.
 */
static bool enable_rx_immediate(void)
{
    return dwt_rxenable(DWT_START_RX_IMMEDIATE) == DWT_SUCCESS;
}

/* ==========================================================================
 * Local helper — build a frame addressed to a specific 16-bit short addr
 * ========================================================================== */

/**
 * @brief  Build a minimal 12-byte frame with configurable destination and
 *         source short addresses.
 *
 * IEEE 802.15.4 short-address layout (FC byte 1 = 0x88, PAN-ID compressed):
 *   Bytes 0-1  = FC
 *   Byte  2    = Sequence number
 *   Bytes 3-4  = PAN ID (0xDECA)
 *   Bytes 5-6  = Destination short address (little-endian)
 *   Bytes 7-8  = Source short address (little-endian)
 *   Byte  9    = Function code
 *   Bytes 10-11 = Reserved / padding
 */
static uint8_t build_addressed_frame(uint8_t *buf, uint8_t seq, uint8_t func,
                                     uint16_t dst_addr, uint16_t src_addr)
{
    buf[0]  = 0x41;                              /* FC byte 0                      */
    buf[1]  = 0x88;                              /* FC byte 1 (src+dst present)    */
    buf[2]  = seq;                               /* Sequence number                */
    buf[3]  = 0xCA;                              /* PAN ID low                     */
    buf[4]  = 0xDE;                              /* PAN ID high                    */
    buf[5]  = (uint8_t)(dst_addr & 0xFF);        /* Destination short addr low     */
    buf[6]  = (uint8_t)((dst_addr >> 8) & 0xFF); /* Destination short addr high    */
    buf[7]  = (uint8_t)(src_addr & 0xFF);        /* Source short addr low          */
    buf[8]  = (uint8_t)((src_addr >> 8) & 0xFF); /* Source short addr high         */
    buf[9]  = func;                              /* Function code                  */
    buf[10] = 0;                                 /* Reserved                       */
    buf[11] = 0;                                 /* Reserved                       */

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

/**
 * @brief Compute signed 32-bit timestamp delta, correctly handling
 *        wraparound of the 32-bit DWM3000 counter (~8.6 ms at 499.2 MHz).
 *
 * Subtracts two uint32_t timestamps (later - earlier) modulo 2^32, then
 * interprets the result as a signed offset:
 *   - values 0 .. 0x7FFFFFFF  are positive (later >= earlier)
 *   - values 0x80000000..0xFFFFFFFF are negative (later < earlier — wrap)
 *
 * @param later   The later timestamp (may have wrapped).
 * @param earlier The earlier timestamp.
 * @return Signed 64-bit delta in device time units.
 */
static int64_t ts_delta_s64(uint32_t later, uint32_t earlier)
{
    uint32_t diff_u32 = later - earlier;  /* modulo 2^32, correct across wrap */
    if (diff_u32 > 0x80000000u) {
        /* diff represents a time in the past (negative delta) */
        return -(int64_t)(0xFFFFFFFFu - diff_u32 + 1u);
    }
    return (int64_t)diff_u32;
}

float twr_compute_distance(uint32_t poll_tx, uint32_t resp_rx, uint32_t final_tx,
                            uint32_t poll_rx, uint32_t resp_tx, uint32_t final_rx)
{
    /*
     * Use unsigned subtraction first (handles 32-bit wraparound),
     * then interpret as signed 64-bit for the DS-TWR formula.
     */
    int64_t Ra = ts_delta_s64(resp_rx, poll_tx);
    int64_t Rb = ts_delta_s64(final_rx, resp_tx);
    int64_t Da = ts_delta_s64(final_tx, resp_rx);
    int64_t Db = ts_delta_s64(resp_tx, poll_rx);
    int64_t denom = Ra + Rb + Da + Db;

    /* Denominator must be strictly positive (all deltas should be > 0). */
    if (denom <= 0) {
        return -1.0f;
    }

    /*
     * Cast to int64_t before multiplication to avoid 32-bit overflow.
     * The product of two round-trip times can exceed 2^31.
     */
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

/** Tag runtime short address (set by tag_twr_init, default TAG_SHORT_ADDR). */
static uint16_t tag_my_addr = TAG_SHORT_ADDR;

/** Anchor index being ranged (0-based, 0..ANCHOR_COUNT-1). */
static uint8_t  tag_curr_anchor = 0;

/** Current tag state. */
static twr_tag_state_t tag_state = TWR_IDLE;

/** Previous state — used to detect state entry in the process function. */
static twr_tag_state_t tag_last_state = TWR_IDLE;

/** Next sequence number for a new exchange (increments only at POLL). */
static uint8_t  tag_next_seq = 0;

/** Sequence number for the current exchange (same for POLL + FINAL). */
static uint8_t  tag_exchange_seq = 0;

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

/* ---- Recovery: set when rearm fails in callback, retried once in process ---- */
static bool     tag_recovery_pending = false;

/* ---- Range callback (TAG only) ---- */
static tag_range_callback_t tag_range_cb = NULL;
static void                *tag_range_cb_ctx = NULL;

void tag_twr_set_range_callback(tag_range_callback_t cb, void *context)
{
    tag_range_cb     = cb;
    tag_range_cb_ctx = context;
}

/* ---- Exchange context — validated on incoming frames ---- */
static uint16_t tag_active_anchor_addr = 0;  /* set when Poll is sent       */
static uint8_t  tag_expected_seq = 0;         /* seq we expect in Response/Report */

/* ==========================================================================
 * Tag — send Poll helper (allocates exchange sequence, sends frame)
 * ========================================================================== */

/**
 * @brief  Allocate a fresh exchange sequence number and send the Poll frame
 *         to the current anchor.  Called from TWR_IDLE and TWR_SEND_POLL.
 */
static void tag_send_poll(void)
{
    uint8_t  tx_buf[FRAME_LEN_MIN];
    uint16_t dst = ANCHOR_ADDR(tag_curr_anchor + 1);

    /* One exchange = one sequence number (shared across POLL + FINAL). */
    tag_exchange_seq = tag_next_seq++;
    uint8_t len = build_addressed_frame(tx_buf, tag_exchange_seq, FC_POLL,
                                        dst, tag_my_addr);

    /* Save exchange context for incoming frame validation */
    tag_active_anchor_addr = dst;
    tag_expected_seq       = tag_exchange_seq;

    if (dwt_writetxdata(len, tx_buf, 0) != DWT_SUCCESS) {
        tag_twr_error_handler();
        return;
    }
    dwt_writetxfctrl((uint16_t)(len + FCS_LEN), 0, 1);
    if (dwt_starttx(DWT_START_TX_IMMEDIATE) != 0) {
        tag_twr_error_handler();
    }

    led_flash(LED_UWB, 1, 50);
}

/* ==========================================================================
 * Tag — initialisation
 * ========================================================================== */

void tag_twr_init(uint16_t tag_addr)
{
    dwt_setpanid(0xDECA);
    dwt_setaddress16(tag_addr);
    dwt_configureframefilter(DWT_FF_ENABLE_802_15_4, DWT_FF_DATA_EN);
    dwt_setrxtimeout((uint32_t)RX_TIMEOUT_UUS);

    tag_my_addr             = tag_addr;
    tag_curr_anchor         = 0;
    tag_state               = TWR_IDLE;
    tag_last_state          = TWR_TIMEOUT;  /* force re-entry on 1st process call */
    tag_next_seq            = 0;
    tag_exchange_seq        = 0;
    tag_rx_enabled          = false;
    tag_recovery_pending    = false;
    tag_active_anchor_addr  = 0;
    tag_expected_seq        = 0;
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
            tag_send_poll();
            break;

        case TWR_SEND_POLL:
            /* Entry action normally reached via TWR_IDLE fall-through above.
             * If we reach here as a clean transition from elsewhere, send. */
            tag_send_poll();
            break;

        case TWR_WAIT_RESP:
            /* Retry once if previous rearm failed in callback */
            if (tag_recovery_pending) {
                tag_recovery_pending = false;
                if (enable_rx_immediate()) {
                    tag_rx_enabled = true;
                    tag_timeout_start_ms = dw3000_port_tick_ms();
                    break;
                }
                tag_twr_error_handler();
                break;
            }
            if (!enable_rx_immediate()) {
                tag_twr_error_handler();
                break;
            }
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
                (void)build_addressed_frame(tx_buf, tag_exchange_seq, FC_FINAL, dst, tag_my_addr);

                uwb_pack_ts(tx_buf, TS_POLL_TX_IDX,  tag_poll_tx_ts);
                uwb_pack_ts(tx_buf, TS_RESP_RX_IDX,  tag_resp_rx_ts);
                uwb_pack_ts(tx_buf, TS_FINAL_TX_IDX, tag_final_tx_predicted);

                if (dwt_writetxdata(FRAME_LEN_FULL, tx_buf, 0) != DWT_SUCCESS) {
                    tag_twr_error_handler();
                    break;
                }
                dwt_writetxfctrl((uint16_t)(FRAME_LEN_FULL + FCS_LEN), 0, 1);

                /*
                 * DW3000 dwt_setdelayedtrxtime() expects the TX time in
                 * device time units right-shifted by 8 bits — the lower
                 * 8 bits live in a sub-register managed by the driver.
                 * The full 40-bit value (tag_final_tx_predicted) is still
                 * packed into the Final frame via uwb_pack_ts() below.
                 */
                dwt_setdelayedtrxtime(tag_final_tx_predicted >> 8);
                if (dwt_starttx(DWT_START_TX_DELAYED) != 0) {
                    /* TX scheduling failed — tx_time already passed */
                    tag_twr_error_handler();
                }

                led_flash(LED_UWB, 1, 50);
            }
            break;

        case TWR_WAIT_REPORT:
            if (!tag_rx_enabled || tag_recovery_pending) {
                tag_recovery_pending = false;
                if (!enable_rx_immediate()) {
                    tag_twr_error_handler();
                    break;
                }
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

                bool valid = (dist > 0.0f && dist < 50.0f);
                printf("$DIST,M1,S%d,%.2f\r\n", anchor_num, valid ? dist : 0.0f);

                if (tag_range_cb) {
                    uint32_t now = dw3000_port_tick_ms();
                    tag_range_cb(anchor_num, valid ? dist : 0.0f, now, valid, tag_range_cb_ctx);
                }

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

                if (tag_range_cb) {
                    tag_range_cb(anchor_num, 0.0f, dw3000_port_tick_ms(), false, tag_range_cb_ctx);
                }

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
        /* Check protocol timeout FIRST — expired deadline forbids re-enable */
        if (dw3000_port_tick_ms() - tag_timeout_start_ms >= TAG_RESP_TIMEOUT_MS) {
            tag_state = TWR_TIMEOUT;
            tag_last_state = TWR_WAIT_RESP;
            tag_recovery_pending = false;
            break;
        }
        /* Retry once if previous rearm failed in callback */
        if (tag_recovery_pending) {
            tag_recovery_pending = false;
            if (enable_rx_immediate()) {
                tag_rx_enabled = true;
            } else {
                /* Transition to timeout — TWR_TIMEOUT entry does the
                 * single dwt_forcetrxoff().  Do NOT call error_handler
                 * here or we would force-off twice. */
                tag_rx_enabled = false;
                tag_state      = TWR_TIMEOUT;
                tag_last_state = TWR_WAIT_RESP;
            }
        }
        break;

    case TWR_WAIT_REPORT:
        if (dw3000_port_tick_ms() - tag_timeout_start_ms >= TAG_REPORT_TIMEOUT_MS) {
            tag_state = TWR_TIMEOUT;
            tag_last_state = TWR_WAIT_REPORT;
            tag_recovery_pending = false;
            break;
        }
        if (tag_recovery_pending) {
            tag_recovery_pending = false;
            if (enable_rx_immediate()) {
                tag_rx_enabled = true;
            } else {
                tag_rx_enabled = false;
                tag_state      = TWR_TIMEOUT;
                tag_last_state = TWR_WAIT_REPORT;
            }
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
    if (!rx_buf || rx_len <= FCS_LEN) return false;
    if (rx_len < FRAME_LEN_MIN) return false;
    if (rx_len > (uint16_t)128) return false;

    switch (tag_state) {

    case TWR_WAIT_RESP:
        if (!validate_frame(rx_buf, rx_len, FC_RESP)) {
            return false;
        }
        if (rx_len != FRAME_LEN_MIN) {
            return false;
        }
        /* Verify source address (bytes 7-8, little-endian) */
        {
            uint16_t src = (uint16_t)(rx_buf[7] | (rx_buf[8] << 8));
            if (src != tag_active_anchor_addr) {
                return false;
            }
        }
        /* Verify sequence number */
        if (rx_buf[2] != tag_expected_seq) {
            return false;
        }
        /* Save Response-RX timestamp */
        tag_resp_rx_ts = dwt_readrxtimestamplo32(DWT_COMPAT_NONE);
        tag_state      = TWR_SEND_FINAL;
        tag_last_state  = TWR_WAIT_RESP;  /* force re-entry */
        return true;

    case TWR_WAIT_REPORT:
        if (!validate_frame(rx_buf, rx_len, FC_REPORT)) {
            return false;
        }
        if (rx_len != FRAME_LEN_FULL) {
            return false;
        }
        /* Verify source address (bytes 7-8, little-endian) */
        {
            uint16_t src = (uint16_t)(rx_buf[7] | (rx_buf[8] << 8));
            if (src != tag_active_anchor_addr) {
                return false;
            }
        }
        /* Verify sequence number */
        if (rx_buf[2] != tag_expected_seq) {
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
         * The process entry for WAIT_REPORT is the single owner of
         * RX enablement (DWT_RESPONSE_EXPECTED is no longer used).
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

/** Exchange sequence number — captured from incoming Poll, replayed on
 *  Response and Report so all 4 frames carry the same sequence. */
static uint8_t  anc_exchange_seq = 0;

/* ---- Timestamps (persist across Poll->Final exchange) ---- */
static uint32_t anc_poll_rx_ts  = 0;
static uint32_t anc_resp_tx_ts  = 0;
static uint32_t anc_final_rx_ts = 0;

/* ---- RX watchdog & exchange state ---- */
static uint32_t anc_rx_start_ms = 0;
static uint32_t anc_final_wait_start_ms = 0;  /* tick at Poll accept, wrap-safe */
static bool     anc_expecting_final = false;  /* only accept Final after valid Poll */
static bool     anc_rx_enabled = false;       /* true when RX is active         */
static bool     anc_recovery_pending = false;  /* rearm failed, retry in process  */

/* ---- Exchange context — validated across Poll/Final ---- */
static uint16_t anc_tag_addr = 0;         /* tag address from Poll          */
static uint8_t  anc_expected_seq = 0;     /* seq from Poll                  */
static uint16_t anc_my_addr = 0;          /* this anchor's short address     */

/* ==========================================================================
 * Anchor — Final deadline helper (wrap-safe elapsed comparison)
 * ========================================================================== */

/**
 * @brief  Check whether the per-exchange Final deadline has expired.
 *
 * Uses unsigned subtraction to correctly handle 32-bit HAL tick wraparound.
 * anc_expecting_final must be true when this is called.
 *
 * @param  now  Current tick (dw3000_port_tick_ms).
 * @return true if the deadline has elapsed.
 */
static bool anchor_final_wait_expired(uint32_t now)
{
    return anc_expecting_final &&
           ((uint32_t)(now - anc_final_wait_start_ms) >= ANC_FINAL_DEADLINE_MS);
}

/* ==========================================================================
 * Anchor — initialisation
 * ========================================================================== */

void anchor_twr_init(uint8_t anchor_id)
{
    /* Derive short address from the runtime anchor ID. */
    uint16_t my_addr = ANCHOR_ADDR(anchor_id);

    dwt_setpanid(0xDECA);
    dwt_setaddress16(my_addr);
    dwt_configureframefilter(DWT_FF_ENABLE_802_15_4, DWT_FF_DATA_EN);
    dwt_setrxtimeout((uint32_t)RX_TIMEOUT_UUS);

    anc_state               = ANC_RX_WAIT;
    anc_last_state          = ANC_SEND_REPORT;  /* force re-entry on 1st process call */
    anc_exchange_seq        = 0;
    anc_tag_addr            = 0;
    anc_expected_seq        = 0;
    anc_my_addr             = my_addr;
    anc_rx_enabled          = false;
    anc_recovery_pending    = false;
    anc_final_wait_start_ms = 0;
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
            if (!enable_rx_immediate()) {
                anc_rx_enabled = false;
                dwt_forcetrxoff();
            } else {
                anc_rx_enabled = true;
            }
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
                (void)build_addressed_frame(tx_buf, anc_exchange_seq, FC_RESP, anc_tag_addr, anc_my_addr);

                if (dwt_writetxdata(FRAME_LEN_MIN, tx_buf, 0) != DWT_SUCCESS) {
                    anchor_twr_error_handler();
                    break;
                }
                dwt_writetxfctrl((uint16_t)(FRAME_LEN_MIN + FCS_LEN), 0, 1);

                /*
                 * DW3000: TX time must be right-shifted by 8 bits
                 * (lower 8 bits in sub-register). The raw 40-bit
                 * value is used for timestamp reporting, not for
                 * hardware scheduling.
                 */
                dwt_setdelayedtrxtime(tx_time >> 8);
                if (dwt_starttx(DWT_START_TX_DELAYED) != 0) {
                    /* TX scheduling failed — tx_time already passed */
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
                (void)build_addressed_frame(tx_buf, anc_exchange_seq, FC_REPORT, anc_tag_addr, anc_my_addr);

                uwb_pack_ts(tx_buf, TS_POLL_RX_IDX,  anc_poll_rx_ts);
                uwb_pack_ts(tx_buf, TS_RESP_TX_IDX,  anc_resp_tx_ts);
                uwb_pack_ts(tx_buf, TS_FINAL_RX_IDX, anc_final_rx_ts);

                if (dwt_writetxdata(FRAME_LEN_FULL, tx_buf, 0) != DWT_SUCCESS) {
                    anchor_twr_error_handler();
                    break;
                }
                dwt_writetxfctrl((uint16_t)(FRAME_LEN_FULL + FCS_LEN), 0, 1);

                /*
                 * DW3000: TX time must be right-shifted by 8 bits
                 * (lower 8 bits in sub-register). The raw 40-bit
                 * value is used for timestamp reporting, not for
                 * hardware scheduling.
                 */
                dwt_setdelayedtrxtime(tx_time >> 8);
                if (dwt_starttx(DWT_START_TX_DELAYED) != 0) {
                    /* TX scheduling failed — tx_time already passed */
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
        {
            uint32_t now = dw3000_port_tick_ms();
            /* Check per-exchange Final deadline BEFORE watchdog */
            if (anchor_final_wait_expired(now)) {
                anchor_twr_error_handler();
                break;
            }
            /* Recovery: rearm failed in callback — retry once immediately */
            if (anc_recovery_pending) {
                anc_recovery_pending = false;
                if (enable_rx_immediate()) {
                    anc_rx_enabled = true;
                    anc_rx_start_ms = now;
                } else {
                    /* Retry failed: force-off once, enter deterministic recovery */
                    if (anc_rx_enabled) {
                        dwt_forcetrxoff();
                        anc_rx_enabled = false;
                    }
                    /* End current exchange if active; always ensure idle RX is
                     * rescheduled via the normal watchdog cycle (up to
                     * ANC_RX_WATCHDOG_MS delay — not immediate). */
                    if (anc_expecting_final) {
                        anchor_twr_error_handler();
                    }
                    /* Idle listening: anc_rx_enabled=false, anc_rx_start_ms
                     * unchanged → watchdog retries on next expiry (up to
                     * ANC_RX_WATCHDOG_MS delay).  No busy-loop re-enable. */
                }
                break;
            }
            /* RX watchdog: force TRX off + re-enable RX every 100 ms */
            if ((uint32_t)(now - anc_rx_start_ms) >= ANC_RX_WATCHDOG_MS) {
                if (anc_rx_enabled) {
                    dwt_forcetrxoff();
                    anc_rx_enabled = false;
                }
                if (enable_rx_immediate()) {
                    anc_rx_enabled = true;
                    anc_rx_start_ms = now;
                } else {
                    anc_recovery_pending = true;
                }
                /* On failure: anc_rx_enabled stays false, recovery_pending set */
            }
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
    if (!rx_buf || rx_len <= FCS_LEN) return false;
    if (rx_len < FRAME_LEN_MIN) return false;
    if (rx_len > (uint16_t)128) return false;
    uint8_t func = rx_buf[9];

    switch (anc_state) {

    case ANC_RX_WAIT:
        if (func == FC_POLL && validate_frame(rx_buf, rx_len, FC_POLL)) {
            if (rx_len != FRAME_LEN_MIN) {
                return false;
            }
            anc_poll_rx_ts = dwt_readrxtimestamplo32(DWT_COMPAT_NONE);
            /* Save tag address and sequence for exchange context */
            anc_tag_addr      = (uint16_t)(rx_buf[7] | (rx_buf[8] << 8));
            anc_exchange_seq  = rx_buf[2];
            anc_expected_seq  = anc_exchange_seq;
            anc_state      = ANC_SEND_RESP;
            anc_last_state = ANC_RX_WAIT;
            anc_final_wait_start_ms = dw3000_port_tick_ms();
            anc_expecting_final = true;  /* now ready to accept the Final */
            return true;

        } else if (func == FC_FINAL && anc_expecting_final
                   && validate_frame(rx_buf, rx_len, FC_FINAL)) {
            /* Verify source address matches the tag that sent Poll */
            {
                uint16_t src = (uint16_t)(rx_buf[7] | (rx_buf[8] << 8));
                if (src != anc_tag_addr) {
                    return false;
                }
            }
            /* Verify sequence matches the Poll seq */
            if (rx_buf[2] != anc_expected_seq) {
                return false;
            }
            /* Final frame must carry full timestamps */
            if (rx_len != FRAME_LEN_FULL) {
                return false;
            }
            anc_final_rx_ts = dwt_readrxtimestamplo32(DWT_COMPAT_NONE);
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
 * RX re-arm — called when a frame arrives but is rejected, or on RX error
 *
 * The DW3000 driver ISR does NOT automatically re-enable the receiver after
 * a frame arrives. These functions re-arm RX without changing the exchange
 * context (sequence, expected address) or resetting the software deadline.
 * ========================================================================== */

bool tag_twr_rearm_rx(void)
{
    bool ok = false;
    if (tag_state == TWR_WAIT_RESP) {
        if ((dw3000_port_tick_ms() - tag_timeout_start_ms) < TAG_RESP_TIMEOUT_MS) {
            ok = enable_rx_immediate();
        }
    } else if (tag_state == TWR_WAIT_REPORT) {
        if ((dw3000_port_tick_ms() - tag_timeout_start_ms) < TAG_REPORT_TIMEOUT_MS) {
            ok = enable_rx_immediate();
        }
    }
    if (!ok) {
        tag_rx_enabled = false;
        tag_recovery_pending = true;
        return false;
    }
    tag_rx_enabled = true;
    tag_recovery_pending = false;
    return true;
}

bool anchor_twr_rearm_rx(void)
{
    if (anc_state != ANC_RX_WAIT) {
        return false;
    }

    /* If waiting for Final and the per-exchange deadline has expired,
     * enter timeout recovery instead of re-arming. */
    if (anchor_final_wait_expired(dw3000_port_tick_ms())) {
        anchor_twr_error_handler();
        return false;
    }

    /*
     * NOTE: ARFE/rejection must NOT reset anc_final_wait_start_ms.
     * Callback must NOT call dwt_forcetrxoff() — that belongs to process().
     * On failure, set recovery_pending; process() retries once next tick.
     */
    if (!enable_rx_immediate()) {
        anc_rx_enabled = false;
        anc_recovery_pending = true;
        return false;
    }
    anc_rx_enabled = true;
    anc_recovery_pending = false;
    return true;
}

/* ==========================================================================
 * Error handlers — used for protocol timeout/deadline, TX setup/start
 * failures, and selected recovery failures.  RX decode/errors use the
 * rearm functions where applicable.
 *
 * TAG during-state recovery double-failure does NOT call error_handler;
 * it transitions directly to TWR_TIMEOUT to avoid double force-off.
 *
 * TAG: does NOT call dwt_forcetrxoff() — TWR_TIMEOUT entry is sole owner.
 * ========================================================================== */

void tag_twr_error_handler(void)
{
    /* TWR_TIMEOUT entry action is the sole owner of dwt_forcetrxoff().
     * This function only transitions the state — never calls force-off. */
    tag_state            = TWR_TIMEOUT;
    tag_last_state       = TWR_WAIT_RESP;
    tag_rx_enabled       = false;
    tag_recovery_pending = false;
}

void anchor_twr_error_handler(void)
{
    dwt_forcetrxoff();
    anc_state               = ANC_RX_WAIT;
    anc_last_state          = ANC_SEND_REPORT;
    anc_expecting_final     = false;
    anc_rx_enabled          = false;
    anc_recovery_pending    = false;
    anc_final_wait_start_ms = 0;
}
