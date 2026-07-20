/**
 * @file    uwb_protocol.h
 * @brief   UWB DS-TWR ranging protocol frame format definitions.
 *
 * Defines the on-air frame layout for Double-Sided Two-Way Ranging (DS-TWR)
 * as specified by IEEE 802.15.4z. Frames consist of:
 *
 *   Basic (12 bytes):  FC[2] SEQ[1] PAN-ID[2] DST[4] FUNC[1] RESV[2]
 *   Full  (22 bytes):  FC[2] SEQ[1] PAN-ID[2] DST[4] FUNC[1] RESV[2]
 *                       + TS_POLL_TX[4] + TS_RESP_RX[4] + TS_FINAL_TX[4]
 *
 * All multi-byte fields are little-endian to match DWM3000 register format.
 *
 * FC (Frame Control):
 *   Byte 0 = 0x41  (16-bit short addressing, data frame, no security)
 *   Byte 1 = 0x88  (source address present, destination address present)
 *
 * DST (Destination):
 *   Byte 3-4 = PAN ID (0xDECA)
 *   Byte 5-8 = Short address (4 ASCII chars: 'W' 'A' 'V' 'E')
 *
 * FUNC (Function Code):
 *   0x21 = POLL (initiator -> responder, starts the ranging exchange)
 *   0x10 = RESP (responder -> initiator, acknowledges poll)
 *   0x23 = FINAL (initiator -> responder, carries timestamps)
 *   0x24 = REPORT (responder -> initiator, final ranging result)
 */

#ifndef UWB_PROTOCOL_H
#define UWB_PROTOCOL_H

#include "../../shared/shared_config.h"

/* ==========================================================================
 * Function codes (FC byte)
 * ========================================================================== */

/** Initiator sends POLL to start ranging. */
#define FC_POLL       0x21

/** Responder replies with RESP (acknowledgment). */
#define FC_RESP       0x10

/** Initiator sends FINAL with accumulated timestamps. */
#define FC_FINAL      0x23

/** Anchor sends REPORT with the computed distance. */
#define FC_REPORT     0x24

/* ==========================================================================
 * Frame sizes
 * ========================================================================== */

/** Minimum (12-byte) frame: FC + SEQ + PAN + DST + FUNC + RSVD. */
#define FRAME_LEN_MIN   12

/** Full (22-byte) frame: 12-byte basic + 3 x 32-bit timestamps. */
#define FRAME_LEN_FULL  22

/* ==========================================================================
 * Timestamp byte offsets within the frame buffer
 *
 * These offsets are relative to byte 0 (FC first byte) of the frame.
 * Used with uwb_pack_ts() / uwb_unpack_ts() to encode/decode the three
 * timestamps carried in FINAL and REPORT frames.
 * ========================================================================== */

/** Offset of Poll-TX timestamp (bytes 10-13). */
#define TS_POLL_TX_IDX   10

/** Offset of Response-RX timestamp (bytes 14-17). */
#define TS_RESP_RX_IDX   14

/** Offset of Final-TX timestamp (bytes 18-21). */
#define TS_FINAL_TX_IDX  18

/** Offset of Poll-RX timestamp  (reported in anchor's REPORT frame). */
#define TS_POLL_RX_IDX   10

/** Offset of Response-TX timestamp (reported in anchor's REPORT frame). */
#define TS_RESP_TX_IDX   14

/** Offset of Final-RX timestamp (reported in anchor's REPORT frame). */
#define TS_FINAL_RX_IDX  18

/* ==========================================================================
 * Short addresses (IEEE 802.15.4 short address format)
 * ========================================================================== */

/** Tag (initiator) short address. */
#define TAG_ADDR         0x0001

/** First anchor short address. Anchors are numbered 1..ANCHOR_COUNT. */
#define ANCHOR_ADDR_BASE 0x0002

/** Return the short address for anchor N (1-based). */
#define ANCHOR_ADDR(n)   ((uint16_t)(ANCHOR_ADDR_BASE + (n) - 1))

/* ==========================================================================
 * Inline helpers — frame construction and validation
 * ========================================================================== */

/**
 * @brief  Build a minimal 12-byte UWB frame header.
 * @param  buf    Output buffer (at least FRAME_LEN_MIN bytes).
 * @param  seq    Sequence number (0-255, wraps).
 * @param  func   Function code (FC_POLL, FC_RESP, FC_FINAL, or FC_REPORT).
 * @return Number of bytes written (always FRAME_LEN_MIN).
 */
static inline uint8_t uwb_build_frame(uint8_t *buf, uint8_t seq, uint8_t func)
{
    buf[0]  = 0x41;      /* FC byte 0: short addr, data frame, no security   */
    buf[1]  = 0x88;      /* FC byte 1: src + dst addressing present           */
    buf[2]  = seq;       /* Sequence number                                    */
    buf[3]  = 0xCA;      /* PAN ID low byte                                    */
    buf[4]  = 0xDE;      /* PAN ID high byte                                  */
    buf[5]  = 'W';       /* Destination byte 0                                 */
    buf[6]  = 'A';       /* Destination byte 1                                 */
    buf[7]  = 'V';       /* Destination byte 2                                 */
    buf[8]  = 'E';       /* Destination byte 3                                 */
    buf[9]  = func;      /* Function code                                      */
    buf[10] = 0;         /* Reserved / padding                                 */
    buf[11] = 0;         /* Reserved / padding                                 */

    return FRAME_LEN_MIN;
}

/**
 * @brief  Validate a received frame against expected parameters.
 * @param  buf           Received data buffer.
 * @param  len           Received byte count.
 * @param  expected_func Function code expected for this exchange step.
 * @return true if frame passes validation, false otherwise.
 *
 * Checks: minimum length, FC bytes, PAN ID, destination ASCII tag, and
 * the function code.
 */
static inline bool uwb_frame_check(const uint8_t *buf, uint16_t len,
                                   uint8_t expected_func)
{
    if (len < FRAME_LEN_MIN)      return false;
    if (buf[0] != 0x41)           return false;
    if (buf[1] != 0x88)           return false;
    if (buf[3] != 0xCA)           return false;
    if (buf[4] != 0xDE)           return false;
    if (buf[5] != 'W')            return false;
    if (buf[6] != 'A')            return false;
    if (buf[7] != 'V')            return false;
    if (buf[8] != 'E')            return false;
    if (buf[9] != expected_func)  return false;

    return true;
}

/* ==========================================================================
 * Inline helpers — timestamp packing / unpacking (little-endian)
 * ========================================================================== */

/**
 * @brief  Pack a 32-bit timestamp into a frame buffer (little-endian).
 * @param  buf    Target buffer.
 * @param  offset Byte offset into buf where the 4-byte timestamp starts.
 * @param  ts     32-bit DWM3000 timestamp value.
 */
static inline void uwb_pack_ts(uint8_t *buf, uint8_t offset, uint32_t ts)
{
    buf[offset + 0] = (uint8_t)(ts & 0xFF);
    buf[offset + 1] = (uint8_t)((ts >> 8)  & 0xFF);
    buf[offset + 2] = (uint8_t)((ts >> 16) & 0xFF);
    buf[offset + 3] = (uint8_t)((ts >> 24) & 0xFF);
}

/**
 * @brief  Unpack a 32-bit timestamp from a frame buffer (little-endian).
 * @param  buf    Source buffer.
 * @param  offset Byte offset into buf where the 4-byte timestamp starts.
 * @return 32-bit DWM3000 timestamp value.
 */
static inline uint32_t uwb_unpack_ts(const uint8_t *buf, uint8_t offset)
{
    return ((uint32_t)buf[offset + 0])
         | ((uint32_t)buf[offset + 1] << 8)
         | ((uint32_t)buf[offset + 2] << 16)
         | ((uint32_t)buf[offset + 3] << 24);
}

#endif /* UWB_PROTOCOL_H */
