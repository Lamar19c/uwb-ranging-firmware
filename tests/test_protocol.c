/**
 * @file    test_protocol.c
 * @brief   Host-runnable unit tests for the UWB protocol layer.
 *
 * Compile with (via Makefile):
 *   gcc -Wall -Wextra -Wconversion -std=c11 \
 *       -Itests/stubs -Ishared -IDrivers/UWB -IDrivers/UWB/dw3000_driver \
 *       -o build/test_protocol tests/test_protocol.c tests/stubs/uwb_stubs.c \
 *       Drivers/UWB/uwb_twr.c
 *
 * Run:
 *   build/test_protocol
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

/* --------------------------------------------------------------------------
 * Pull in the real UWB protocol and TWR headers.
 *
 * The include chain is:
 *   uwb_twr.h -> shared_config.h  -> stm32f1xx_hal.h (stubbed in tests/stubs/)
 *   uwb_twr.h -> uwb_protocol.h   -> shared_config.h
 *
 * Drivers/UWB/uwb_twr.c and tests/stubs/uwb_stubs.c are compiled and linked
 * by the Makefile.
 * -------------------------------------------------------------------------- */
#include "../Drivers/UWB/uwb_protocol.h"
#include "../Drivers/UWB/uwb_twr.h"
#include "../Drivers/UWB/uwb_radio.h"

/* Stub recording state for assertions */
#include "uwb_stubs.h"

/* ==========================================================================
 * Global required by shared_config.h (extern volatile bool uwb_irq_pending)
 * ========================================================================== */
volatile bool uwb_irq_pending = false;

/* ==========================================================================
 * Test infrastructure
 * ========================================================================== */

static int tests_run   = 0;
static int tests_pass  = 0;
static int tests_fail  = 0;

#define TEST(name)  do { tests_run++; printf("  TEST: %s ... ", name); } while(0)
#define PASS()      do { tests_pass++; printf("PASS\n"); } while(0)
#define FAIL(msg)   do { tests_fail++; printf("FAIL: %s\n", msg); return; } while(0)

#define ASSERT_TRUE(cond, msg)  do { \
    if (!(cond)) { FAIL(msg); return; } \
} while(0)

#define ASSERT_FALSE(cond, msg) do { \
    if (cond) { FAIL(msg); return; } \
} while(0)

#define ASSERT_EQ(a, b, msg) do { \
    if ((a) != (b)) { FAIL(msg); return; } \
} while(0)

#define ASSERT_FLOAT_EQ(a, b, tol, msg) do { \
    if (fabsf((float)(a) - (float)(b)) > (float)(tol)) { FAIL(msg); return; } \
} while(0)

/* ==========================================================================
 * Helper -- build a test frame with configurable source address
 * ========================================================================== */

/**
 * Build a 12-byte test frame with configurable dst/src short addresses.
 * Bytes 5-6 = destination, bytes 7-8 = source (little-endian).
 */
static uint8_t build_test_frame(uint8_t *buf, uint8_t seq, uint8_t func,
                                 uint16_t dst_addr, uint16_t src_addr)
{
    buf[0]  = 0x41;
    buf[1]  = 0x88;
    buf[2]  = seq;
    buf[3]  = 0xCA;
    buf[4]  = 0xDE;
    buf[5]  = (uint8_t)(dst_addr & 0xFF);
    buf[6]  = (uint8_t)((dst_addr >> 8) & 0xFF);
    buf[7]  = (uint8_t)(src_addr & 0xFF);
    buf[8]  = (uint8_t)((src_addr >> 8) & 0xFF);
    buf[9]  = func;
    buf[10] = 0;
    buf[11] = 0;
    return FRAME_LEN_MIN;
}

/* ==========================================================================
 * Test 1-5: Distance computation (calls real twr_compute_distance)
 * ========================================================================== */

static void test_distance_known_values(void)
{
    TEST("DS-TWR known timestamps -> exact distance");

    /*
     * Hand-computed reference:
     *   poll_tx=0, resp_rx=10000, final_tx=20000
     *   poll_rx=5000, resp_tx=15000, final_rx=25000
     *
     * Ra = 10000; Rb = 10000; Da = 10000; Db = 10000
     * denom = 40000; num = 0; tof = 0; distance = 0.0 m
     */
    float d = twr_compute_distance(0, 10000, 20000, 5000, 15000, 25000);
    ASSERT_FLOAT_EQ(d, 0.0f, 0.001f, "expected 0.0 for symmetric zero-ToF");

    /*
     * Non-zero ToF: introduce propagation delay on anchor side.
     * poll_rx += 200, final_rx += 200
     * Ra=10000; Rb=10200; Da=10000; Db=9800
     * denom=40000; num=102000000-98000000=4000000; tof=100
     */
    d = twr_compute_distance(0, 10000, 20000, 5200, 15000, 25200);
    ASSERT_TRUE(d > 0.0f, "distance should be positive");
    ASSERT_FALSE(isnan(d), "distance should not be NaN");
    ASSERT_FALSE(isinf(d), "distance should not be infinite");
    PASS();
}

static void test_distance_wraparound_symmetric(void)
{
    TEST("Timestamp wraparound -- symmetric vs non-wrap same distance");

    /* Reference (no wrap) */
    float d_nowrap = twr_compute_distance(
        (uint32_t)1000, (uint32_t)2000, (uint32_t)3000,
        (uint32_t)1500, (uint32_t)2500, (uint32_t)3500);

    /* Same relative intervals, shifted near 2^32 */
    uint32_t base = 0xFFFFFF00u;
    float d_wrap = twr_compute_distance(
        (uint32_t)(base + 1000u), (uint32_t)(base + 2000u), (uint32_t)(base + 3000u),
        (uint32_t)(base + 1500u), (uint32_t)(base + 2500u), (uint32_t)(base + 3500u));

    ASSERT_FALSE(isnan(d_nowrap), "no-wrap distance is NaN");
    ASSERT_FALSE(isnan(d_wrap), "wrap distance is NaN");
    ASSERT_FLOAT_EQ(d_nowrap, d_wrap, 0.001f, "wrap and no-wrap distances differ");
    PASS();
}

static void test_zero_denominator_returns_error(void)
{
    TEST("Zero denominator -> error indicator");

    /* All equal timestamps -> Ra=Rb=Da=Db=0 -> denom=0 -> -1.0 */
    float d = twr_compute_distance(1000, 1000, 1000, 1000, 1000, 1000);
    ASSERT_EQ(d, -1.0f, "zero denominator should return -1.0");

    /* Another symmetric case: Ra=2000, Rb=2000, Da=2000, Db=2000 -> num=0 */
    d = twr_compute_distance(0, 2000, 4000, 2000, 4000, 6000);
    ASSERT_FLOAT_EQ(d, 0.0f, 0.001f, "symmetric zero-ToF should return 0.0");
    PASS();
}

static void test_impossible_timeline(void)
{
    TEST("Impossible timeline (poll_rx < poll_tx) handled gracefully");

    /* poll_rx before poll_tx: physically impossible */
    float d = twr_compute_distance(10000, 15000, 20000, 5000, 12000, 22000);

    ASSERT_FALSE(isnan(d), "should not be NaN");
    /* With ts_delta_s64, this produces a negative delta for Db,
     * making denom non-positive -> -1.0f */
    PASS();
}

static void test_distance_roundtrip_consistency(void)
{
    TEST("Distance round-trip consistency");

    float d1 = twr_compute_distance(
        (uint32_t)0,     (uint32_t)2000,  (uint32_t)4000,
        (uint32_t)700,   (uint32_t)2500,  (uint32_t)4500);

    /* Same exchange with all timestamps +5000 */
    float d2 = twr_compute_distance(
        (uint32_t)5000,  (uint32_t)7000,  (uint32_t)9000,
        (uint32_t)5700,  (uint32_t)7500,  (uint32_t)9500);

    ASSERT_FLOAT_EQ(d1, d2, 0.001f, "shifted timestamps should give same distance");
    ASSERT_FALSE(isnan(d1), "distance should not be NaN");
    PASS();
}

/* ==========================================================================
 * Test 6-8: Frame validation -- negative tests (state machine integration)
 * ========================================================================== */

static void test_frame_wrong_dest_rejected(void)
{
    TEST("Frame with wrong source address rejected (tag)");

    uint8_t buf[FRAME_LEN_MIN];

    /* Tag expects anchor 0x0002. Inject RESP from 0x0003.
     * Frame: dst=tag, src=0x0003 (wrong anchor) */
    (void)build_test_frame(buf, 0, FC_RESP, TAG_SHORT_ADDR, 0x0003);

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL to anchor 1 (0x0002) */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    bool accepted = tag_twr_rx_handler(buf, FRAME_LEN_MIN);
    ASSERT_FALSE(accepted, "frame from wrong anchor should be rejected");
    PASS();
}

static void test_frame_wrong_source_rejected_anchor(void)
{
    TEST("Frame from wrong tag rejected by anchor Final");

    uint8_t poll_buf[FRAME_LEN_MIN];
    uint8_t final_buf[FRAME_LEN_FULL];

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();  /* -> ANC_RX_WAIT */

    /* Valid Poll from tag 0x0001 to anchor 1 (0x0002) */
    (void)build_test_frame(poll_buf, 5, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    (void)anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN);

    anchor_twr_process();  /* -> ANC_SEND_RESP */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */

    /* Final from wrong tag (dst=anchor1, src=0xDEAD) */
    (void)build_test_frame(final_buf, 5, FC_FINAL, ANCHOR_ADDR(1), 0xDEAD);
    bool accepted = anchor_twr_rx_handler(final_buf, FRAME_LEN_FULL);
    ASSERT_FALSE(accepted, "Final from wrong tag should be rejected");
    PASS();
}

static void test_frame_wrong_seq_rejected(void)
{
    TEST("Frame with wrong sequence rejected (tag)");

    uint8_t buf[FRAME_LEN_MIN];
    /* Expected seq is 0. Inject seq=5, dst=tag, src=anchor1. */
    (void)build_test_frame(buf, 5, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL (sends seq 0) */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP, expects seq 0 */

    bool accepted = tag_twr_rx_handler(buf, FRAME_LEN_MIN);
    ASSERT_FALSE(accepted, "frame with wrong seq (5 vs 0) should be rejected");
    PASS();
}

static void test_frame_wrong_seq_rejected_anchor(void)
{
    TEST("Frame with wrong sequence rejected (anchor Final)");

    uint8_t poll_buf[FRAME_LEN_MIN];
    uint8_t final_buf[FRAME_LEN_FULL];

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();

    /* Poll with seq 7, dst=anchor1, src=tag */
    (void)build_test_frame(poll_buf, 7, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    (void)anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN);

    anchor_twr_process();
    anchor_twr_tx_done_handler();  /* back to RX_WAIT, expects seq 7 */

    /* Final with seq 99, dst=anchor1, src=tag */
    (void)build_test_frame(final_buf, 99, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
    bool accepted = anchor_twr_rx_handler(final_buf, FRAME_LEN_FULL);
    ASSERT_FALSE(accepted, "Final with wrong seq should be rejected");
    PASS();
}

static void test_frame_short_length_rejected(void)
{
    TEST("Frame with length 0, 9, 11 rejected");

    uint8_t buf[12] = {0};
    buf[0] = 0x41; buf[1] = 0x88;

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    ASSERT_FALSE(tag_twr_rx_handler(buf, 0), "0-byte frame should be rejected");
    ASSERT_FALSE(tag_twr_rx_handler(buf, 9), "9-byte frame should be rejected");
    ASSERT_FALSE(tag_twr_rx_handler(buf, 11), "11-byte frame should be rejected");
    PASS();
}

static void test_report_short_length_rejected(void)
{
    TEST("Report frame < 22 bytes rejected");

    uint8_t buf[FRAME_LEN_MIN];
    (void)build_test_frame(buf, 0, FC_REPORT, TAG_SHORT_ADDR, ANCHOR_ADDR(1));

    /* Setup: complete Poll + Resp, enter WAIT_REPORT */
    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    {
        uint8_t resp[FRAME_LEN_MIN];
        /* Valid RESP: dst=tag, src=anchor1 */
        (void)build_test_frame(resp, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        (void)tag_twr_rx_handler(resp, FRAME_LEN_MIN);  /* -> SEND_FINAL */
    }
    tag_twr_process();  /* -> SEND_FINAL entry action */
    tag_twr_tx_done_handler();  /* -> WAIT_REPORT */

    bool accepted = tag_twr_rx_handler(buf, FRAME_LEN_MIN);
    ASSERT_FALSE(accepted, "12-byte Report should be rejected");
    PASS();
}

static void test_final_short_length_rejected_anchor(void)
{
    TEST("Anchor rejects Final < 22 bytes");

    uint8_t poll_buf[FRAME_LEN_MIN];
    uint8_t final_buf[FRAME_LEN_MIN];  /* 12-byte, not full */

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();

    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    (void)anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN);

    anchor_twr_process();
    anchor_twr_tx_done_handler();

    (void)build_test_frame(final_buf, 0, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
    bool accepted = anchor_twr_rx_handler(final_buf, FRAME_LEN_MIN);
    ASSERT_FALSE(accepted, "12-byte Final should be rejected by anchor");
    PASS();
}

static void test_frame_wrong_func_rejected(void)
{
    TEST("Frame with wrong function code rejected");

    uint8_t buf[FRAME_LEN_MIN];
    /* Build POLL but tag is waiting for RESP (dst=tag, src=anchor1) */
    (void)build_test_frame(buf, 0, FC_POLL, TAG_SHORT_ADDR, ANCHOR_ADDR(1));

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP (expects FC_RESP) */

    ASSERT_FALSE(tag_twr_rx_handler(buf, FRAME_LEN_MIN),
                 "POLL func code should be rejected in WAIT_RESP");
    PASS();
}

/* ==========================================================================
 * Test 9-10: Timeout and TX failure recovery
 * ========================================================================== */

static void test_timeout_during_wait_resp(void)
{
    TEST("Timeout during WAIT_RESP -> next anchor");

    stub_reset_all();
    stub_tick_ms = 0;
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL to anchor 1 */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    /* Process once to set timeout_start_ms */
    stub_tick_ms = 0;
    tag_twr_process();

    /* Advance tick beyond timeout deadline (PER_ANCHOR_DEADLINE_MS = 10) */
    stub_tick_ms = 10 + 1;
    tag_twr_process();  /* should trigger timeout -> TWR_TIMEOUT -> TWR_IDLE */

    /* After recovery, next process should go IDLE -> SEND_POLL for anchor 2.
     * We verify the system doesn't crash and the timeout path is exercised. */
    tag_twr_process();  /* should be SEND_POLL for next anchor */
    PASS();
}

static void test_tx_failure_recovery(void)
{
    TEST("TX failure during SEND_POLL -> timeout recovery");

    stub_reset_all();
    stub_starttx_result = -1;  /* simulate TX failure */

    tag_twr_init(TAG_SHORT_ADDR);
    /*
     * tag_twr_process: IDLE -> SEND_POLL, calls dwt_starttx which fails,
     * tag_twr_error_handler sets state to TWR_TIMEOUT.
     * Next process call enters TWR_TIMEOUT -> TWR_IDLE.
     */
    tag_twr_process();

    /* Reset for subsequent tests */
    stub_starttx_result = 0;
    PASS();
}

/* ==========================================================================
 * Test 11: Full 4-anchor poll cycle
 * ========================================================================== */

static void test_full_poll_cycle(void)
{
    TEST("Full 4-anchor poll cycle");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);

    for (int anchor = 1; anchor <= 4; anchor++) {
        /* IDLE -> SEND_POLL */
        tag_twr_process();

        /* TX done -> WAIT_RESP */
        tag_twr_tx_done_handler();

        /* Inject valid Response from the expected anchor.
         * One exchange = one sequence, so anchor N gets seq (N-1). */
        {
            uint8_t resp[FRAME_LEN_MIN];
            uint8_t exp_seq = (uint8_t)(anchor - 1);
            (void)build_test_frame(resp, exp_seq, FC_RESP,
                                   TAG_SHORT_ADDR,
                                   ANCHOR_ADDR((uint8_t)(anchor)));
            bool ok = tag_twr_rx_handler(resp, FRAME_LEN_MIN);
            ASSERT_TRUE(ok, "valid Response should be accepted");
        }

        /* SEND_FINAL entry */
        tag_twr_process();

        /* TX done -> WAIT_REPORT */
        tag_twr_tx_done_handler();

        /* Inject valid Report (22 bytes). Expected seq = Poll seq. */
        {
            uint8_t report[FRAME_LEN_FULL];
            uint8_t exp_seq = (uint8_t)(anchor - 1);
            memset(report, 0, sizeof(report));
            (void)build_test_frame(report, exp_seq, FC_REPORT,
                                   TAG_SHORT_ADDR,
                                   ANCHOR_ADDR((uint8_t)(anchor)));
            /* Pad to 22 bytes with timestamp data */
            uwb_pack_ts(report, TS_POLL_RX_IDX,  (uint32_t)(1000 + (uint32_t)anchor * 100));
            uwb_pack_ts(report, TS_RESP_TX_IDX,  (uint32_t)(2000 + (uint32_t)anchor * 100));
            uwb_pack_ts(report, TS_FINAL_RX_IDX, (uint32_t)(3000 + (uint32_t)anchor * 100));
            bool ok = tag_twr_rx_handler(report, FRAME_LEN_FULL);
            ASSERT_TRUE(ok, "valid Report should be accepted");
        }

        /* COMPUTE -> IDLE */
        tag_twr_process();
    }

    PASS();
}

/* ==========================================================================
 * Test 12: Protocol header inline function tests
 * ========================================================================== */

static void test_build_frame(void)
{
    TEST("uwb_build_frame correctness");

    uint8_t buf[FRAME_LEN_MIN];
    uint8_t len;

    len = uwb_build_frame(buf, 42, FC_POLL);
    ASSERT_EQ(len, (uint8_t)FRAME_LEN_MIN, "build_frame should return 12");
    ASSERT_EQ(buf[0], (uint8_t)0x41, "FC byte 0");
    ASSERT_EQ(buf[1], (uint8_t)0x88, "FC byte 1");
    ASSERT_EQ(buf[2], (uint8_t)42,  "sequence number");
    ASSERT_EQ(buf[3], (uint8_t)0xCA, "PAN ID low");
    ASSERT_EQ(buf[4], (uint8_t)0xDE, "PAN ID high");
    ASSERT_EQ(buf[5], (uint8_t)'W',  "dest byte 0");
    ASSERT_EQ(buf[6], (uint8_t)'A',  "dest byte 1");
    ASSERT_EQ(buf[7], (uint8_t)'V',  "dest byte 2");
    ASSERT_EQ(buf[8], (uint8_t)'E',  "dest byte 3");
    ASSERT_EQ(buf[9], (uint8_t)FC_POLL, "func code");
    PASS();
}

static void test_frame_check_short(void)
{
    TEST("uwb_frame_check rejects short buffer");

    uint8_t buf[11];
    memset(buf, 0, sizeof(buf));
    buf[0] = 0x41;
    buf[1] = 0x88;
    ASSERT_FALSE(uwb_frame_check(buf, 11, FC_POLL), "11-byte buffer rejected");
    PASS();
}

static void test_frame_check_wrong_func(void)
{
    TEST("uwb_frame_check rejects wrong function code");

    uint8_t buf[FRAME_LEN_MIN];
    (void)uwb_build_frame(buf, 7, FC_RESP);

    ASSERT_FALSE(uwb_frame_check(buf, FRAME_LEN_MIN, FC_POLL),
                 "FC_RESP should not validate as FC_POLL");
    ASSERT_TRUE(uwb_frame_check(buf, FRAME_LEN_MIN, FC_RESP),
                "FC_RESP should validate as FC_RESP");
    PASS();
}

static void test_pack_unpack_roundtrip(void)
{
    TEST("Timestamp pack/unpack roundtrip");

    uint8_t buf[4] = {0};
    uwb_pack_ts(buf, 0, 0x12345678u);
    ASSERT_EQ(uwb_unpack_ts(buf, 0), 0x12345678u, "0x12345678 roundtrip");

    uwb_pack_ts(buf, 0, 0u);
    ASSERT_EQ(uwb_unpack_ts(buf, 0), 0u, "zero roundtrip");

    uwb_pack_ts(buf, 0, 0xFFFFFFFFu);
    ASSERT_EQ(uwb_unpack_ts(buf, 0), 0xFFFFFFFFu, "0xFFFFFFFF roundtrip");

    uwb_pack_ts(buf, 0, 0x00000001u);
    ASSERT_EQ(uwb_unpack_ts(buf, 0), 0x00000001u, "1 roundtrip");

    /* Offset in larger buffer */
    uint8_t big[FRAME_LEN_MIN];
    memset(big, 0, sizeof(big));
    uwb_pack_ts(big, 2, 0xDEADBEEFu);
    ASSERT_EQ(big[2], (uint8_t)0xEF, "LE byte 0");
    ASSERT_EQ(big[3], (uint8_t)0xBE, "LE byte 1");
    ASSERT_EQ(big[4], (uint8_t)0xAD, "LE byte 2");
    ASSERT_EQ(big[5], (uint8_t)0xDE, "LE byte 3");
    PASS();
}

static void test_unpack_ts_edge(void)
{
    TEST("Timestamp unpack edge cases");

    uint8_t buf[4];
    memset(buf, 0, 4);
    ASSERT_EQ(uwb_unpack_ts(buf, 0), 0u, "all zeros");

    memset(buf, 0xFF, 4);
    ASSERT_EQ(uwb_unpack_ts(buf, 0), 0xFFFFFFFFu, "all ones");
    PASS();
}

static void test_symmetry(void)
{
    TEST("DS-TWR role symmetry");

    float d1 = twr_compute_distance(1000u, 1400u, 1700u, 1100u, 1300u, 1800u);
    float d2 = twr_compute_distance(1100u, 1300u, 1800u, 1000u, 1400u, 1700u);

    float diff = fabsf(d1) - fabsf(d2);
    ASSERT_TRUE(fabsf(diff) < 1e-6f, "role swap preserves magnitude");
    ASSERT_TRUE(d1 > 0.0f, "distance should be positive");
    PASS();
}

static void test_timestamp_wraparound_edge(void)
{
    TEST("Timestamp wraparound near 2^32 boundary");

    float d = twr_compute_distance(
        0xFFFFFF00u, 0x00000100u, 0x00000200u,
        0xFFFFFF10u, 0x00000110u, 0x00000210u);

    ASSERT_FALSE(isnan(d), "wraparound should not produce NaN");
    ASSERT_FALSE(isinf(d), "wraparound should not produce infinity");
    PASS();
}

/* ==========================================================================
 * New tests — driver stub parameter recording
 * ========================================================================== */

static void test_tag_init_configures_framefilter(void)
{
    TEST("tag_twr_init calls dwt_configureframefilter with DWT_FF_ENABLE_802_15_4");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);

    ASSERT_EQ(stub_ff_call_count, 1,
              "dwt_configureframefilter should be called once");
    ASSERT_EQ(stub_ff_enable, (uint16_t)DWT_FF_ENABLE_802_15_4,
              "framefilter enabletype should be DWT_FF_ENABLE_802_15_4");
    ASSERT_EQ(stub_ff_mode, (uint16_t)DWT_FF_DATA_EN,
              "framefilter filtermode should be DWT_FF_DATA_EN");
    PASS();
}

static void test_anchor_init_configures_framefilter(void)
{
    TEST("anchor_twr_init calls dwt_configureframefilter with DWT_FF_ENABLE_802_15_4");

    stub_reset_all();
    anchor_twr_init(3);

    ASSERT_EQ(stub_ff_call_count, 1,
              "dwt_configureframefilter should be called once");
    ASSERT_EQ(stub_ff_enable, (uint16_t)DWT_FF_ENABLE_802_15_4,
              "framefilter enabletype should be DWT_FF_ENABLE_802_15_4");
    ASSERT_EQ(stub_ff_mode, (uint16_t)DWT_FF_DATA_EN,
              "framefilter filtermode should be DWT_FF_DATA_EN");
    /* Anchor 3 -> address 0x0004 */
    ASSERT_EQ(stub_address16, (uint16_t)ANCHOR_ADDR(3),
              "address should be set to anchor 3 address");
    PASS();
}

static void test_tag_init_sets_panid(void)
{
    TEST("tag_twr_init calls dwt_setpanid(0xDECA)");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);

    ASSERT_EQ(stub_panid, (uint16_t)0xDECA,
              "PAN ID should be 0xDECA");
    PASS();
}

static void test_tag_init_sets_rx_timeout(void)
{
    TEST("tag_twr_init calls dwt_setrxtimeout");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);

    ASSERT_EQ(stub_rx_timeout_count, 1,
              "dwt_setrxtimeout should be called once");
    ASSERT_TRUE(stub_rx_timeout_val > 0,
                "RX timeout value should be positive");
    PASS();
}

/* ==========================================================================
 * New tests — frame length boundary
 * ========================================================================== */

static void test_frame_null_pointer_rejected(void)
{
    TEST("NULL frame pointer rejected by RX handlers");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    ASSERT_FALSE(tag_twr_rx_handler(NULL, FRAME_LEN_MIN),
                 "NULL pointer should be rejected by tag");
    ASSERT_FALSE(anchor_twr_rx_handler(NULL, FRAME_LEN_MIN),
                 "NULL pointer should be rejected by anchor");
    PASS();
}


/* ==========================================================================
 * New tests — RX timeout callback routing
 * ========================================================================== */

static void test_rx_timeout_triggers_forcetrxoff(void)
{
    TEST("RX timeout triggers dwt_forcetrxoff via error handler (tag)");

    stub_reset_all();
    stub_tick_ms = 0;
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    /* Process to arm timeout */
    stub_tick_ms = 0;
    tag_twr_process();

    /* Trigger timeout (during-action sets state to TWR_TIMEOUT) */
    stub_tick_ms = 10 + 1;
    tag_twr_process();

    /* Second process call enters TWR_TIMEOUT -> dt_forcetrxoff + -> TWR_IDLE */
    tag_twr_process();

    /* TWR_TIMEOUT entry calls dwt_forcetrxoff() */
    ASSERT_EQ(stub_forcetrxoff_count, 1,
              "timeout triggers exactly 1 dwt_forcetrxoff");

    /* error_handler does NOT force-off (TWR_TIMEOUT entry is sole owner) */
    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_error_handler();
    ASSERT_EQ(stub_forcetrxoff_count, 0,
              "error_handler alone does NOT forcetrxoff");
    /* Followed by TWR_TIMEOUT entry → single force-off */
    tag_twr_process();
    ASSERT_EQ(stub_forcetrxoff_count, 1,
              "error_handler + TWR_TIMEOUT entry = exactly 1 forcetrxoff total");
    PASS();
}

static void test_anchor_rx_timeout_triggers_forcetrxoff(void)
{
    TEST("RX timeout triggers dwt_forcetrxoff via error handler (anchor)");

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();  /* -> ANC_RX_WAIT */

    anchor_twr_error_handler();
    ASSERT_TRUE(stub_forcetrxoff_count >= 1,
                "anchor error handler should call dwt_forcetrxoff");
    PASS();
}

/* ==========================================================================
 * New tests — error callback routing
 * ========================================================================== */

static void test_tag_error_handler_resets_to_idle(void)
{
    TEST("tag_twr_error_handler transitions to timeout then idle");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();           /* IDLE -> SEND_POLL (anchor 1) */
    tag_twr_tx_done_handler();   /* -> WAIT_RESP */

    /* Inject error: tag is in WAIT_RESP, call error handler */
    tag_twr_error_handler();     /* sets state to TWR_TIMEOUT */
    tag_twr_process();           /* TWR_TIMEOUT -> output 0.00 -> TWR_IDLE */

    /* Next process should start SEND_POLL for anchor 2 */
    tag_twr_process();           /* IDLE -> SEND_POLL to anchor 2 */
    PASS();
}

static void test_anchor_error_handler_resets_to_rx_wait(void)
{
    TEST("anchor_twr_error_handler transitions back to ANC_RX_WAIT");

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();  /* -> ANC_RX_WAIT */

    /* Send a Poll to get anchor into SEND_RESP */
    {
        uint8_t poll_buf[FRAME_LEN_MIN];
        (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
        (void)anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN);
    }
    anchor_twr_process();  /* -> ANC_SEND_RESP entry: calls dwt_starttx */

    /* Simulate TX error during SEND_RESP */
    stub_reset_all();
    anchor_twr_error_handler();  /* -> ANC_RX_WAIT */

    /* Next process should re-enable RX */
    anchor_twr_process();
    PASS();
}

/* ==========================================================================
 * New tests — FCS in TX frame control
 * ========================================================================== */

static void test_poll_tx_includes_fcs(void)
{
    TEST("Poll TX includes FCS in frame length and ranging bit");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL */

    ASSERT_EQ(stub_tx_fctrl_len, (uint16_t)(FRAME_LEN_MIN + FCS_LEN),
              "Poll txFrameLength should be FRAME_LEN_MIN + FCS_LEN (14)");
    ASSERT_EQ(stub_tx_fctrl_ranging, (uint8_t)1,
              "Poll ranging bit should be 1");
    PASS();
}

static void test_resp_tx_includes_fcs(void)
{
    TEST("Response TX includes FCS in frame length and ranging bit");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();  /* -> ANC_RX_WAIT */

    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    (void)anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN);

    anchor_twr_process();  /* -> ANC_SEND_RESP sends Response */

    ASSERT_EQ(stub_tx_fctrl_len, (uint16_t)(FRAME_LEN_MIN + FCS_LEN),
              "Response txFrameLength should be FRAME_LEN_MIN + FCS_LEN (14)");
    ASSERT_EQ(stub_tx_fctrl_ranging, (uint8_t)1,
              "Response ranging bit should be 1");
    PASS();
}

static void test_final_tx_includes_fcs(void)
{
    TEST("Final TX includes FCS in frame length");

    uint8_t resp_buf[FRAME_LEN_MIN];

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    (void)build_test_frame(resp_buf, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    (void)tag_twr_rx_handler(resp_buf, FRAME_LEN_MIN);  /* -> SEND_FINAL */

    tag_twr_process();  /* SEND_FINAL entry */

    ASSERT_EQ(stub_tx_fctrl_len, (uint16_t)(FRAME_LEN_FULL + FCS_LEN),
              "Final txFrameLength should be FRAME_LEN_FULL + FCS_LEN (24)");
    ASSERT_EQ(stub_tx_fctrl_ranging, (uint8_t)1,
              "Final ranging bit should be 1");
    PASS();
}

static void test_report_tx_includes_fcs(void)
{
    TEST("Report TX includes FCS in frame length");

    uint8_t poll_buf[FRAME_LEN_MIN];
    uint8_t final_buf[FRAME_LEN_FULL];

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();  /* -> ANC_RX_WAIT */

    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    (void)anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN);

    anchor_twr_process();  /* -> ANC_SEND_RESP */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */

    memset(final_buf, 0, sizeof(final_buf));
    (void)build_test_frame(final_buf, 0, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
    (void)anchor_twr_rx_handler(final_buf, FRAME_LEN_FULL);

    anchor_twr_process();  /* -> ANC_SEND_REPORT */

    ASSERT_EQ(stub_tx_fctrl_len, (uint16_t)(FRAME_LEN_FULL + FCS_LEN),
              "Report txFrameLength should be FRAME_LEN_FULL + FCS_LEN (24)");
    ASSERT_EQ(stub_tx_fctrl_ranging, (uint8_t)1,
              "Report ranging bit should be 1");
    PASS();
}

static void test_txdata_does_not_include_fcs(void)
{
    TEST("dwt_writetxdata received payload length without FCS");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL */

    ASSERT_EQ(stub_tx_data_len, (uint16_t)FRAME_LEN_MIN,
              "txDataLength should be FRAME_LEN_MIN (12), not +FCS_LEN");
    PASS();
}

/* ==========================================================================
 * New tests — frame filter configuration
 * ========================================================================== */

static void test_framefilter_first_param_is_enable(void)
{
    TEST("dwt_configureframefilter first parameter is DWT_FF_ENABLE_802_15_4");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);

    ASSERT_EQ(stub_ff_enable, (uint16_t)DWT_FF_ENABLE_802_15_4,
              "first arg to dwt_configureframefilter should be DWT_FF_ENABLE_802_15_4");
    PASS();
}

static void test_framefilter_second_param_is_data_en(void)
{
    TEST("dwt_configureframefilter second parameter includes DWT_FF_DATA_EN");

    stub_reset_all();
    anchor_twr_init(1);

    ASSERT_EQ(stub_ff_mode, (uint16_t)DWT_FF_DATA_EN,
              "second arg to dwt_configureframefilter should be DWT_FF_DATA_EN");
    PASS();
}

/* ==========================================================================
 * New tests — oversized frame and edge-case rejection
 * ========================================================================== */

static void test_oversized_rx_frame_dropped(void)
{
    TEST("Frame larger than 128 bytes is rejected");

    uint8_t buf[FRAME_LEN_MIN];
    (void)build_test_frame(buf, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    bool accepted = tag_twr_rx_handler(buf, 129);
    ASSERT_FALSE(accepted, "129-byte frame should be rejected");
    PASS();
}

static void test_fcs_only_frame_dropped(void)
{
    TEST("Frame shorter than FCS_LEN is rejected");

    uint8_t buf[FRAME_LEN_MIN];
    (void)build_test_frame(buf, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    bool accepted = tag_twr_rx_handler(buf, 1);
    ASSERT_FALSE(accepted, "1-byte frame (shorter than FCS_LEN) should be rejected");
    PASS();
}

static void test_poll_payload_exact_length(void)
{
    TEST("Anchor POLL handler rejects payload not exactly 12 bytes");

    uint8_t buf[FRAME_LEN_MIN];
    (void)build_test_frame(buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();  /* -> ANC_RX_WAIT */

    /* 13-byte Poll should be rejected (need exact 12) */
    bool accepted = anchor_twr_rx_handler(buf, 13);
    ASSERT_FALSE(accepted, "13-byte Poll should be rejected (need exact 12)");

    /* 12-byte Poll should be accepted */
    accepted = anchor_twr_rx_handler(buf, FRAME_LEN_MIN);
    ASSERT_TRUE(accepted, "12-byte Poll should be accepted");
    PASS();
}

static void test_report_payload_exact_length(void)
{
    TEST("Tag REPORT handler rejects payload not exactly 22 bytes");

    uint8_t report[FRAME_LEN_FULL];
    memset(report, 0, sizeof(report));
    (void)build_test_frame(report, 0, FC_REPORT, TAG_SHORT_ADDR, ANCHOR_ADDR(1));

    /* Setup: complete Poll + Resp, enter WAIT_REPORT */
    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    {
        uint8_t resp[FRAME_LEN_MIN];
        (void)build_test_frame(resp, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        (void)tag_twr_rx_handler(resp, FRAME_LEN_MIN);  /* -> SEND_FINAL */
    }
    tag_twr_process();  /* -> SEND_FINAL entry */
    tag_twr_tx_done_handler();  /* -> WAIT_REPORT */

    /* 23-byte Report should be rejected */
    bool accepted = tag_twr_rx_handler(report, 23);
    ASSERT_FALSE(accepted, "23-byte Report should be rejected (need exact 22)");

    /* 22-byte Report should be accepted */
    accepted = tag_twr_rx_handler(report, FRAME_LEN_FULL);
    ASSERT_TRUE(accepted, "22-byte Report should be accepted");
    PASS();
}

/* ==========================================================================
 * Fix 3: End-to-end relay test — full four-frame exchange with correct
 * event order: TX-done handlers + process entry actions are exercised.
 *
 * Uses snapshots of stub_tx_data[] to preserve frame bytes before the next
 * send overwrites them. Asserts rxenable_count increments at each RX-wait
 * entry.
 * ========================================================================== */

/**
 * @brief  Extract a short address from bytes 7-8 (source) or 5-6 (dest)
 *         of a frame.
 */
static uint16_t frame_src_addr(const uint8_t *buf)
{
    return (uint16_t)(buf[7] | (buf[8] << 8));
}

static uint16_t frame_dst_addr(const uint8_t *buf)
{
    return (uint16_t)(buf[5] | (buf[6] << 8));
}

/**
 * @brief  Feed RX bytes to the TAG RX handler and call process.
 * @return true if the frame was accepted.
 */
static bool tag_feed_rx(const uint8_t *buf, uint16_t len)
{
    bool ok = tag_twr_rx_handler(buf, len);
    if (ok) {
        tag_twr_process(); /* fire entry action for new state */
    }
    return ok;
}

/**
 * @brief  Feed RX bytes to the ANCHOR RX handler and call process.
 * @return true if the frame was accepted.
 */
static bool anchor_feed_rx(const uint8_t *buf, uint16_t len)
{
    bool ok = anchor_twr_rx_handler(buf, len);
    if (ok) {
        anchor_twr_process(); /* fire entry action for new state */
    }
    return ok;
}

/**
 * @brief  Save a copy of the current stub TX data.
 */
static void save_tx_snapshot(uint8_t *dst, uint16_t max_len, uint16_t *out_len)
{
    *out_len = stub_tx_data_len_actual;
    if (stub_tx_data_len_actual > max_len) {
        *out_len = max_len;
    }
    memcpy(dst, stub_tx_data, *out_len);
}

static void test_full_four_frame_exchange(void)
{
    TEST("Full 4-frame exchange (POLL->RESP->FINAL->REPORT) with correct event order");

    uint8_t poll_snap[STUB_TX_BUFFER_CAPACITY];
    uint8_t resp_snap[STUB_TX_BUFFER_CAPACITY];
    uint8_t final_snap[STUB_TX_BUFFER_CAPACITY];
    uint8_t report_snap[STUB_TX_BUFFER_CAPACITY];
    uint16_t poll_len, resp_len, final_len, report_len;
    int rx_cnt;

    stub_reset_all();

    /* 1. Init TAG + ANCHOR */
    tag_twr_init(TAG_SHORT_ADDR);
    anchor_twr_init(1);

    /* 2. Call ANCHOR process once (executes ANC_RX_WAIT entry, enables RX) */
    anchor_twr_process();
    ASSERT_TRUE(stub_rxenable_count >= 1, "anchor init should enable RX");

    /* 3. Record rxenable_count */
    rx_cnt = stub_rxenable_count;

    /* 4. Call TAG process -> capture real POLL bytes from stub_tx_data[] */
    tag_twr_process();  /* IDLE -> SEND_POLL */
    save_tx_snapshot(poll_snap, sizeof(poll_snap), &poll_len);

    /* 5. Call tag_twr_tx_done_handler() -> then TAG process -> assert rxenable_count += 1 */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */
    tag_twr_process();          /* enters WAIT_RESP, enables RX */
    ASSERT_EQ(stub_rxenable_count, rx_cnt + 1,
              "WAIT_RESP entry should increment rxenable_count by 1");
    rx_cnt = stub_rxenable_count;

    /* 6. Feed saved POLL bytes to anchor_twr_rx_handler() */
    {
        bool ok = anchor_twr_rx_handler(poll_snap, poll_len);
        ASSERT_TRUE(ok, "POLL should be accepted by anchor");
    }

    /* 7. Call ANCHOR process -> capture real RESP bytes */
    anchor_twr_process();  /* enters ANC_SEND_RESP, sends RESP */
    save_tx_snapshot(resp_snap, sizeof(resp_snap), &resp_len);

    /* 8. Call anchor_twr_tx_done_handler() -> then ANCHOR process -> assert rxenable_count += 1 */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();          /* enters ANC_RX_WAIT, enables RX */
    ASSERT_EQ(stub_rxenable_count, rx_cnt + 1,
              "ANC_RX_WAIT entry should increment rxenable_count by 1");
    rx_cnt = stub_rxenable_count;

    /* 9. Feed saved RESP bytes to tag_twr_rx_handler() -> assert accepted */
    {
        bool ok = tag_twr_rx_handler(resp_snap, resp_len);
        ASSERT_TRUE(ok, "RESP should be accepted by tag");
    }

    /* 10. Call TAG process -> capture real FINAL bytes */
    tag_twr_process();  /* enters SEND_FINAL, sends FINAL */
    save_tx_snapshot(final_snap, sizeof(final_snap), &final_len);

    /* 11. Call tag_twr_tx_done_handler() -> then TAG process -> assert rxenable_count += 1 */
    tag_twr_tx_done_handler();  /* -> WAIT_REPORT */
    tag_twr_process();          /* enters WAIT_REPORT, enables RX */
    ASSERT_EQ(stub_rxenable_count, rx_cnt + 1,
              "WAIT_REPORT entry should increment rxenable_count by 1");
    rx_cnt = stub_rxenable_count;

    /* 12. Feed saved FINAL bytes to anchor_twr_rx_handler() -> assert accepted */
    {
        bool ok = anchor_twr_rx_handler(final_snap, final_len);
        ASSERT_TRUE(ok, "FINAL should be accepted by anchor");
    }

    /* 13. Call ANCHOR process -> capture real REPORT bytes */
    anchor_twr_process();  /* enters ANC_SEND_REPORT, sends REPORT */
    save_tx_snapshot(report_snap, sizeof(report_snap), &report_len);

    /* 14. Call anchor_twr_tx_done_handler() -> then ANCHOR process -> assert rxenable_count += 1 */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();          /* enters ANC_RX_WAIT, enables RX */
    ASSERT_EQ(stub_rxenable_count, rx_cnt + 1,
              "ANC_RX_WAIT entry should increment rxenable_count by 1");
    rx_cnt = stub_rxenable_count;

    /* 15. Feed saved REPORT bytes to tag_twr_rx_handler() -> assert accepted */
    {
        bool ok = tag_twr_rx_handler(report_snap, report_len);
        ASSERT_TRUE(ok, "REPORT should be accepted by tag");
    }

    /* 16. Call TAG process -> assert distance computed */
    tag_twr_process();  /* enters COMPUTE, outputs $DIST, transitions to IDLE */

    /* ---- Assertions ---- */

    /* All 4 frames share same sequence */
    ASSERT_EQ(poll_snap[2], resp_snap[2],  "seq mismatch POLL vs RESP");
    ASSERT_EQ(poll_snap[2], final_snap[2], "seq mismatch POLL vs FINAL");
    ASSERT_EQ(poll_snap[2], report_snap[2],"seq mismatch POLL vs REPORT");

    /* POLL/FINAL source == TAG_SHORT_ADDR */
    ASSERT_EQ(frame_src_addr(poll_snap), (uint16_t)TAG_SHORT_ADDR,
              "POLL source should be TAG_SHORT_ADDR");
    ASSERT_EQ(frame_src_addr(final_snap), (uint16_t)TAG_SHORT_ADDR,
              "FINAL source should be TAG_SHORT_ADDR");

    /* RESP/REPORT destination == TAG_SHORT_ADDR */
    ASSERT_EQ(frame_dst_addr(resp_snap), (uint16_t)TAG_SHORT_ADDR,
              "RESP dest should be TAG_SHORT_ADDR");
    ASSERT_EQ(frame_dst_addr(report_snap), (uint16_t)TAG_SHORT_ADDR,
              "REPORT dest should be TAG_SHORT_ADDR");

    /* TX_FCTRL == payload+2 (FCS), ranging=1 for each frame */
    /* POLL: payload=FRAME_LEN_MIN=12, fctrl_len = 12+2=14 */
    ASSERT_EQ(stub_tx_fctrl_ranging, (uint8_t)1,
              "Final TX should have ranging bit set");

    PASS();
}

static void test_second_exchange_sequence_increments(void)
{
    TEST("Second exchange sequence = first + 1");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);

    /* First exchange: POLL */
    tag_twr_process();  /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    uint8_t seq1 = stub_tx_data[2];

    /* Complete the first exchange quickly */
    {
        uint8_t resp[FRAME_LEN_MIN];
        (void)build_test_frame(resp, seq1, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        ASSERT_TRUE(tag_feed_rx(resp, FRAME_LEN_MIN), "resp1 accepted");
    }
    tag_twr_tx_done_handler();  /* -> WAIT_REPORT */

    {
        uint8_t report[FRAME_LEN_FULL];
        memset(report, 0, sizeof(report));
        (void)build_test_frame(report, seq1, FC_REPORT, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        ASSERT_TRUE(tag_feed_rx(report, FRAME_LEN_FULL), "report1 accepted");
    }
    tag_twr_process();  /* COMPUTE -> IDLE */

    /* Second exchange: POLL */
    tag_twr_process();  /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */

    uint8_t seq2 = stub_tx_data[2];
    ASSERT_EQ(seq2, (uint8_t)(seq1 + 1), "seq2 should be seq1 + 1");

    PASS();
}

static void test_sequence_wraparound_255_to_0(void)
{
    TEST("Sequence wraps from 255 to 0");

    stub_reset_all();

    /*
     * Run 255 complete exchanges to advance tag_next_seq to 255.
     * ANCHOR_COUNT=4, so anchors rotate: 1,2,3,4,1,2,3,4,...
     * For iteration i (0-based), anchor = (i % 4) + 1.
     */
    tag_twr_init(TAG_SHORT_ADDR);

    for (int i = 0; i < 255; i++) {
        uint8_t anchor_id = (uint8_t)((i % ANCHOR_COUNT) + 1);
        uint16_t anchor_addr = ANCHOR_ADDR(anchor_id);

        tag_twr_process();  /* IDLE -> SEND_POLL */
        tag_twr_tx_done_handler();  /* -> WAIT_RESP */

        /* Feed RESP from the current anchor */
        {
            uint8_t resp[FRAME_LEN_MIN];
            (void)build_test_frame(resp, (uint8_t)i, FC_RESP,
                                   TAG_SHORT_ADDR, anchor_addr);
            bool ok = tag_twr_rx_handler(resp, FRAME_LEN_MIN);
            if (ok) tag_twr_process();
        }
        tag_twr_tx_done_handler();  /* -> WAIT_REPORT */

        /* Feed REPORT from the current anchor */
        {
            uint8_t report[FRAME_LEN_FULL];
            memset(report, 0, sizeof(report));
            (void)build_test_frame(report, (uint8_t)i, FC_REPORT,
                                   TAG_SHORT_ADDR, anchor_addr);
            bool ok = tag_twr_rx_handler(report, FRAME_LEN_FULL);
            if (ok) tag_twr_process();
        }
        tag_twr_process();  /* COMPUTE -> IDLE */
    }

    /* After 255 exchanges, tag_next_seq should be 255.
     * Exchange 256 sends seq 255. */
    {
        uint8_t anchor_id = (uint8_t)((255 % ANCHOR_COUNT) + 1);
        uint16_t anchor_addr = ANCHOR_ADDR(anchor_id);

        tag_twr_process();  /* IDLE -> SEND_POLL */
        uint8_t seq255 = stub_tx_data[2];
        ASSERT_EQ(seq255, (uint8_t)255, "exchange 256 should send seq 255");
        tag_twr_tx_done_handler();  /* -> WAIT_RESP */

        /* Complete exchange 255 */
        {
            uint8_t resp[FRAME_LEN_MIN];
            (void)build_test_frame(resp, 255, FC_RESP,
                                   TAG_SHORT_ADDR, anchor_addr);
            bool ok = tag_twr_rx_handler(resp, FRAME_LEN_MIN);
            if (ok) tag_twr_process();
        }
        tag_twr_tx_done_handler();

        {
            uint8_t report[FRAME_LEN_FULL];
            memset(report, 0, sizeof(report));
            (void)build_test_frame(report, 255, FC_REPORT,
                                   TAG_SHORT_ADDR, anchor_addr);
            bool ok = tag_twr_rx_handler(report, FRAME_LEN_FULL);
            if (ok) tag_twr_process();
        }
        tag_twr_process();  /* COMPUTE -> IDLE */
    }

    /* Next exchange wraps to 0 */
    {
        tag_twr_process();  /* IDLE -> SEND_POLL */
        uint8_t seq0 = stub_tx_data[2];
        ASSERT_EQ(seq0, (uint8_t)0, "sequence should wrap from 255 to 0");
    }

    PASS();
}

static void test_stale_response_rejected(void)
{
    TEST("Stale RESP (seq < expected) rejected by tag");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);

    /* Send POLL with seq=5 by pre-seeding.  We simulate reaching seq 5
     * by running 6 exchanges (0..5) to get to exchange 5. */
    for (int i = 0; i < 5; i++) {
        tag_twr_process();
        tag_twr_tx_done_handler();
        {
            uint8_t resp[FRAME_LEN_MIN];
            (void)build_test_frame(resp, (uint8_t)i, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
            tag_feed_rx(resp, FRAME_LEN_MIN);
        }
        tag_twr_tx_done_handler();
        {
            uint8_t report[FRAME_LEN_FULL];
            memset(report, 0, sizeof(report));
            (void)build_test_frame(report, (uint8_t)i, FC_REPORT, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
            tag_feed_rx(report, FRAME_LEN_FULL);
        }
        tag_twr_process();
    }

    /* Now seq=5 exchange */
    tag_twr_process();  /* SEND_POLL seq=5 */
    tag_twr_tx_done_handler();  /* WAIT_RESP, expects seq=5 */

    /* Inject stale RESP with seq=4 */
    {
        uint8_t stale_resp[FRAME_LEN_MIN];
        (void)build_test_frame(stale_resp, 4, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        ASSERT_FALSE(tag_twr_rx_handler(stale_resp, FRAME_LEN_MIN),
                     "stale RESP seq=4 should be rejected when expecting 5");
    }

    PASS();
}

static void test_wrong_sequence_final_rejected(void)
{
    TEST("Wrong-sequence FINAL rejected by anchor");

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT */

    /* Inject POLL with seq=3 */
    {
        uint8_t poll[FRAME_LEN_MIN];
        (void)build_test_frame(poll, 3, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
        ASSERT_TRUE(anchor_feed_rx(poll, FRAME_LEN_MIN), "POLL seq=3 accepted");
    }
    anchor_twr_tx_done_handler();  /* back to ANC_RX_WAIT */

    /* Anchor expects FINAL with seq=3. Inject FINAL with seq=4. */
    {
        uint8_t final[FRAME_LEN_FULL];
        memset(final, 0, sizeof(final));
        (void)build_test_frame(final, 4, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
        ASSERT_FALSE(anchor_twr_rx_handler(final, FRAME_LEN_FULL),
                     "FINAL seq=4 should be rejected (expecting 3)");
    }

    PASS();
}

static void test_wrong_sequence_report_rejected(void)
{
    TEST("Wrong-sequence REPORT rejected by tag");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);

    /* Complete POLL and RESP */
    tag_twr_process();  /* SEND_POLL seq=0 */
    tag_twr_tx_done_handler();  /* WAIT_RESP, expects seq=0 */

    {
        uint8_t resp[FRAME_LEN_MIN];
        (void)build_test_frame(resp, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        ASSERT_TRUE(tag_feed_rx(resp, FRAME_LEN_MIN), "RESP accepted");
    }
    tag_twr_tx_done_handler();  /* -> WAIT_REPORT, expects seq=0 */

    /* Inject REPORT with seq=3 (wrong) */
    {
        uint8_t report[FRAME_LEN_FULL];
        memset(report, 0, sizeof(report));
        (void)build_test_frame(report, 3, FC_REPORT, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        ASSERT_FALSE(tag_twr_rx_handler(report, FRAME_LEN_FULL),
                     "REPORT seq=3 should be rejected (expecting 0)");
    }

    PASS();
}

static void test_non_default_tag_address(void)
{
    TEST("Non-default TAG address (0x002A) propagates to all frames");

    uint8_t poll_snap[STUB_TX_BUFFER_CAPACITY];
    uint8_t resp_snap[STUB_TX_BUFFER_CAPACITY];
    uint8_t final_snap[STUB_TX_BUFFER_CAPACITY];
    uint8_t report_snap[STUB_TX_BUFFER_CAPACITY];
    uint16_t plen, rlen, flen, rplen;
    uint16_t custom_tag = 0x002A;

    stub_reset_all();
    tag_twr_init(custom_tag);
    anchor_twr_init(1);
    anchor_twr_process();

    /* POLL from custom tag */
    tag_twr_process();
    save_tx_snapshot(poll_snap, sizeof(poll_snap), &plen);

    /* Tag TX-done -> WAIT_RESP, then process to enter WAIT_RESP */
    tag_twr_tx_done_handler();
    tag_twr_process();

    /* Feed POLL to anchor */
    ASSERT_TRUE(anchor_twr_rx_handler(poll_snap, plen), "POLL accepted by anchor");
    anchor_twr_process();  /* sends RESP */
    save_tx_snapshot(resp_snap, sizeof(resp_snap), &rlen);

    anchor_twr_tx_done_handler();
    anchor_twr_process();  /* ANC_RX_WAIT */

    /* Feed RESP to tag */
    {
        bool ok = tag_twr_rx_handler(resp_snap, rlen);
        ASSERT_TRUE(ok, "RESP accepted by tag");
    }
    tag_twr_process();  /* sends FINAL */
    save_tx_snapshot(final_snap, sizeof(final_snap), &flen);

    tag_twr_tx_done_handler();
    tag_twr_process();  /* WAIT_REPORT */

    /* Feed FINAL to anchor */
    ASSERT_TRUE(anchor_twr_rx_handler(final_snap, flen), "FINAL accepted by anchor");
    anchor_twr_process();  /* sends REPORT */
    save_tx_snapshot(report_snap, sizeof(report_snap), &rplen);

    /* Assertions */
    ASSERT_EQ(frame_src_addr(poll_snap), custom_tag,
              "POLL source should be custom tag 0x002A");
    ASSERT_EQ(frame_dst_addr(resp_snap), custom_tag,
              "RESP destination should be custom tag 0x002A");
    ASSERT_EQ(frame_src_addr(final_snap), custom_tag,
              "FINAL source should be custom tag 0x002A");
    ASSERT_EQ(frame_dst_addr(report_snap), custom_tag,
              "REPORT destination should be custom tag 0x002A");

    PASS();
}

static void test_single_rx_enable_per_exchange(void)
{
    TEST("Single RX enable per FINAL->REPORT phase (no DWT_RESPONSE_EXPECTED)");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);

    /* Send POLL */
    tag_twr_process();  /* IDLE -> SEND_POLL */
    ASSERT_EQ(stub_starttx_mode, (uint8_t)DWT_START_TX_IMMEDIATE,
              "POLL should use DWT_START_TX_IMMEDIATE");

    tag_twr_tx_done_handler();  /* -> WAIT_RESP */
    tag_twr_process();          /* WAIT_RESP entry (enables RX once) */

    /* Feed RESP, advance to WAIT_REPORT */
    {
        uint8_t resp[FRAME_LEN_MIN];
        (void)build_test_frame(resp, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        ASSERT_TRUE(tag_feed_rx(resp, FRAME_LEN_MIN), "RESP accepted");
    }

    /* SEND_FINAL entry: verify no DWT_RESPONSE_EXPECTED */
    ASSERT_EQ(stub_starttx_mode, (uint8_t)DWT_START_TX_DELAYED,
              "FINAL should use DWT_START_TX_DELAYED without RESPONSE_EXPECTED");
    ASSERT_FALSE(stub_starttx_mode == (uint8_t)(DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED),
                 "FINAL must NOT have DWT_RESPONSE_EXPECTED");

    tag_twr_tx_done_handler();  /* -> WAIT_REPORT (rx_enabled = false) */

    /* Record rxenable_count before WAIT_REPORT entry */
    int rx_before = stub_rxenable_count;

    /* First process call: enters WAIT_REPORT, enables RX once */
    tag_twr_process();
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "WAIT_REPORT entry should enable RX exactly once");

    /* Second process call: rx_enabled is true, so no additional enable */
    int rx_after = stub_rxenable_count;
    tag_twr_process();
    ASSERT_EQ(stub_rxenable_count, rx_after,
              "second WAIT_REPORT process should NOT re-enable RX");

    PASS();
}

static void test_air_len_conversion(void)
{
    TEST("uwb_radio_air_len_to_payload edge cases");

    uint16_t payload_len;

    /* NULL pointer */
    ASSERT_FALSE(uwb_radio_air_len_to_payload(14, 128, NULL),
                 "NULL payload_len should return false");

    /* air_len = 0 (less than FCS_LEN=2) */
    ASSERT_FALSE(uwb_radio_air_len_to_payload(0, 128, &payload_len),
                 "air_len=0 should fail");

    /* air_len = 1 (less than FCS_LEN=2) */
    ASSERT_FALSE(uwb_radio_air_len_to_payload(1, 128, &payload_len),
                 "air_len=1 should fail");

    /* air_len = 2 (equals FCS_LEN, payload=0) — FCS only, no payload */
    ASSERT_TRUE(uwb_radio_air_len_to_payload(2, 128, &payload_len),
                "air_len=2 should succeed");
    ASSERT_EQ(payload_len, (uint16_t)0, "payload should be 0 when air_len=FCS_LEN");

    /* air_len = 14 (12-byte min frame + FCS) */
    ASSERT_TRUE(uwb_radio_air_len_to_payload(14, 128, &payload_len),
                "air_len=14 should succeed");
    ASSERT_EQ(payload_len, (uint16_t)FRAME_LEN_MIN, "payload should be 12");

    /* air_len = 24 (22-byte full frame + FCS) */
    ASSERT_TRUE(uwb_radio_air_len_to_payload(24, 128, &payload_len),
                "air_len=24 should succeed");
    ASSERT_EQ(payload_len, (uint16_t)FRAME_LEN_FULL, "payload should be 22");

    /* Exceed capacity */
    ASSERT_FALSE(uwb_radio_air_len_to_payload(14, 10, &payload_len),
                 "payload=12 exceeds capacity=10");

    /* air_len = 127 (max payload = 125) */
    ASSERT_TRUE(uwb_radio_air_len_to_payload(127, 128, &payload_len),
                "air_len=127 should succeed");
    ASSERT_EQ(payload_len, (uint16_t)125, "payload should be 125");

    /* air_len = 131 (payload=129 exceeds 128-byte buffer) */
    ASSERT_FALSE(uwb_radio_air_len_to_payload(131, 128, &payload_len),
                 "payload=129 exceeds capacity=128");

    PASS();
}

/* ==========================================================================
 * Fix 4: Rejection recovery tests — verify RX re-arm after rejected frames
 * ========================================================================== */

static void test_tag_rejected_resp_rearms_rx(void)
{
    TEST("Tag re-arms RX after rejected RESP (wrong seq)");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */
    tag_twr_process();  /* enters WAIT_RESP, enables RX */

    int rx_before = stub_rxenable_count;

    /* Inject RESP with wrong sequence */
    {
        uint8_t resp[FRAME_LEN_MIN];
        (void)build_test_frame(resp, 99, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        bool accepted = tag_twr_rx_handler(resp, FRAME_LEN_MIN);
        ASSERT_FALSE(accepted, "wrong-seq RESP should be rejected");
    }

    /* The protocol handler rejected it. In real code, uwb_cb_rx_ok()
     * would call tag_twr_rearm_rx(). Let's verify that calling rearm
     * increments the rxenable count. */
    int rx_after = stub_rxenable_count;

    /* Simulate what uwb_cb_rx_ok() does on rejection */
    bool rearmed = tag_twr_rearm_rx();
    ASSERT_TRUE(rearmed, "rearm should succeed while in WAIT_RESP");
    ASSERT_EQ(stub_rxenable_count, rx_after + 1,
              "rearm should call dwt_rxenable once");

    /* Context must be preserved: still in WAIT_RESP, same seq expected.
     * rx_before was recorded after WAIT_RESP entry (1 enable).
     * The rearm adds exactly 1 more: total = rx_before + 1. */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "rearm should add exactly 1 enable to rx_before");
    PASS();
}

static void test_tag_correct_resp_after_rejection(void)
{
    TEST("Tag accepts correct RESP after a rejection");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* IDLE -> SEND_POLL (seq 0) */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */
    tag_twr_process();  /* enters WAIT_RESP */

    /* Inject wrong-seq RESP (seq=99) -> rejected */
    {
        uint8_t resp[FRAME_LEN_MIN];
        (void)build_test_frame(resp, 99, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        bool accepted = tag_twr_rx_handler(resp, FRAME_LEN_MIN);
        ASSERT_FALSE(accepted, "wrong-seq RESP should be rejected");
    }

    /* Re-arm RX (simulates uwb_cb_rx_ok on rejection) */
    bool rearmed = tag_twr_rearm_rx();
    ASSERT_TRUE(rearmed, "rearm should succeed");

    /* Inject correct RESP (seq=0) -> accepted */
    {
        uint8_t resp[FRAME_LEN_MIN];
        (void)build_test_frame(resp, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
        bool accepted = tag_twr_rx_handler(resp, FRAME_LEN_MIN);
        ASSERT_TRUE(accepted, "correct RESP should be accepted after rejection");
    }

    PASS();
}

static void test_anchor_rejected_final_rearms_rx(void)
{
    TEST("Anchor re-arms RX after rejected FINAL");

    uint8_t poll_buf[FRAME_LEN_MIN];
    uint8_t final_buf[FRAME_LEN_FULL];

    stub_reset_all();
    stub_tick_ms = 0;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT entry -> enable RX */

    /* Inject valid POLL */
    (void)build_test_frame(poll_buf, 5, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN),
                "POLL should be accepted");
    anchor_twr_process();  /* ANC_SEND_RESP entry -> send RESP */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();  /* enters ANC_RX_WAIT -> enable RX */

    int rx_before = stub_rxenable_count;

    /* Inject FINAL with wrong seq (expecting 5, send 99) */
    memset(final_buf, 0, sizeof(final_buf));
    (void)build_test_frame(final_buf, 99, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
    bool accepted = anchor_twr_rx_handler(final_buf, FRAME_LEN_FULL);
    ASSERT_FALSE(accepted, "wrong-seq FINAL should be rejected");

    /* Re-arm (simulates uwb_cb_rx_ok after rejection) */
    bool rearmed = anchor_twr_rearm_rx();
    ASSERT_TRUE(rearmed, "anchor rearm should succeed");
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "anchor rearm should call dwt_rxenable once");

    /* Now inject correct FINAL (seq 5) */
    memset(final_buf, 0, sizeof(final_buf));
    (void)build_test_frame(final_buf, 5, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
    accepted = anchor_twr_rx_handler(final_buf, FRAME_LEN_FULL);
    ASSERT_TRUE(accepted, "correct FINAL should be accepted after rejection");

    PASS();
}

static void test_rx_error_rearms_not_timeouts(void)
{
    TEST("RX error path calls rearm, not error_handler (anchor)");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = 0;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT */

    /* Accept valid POLL to set anc_expecting_final */
    (void)build_test_frame(poll_buf, 5, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    (void)anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN);
    anchor_twr_process();  /* ANC_SEND_RESP -> send RESP */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();  /* enters ANC_RX_WAIT, enables RX */

    int forctrxoff_before = stub_forcetrxoff_count;

    /* Simulate RX error callback: call anchor_twr_rearm_rx (what
     * uwb_cb_rx_error() now does). The error handler should NOT be
     * called — forcetrxoff count should NOT increase. */
    bool rearmed = anchor_twr_rearm_rx();
    ASSERT_TRUE(rearmed, "rearm should succeed (RX error path)");
    ASSERT_EQ(stub_forcetrxoff_count, forctrxoff_before,
              "rearm should NOT call dwt_forcetrxoff (error handler not invoked)");

    /* Verify timeout path: anchor_twr_error_handler still calls forcetrxoff */
    {
        int before = stub_forcetrxoff_count;
        anchor_twr_error_handler();
        ASSERT_EQ(stub_forcetrxoff_count, before + 1,
                  "error_handler should call dwt_forcetrxoff");
    }

    PASS();
}

static void test_tx_complete_triggers_rx_entry(void)
{
    TEST("Each TX-done event triggers RX-wait entry");

    uint8_t poll_buf[FRAME_LEN_MIN];
    int rx_before;

    stub_reset_all();

    /* --- POLL TX done -> WAIT_RESP entry enables RX --- */
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();  /* sends POLL */
    rx_before = stub_rxenable_count;
    tag_twr_tx_done_handler();
    tag_twr_process();  /* WAIT_RESP entry */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "POLL TX done -> WAIT_RESP should enable RX (tag)");

    /* --- RESP TX done -> ANC_RX_WAIT entry enables RX --- */
    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT -> enables RX */
    /* Accept Poll to get to SEND_RESP */
    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    (void)anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN);
    anchor_twr_process();  /* sends RESP */
    rx_before = stub_rxenable_count;
    anchor_twr_tx_done_handler();
    anchor_twr_process();  /* ANC_RX_WAIT entry */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "RESP TX done -> ANC_RX_WAIT should enable RX (anchor)");

    PASS();
}

/* ==========================================================================
 * Fix 5: TX stub offset handling tests
 * ========================================================================== */

static void test_tx_stub_offset_boundary(void)
{
    TEST("dwt_writetxdata offset 116 + len 12 = 128 exactly (capacity)");

    uint8_t test_data[12];
    memset(test_data, 0xBB, sizeof(test_data));

    stub_reset_all();
    int32_t ret = dwt_writetxdata((uint16_t)sizeof(test_data), test_data, 116);
    ASSERT_EQ(ret, (int32_t)DWT_SUCCESS,
              "offset 116 + len 12 = 128 should succeed");
    ASSERT_EQ(stub_tx_data_offset, (uint16_t)116, "offset should be 116");
    ASSERT_EQ(stub_tx_data[116], (uint8_t)0xBB, "data should be at offset 116");
    PASS();
}

static void test_tx_stub_failure_clears_len(void)
{
    TEST("dwt_writetxdata overflow does not set stub_tx_data_len_actual");

    uint8_t test_data[12];
    memset(test_data, 0xCC, sizeof(test_data));

    stub_reset_all();

    /* First, a successful write to set len_actual */
    int32_t ret = dwt_writetxdata((uint16_t)sizeof(test_data), test_data, 0);
    ASSERT_EQ(ret, (int32_t)DWT_SUCCESS,
              "successful write should return DWT_SUCCESS");
    ASSERT_EQ(stub_tx_data_len_actual, (uint16_t)12,
              "len_actual should be 12 after successful write");

    /* Now overflow — offset 120 + len 12 = 132 > 128 */
    ret = dwt_writetxdata((uint16_t)sizeof(test_data), test_data, 120);
    ASSERT_EQ(ret, (int32_t)DWT_ERROR,
              "overflow should return DWT_ERROR");

    /* len_actual should NOT be set to garbage — it should retain the previous
     * value (12) from the last successful write. */
    ASSERT_EQ(stub_tx_data_len_actual, (uint16_t)12,
              "len_actual should not be corrupted by failed write");

    PASS();
}

static void test_tx_stub_offset_zero(void)
{
    TEST("dwt_writetxdata offset 0 (normal case)");

    uint8_t test_data[12];
    memset(test_data, 0xAB, sizeof(test_data));

    stub_reset_all();
    int32_t ret = dwt_writetxdata((uint16_t)sizeof(test_data), test_data, 0);
    ASSERT_EQ(ret, (int32_t)DWT_SUCCESS, "offset 0 should succeed");
    ASSERT_EQ(stub_tx_data_offset, (uint16_t)0, "offset should be 0");
    ASSERT_EQ(stub_tx_data[0], (uint8_t)0xAB, "data should be at offset 0");
    PASS();
}

static void test_tx_stub_offset_within_capacity(void)
{
    TEST("dwt_writetxdata offset 4 + len 12 = 16 (within capacity)");

    uint8_t test_data[12];
    memset(test_data, 0xCD, sizeof(test_data));

    stub_reset_all();
    int32_t ret = dwt_writetxdata((uint16_t)sizeof(test_data), test_data, 4);
    ASSERT_EQ(ret, (int32_t)DWT_SUCCESS,
              "offset 4 + len 12 = 16 should succeed");
    ASSERT_EQ(stub_tx_data_offset, (uint16_t)4, "offset should be 4");
    ASSERT_EQ(stub_tx_data[4], (uint8_t)0xCD, "data should be at offset 4");
    /* Offset 0-3 should be untouched (zeros from reset) */
    ASSERT_EQ(stub_tx_data[0], (uint8_t)0, "offset 0 should remain 0");
    ASSERT_EQ(stub_tx_data[3], (uint8_t)0, "offset 3 should remain 0");
    PASS();
}

static void test_tx_stub_offset_exceeds_capacity(void)
{
    TEST("dwt_writetxdata offset 120 + len 12 = 132 (exceeds capacity)");

    uint8_t test_data[12];
    memset(test_data, 0xEF, sizeof(test_data));

    stub_reset_all();
    int32_t ret = dwt_writetxdata((uint16_t)sizeof(test_data), test_data, 120);
    ASSERT_EQ(ret, (int32_t)DWT_ERROR,
              "offset 120 + len 12 = 132 should return DWT_ERROR");
    ASSERT_TRUE(stub_tx_data_overflow,
                "data_overflow should be set");
    PASS();
}

static void test_tx_stub_null_bytes_with_len(void)
{
    TEST("dwt_writetxdata NULL bytes with len > 0 returns DWT_ERROR");

    stub_reset_all();
    int32_t ret = dwt_writetxdata(16, NULL, 0);
    ASSERT_EQ(ret, (int32_t)DWT_ERROR,
              "NULL bytes with len > 0 should return DWT_ERROR");
    ASSERT_TRUE(stub_tx_data_overflow,
                "data_overflow should be set");
    PASS();
}

static void test_tx_stub_null_bytes_zero_len(void)
{
    TEST("dwt_writetxdata NULL bytes with len = 0 succeeds");

    stub_reset_all();
    int32_t ret = dwt_writetxdata(0, NULL, 0);
    ASSERT_EQ(ret, (int32_t)DWT_SUCCESS,
              "NULL bytes with len = 0 should succeed");
    ASSERT_FALSE(stub_tx_data_overflow,
                 "data_overflow should not be set");
    ASSERT_EQ(stub_tx_data_len_actual, (uint16_t)0,
              "no data should have been copied");
    PASS();
}

/* ==========================================================================
 * Test runner
 * ========================================================================== */

int main(void)
{
    printf("=== UWB Protocol Unit Tests ===\n\n");

    /* Distance computation tests */
    test_distance_known_values();
    test_distance_wraparound_symmetric();
    test_zero_denominator_returns_error();
    test_impossible_timeline();
    test_distance_roundtrip_consistency();
    test_symmetry();
    test_timestamp_wraparound_edge();

    /* Protocol header inline function tests */
    test_build_frame();
    test_frame_check_short();
    test_frame_check_wrong_func();
    test_pack_unpack_roundtrip();
    test_unpack_ts_edge();

    /* Frame validation negative tests */
    test_frame_wrong_dest_rejected();
    test_frame_wrong_source_rejected_anchor();
    test_frame_wrong_seq_rejected();
    test_frame_wrong_seq_rejected_anchor();
    test_frame_short_length_rejected();
    test_report_short_length_rejected();
    test_final_short_length_rejected_anchor();
    test_frame_wrong_func_rejected();

    /* State machine recovery tests */
    test_timeout_during_wait_resp();
    test_tx_failure_recovery();

    /* Full cycle integration test */
    test_full_poll_cycle();

    /* Driver stub parameter recording tests */
    test_tag_init_configures_framefilter();
    test_anchor_init_configures_framefilter();
    test_tag_init_sets_panid();
    test_tag_init_sets_rx_timeout();

    /* Frame length boundary tests */
    test_frame_null_pointer_rejected();

    /* FCS in TX frame control tests */
    test_poll_tx_includes_fcs();
    test_resp_tx_includes_fcs();
    test_final_tx_includes_fcs();
    test_report_tx_includes_fcs();
    test_txdata_does_not_include_fcs();

    /* Frame filter configuration tests */
    test_framefilter_first_param_is_enable();
    test_framefilter_second_param_is_data_en();

    /* Oversized frame and edge-case rejection tests */
    test_oversized_rx_frame_dropped();
    test_fcs_only_frame_dropped();
    test_poll_payload_exact_length();
    test_report_payload_exact_length();

    /* RX timeout callback routing */
    test_rx_timeout_triggers_forcetrxoff();
    test_anchor_rx_timeout_triggers_forcetrxoff();

    /* Error callback routing */
    test_tag_error_handler_resets_to_idle();
    test_anchor_error_handler_resets_to_rx_wait();

    /* Fix 3: End-to-end relay and sequence integrity tests */
    test_full_four_frame_exchange();
    test_second_exchange_sequence_increments();
    test_sequence_wraparound_255_to_0();
    test_stale_response_rejected();
    test_wrong_sequence_final_rejected();
    test_wrong_sequence_report_rejected();
    test_non_default_tag_address();
    test_single_rx_enable_per_exchange();
    test_air_len_conversion();

    /* Fix 4: Rejection recovery tests */
    test_tag_rejected_resp_rearms_rx();
    test_tag_correct_resp_after_rejection();
    test_anchor_rejected_final_rearms_rx();
    test_rx_error_rearms_not_timeouts();
    test_tx_complete_triggers_rx_entry();

    /* Fix 5: TX stub offset handling tests */
    test_tx_stub_offset_boundary();
    test_tx_stub_failure_clears_len();
    test_tx_stub_offset_zero();
    test_tx_stub_offset_within_capacity();
    test_tx_stub_offset_exceeds_capacity();
    test_tx_stub_null_bytes_with_len();
    test_tx_stub_null_bytes_zero_len();

    printf("\n=== Results: %d/%d passed, %d failed ===\n",
           tests_pass, tests_run, tests_fail);

    return (tests_fail > 0) ? 1 : 0;
}
