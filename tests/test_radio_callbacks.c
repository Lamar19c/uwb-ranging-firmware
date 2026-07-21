/**
 * @file    test_radio_callbacks.c
 * @brief   Host-runnable tests for the production uwb_cb_rx_ok / uwb_cb_rx_error
 *          callbacks.
 *
 * Compiled twice (TAG_MODE + ANCHOR_MODE) by the Makefile test target.
 * Links against the production uwb_radio.c (no UWB_STUB_MODE, with UWB_HOST_TEST)
 * and uwb_twr.c, plus stub driver implementations from uwb_stubs.c.
 */

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "uwb_protocol.h"
#include "uwb_twr.h"
#include "uwb_radio.h"

/* Stub recording state for assertions */
#include "uwb_stubs.h"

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

/* ==========================================================================
 * Helper -- build a test frame with configurable source address
 * ========================================================================== */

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
 * Test 1: TAG — wrong-seq RESP re-arms, correct RESP accepted
 *         Enhanced: precise assertions on re-arm count and TX content.
 * ========================================================================== */

#ifdef TAG_MODE

static void test_tag_wrong_seq_resp_rearms(void)
{
    TEST("TAG cb_rx_ok: wrong-seq RESP -> re-arm, correct RESP -> accepted, TX is FC_FINAL");

    uint8_t resp_wrong[FRAME_LEN_MIN];
    uint8_t resp_correct[FRAME_LEN_MIN];

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();          /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */
    tag_twr_process();          /* WAIT_RESP entry: enables RX */

    int rx_before = stub_rxenable_count;

    /* Inject wrong-seq RESP (seq=99, expected=0) via callback */
    (void)build_test_frame(resp_wrong, 99, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    stub_set_rx_data(resp_wrong, FRAME_LEN_MIN);

    {
        dwt_cb_data_t cb = {0};
        cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
        uwb_radio_test_invoke_rx_ok(&cb);
    }

    /* Re-arm should have been called: rxenable_count increased by 1 */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "wrong-seq RESP should trigger 1 re-arm");

    /* Now inject correct RESP (seq=0) via callback.
     * Save tx_before and rxenable_before to verify accepted frame does NOT re-arm. */
    int tx_before      = stub_tx_data_call_count;
    int rxenable_before = stub_rxenable_count;

    (void)build_test_frame(resp_correct, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    stub_set_rx_data(resp_correct, FRAME_LEN_MIN);

    {
        dwt_cb_data_t cb = {0};
        cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
        uwb_radio_test_invoke_rx_ok(&cb);
    }

    /* Accepted frame must NOT re-arm RX */
    ASSERT_EQ(stub_rxenable_count, rxenable_before,
              "accepted RESP should NOT re-arm RX");

    /* After tag_twr_process(), a Final TX must have been queued */
    tag_twr_process();  /* enters SEND_FINAL, sends FINAL */
    ASSERT_EQ(stub_tx_data_call_count, tx_before + 1,
              "accepted RESP should queue exactly 1 TX (Final)");
    ASSERT_EQ(stub_tx_data[9], (uint8_t)FC_FINAL,
              "new TX should be FC_FINAL");

    PASS();
}

#endif /* TAG_MODE */

/* ==========================================================================
 * Test 2: TAG — air_len < 2 -> re-arm, no crash
 * ========================================================================== */

#ifdef TAG_MODE

static void test_tag_short_air_len_rearms(void)
{
    TEST("TAG cb_rx_ok: air_len < FCS_LEN -> re-arm, no crash");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();          /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */
    tag_twr_process();          /* WAIT_RESP entry */

    int rx_before = stub_rxenable_count;

    /* Invoke callback with datalength < FCS_LEN (2) */
    {
        dwt_cb_data_t cb = {0};
        cb.datalength = 1;  /* less than FCS_LEN */
        uwb_radio_test_invoke_rx_ok(&cb);
    }

    /* Should have re-armed (rxenable_count + 1) */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "air_len < FCS_LEN should trigger 1 re-arm");

    PASS();
}

#endif /* TAG_MODE */

/* ==========================================================================
 * Test 3: Anchor — wrong-seq FINAL re-arms, correct FINAL accepted
 *         Enhanced: precise assertions on re-arm count and TX content.
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_wrong_seq_final_rearms(void)
{
    TEST("Anchor cb_rx_ok: wrong-seq FINAL -> re-arm, correct FINAL -> accepted, TX is FC_REPORT");

    uint8_t poll_buf[FRAME_LEN_MIN];
    uint8_t final_wrong[FRAME_LEN_FULL];
    uint8_t final_correct[FRAME_LEN_FULL];

    stub_reset_all();
    stub_tick_ms = 0;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT entry */

    /* Inject valid POLL */
    (void)build_test_frame(poll_buf, 5, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    {
        bool ok = anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN);
        ASSERT_TRUE(ok, "POLL should be accepted");
    }

    anchor_twr_process();          /* ANC_SEND_RESP entry */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();          /* ANC_RX_WAIT entry: enables RX */

    int rx_before = stub_rxenable_count;

    /* Inject wrong-seq FINAL (seq=99, expected=5) via callback */
    memset(final_wrong, 0, sizeof(final_wrong));
    (void)build_test_frame(final_wrong, 99, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
    stub_set_rx_data(final_wrong, FRAME_LEN_FULL);

    {
        dwt_cb_data_t cb = {0};
        cb.datalength = (uint16_t)(FRAME_LEN_FULL + FCS_LEN);
        uwb_radio_test_invoke_rx_ok(&cb);
    }

    /* Re-arm should have been called */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "wrong-seq FINAL should trigger 1 re-arm");

    /* Now inject correct FINAL (seq=5) via callback.
     * Save tx_before and rxenable_before. */
    int tx_before       = stub_tx_data_call_count;
    int rxenable_before  = stub_rxenable_count;

    memset(final_correct, 0, sizeof(final_correct));
    (void)build_test_frame(final_correct, 5, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
    stub_set_rx_data(final_correct, FRAME_LEN_FULL);

    {
        dwt_cb_data_t cb = {0};
        cb.datalength = (uint16_t)(FRAME_LEN_FULL + FCS_LEN);
        uwb_radio_test_invoke_rx_ok(&cb);
    }

    /* Accepted frame must NOT re-arm RX */
    ASSERT_EQ(stub_rxenable_count, rxenable_before,
              "accepted FINAL should NOT re-arm RX");

    /* After anchor_twr_process(), a Report TX must have been queued */
    anchor_twr_process();  /* enters ANC_SEND_REPORT, sends REPORT */
    ASSERT_EQ(stub_tx_data_call_count, tx_before + 1,
              "accepted FINAL should queue exactly 1 TX (Report)");
    ASSERT_EQ(stub_tx_data[9], (uint8_t)FC_REPORT,
              "new TX should be FC_REPORT");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 4: Anchor — rx_error during FINAL wait re-arms, deadline unchanged
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_rx_error_during_final_wait(void)
{
    TEST("Anchor cb_rx_error: FINAL wait -> re-arm, deadline unchanged");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = 0;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT entry */

    /* Inject valid POLL to set anc_expecting_final */
    (void)build_test_frame(poll_buf, 3, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN), "POLL accepted");

    anchor_twr_process();          /* ANC_SEND_RESP entry */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();          /* ANC_RX_WAIT entry: enables RX */

    int rx_before = stub_rxenable_count;
    int forcetrxoff_before = stub_forcetrxoff_count;

    /* Invoke rx_error callback */
    {
        dwt_cb_data_t cb = {0};
        uwb_radio_test_invoke_rx_error(&cb);
    }

    /* Should have re-armed (rxenable_count + 1),
     * and NOT called error handler (forcetrxoff unchanged). */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "RX error during FINAL wait should re-arm RX");
    ASSERT_EQ(stub_forcetrxoff_count, forcetrxoff_before,
              "RX error re-arm should NOT call forcetrxoff");

    /* Deadline should still be active: re-arm should succeed */
    ASSERT_TRUE(anchor_twr_rearm_rx(),
                "re-arm should succeed (deadline not expired)");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 5A: Anchor — process detects deadline (production path, no re-arm)
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_process_detects_deadline(void)
{
    TEST("Anchor process detects expired Final deadline -> timeout recovery");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = 0;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT entry */

    /* Inject POLL: sets anc_final_wait_start_ms = 0, anc_expecting_final = true */
    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN), "POLL accepted");

    anchor_twr_process();          /* ANC_SEND_RESP entry */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();          /* ANC_RX_WAIT entry: enables RX */

    int forctrxoff_before = stub_forcetrxoff_count;

    /* Advance tick past ANC_FINAL_DEADLINE_MS (50 ms).
     * Do NOT call rearm — only call process. */
    stub_tick_ms = 50 + 1;

    /* During-state action in ANC_RX_WAIT should detect expired deadline */
    anchor_twr_process();

    /* Error handler should have been called (calls dwt_forcetrxoff) */
    ASSERT_EQ(stub_forcetrxoff_count, forctrxoff_before + 1,
              "process should trigger error handler on deadline expiry");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 5A2: Anchor — wraparound: process does NOT timeout when elapsed < 50
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_deadline_wraparound_not_expired_process(void)
{
    TEST("Anchor process: wraparound, elapsed < 50ms -> no timeout");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = (uint32_t)(UINT32_MAX - 20);

    anchor_twr_init(1);
    anchor_twr_process();
    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN), "POLL accepted");
    anchor_twr_process();
    anchor_twr_tx_done_handler();
    anchor_twr_process();

    int forctrxoff_before = stub_forcetrxoff_count;
    /* Advance: (UINT32_MAX - 20) + 48 = UINT32_MAX + 28 -> wraps to 28.
     * Elapsed = (uint32_t)(28 - (UINT32_MAX - 20)) = 49 < 50, NOT expired. */
    stub_tick_ms = 28;

    anchor_twr_process();  /* during-state: anchor_final_wait_expired returns false */
    ASSERT_EQ(stub_forcetrxoff_count, forctrxoff_before,
              "elapsed < 50ms across wraparound should NOT trigger timeout");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 5B: Anchor — re-arm refuses on expired deadline
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_rearm_refuses_on_deadline(void)
{
    TEST("Anchor re-arm returns false when Final deadline expired");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = 0;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT entry */

    /* Inject POLL */
    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN), "POLL accepted");

    anchor_twr_process();          /* ANC_SEND_RESP entry */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();          /* ANC_RX_WAIT entry: enables RX */

    int tx_before      = stub_tx_data_call_count;
    int rx_before      = stub_rxenable_count;

    /* Advance tick past deadline */
    stub_tick_ms = 50 + 1;

    /* Re-arm should return false (deadline expired) */
    ASSERT_FALSE(anchor_twr_rearm_rx(),
                 "re-arm should return false when deadline expired");

    /* TX and RX counts should be unchanged (re-arm did nothing useful) */
    ASSERT_EQ(stub_tx_data_call_count, tx_before,
              "TX count should not change on failed re-arm");
    ASSERT_EQ(stub_rxenable_count, rx_before,
              "RX enable count should not change on failed re-arm");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 5C: Anchor — wraparound: process detects deadline near UINT32_MAX
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_deadline_wraparound_process(void)
{
    TEST("Anchor process detects deadline across 32-bit tick wraparound");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = UINT32_MAX - 20;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT entry */

    /* Inject POLL: anc_final_wait_start_ms = UINT32_MAX - 20 */
    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN), "POLL accepted");

    anchor_twr_process();          /* ANC_SEND_RESP entry */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();          /* ANC_RX_WAIT entry: enables RX */

    int forctrxoff_before = stub_forcetrxoff_count;

    /* Advance tick past 50ms from UINT32_MAX-20:
     * (UINT32_MAX - 20) + 51 wraps to 31.
     * Unsigned: (uint32_t)(31 - (UINT32_MAX - 20)) = 31 + 21 = 52 >= 50. */
    stub_tick_ms = 31;

    /* Process should detect expired deadline */
    anchor_twr_process();

    ASSERT_TRUE(stub_forcetrxoff_count > forctrxoff_before,
                "process should trigger error handler across wraparound");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 5D: Anchor — wraparound: re-arm refuses near UINT32_MAX
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_deadline_wraparound_rearm(void)
{
    TEST("Anchor re-arm returns false across 32-bit tick wraparound");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = UINT32_MAX - 20;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT entry */

    /* Inject POLL: anc_final_wait_start_ms = UINT32_MAX - 20 */
    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN), "POLL accepted");

    anchor_twr_process();          /* ANC_SEND_RESP entry */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();          /* ANC_RX_WAIT entry: enables RX */

    int rx_before = stub_rxenable_count;

    /* Advance tick past 50ms from UINT32_MAX-20 */
    stub_tick_ms = 31;

    /* Re-arm should return false (deadline expired across wraparound) */
    ASSERT_FALSE(anchor_twr_rearm_rx(),
                 "re-arm should return false when deadline expired across wraparound");

    /* RX count should be unchanged (re-arm failed) */
    ASSERT_EQ(stub_rxenable_count, rx_before,
              "RX enable count should not change on failed re-arm across wraparound");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 5E: Anchor — wraparound: re-arm succeeds when elapsed < 50
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_deadline_wraparound_rearm_ok(void)
{
    TEST("Anchor re-arm succeeds across 32-bit tick wraparound when elapsed < 50");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = (uint32_t)(UINT32_MAX - 20);

    anchor_twr_init(1);
    anchor_twr_process();
    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN), "POLL accepted");
    anchor_twr_process();
    anchor_twr_tx_done_handler();
    anchor_twr_process();

    int rx_before = stub_rxenable_count;
    /* Advance 48ms: (UINT32_MAX-20)+48 wraps to 28, elapsed = 48 < 50 */
    stub_tick_ms = 28;

    ASSERT_TRUE(anchor_twr_rearm_rx(),
                "re-arm should succeed when elapsed < 50 across wraparound");
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "successful re-arm should increment rxenable_count");
    ASSERT_EQ(stub_rxenable_last_mode, (int)DWT_START_RX_IMMEDIATE,
              "re-arm should use DWT_START_RX_IMMEDIATE mode");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 6: Anchor — rxenable failure in callback, process recovery
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_rxenable_failure(void)
{
    TEST("Anchor: callback rearm fails -> process retries -> SAME exchange accepts FINAL");

    stub_reset_all();
    uint8_t poll_buf[FRAME_LEN_MIN];

    /* Phase 1: enter FINAL wait via production path (DWT_SUCCESS) */
    anchor_twr_init(1);
    anchor_twr_process();
    (void)build_test_frame(poll_buf, 5, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN), "POLL accepted");
    anchor_twr_process();           /* ANC_SEND_RESP */
    anchor_twr_tx_done_handler();   /* -> ANC_RX_WAIT */
    anchor_twr_process();           /* enables RX */

    /* Phase 2: set failure, inject wrong-seq FINAL via callback */
    stub_rxenable_result = (int)DWT_ERROR;
    int rx_before  = stub_rxenable_count;
    int foff_before = stub_forcetrxoff_count;

    { uint8_t fw[FRAME_LEN_FULL]; memset(fw, 0, sizeof(fw));
      (void)build_test_frame(fw, 99, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
      stub_set_rx_data(fw, FRAME_LEN_FULL);
      dwt_cb_data_t cb = {0}; cb.datalength = (uint16_t)(FRAME_LEN_FULL + FCS_LEN);
      uwb_radio_test_invoke_rx_ok(&cb); }

    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "callback: exactly 1 re-arm attempt");
    ASSERT_EQ(stub_forcetrxoff_count, foff_before,
              "callback: no forcetrxoff");

    /* Phase 3: fix rxenable, process retries once and succeeds.
     * Same exchange context intact (seq=5, anc_expecting_final=true). */
    stub_rxenable_result = 0;
    int rx_before2 = stub_rxenable_count;
    anchor_twr_process();
    ASSERT_EQ(stub_rxenable_count, rx_before2 + 1,
              "process: exactly 1 retry");
    ASSERT_EQ(stub_forcetrxoff_count, foff_before,
              "process: no extra forcetrxoff on success");

    /* Phase 4: correct FINAL (seq=5) in same exchange -> accepted, sends REPORT */
    int tx_before = stub_tx_data_call_count;
    { uint8_t fc[FRAME_LEN_FULL]; memset(fc, 0, sizeof(fc));
      (void)build_test_frame(fc, 5, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
      stub_set_rx_data(fc, FRAME_LEN_FULL);
      dwt_cb_data_t cb = {0}; cb.datalength = (uint16_t)(FRAME_LEN_FULL + FCS_LEN);
      uwb_radio_test_invoke_rx_ok(&cb); }
    anchor_twr_process();

    ASSERT_EQ(stub_tx_data_call_count, tx_before + 1,
              "correct FINAL accepted: REPORT sent");
    ASSERT_EQ(stub_tx_data[9], (uint8_t)FC_REPORT,
              "TX is FC_REPORT");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 7 (Fix 5): TAG — wrong-seq RESP with rxenable failure, no extra TX
 * ========================================================================== */

#ifdef TAG_MODE

static void test_tag_rxenable_failure_on_rejection(void)
{
    TEST("TAG: wrong-seq RESP with rxenable failure -> re-arm fails, no extra TX");

    uint8_t resp_wrong[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = 0;

    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();          /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();  /* -> WAIT_RESP */
    tag_twr_process();          /* WAIT_RESP entry: enables RX */

    /* Now make rxenable fail */
    stub_rxenable_result = (int)DWT_ERROR;

    int rx_before   = stub_rxenable_count;
    int tx_before   = stub_tx_data_call_count;

    /* Inject wrong-seq RESP via callback. The callback will call rearm,
     * which will call enable_rx_immediate() and fail. */
    (void)build_test_frame(resp_wrong, 99, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    stub_set_rx_data(resp_wrong, FRAME_LEN_MIN);

    {
        dwt_cb_data_t cb = {0};
        cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
        uwb_radio_test_invoke_rx_ok(&cb);
    }

    /* Re-arm was attempted (rxenable_count + 1) but failed. */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "re-arm should be attempted (rxenable_count + 1)");

    /* No extra TX should have been queued */
    ASSERT_EQ(stub_tx_data_call_count, tx_before,
              "failed re-arm should NOT queue extra TX");

    PASS();
}

/* ==========================================================================
 * Test TAG-4: rxenable failure → process retry → success → accept RESP → send FINAL
 * ========================================================================== */

static void test_tag_rxenable_failure_recovery_accept_resp(void)
{
    TEST("TAG: callback rearm fails -> process retries -> correct RESP accepted -> sends FINAL");

    uint8_t resp_wrong[FRAME_LEN_MIN], resp_correct[FRAME_LEN_MIN];

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();           /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();   /* -> WAIT_RESP */
    tag_twr_process();           /* WAIT_RESP entry: enables RX */

    /* Set rxenable failure, inject wrong-seq RESP via callback */
    stub_rxenable_result = (int)DWT_ERROR;
    int rx_before = stub_rxenable_count;
    int tx_before = stub_tx_data_call_count;

    (void)build_test_frame(resp_wrong, 99, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    stub_set_rx_data(resp_wrong, FRAME_LEN_MIN);
    { dwt_cb_data_t cb = {0}; cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
      uwb_radio_test_invoke_rx_ok(&cb); }

    ASSERT_EQ(stub_rxenable_count, rx_before + 1, "callback: exactly 1 re-arm attempt");
    ASSERT_EQ(stub_tx_data_call_count, tx_before, "callback: no TX");

    /* Fix rxenable. Process retries once, succeeds. */
    stub_rxenable_result = 0;
    int rx_before2 = stub_rxenable_count;
    tag_twr_process();
    ASSERT_EQ(stub_rxenable_count, rx_before2 + 1, "process: exactly 1 retry");

    /* Inject correct RESP (seq=0) — accepted, sends FINAL */
    (void)build_test_frame(resp_correct, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    stub_set_rx_data(resp_correct, FRAME_LEN_MIN);
    { dwt_cb_data_t cb = {0}; cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
      uwb_radio_test_invoke_rx_ok(&cb); }
    tag_twr_process();  /* enters SEND_FINAL, sends FINAL */

    ASSERT_EQ(stub_tx_data_call_count, tx_before + 1, "correct RESP: exactly 1 TX");
    ASSERT_EQ(stub_tx_data[9], (uint8_t)FC_FINAL, "TX is FC_FINAL");
    ASSERT_EQ(stub_tx_data[2], (uint8_t)0, "FINAL seq matches exchange");

    PASS();
}

/* ==========================================================================
 * Test TAG-5: callback not timed out, process timed out → no re-enable
 * ========================================================================== */

static void test_tag_process_timeout_no_reenable(void)
{
    TEST("TAG: callback rearm fails, process deadline expired -> no re-enable, timeout");

    uint8_t resp_wrong[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = 0;
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();           /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();   /* -> WAIT_RESP */
    tag_twr_process();           /* WAIT_RESP entry: enables RX at tick=0 */

    /* Inject wrong-seq RESP: callback rearm fails (rxenable=DWT_ERROR).
     * At this point, the software deadline has NOT expired (tick=0). */
    stub_rxenable_result = (int)DWT_ERROR;
    int rx_before = stub_rxenable_count;

    (void)build_test_frame(resp_wrong, 99, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    stub_set_rx_data(resp_wrong, FRAME_LEN_MIN);
    { dwt_cb_data_t cb = {0}; cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
      uwb_radio_test_invoke_rx_ok(&cb); }

    ASSERT_EQ(stub_rxenable_count, rx_before + 1, "callback: 1 re-arm attempt");

    /* Advance tick past deadline. Process must NOT re-enable. */
    stub_tick_ms = PER_ANCHOR_DEADLINE_MS + 1;
    int rx_before2 = stub_rxenable_count;
    tag_twr_process();

    ASSERT_EQ(stub_rxenable_count, rx_before2,
              "deadline expired: process must NOT re-enable RX");

    /* Next process enters TWR_TIMEOUT -> calls error_handler -> forcetrxoff */
    tag_twr_process();
    ASSERT_EQ(stub_forcetrxoff_count, 1,
              "TWR_TIMEOUT entry: exactly 1 forcetrxoff");

    PASS();
}

/* ==========================================================================
 * Test TAG-6: rxenable double failure → single forcetrxoff, anchor advances once
 * ========================================================================== */

static void test_tag_double_rxenable_failure_single_forcetrxoff(void)
{
    TEST("TAG: double rxenable fail -> single forcetrxoff, anchor advances once");

    uint8_t resp_wrong[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = 0;
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();           /* IDLE -> SEND_POLL, exchange_seq=0 */
    tag_twr_tx_done_handler();   /* -> WAIT_RESP */
    tag_twr_process();           /* WAIT_RESP entry: RX succeeds */

    /* Inject wrong-seq RESP: callback rearm fails (DWT_ERROR) */
    stub_rxenable_result = (int)DWT_ERROR;
    (void)build_test_frame(resp_wrong, 99, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    stub_set_rx_data(resp_wrong, FRAME_LEN_MIN);
    { dwt_cb_data_t cb = {0}; cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
      uwb_radio_test_invoke_rx_ok(&cb); }

    /* Process: recovery_pending retry fails.
     * during-state transitions to TWR_TIMEOUT WITHOUT calling error_handler.
     * Next process enters TWR_TIMEOUT: single forcetrxoff. */
    int rx_before = stub_rxenable_count;
    int foff_before = stub_forcetrxoff_count;
    tag_twr_process();  /* during-state: retry fails -> sets tag_state=TWR_TIMEOUT */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "during-state: exactly 1 retry attempt");
    ASSERT_EQ(stub_forcetrxoff_count, foff_before,
              "during-state: no forcetrxoff (TWR_TIMEOUT entry will do it)");

    /* Next process enters TWR_TIMEOUT -> exactly 1 forcetrxoff total */
    tag_twr_process();
    ASSERT_EQ(stub_forcetrxoff_count, foff_before + 1,
              "TWR_TIMEOUT entry: exactly 1 forcetrxoff total across entire failure chain");

    PASS();
}

/* ==========================================================================
 * Test TAG-7: error_handler + TWR_TIMEOUT = exactly 1 forcetrxoff
 * ========================================================================== */

static void test_tag_error_handler_single_forcetrxoff(void)
{
    TEST("TAG: error_handler then TWR_TIMEOUT -> total forcetrxoff = 1");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();           /* IDLE -> SEND_POLL */
    tag_twr_tx_done_handler();   /* -> WAIT_RESP */
    tag_twr_process();           /* WAIT_RESP entry: RX succeeds */

    /* Call error_handler directly (simulates RX timeout callback) */
    int foff_before = stub_forcetrxoff_count;
    tag_twr_error_handler();  /* sets tag_state=TWR_TIMEOUT, no force-off */
    ASSERT_EQ(stub_forcetrxoff_count, foff_before,
              "error_handler: no forcetrxoff (TWR_TIMEOUT entry does it)");

    /* Next process enters TWR_TIMEOUT */
    tag_twr_process();
    ASSERT_EQ(stub_forcetrxoff_count, foff_before + 1,
              "TWR_TIMEOUT entry: exactly 1 forcetrxoff total");

    PASS();
}

/* ==========================================================================
 * Test TAG-8: TX start failure -> 1 forcetrxoff total
 * ========================================================================== */

static void test_tag_tx_start_failure_single_forcetrxoff(void)
{
    TEST("TAG: TX start failure -> exactly 1 forcetrxoff");

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();           /* IDLE -> SEND_POLL (sends POLL) */
    tag_twr_tx_done_handler();   /* -> WAIT_RESP */
    tag_twr_process();           /* WAIT_RESP entry: RX succeeds */

    /* Inject correct RESP -> accepted, -> SEND_FINAL */
    { uint8_t resp[FRAME_LEN_MIN];
      (void)build_test_frame(resp, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
      stub_set_rx_data(resp, FRAME_LEN_MIN);
      dwt_cb_data_t cb = {0}; cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
      uwb_radio_test_invoke_rx_ok(&cb); }
    ASSERT_EQ(stub_tx_data_call_count, 1,
              "only POLL sent so far");

    /* Force TX start to fail */
    stub_starttx_result = (int)DWT_ERROR;
    int foff_before = stub_forcetrxoff_count;
    tag_twr_process();  /* SEND_FINAL entry: TX fails -> error_handler -> TWR_TIMEOUT */

    /* No force-off from error_handler. Next process does TWR_TIMEOUT entry. */
    ASSERT_EQ(stub_forcetrxoff_count, foff_before,
              "TX failure path: no forcetrxoff yet");
    tag_twr_process();  /* TWR_TIMEOUT entry */
    ASSERT_EQ(stub_forcetrxoff_count, foff_before + 1,
              "TWR_TIMEOUT entry: exactly 1 forcetrxoff total");

    PASS();
}

/* ==========================================================================
 * Test TAG-9: recovery double failure -> next POLL is to Anchor 2
 * ========================================================================== */

static void test_tag_double_failure_next_poll_to_anchor2(void)
{
    TEST("TAG: double failure -> next POLL destination is Anchor 2");

    uint8_t resp_wrong[FRAME_LEN_MIN];

    stub_reset_all();
    tag_twr_init(TAG_SHORT_ADDR);
    tag_twr_process();           /* IDLE -> SEND_POLL to anchor 1 */
    tag_twr_tx_done_handler();   /* -> WAIT_RESP */
    tag_twr_process();           /* WAIT_RESP entry: RX succeeds */

    /* Re-arm fails (DWT_ERROR), recovery retry also fails -> TIMEOUT.
     * TWR_TIMEOUT entry advances anchor index to 2. */
    stub_rxenable_result = (int)DWT_ERROR;
    (void)build_test_frame(resp_wrong, 99, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    stub_set_rx_data(resp_wrong, FRAME_LEN_MIN);
    { dwt_cb_data_t cb = {0}; cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
      uwb_radio_test_invoke_rx_ok(&cb); }
    tag_twr_process();  /* during-state: retry fails -> sets TWR_TIMEOUT */
    tag_twr_process();  /* TWR_TIMEOUT entry: force-off, advance to anchor 2 */

    /* Next process: TWR_IDLE -> SEND_POLL to anchor 2.
     * stub_tx_data[5:6] = destination short address, little-endian.
     * ANCHOR_ADDR(2) = 0x0003. */
    stub_rxenable_result = 0;
    tag_twr_process();  /* sends POLL to anchor 2 */
    ASSERT_TRUE(stub_tx_data_call_count > 0, "POLL should have been sent");
    { uint16_t dst = (uint16_t)(stub_tx_data[5] | (stub_tx_data[6] << 8));
      ASSERT_EQ(dst, ANCHOR_ADDR(2),
                "next POLL destination is Anchor 2 (index advanced once)"); }

    PASS();
}

#endif /* TAG_MODE */

/* ==========================================================================
 * Test 8 (Fix 5): Anchor — watchdog fires, rxenable fails, forcetrxoff once
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_watchdog_rxenable_failure(void)
{
    TEST("Anchor watchdog: rxenable fails -> forcetrxoff exactly once (not twice)");

    stub_reset_all();
    stub_tick_ms = 0;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT entry (rxenable succeeds by default) */

    /* Advance tick past watchdog (100 ms) */
    stub_tick_ms = 100 + 1;

    /* Make rxenable fail for the watchdog retry */
    stub_rxenable_result = (int)DWT_ERROR;

    int forctrxoff_before = stub_forcetrxoff_count;

    /* Process: watchdog fires, RX was enabled -> forcetrxoff once,
     * then re-enable fails -> anc_rx_enabled stays false, NO second forcetrxoff. */
    anchor_twr_process();

    /* Forcetrxoff should be called exactly once (not twice!) */
    ASSERT_EQ(stub_forcetrxoff_count, forctrxoff_before + 1,
              "watchdog rxenable failure should call forcetrxoff exactly once");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 9 (Fix 5): Recovery — after rxenable failure, next process retries
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_rxenable_recovery(void)
{
    TEST("Anchor rxenable recovery: after failure, next process retries and succeeds");

    stub_reset_all();
    stub_tick_ms = 0;

    anchor_twr_init(1);

    /* First entry: rxenable succeeds normally */
    anchor_twr_process();  /* ANC_RX_WAIT entry */

    /* Advance tick past watchdog */
    stub_tick_ms = 100 + 1;

    /* Make rxenable fail */
    stub_rxenable_result = (int)DWT_ERROR;

    /* Process: watchdog fires, rxenable fails */
    anchor_twr_process();

    int rx_before = stub_rxenable_count;

    /* Now make rxenable succeed again */
    stub_rxenable_result = 0;  /* DWT_SUCCESS */

    /* Next process call: watchdog still expired (anc_rx_start_ms not updated),
     * but anc_rx_enabled is false so skip forcetrxoff,
     * retry rxenable which now succeeds. */
    anchor_twr_process();

    /* Should have successfully re-enabled RX exactly once */
    ASSERT_EQ(stub_rxenable_count, rx_before + 1,
              "recovery should enable RX exactly once");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 7: Anchor idle listening — double enable failure, not deaf
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_idle_double_failure_not_deaf(void)
{
    TEST("Anchor idle: double rxenable failure via callback -> watchdog recovers");

    stub_reset_all();
    anchor_twr_init(1);
    anchor_twr_process();  /* entry: RX succeeds (DWT_SUCCESS) */

    /* Make rxenable fail, inject RX error via production callback.
     * Re-arm fails → anc_recovery_pending=true, anc_rx_enabled=false.
     * Callback must NOT call forcetrxoff. */
    stub_rxenable_result = (int)DWT_ERROR;
    { dwt_cb_data_t cb = {0};
      uwb_radio_test_invoke_rx_error(&cb); }

    /* Process: recovery_pending retry fails again (still DWT_ERROR).
     * anc_expecting_final=false → no error_handler, anc_rx_enabled stays false. */
    {
        int rx_before = stub_rxenable_count;
        anchor_twr_process();
        ASSERT_EQ(stub_rxenable_count, rx_before + 1,
                  "recovery_pending: exactly 1 retry attempt");
        ASSERT_EQ(stub_forcetrxoff_count, 0,
                  "no forcetrxoff: callback never force-offs, retry path doesn't either");
    }

    /* Fix rxenable, advance tick past watchdog.
     * anc_rx_enabled=false → skip forcetrxoff → enable succeeds. */
    stub_rxenable_result = 0;
    stub_tick_ms = 101;  /* past ANC_RX_WATCHDOG_MS (100) */
    {
        int rx_before = stub_rxenable_count;
        anchor_twr_process();
        ASSERT_EQ(stub_rxenable_count, rx_before + 1,
                  "watchdog: rxenable succeeds, anchor recovers");
    }

    /* Can accept valid POLL */
    {
        uint8_t pb[FRAME_LEN_MIN];
        (void)build_test_frame(pb, 7, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
        ASSERT_TRUE(anchor_twr_rx_handler(pb, FRAME_LEN_MIN),
                    "after double failure recovery, valid POLL accepted");
    }

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test runner
 * ========================================================================== */

int main(void)
{
#ifdef TAG_MODE
    printf("=== TAG Radio Callback Tests ===\n\n");
    test_tag_wrong_seq_resp_rearms();
    test_tag_short_air_len_rearms();
    test_tag_rxenable_failure_on_rejection();
    test_tag_rxenable_failure_recovery_accept_resp();
    test_tag_process_timeout_no_reenable();
    test_tag_double_rxenable_failure_single_forcetrxoff();
    test_tag_error_handler_single_forcetrxoff();
    test_tag_tx_start_failure_single_forcetrxoff();
    test_tag_double_failure_next_poll_to_anchor2();
#else
    printf("=== Anchor Radio Callback Tests ===\n\n");
    test_anchor_wrong_seq_final_rearms();
    test_anchor_rx_error_during_final_wait();
    test_anchor_process_detects_deadline();
    test_anchor_rearm_refuses_on_deadline();
    test_anchor_deadline_wraparound_not_expired_process();
    test_anchor_deadline_wraparound_process();
    test_anchor_deadline_wraparound_rearm();
    test_anchor_deadline_wraparound_rearm_ok();
    test_anchor_watchdog_rxenable_failure();
    test_anchor_rxenable_recovery();
    test_rxenable_failure();
    test_anchor_idle_double_failure_not_deaf();
#endif

    printf("\n=== Results: %d/%d passed, %d failed ===\n",
           tests_pass, tests_run, tests_fail);

    return (tests_fail > 0) ? 1 : 0;
}
