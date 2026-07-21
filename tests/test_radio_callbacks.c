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
 * ========================================================================== */

#ifdef TAG_MODE

static void test_tag_wrong_seq_resp_rearms(void)
{
    TEST("TAG cb_rx_ok: wrong-seq RESP -> re-arm, correct RESP -> accepted");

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

    /* Now inject correct RESP (seq=0) */
    (void)build_test_frame(resp_correct, 0, FC_RESP, TAG_SHORT_ADDR, ANCHOR_ADDR(1));
    stub_set_rx_data(resp_correct, FRAME_LEN_MIN);

    {
        dwt_cb_data_t cb = {0};
        cb.datalength = (uint16_t)(FRAME_LEN_MIN + FCS_LEN);
        uwb_radio_test_invoke_rx_ok(&cb);
    }

    /* The tag state should have advanced to SEND_FINAL.
     * We verify by checking that a TX was queued (stub_tx_data_call_count > 0). */
    ASSERT_TRUE(stub_tx_data_call_count > 0,
                "correct RESP should advance state to SEND_FINAL");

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
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_wrong_seq_final_rearms(void)
{
    TEST("Anchor cb_rx_ok: wrong-seq FINAL -> re-arm, correct FINAL -> accepted");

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

    /* Now inject correct FINAL (seq=5) */
    memset(final_correct, 0, sizeof(final_correct));
    (void)build_test_frame(final_correct, 5, FC_FINAL, ANCHOR_ADDR(1), TAG_ADDR);
    stub_set_rx_data(final_correct, FRAME_LEN_FULL);

    {
        dwt_cb_data_t cb = {0};
        cb.datalength = (uint16_t)(FRAME_LEN_FULL + FCS_LEN);
        uwb_radio_test_invoke_rx_ok(&cb);
    }

    /* Anchor should have advanced to ANC_SEND_REPORT.
     * Verify by checking a TX was queued. */
    ASSERT_TRUE(stub_tx_data_call_count > 0,
                "correct FINAL should advance state to ANC_SEND_REPORT");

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
 * Test 5: Anchor — deadline expired does NOT re-arm
 * ========================================================================== */

#ifdef ANCHOR_MODE

static void test_anchor_deadline_expired_no_rearm(void)
{
    TEST("Anchor FINAL deadline expired -> re-arm returns false, timeout");

    uint8_t poll_buf[FRAME_LEN_MIN];

    stub_reset_all();
    stub_tick_ms = 0;

    anchor_twr_init(1);
    anchor_twr_process();  /* ANC_RX_WAIT entry */

    /* Inject POLL: sets anc_final_wait_start_ms = 0 */
    (void)build_test_frame(poll_buf, 0, FC_POLL, ANCHOR_ADDR(1), TAG_ADDR);
    ASSERT_TRUE(anchor_twr_rx_handler(poll_buf, FRAME_LEN_MIN), "POLL accepted");

    anchor_twr_process();          /* ANC_SEND_RESP entry */
    anchor_twr_tx_done_handler();  /* -> ANC_RX_WAIT */
    anchor_twr_process();          /* ANC_RX_WAIT entry */

    /* Advance tick past ANC_FINAL_DEADLINE_MS (50 ms) */
    stub_tick_ms = 50 + 1;

    /* Re-arm should return false (deadline expired) */
    ASSERT_FALSE(anchor_twr_rearm_rx(),
                 "re-arm should return false when deadline expired");

    /* Process should detect expired deadline and call error handler */
    anchor_twr_process();  /* during-state: anchor_final_wait_expired -> error handler */
    ASSERT_TRUE(stub_forcetrxoff_count >= 1,
                "deadline expiry should trigger error handler with forcetrxoff");

    PASS();
}

#endif /* ANCHOR_MODE */

/* ==========================================================================
 * Test 6: stub_rxenable_result = DWT_ERROR -> callback does not crash
 * ========================================================================== */

static void test_rxenable_failure(void)
{
    TEST("dwt_rxenable returns DWT_ERROR -> re-arm returns false");

    stub_reset_all();
    stub_rxenable_result = (int)DWT_ERROR;

    /* TAG re-arm with rxenable failure */
    {
        tag_twr_init(TAG_SHORT_ADDR);
        tag_twr_process();          /* IDLE -> SEND_POLL */
        tag_twr_tx_done_handler();  /* -> WAIT_RESP */
        tag_twr_process();          /* WAIT_RESP entry */

        /* Force re-arm: should return false due to rxenable failure */
        bool rearmed = tag_twr_rearm_rx();
        ASSERT_FALSE(rearmed,
                     "tag re-arm should return false when rxenable fails");
    }

    /* Anchor re-arm with rxenable failure */
    stub_reset_all();
    stub_rxenable_result = (int)DWT_ERROR;
    {
        anchor_twr_init(1);
        anchor_twr_process();  /* ANC_RX_WAIT entry */
        (void)anchor_twr_rearm_rx();  /* fails, sets anc_rx_failed */

        /* A second re-arm should also return false while in failed state */
        bool rearmed = anchor_twr_rearm_rx();
        ASSERT_FALSE(rearmed,
                     "anchor re-arm should return false when anc_rx_failed");

        /* forcetrxoff should have been called (once per failure) */
        ASSERT_TRUE(stub_forcetrxoff_count >= 1,
                    "rxenable failure should call forcetrxoff on anchor");
    }

    PASS();
}

/* ==========================================================================
 * Test runner
 * ========================================================================== */

int main(void)
{
#ifdef TAG_MODE
    printf("=== TAG Radio Callback Tests ===\n\n");
    test_tag_wrong_seq_resp_rearms();
    test_tag_short_air_len_rearms();
#else
    printf("=== Anchor Radio Callback Tests ===\n\n");
    test_anchor_wrong_seq_final_rearms();
    test_anchor_rx_error_during_final_wait();
    test_anchor_deadline_expired_no_rearm();
#endif
    test_rxenable_failure();

    printf("\n=== Results: %d/%d passed, %d failed ===\n",
           tests_pass, tests_run, tests_fail);

    return (tests_fail > 0) ? 1 : 0;
}
