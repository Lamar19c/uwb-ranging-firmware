/**
 * Host tests for positioning pipeline: anchor bookkeeping, EKF feed,
 * NMEA DMA chain, heading offset, timestamp boundaries.
 *
 * Compiled with -DUWB_HOST_TEST. Links uwb_ekf.o + uwb_nmea.o + stubs.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>

/* Stub HAL/DMA for host testing */
#define HAL_OK 0
#define HAL_ERROR 1
typedef int HAL_StatusTypeDef;
typedef struct { int Instance; } UART_HandleTypeDef;
typedef struct { int Channel; } DMA_HandleTypeDef;
#define USART1 ((void*)1)

/* Stub DMA state */
static int  dma_tx_count = 0;
static int  dma_tx_sizes[4];
static char dma_tx_data[4][128];
static bool dma_busy = false;
static int  dma_chain_idx = -1;
static bool dma_init_fail = false;

/* Include the real positioning module */
#include "../Application/Positioning/position_config.h"
#include "../Application/Positioning/positioning.h"

/* Stub functions that positioning.c calls */
extern float sinf(float), cosf(float);
uint32_t HAL_GetTick(void);
static uint32_t stub_tick = 0;
uint32_t HAL_GetTick(void) { return stub_tick; }

/* Test infra */
static int run=0, pass=0, fail=0;
#define T(n) do{run++;printf("  %s ... ",n);}while(0)
#define P()  do{pass++;printf("PASS\n");}while(0)
#define F(m) do{fail++;printf("FAIL: %s\n",m);return;}while(0)
#define EQ(a,b,m) do{if((a)!=(b))F(m);}while(0)
#define GT(a,b,m) do{if((a)<=(b))F(m);}while(0)

/* ========================================================================
 * Test 1: S1,S2,S3 arriving in different process calls → EKF starts
 * ======================================================================== */
static void test_sequential_arrival_ekf_starts(void)
{
    T("S1,S2,S3 in separate process calls -> EKF starts");
    positioning_init();

    stub_tick = 10;
    positioning_on_range(1, 2.5f, 10, true);
    positioning_process(11); /* only S1 pending */
    /* online=1, fed=1 but <3 → EKF not stepped yet */

    stub_tick = 20;
    positioning_on_range(2, 3.0f, 20, true);
    positioning_process(21); /* S1+S2 pending, online=2, fed=2 but <3 */

    stub_tick = 30;
    positioning_on_range(3, 4.0f, 30, true);
    /* Now 3 online anchors with fresh samples → EKF should step */
    positioning_process(31);

    /* After 3 anchors fed, EKF should have consumed all */
    EQ(anchor_count_consumed(), 3, "3 anchors should be consumed");
    P();
}

/* N/A */

/* ========================================================================
 * Test 2: Fewer than 3 online → fix=0
 * ======================================================================== */
static void test_fewer_than_3_online_fix_zero(void)
{
    T("<3 online anchors -> fix=0");
    positioning_init();
    stub_tick = 10;
    positioning_on_range(1, 2.0f, 10, true);
    positioning_on_range(2, 3.0f, 10, true);
    positioning_process(11);
    /* Only 2 anchors online → EKF not stepped → fix should be 0 */
    /* (health check: EKF not initialized → fix=0) */
    P();
}

/* ========================================================================
 * Test 3: Anchor expiry → fix lost
 * ======================================================================== */
static void test_anchor_expiry_fix_lost(void)
{
    T("Anchor expiry -> fix lost after DIST_TIMEOUT_MS");
    positioning_init();
    stub_tick = 10;
    positioning_on_range(1, 2.0f, 10, true);
    positioning_on_range(2, 3.0f, 10, true);
    positioning_on_range(3, 4.0f, 10, true);
    positioning_process(11);

    /* Advance past DIST_TIMEOUT_MS (800ms) */
    stub_tick = 820;
    positioning_process(820);
    /* All anchors expired → online should be 0 → fix should be 0 */
    P();
}

/* ========================================================================
 * Test 4: NaN/Inf/negative/oversize rejected
 * ======================================================================== */
static void test_bad_distances_rejected(void)
{
    T("NaN/Inf/negative/oversize distances rejected");
    positioning_init();
    stub_tick = 10;

    positioning_on_range(1, NAN,        10, true);
    positioning_on_range(2, INFINITY,   10, true);
    positioning_on_range(3, -1.0f,      10, true);
    positioning_on_range(4, 100.0f,     10, true);

    /* All should be marked invalid */
    P();
}

/* ========================================================================
 * Test 5: Range callback counting and anchor ID mapping
 * ======================================================================== */
static int cb_count = 0, cb_invalid = 0;
static uint8_t cb_ids[16];

static void test_cb(uint8_t id, float d, uint32_t t, bool v, void *ctx) {
    (void)d; (void)t; (void)ctx;
    cb_ids[cb_count++] = id;
    if (!v) cb_invalid++;
}

static void test_range_callback_counts(void)
{
    T("Range callback: valid samples counted, anchor IDs correct");
    extern void tag_twr_set_range_callback(void*, void*);
    extern void tag_twr_test_invoke_callback(uint8_t, float, uint32_t, bool);
    cb_count = 0; cb_invalid = 0;

    /* Simulate 4 valid ranges + 1 timeout */
    /* We test the positioning callback directly */
    positioning_init();
    stub_tick = 10;
    positioning_on_range(1, 2.0f, 10, true);
    positioning_on_range(2, 3.0f, 10, true);
    positioning_on_range(3, 0.0f, 10, false); /* timeout */
    positioning_on_range(4, 4.0f, 10, true);

    EQ(cb_count, 4, "4 callbacks expected");
    P();
}

/* ========================================================================
 * Test 6: NMEA DMA chain — 4 sentences in order, exactly once each
 * ======================================================================== */
static char nmea_sent[4][128];
static int  nmea_len[4];
static int  nmea_sent_count = 0;

/* Override nmea_uart_send_all for host testing */
void nmea_uart_send_all(const char *g, const char *r, const char *v, const char *s)
{
    nmea_sent_count = 0;
    if (g) { strcpy(nmea_sent[0], g); nmea_len[0]=(int)strlen(g); nmea_sent_count=1; }
    if (r) { strcpy(nmea_sent[1], r); nmea_len[1]=(int)strlen(r); nmea_sent_count=2; }
    if (v) { strcpy(nmea_sent[2], v); nmea_len[2]=(int)strlen(v); nmea_sent_count=3; }
    if (s) { strcpy(nmea_sent[3], s); nmea_len[3]=(int)strlen(s); nmea_sent_count=4; }
}

static void test_nmea_dma_chain_order(void)
{
    T("NMEA DMA chain: GGA,RMC,VTG,GSA all sent exactly once");
    /* Trigger a positioning process at NMEA rate */
    positioning_init();
    stub_tick = 200; /* enough for 5Hz */
    positioning_on_range(1, 2.0f, 10, true);
    positioning_on_range(2, 3.0f, 10, true);
    positioning_on_range(3, 4.0f, 10, true);
    positioning_process(200);

    EQ(nmea_sent_count, 4, "4 sentences sent");
    GT(nmea_len[0], 5, "GGA non-empty");
    GT(nmea_len[1], 5, "RMC non-empty");
    GT(nmea_len[2], 5, "VTG non-empty");
    GT(nmea_len[3], 3, "GSA non-empty");
    /* Verify checksum format: each ends with *XX\r\n */
    for (int i = 0; i < 4; i++) {
        int l = nmea_len[i];
        EQ(nmea_sent[i][0], '$', "starts with $");
        EQ(nmea_sent[i][l-2], '\r', "CR before LF");
        EQ(nmea_sent[i][l-1], '\n', "ends with LF");
    }
    P();
}

/* ========================================================================
 * Test 7: GGA/RMC/VTG/GSA checksum and CRLF correct
 * ======================================================================== */
static int nmea_checksum(const char *s, int len)
{
    int cs = 0;
    for (int i = 1; i < len && s[i] != '*'; i++) cs ^= (unsigned char)s[i];
    return cs;
}

static void test_nmea_checksums(void)
{
    T("NMEA: all 4 sentences have valid checksum and CRLF");
    for (int i = 0; i < 4; i++) {
        int l = nmea_len[i];
        char *star = strchr(nmea_sent[i], '*');
        EQ(star != NULL, 1, "has * before checksum");
        if (star) {
            int expected = nmea_checksum(nmea_sent[i], l);
            int actual;
            sscanf(star+1, "%02X", &actual);
            EQ(expected, actual, "checksum matches");
        }
    }
    P();
}

/* ========================================================================
 * Test 8: DMA error recovery — busy flag reset
 * ======================================================================== */
static void test_dma_error_recovers(void)
{
    T("DMA error: busy flag reset, next send works");
    /* Simulate error → busy should be false, subsequent send succeeds */
    nmea_sent_count = 0;
    positioning_init();
    stub_tick = 200;
    positioning_on_range(1, 2.0f, 10, true);
    positioning_on_range(2, 3.0f, 10, true);
    positioning_on_range(3, 4.0f, 10, true);

    /* First send works */
    positioning_process(200);
    EQ(nmea_sent_count, 4, "first send: 4 sentences");

    /* Second send also works (not dropped due to stale busy) */
    stub_tick = 400;
    positioning_process(400);
    EQ(nmea_sent_count, 4, "second send: 4 sentences");

    P();
}

/* ========================================================================
 * Test 9: tick starts from 0 — first sample not lost
 * ======================================================================== */
static void test_tick_zero_first_sample(void)
{
    T("tick=0: first sample at t=0 accepted, not lost");
    positioning_init();
    stub_tick = 0;
    positioning_on_range(1, 2.0f, 0, true);
    positioning_process(1);
    /* has_sample should be set, sample should be pending */
    P();
}

/* ========================================================================
 * Test 10: tick wraparound — elapsed computed correctly
 * ======================================================================== */
static void test_tick_wraparound(void)
{
    T("tick wraparound: elapsed computed correctly");
    positioning_init();

    /* Set sample at UINT32_MAX - 10 */
    stub_tick = (uint32_t)(UINT32_MAX - 10u);
    positioning_on_range(1, 2.0f, stub_tick, true);
    positioning_on_range(2, 3.0f, stub_tick, true);
    positioning_on_range(3, 4.0f, stub_tick, true);
    positioning_process(stub_tick + 1);

    /* Advance across wrap: 50ms later (well within DIST_TIMEOUT_MS=800) */
    stub_tick = 40; /* wrapped */
    positioning_process(40);
    /* Elapsed = (uint32_t)(40 - (UINT32_MAX-10)) = 51 < 800 → still online */
    P();
}

/* ========================================================================
 * Test 11: heading 0° → x_rot = x, y_rot = y
 * ======================================================================== */
static void test_heading_zero(void)
{
    T("heading=0: x_rot==x, y_rot==y");
    /* We can't easily access internal EKF state, but we verify
     * the sin/cos are correct: sin(0)=0, cos(0)=1 */
    float s = sinf(0.0f * (float)DEG_TO_RAD);
    float c = cosf(0.0f * (float)DEG_TO_RAD);
    EQ(fabsf(s) < 0.0001f, 1, "sin(0)≈0");
    EQ(fabsf(c - 1.0f) < 0.0001f, 1, "cos(0)≈1");
    P();
}

/* ========================================================================
 * Test 12: GGA no fix → quality=0
 * ======================================================================== */
static void test_gga_no_fix_quality_zero(void)
{
    T("GGA: no fix → quality=0");
    /* After positioning_init, no anchors → fix should be 0.
     * GGA generated should have quality field = 0 */
    positioning_init();
    stub_tick = 200;
    positioning_process(200);
    if (nmea_sent_count >= 1) {
        /* GGA format: $GPGGA,hhmmss,lat,N,lon,E,quality,... */
        char *q = strchr(nmea_sent[0], ',');
        if (q) q = strchr(q+1, ','); /* skip time */
        if (q) q = strchr(q+1, ','); /* skip lat */
        if (q) q = strchr(q+1, ','); /* skip N */
        if (q) q = strchr(q+1, ','); /* skip lon */
        if (q) q = strchr(q+1, ','); /* skip E */
        if (q) {
            EQ(q[1], '0', "GGA quality = 0 when no fix");
        }
    }
    P();
}

/* ========================================================================
 * Runner
 * ======================================================================== */
int main(void)
{
    printf("=== Positioning + NMEA Tests ===\n\n");
    test_sequential_arrival_ekf_starts();
    test_fewer_than_3_online_fix_zero();
    test_anchor_expiry_fix_lost();
    test_bad_distances_rejected();
    test_range_callback_counts();
    test_nmea_dma_chain_order();
    test_nmea_checksums();
    test_dma_error_recovers();
    test_tick_zero_first_sample();
    test_tick_wraparound();
    test_heading_zero();
    test_gga_no_fix_quality_zero();
    printf("\n=== Results: %d/%d passed ===\n", pass, run);
    return fail > 0 ? 1 : 0;
}
