/**
 * @file    uwb_stubs.h
 * @brief   Stub functions for DW3000 driver, platform, and LED manager.
 *
 * Provides host-compilable stub implementations of all functions that
 * uwb_twr.c calls through the driver and platform layers. Each stub
 * records its parameters so tests can assert on call history.
 *
 * The real deca_device_api.h is included (via the tests/stubs/ redirect)
 * so that enum constants like DWT_FF_DATA_EN are available to tests.
 *
 * Included by test_protocol.c to get access to the recorded state.
 */

#ifndef UWB_STUBS_H
#define UWB_STUBS_H

#include <stdint.h>
#include <stdbool.h>

/* Pull in real Qorvo API types and constants (DWT_FF_DATA_EN etc.) via
 * the test stub redirect at tests/stubs/deca_device_api.h */
#include "deca_device_api.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * Recorded parameter storage -- set by stubs, read by tests
 * ========================================================================== */

/** Controllable return value for dwt_starttx(). */
extern int      stub_starttx_result;

/** Mock tick counter for dw3000_port_tick_ms(). */
extern uint32_t stub_tick_ms;

/** Mock RX timestamp returned by dwt_readrxtimestamplo32. */
extern uint32_t stub_rx_timestamp;

/** Mock TX timestamp returned by dwt_readtxtimestamplo32. */
extern uint32_t stub_tx_timestamp;

/* ---- dwt_configureframefilter recorded parameters ---- */
extern uint16_t stub_ff_enable;
extern uint16_t stub_ff_mode;
extern int      stub_ff_call_count;

/* ---- dwt_setrxtimeout recorded parameter ---- */
extern uint32_t stub_rx_timeout_val;
extern int      stub_rx_timeout_count;

/* ---- dwt_readrxtimestamplo32 recorded parameter ---- */
extern uint16_t stub_rx_segment;
extern int      stub_rx_ts_call_count;

/* ---- dwt_setpanid recorded parameter ---- */
extern uint16_t stub_panid;

/* ---- dwt_setaddress16 recorded parameter ---- */
extern uint16_t stub_address16;

/* ---- dwt_writetxfctrl recorded parameters ---- */
extern uint16_t stub_tx_fctrl_len;
extern uint16_t stub_tx_fctrl_offset;
extern uint8_t  stub_tx_fctrl_ranging;
extern int      stub_tx_fctrl_call_count;

/* ---- dwt_writetxdata recorded parameters ---- */
extern uint16_t stub_tx_data_len;
extern uint16_t stub_tx_data_offset;
extern int      stub_tx_data_call_count;

/** Capacity and storage for actual TX payload bytes. */
#define STUB_TX_BUFFER_CAPACITY  128U
extern uint8_t  stub_tx_data[STUB_TX_BUFFER_CAPACITY];
extern uint16_t stub_tx_data_len_actual;
extern bool     stub_tx_data_overflow;

/* ---- dwt_starttx recorded mode ---- */
extern uint8_t  stub_starttx_mode;

/* ---- dwt_rxenable call counter ---- */
extern int      stub_rxenable_count;
extern int      stub_rxenable_last_mode;

/** Controllable return value for dwt_rxenable() (0 = DWT_SUCCESS). */
extern int      stub_rxenable_result;

/* ---- dwt_forcetrxoff call counter ---- */
extern int      stub_forcetrxoff_count;

/* ---- dwt_setcallbacks recorded parameter ---- */
extern const dwt_callbacks_s *stub_callbacks_ptr;

/* ---- LED call counters ---- */
extern int      stub_led_flash_count;
extern int      stub_led_on_count;
extern int      stub_led_off_count;
extern int      stub_led_tick_count;
extern int      stub_led_set_blink_count;

/* ---- injectable RX data for dwt_readrxdata stub ---- */
#define STUB_RX_BUFFER_CAPACITY  128U
extern uint8_t  stub_rx_buffer[STUB_RX_BUFFER_CAPACITY];
extern uint16_t stub_rx_buffer_len;

/** Set injectable RX data returned by the dwt_readrxdata stub. */
void stub_set_rx_data(const uint8_t *data, uint16_t len);

/** Reset all stub recording state to defaults. */
void stub_reset_all(void);

/* ==========================================================================
 * Non-Qorvo stubs (dw3000_port, LED manager)
 *
 * The dwt_* function declarations come from deca_device_api.h above.
 * ========================================================================== */

typedef int led_id_t;  /* Mirror Application/led_manager.h enum */

/* dw3000_port */
uint32_t dw3000_port_tick_ms(void);

/* LED manager */
void led_flash(led_id_t id, uint8_t count, uint32_t duration_ms);
void led_set_blink(led_id_t id, uint32_t on_ms, uint32_t off_ms);
void led_on(led_id_t id);
void led_off(led_id_t id);
void led_tick(void);

/* ==========================================================================
 * Radio test invoker — exposes production callbacks to host tests
 * ========================================================================== */

#ifdef UWB_HOST_TEST
void uwb_radio_test_invoke_rx_ok(const dwt_cb_data_t *data);
void uwb_radio_test_invoke_rx_error(const dwt_cb_data_t *data);
#endif

#ifdef __cplusplus
}
#endif

#endif /* UWB_STUBS_H */
