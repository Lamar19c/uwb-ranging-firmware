/**
 * @file    uwb_stubs.c
 * @brief   Host-test stub implementations for DW3000 driver and platform.
 *
 * Each stub records its parameters so that test_protocol.c can assert
 * on them after calling TWR state machine functions.
 */

#include "uwb_stubs.h"

#include <string.h>

/* ==========================================================================
 * Recorded state (defined here, declared extern in uwb_stubs.h)
 * ========================================================================== */

int      stub_starttx_result  = 0;
uint32_t stub_tick_ms         = 0;
uint32_t stub_rx_timestamp    = 0;
uint32_t stub_tx_timestamp    = 0;

uint16_t stub_ff_enable       = 0;
uint16_t stub_ff_mode         = 0;
int      stub_ff_call_count   = 0;

uint32_t stub_rx_timeout_val  = 0;
int      stub_rx_timeout_count = 0;

uint16_t stub_rx_segment      = 0;
int      stub_rx_ts_call_count = 0;

uint16_t stub_panid           = 0;
uint16_t stub_address16       = 0;

uint16_t stub_tx_fctrl_len    = 0;
uint16_t stub_tx_fctrl_offset = 0;
uint8_t  stub_tx_fctrl_ranging = 0;
int      stub_tx_fctrl_call_count = 0;

uint16_t stub_tx_data_len     = 0;
uint16_t stub_tx_data_offset  = 0;
int      stub_tx_data_call_count = 0;

uint8_t  stub_tx_data[STUB_TX_BUFFER_CAPACITY] = {0};
uint16_t stub_tx_data_len_actual = 0;
bool     stub_tx_data_overflow   = false;

uint8_t  stub_starttx_mode      = 0;

int      stub_rxenable_count    = 0;
int      stub_rxenable_last_mode = 0;
int      stub_rxenable_result   = 0;   /* 0 = DWT_SUCCESS */

int      stub_forcetrxoff_count = 0;

const dwt_callbacks_s *stub_callbacks_ptr = NULL;

/* ---- injectable RX data ---- */
uint8_t  stub_rx_buffer[STUB_RX_BUFFER_CAPACITY] = {0};
uint16_t stub_rx_buffer_len = 0;

int      stub_led_flash_count    = 0;
int      stub_led_on_count       = 0;
int      stub_led_off_count      = 0;
int      stub_led_tick_count     = 0;
int      stub_led_set_blink_count = 0;

/* ==========================================================================
 * Reset all recording state
 * ========================================================================== */

void stub_reset_all(void)
{
    stub_starttx_result     = 0;
    stub_tick_ms            = 0;
    stub_rx_timestamp       = 0;
    stub_tx_timestamp       = 0;

    stub_ff_enable          = 0;
    stub_ff_mode            = 0;
    stub_ff_call_count      = 0;

    stub_rx_timeout_val     = 0;
    stub_rx_timeout_count   = 0;

    stub_rx_segment         = 0;
    stub_rx_ts_call_count   = 0;

    stub_panid              = 0;
    stub_address16          = 0;

    stub_tx_fctrl_len        = 0;
    stub_tx_fctrl_offset     = 0;
    stub_tx_fctrl_ranging    = 0;
    stub_tx_fctrl_call_count = 0;

    stub_tx_data_len        = 0;
    stub_tx_data_offset     = 0;
    stub_tx_data_call_count = 0;

    memset(stub_tx_data, 0, sizeof(stub_tx_data));
    stub_tx_data_len_actual = 0;
    stub_tx_data_overflow   = false;

    stub_starttx_mode       = 0;

    stub_rxenable_count     = 0;
    stub_rxenable_last_mode = 0;
    stub_rxenable_result    = 0;

    stub_forcetrxoff_count  = 0;

    stub_callbacks_ptr      = NULL;

    memset(stub_rx_buffer, 0, sizeof(stub_rx_buffer));
    stub_rx_buffer_len      = 0;

    stub_led_flash_count     = 0;
    stub_led_on_count        = 0;
    stub_led_off_count       = 0;
    stub_led_tick_count      = 0;
    stub_led_set_blink_count = 0;
}

/* ==========================================================================
 * dw3000_port stub
 * ========================================================================== */

uint32_t dw3000_port_tick_ms(void)
{
    return stub_tick_ms;
}

/* ==========================================================================
 * dwt device API stubs
 * ========================================================================== */

void dwt_setpanid(uint16_t panID)
{
    stub_panid = panID;
}

void dwt_setaddress16(uint16_t shortAddress)
{
    stub_address16 = shortAddress;
}

void dwt_configureframefilter(uint16_t enabletype, uint16_t filtermode)
{
    stub_ff_enable     = enabletype;
    stub_ff_mode       = filtermode;
    stub_ff_call_count++;
}

void dwt_setrxtimeout(uint32_t rx_time)
{
    stub_rx_timeout_val = rx_time;
    stub_rx_timeout_count++;
}

int32_t dwt_writetxdata(uint16_t txDataLength, uint8_t *txDataBytes,
                        uint16_t txBufferOffset)
{
    stub_tx_data_len    = txDataLength;
    stub_tx_data_offset = txBufferOffset;
    stub_tx_data_call_count++;

    /* NULL buffer with non-zero length is an error */
    if (txDataBytes == NULL && txDataLength > 0) {
        stub_tx_data_overflow = true;
        return (int32_t)DWT_ERROR;
    }

    /* Check 16-bit overflow on offset + length */
    {
        uint32_t total = (uint32_t)txBufferOffset + (uint32_t)txDataLength;
        if (total > 0xFFFFu) {
            stub_tx_data_overflow = true;
            return (int32_t)DWT_ERROR;
        }
    }

    /* Check offset + length fits in the stub buffer */
    if ((uint32_t)txBufferOffset + (uint32_t)txDataLength
        > (uint32_t)STUB_TX_BUFFER_CAPACITY) {
        stub_tx_data_overflow = true;
        return (int32_t)DWT_ERROR;
    }

    /* Copy payload to the correct offset within the stub buffer */
    if (txDataBytes != NULL && txDataLength > 0) {
        memcpy(&stub_tx_data[txBufferOffset], txDataBytes, txDataLength);
        stub_tx_data_len_actual = txDataLength;
    } else {
        stub_tx_data_len_actual = 0;
    }

    return (int32_t)DWT_SUCCESS;
}

void dwt_writetxfctrl(uint16_t txFrameLength, uint16_t txBufferOffset,
                      uint8_t ranging)
{
    stub_tx_fctrl_len    = txFrameLength;
    stub_tx_fctrl_offset = txBufferOffset;
    stub_tx_fctrl_ranging = ranging;
    stub_tx_fctrl_call_count++;
}

int32_t dwt_starttx(uint8_t mode)
{
    stub_starttx_mode = mode;
    return stub_starttx_result;
}

int32_t dwt_rxenable(int32_t mode)
{
    stub_rxenable_last_mode = (int)mode;
    stub_rxenable_count++;
    return (int32_t)stub_rxenable_result;
}

void dwt_readrxdata(uint8_t *buffer, uint16_t length, uint16_t rxBufferOffset)
{
    if (!buffer || length == 0) return;
    if ((uint32_t)rxBufferOffset + (uint32_t)length > STUB_RX_BUFFER_CAPACITY) return;
    if (rxBufferOffset >= stub_rx_buffer_len) return;
    uint16_t avail = (uint16_t)(stub_rx_buffer_len - rxBufferOffset);
    uint16_t copy_len = (length < avail) ? length : avail;
    memcpy(buffer, stub_rx_buffer + rxBufferOffset, copy_len);
}

void stub_set_rx_data(const uint8_t *data, uint16_t len)
{
    if (data && len <= sizeof(stub_rx_buffer)) {
        memcpy(stub_rx_buffer, data, len);
        stub_rx_buffer_len = len;
    } else {
        stub_rx_buffer_len = 0;
    }
}

void dwt_forcetrxoff(void)
{
    stub_forcetrxoff_count++;
}

void dwt_setdelayedtrxtime(uint32_t starttime)
{
    (void)starttime;
}

uint32_t dwt_readtxtimestamplo32(void)
{
    return stub_tx_timestamp;
}

uint32_t dwt_readrxtimestamplo32(dwt_ip_sts_segment_e segment)
{
    stub_rx_segment = (uint16_t)segment;
    stub_rx_ts_call_count++;
    return stub_rx_timestamp;
}

void dwt_setcallbacks(dwt_callbacks_s *callbacks)
{
    stub_callbacks_ptr = callbacks;
}

/* ==========================================================================
 * LED manager stubs
 * ========================================================================== */

void led_flash(led_id_t id, uint8_t count, uint32_t duration_ms)
{
    (void)id;
    (void)count;
    (void)duration_ms;
    stub_led_flash_count++;
}

void led_set_blink(led_id_t id, uint32_t on_ms, uint32_t off_ms)
{
    (void)id;
    (void)on_ms;
    (void)off_ms;
    stub_led_set_blink_count++;
}

void led_on(led_id_t id)
{
    (void)id;
    stub_led_on_count++;
}

void led_off(led_id_t id)
{
    (void)id;
    stub_led_off_count++;
}

void led_tick(void)
{
    stub_led_tick_count++;
}

/* ==========================================================================
 * Additional stubs needed when compiling uwb_radio.c in host tests
 * (no UWB_STUB_MODE, with UWB_HOST_TEST)
 * ========================================================================== */

int32_t deca_platform_init(void)
{
    return (int32_t)DWT_SUCCESS;
}

int32_t dwt_initialise(int32_t mode)
{
    (void)mode;
    return (int32_t)DWT_SUCCESS;
}

uint32_t dwt_readdevid(void)
{
    return (uint32_t)DWT_DW3000_DEV_ID;
}

int32_t dwt_configure(dwt_config_t *config)
{
    (void)config;
    return (int32_t)DWT_SUCCESS;
}

void dwt_setrxantennadelay(uint16_t antennaDly)
{
    (void)antennaDly;
}

void dwt_settxantennadelay(uint16_t antennaDly)
{
    (void)antennaDly;
}

void dwt_setinterrupt(uint32_t bitmask_lo, uint32_t bitmask_hi,
                      dwt_INT_options_e INT_options)
{
    (void)bitmask_lo;
    (void)bitmask_hi;
    (void)INT_options;
}

void dwt_isr(void)
{
    /* no-op */
}

void dw3000_spi_slow_rate(void)
{
    /* no-op */
}

void dw3000_spi_fast_rate(void)
{
    /* no-op */
}

void reset_DWIC(void)
{
    /* no-op */
}

void wakeup_device_with_io(void)
{
    /* no-op */
}

/* Minimal HAL_NVIC stubs — uwb_radio_enable_interrupts calls these */
void HAL_NVIC_SetPriority(int irq, uint32_t preempt, uint32_t sub)
{
    (void)irq;
    (void)preempt;
    (void)sub;
}

void HAL_NVIC_EnableIRQ(int irq)
{
    (void)irq;
}

/* Dummy peripheral handles — main.h declares these as extern */
void *huart2 = NULL;
void *hi2c1  = NULL;
void *hspi1  = NULL;

void Error_Handler(void)
{
    /* no-op in test */
}
