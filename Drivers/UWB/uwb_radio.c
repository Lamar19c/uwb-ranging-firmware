/**
 * @file    uwb_radio.c
 * @brief   DWM3000 radio initialisation and IRQ handling.
 *
 * Uses the real Qorvo DW3000 driver (v08.02.02).
 *
 * Hardware bindings (from shared_config.h):
 *   - SPI1  (PA4=CS, PA5=SCK, PA6=MISO, PA7=MOSI)
 *   - RSTN  (PB1)   — active-low reset
 *   - IRQ   (PB0)   — EXT0, falling-edge
 *   - WAKEUP(PB10)  — active-high wakeup pulse
 *
 * Two build modes, selected by UWB_STUB_MODE:
 *   - UWB_STUB_MODE defined: no real RF hardware access.
 *   - UWB_STUB_MODE not defined: full Qorvo driver initialisation.
 */

#include "uwb_radio.h"
#include "uwb_twr.h"
#include "deca_port.h"
#include "dw3000_port.h"
#include "deca_device_api.h"
#include "deca_platform.h"
#include "main.h"

#include "stm32f1xx_hal.h"

#include <stdio.h>

/* ==========================================================================
 * Module state
 * ========================================================================== */

/** Current UWB channel (5 or 9 on DWM3000). */
static uint8_t uwb_channel = 5;

/** Flag: set once uwb_radio_init() succeeds. */
static bool radio_initialized = false;

/* ==========================================================================
 * Default DW3000 configuration (channel 5, PRF 64 MHz, 6.8 Mbps)
 * ========================================================================== */

static const dwt_config_t cfg_ch5 = {
    .chan          = 5,
    .txPreambLength = DWT_PLEN_128,
    .rxPAC          = DWT_PAC8,
    .txCode         = 9,               /* PRF 64 MHz */
    .rxCode         = 9,
    .sfdType        = DWT_SFD_IEEE_4A,
    .dataRate       = DWT_BR_6M8,
    .phrMode        = DWT_PHRMODE_STD,
    .phrRate        = DWT_PHRRATE_STD,
    .sfdTO          = DWT_SFDTOC_DEF,
    .stsMode        = DWT_STS_MODE_OFF,
    .stsLength      = DWT_STS_LEN_64,
    .pdoaMode       = DWT_PDOA_M0,
};

static const dwt_config_t cfg_ch9 = {
    .chan          = 9,
    .txPreambLength = DWT_PLEN_128,
    .rxPAC          = DWT_PAC8,
    .txCode         = 9,               /* PRF 64 MHz */
    .rxCode         = 9,
    .sfdType        = DWT_SFD_IEEE_4A,
    .dataRate       = DWT_BR_6M8,
    .phrMode        = DWT_PHRMODE_STD,
    .phrRate        = DWT_PHRRATE_STD,
    .sfdTO          = DWT_SFDTOC_DEF,
    .stsMode        = DWT_STS_MODE_OFF,
    .stsLength      = DWT_STS_LEN_64,
    .pdoaMode       = DWT_PDOA_M0,
};

/* ==========================================================================
 * Driver callbacks — routed to the appropriate TWR state machine
 * (only used in real driver mode)
 * ========================================================================== */

#ifndef UWB_STUB_MODE

static void uwb_cb_tx_done(const dwt_cb_data_t *cb_data);
static void uwb_cb_rx_ok(const dwt_cb_data_t *cb_data);
static void uwb_cb_rx_timeout(const dwt_cb_data_t *cb_data);
static void uwb_cb_rx_error(const dwt_cb_data_t *cb_data);

static dwt_callbacks_s uwb_callbacks = {
    .cbTxDone   = uwb_cb_tx_done,
    .cbRxOk     = uwb_cb_rx_ok,
    .cbRxTo     = uwb_cb_rx_timeout,
    .cbRxErr    = uwb_cb_rx_error,
    .cbSPIErr   = NULL,
    .cbSPIRDErr = NULL,
    .cbSPIRdy   = NULL,
    .cbDualSPIEv = NULL,
    .cbFrmRdy   = NULL,
    .cbCiaDone  = NULL,
    .devErr     = NULL,
    .cbSysEvent = NULL,
};

/**
 * @brief  TX-done callback: save timestamp, advance TWR state machine.
 */
static void uwb_cb_tx_done(const dwt_cb_data_t *cb_data)
{
    (void)cb_data;
#ifdef TAG_MODE
    tag_twr_tx_done_handler();
#else
    anchor_twr_tx_done_handler();
#endif
}

/**
 * @brief  RX-good callback: read frame from DW3000 buffer, dispatch to TWR FSM.
 *
 * IMPORTANT: The DW3000 ISR does NOT automatically re-enable RX after a
 * frame arrives. If this callback does not accept the frame (wrong sequence,
 * wrong source, etc.), we MUST re-arm the receiver or the next frame will
 * never arrive.
 */
static void uwb_cb_rx_ok(const dwt_cb_data_t *cb_data)
{
    uint8_t  rx_buf[128];
    uint16_t datalen = cb_data->datalength;
    uint16_t payload_len;

    /* Strip FCS and validate payload fits our buffer */
    if (!uwb_radio_air_len_to_payload(datalen, (uint16_t)sizeof(rx_buf),
                                      &payload_len)) {
#ifdef TAG_MODE
        (void)tag_twr_rearm_rx();
#else
        (void)anchor_twr_rearm_rx();
#endif
        return;
    }

    dwt_readrxdata(rx_buf, payload_len, 0);

#ifdef TAG_MODE
    {
        bool accepted = tag_twr_rx_handler(rx_buf, payload_len);
        if (!accepted) {
            (void)tag_twr_rearm_rx();
        }
        /* If accepted, don't rearm — the next state entry will enable RX */
    }
#else
    {
        bool accepted = anchor_twr_rx_handler(rx_buf, payload_len);
        if (!accepted) {
            (void)anchor_twr_rearm_rx();
        }
        /* If accepted, don't rearm — the next state entry will enable RX */
    }
#endif
}

/**
 * @brief  RX-timeout callback: notify TWR FSM of the error.
 */
static void uwb_cb_rx_timeout(const dwt_cb_data_t *cb_data)
{
    (void)cb_data;
#ifdef TAG_MODE
    tag_twr_error_handler();
#else
    anchor_twr_error_handler();
#endif
}

/**
 * @brief  RX-error callback: re-arm RX without triggering protocol timeout.
 *
 * Unlike RX timeout (which means no frame arrived at all), an RX error means
 * the radio received something (ARFE, FCS error, etc.). We keep the exchange
 * context intact and re-arm the receiver — the software deadline will catch
 * a true stall.
 */
static void uwb_cb_rx_error(const dwt_cb_data_t *cb_data)
{
    (void)cb_data;
#ifdef TAG_MODE
    tag_twr_rearm_rx();
#else
    anchor_twr_rearm_rx();
#endif
}

#endif /* !UWB_STUB_MODE */

/* ==========================================================================
 * Initialisation
 * ========================================================================== */

/**
 * @brief  Hardware reset, driver probe, and full Qorvo driver initialisation.
 */
bool uwb_radio_init(void)
{
#ifdef UWB_STUB_MODE
    printf("Driver: STUB (no RF hardware access)\r\n");
    radio_initialized = true;
    return true;
#else
    /* ---- 1. Hardware reset ---- */
    dw3000_spi_slow_rate();
    reset_DWIC();
    wakeup_device_with_io();

    /*
     * Real mode: full Qorvo driver initialisation.
     */

    /* 2. Initialize platform and probe the driver */
    if (deca_platform_init() != DWT_SUCCESS) {
        printf("DWM3000: probe failed\r\n");
        return false;
    }

    /* 3. Initialize driver (reads OTP, loads firmware) */
    {
        int32_t ret = dwt_initialise(DWT_READ_OTP_PID | DWT_READ_OTP_LID
                                     | DWT_READ_OTP_BAT | DWT_READ_OTP_TMP);
        if (ret != DWT_SUCCESS) {
            printf("DWM3000: initialise failed: %ld\r\n", (long)ret);
            return false;
        }
    }

    /* 4. Read and verify DEV_ID via driver API */
    {
        uint32_t dev_id = dwt_readdevid();
        printf("DWM3000 DEV_ID: 0x%08lX\r\n", (unsigned long)dev_id);
        if (dev_id != (uint32_t)DWT_DW3000_DEV_ID
            && dev_id != (uint32_t)DWT_QM33110_DEV_ID
            && dev_id != (uint32_t)DWT_DW3000_PDOA_DEV_ID
            && dev_id != (uint32_t)DWT_QM33120_PDOA_DEV_ID) {
            printf("DWM3000: unexpected DEV_ID (expected 0xDECA0302)\r\n");
            return false;
        }
    }

    /* 5. Configure channel */
    if (!uwb_radio_configure_channel(uwb_channel)) {
        printf("DWM3000: initial channel configuration failed\r\n");
        return false;
    }

    /* 6. Set antenna delays (from config) */
    dwt_setrxantennadelay(RX_ANT_DLY_DEFAULT);
    dwt_settxantennadelay(TX_ANT_DLY_DEFAULT);

    /* 7. Set default PAN ID (frame filter is configured by tag/anchor init) */
    dwt_setpanid(0xDECA);

    /* 8. Set RX timeout */
    dwt_setrxtimeout((uint32_t)RX_TIMEOUT_UUS);

    /* 9. Register callbacks */
    dwt_setcallbacks(&uwb_callbacks);

    /* 10. Enable interrupts in the DW3000 */
    dwt_setinterrupt(DWT_INT_RXFCG_BIT_MASK
                     | DWT_INT_TXFRS_BIT_MASK
                     | (uint32_t)SYS_STATUS_ALL_RX_ERR
                     | (uint32_t)SYS_STATUS_ALL_RX_TO,
                     0U,
                     DWT_ENABLE_INT_ONLY);

    /* 11. Switch to fast SPI */
    dw3000_spi_fast_rate();

    /* 12. Enable NVIC interrupt */
    uwb_radio_enable_interrupts();

    printf("Driver: DW3000 real, dwt_uwb_driver 08.02.02\r\n");

    radio_initialized = true;
    return true;
#endif
}

/* ==========================================================================
 * Channel configuration
 * ========================================================================== */

bool uwb_radio_configure_channel(uint8_t channel)
{
    dwt_config_t config;

    if (channel == 5) {
        config = cfg_ch5;
    } else if (channel == 9) {
        config = cfg_ch9;
    } else {
        printf("DWM3000: unsupported channel %u (only 5 and 9)\r\n", (unsigned)channel);
        return false;
    }

    if (dwt_configure(&config) != DWT_SUCCESS) {
        return false;
    }
    uwb_channel = channel;
    return true;
}

/* ==========================================================================
 * Antenna delay calibration
 * ========================================================================== */

void uwb_radio_set_antenna_delay(uint16_t tx_dly, uint16_t rx_dly)
{
    dwt_settxantennadelay(tx_dly);
    dwt_setrxantennadelay(rx_dly);
}

/* ==========================================================================
 * Interrupt setup
 * ========================================================================== */

void uwb_radio_enable_interrupts(void)
{
    HAL_NVIC_SetPriority(EXTI0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

/* ==========================================================================
 * IRQ processing — delegates entirely to the driver's dwt_isr()
 * ========================================================================== */

void uwb_radio_process_irq(void)
{
    if (!radio_initialized) {
        return;
    }

#ifdef UWB_STUB_MODE
    (void)0; /* nothing to do in stub mode */
#else
    dwt_isr(); /* driver handles ALL SYS_STATUS parsing, clearing, and callbacks */
#endif
}

/* ==========================================================================
 * Host-test hooks — expose production callbacks to unit tests
 * ========================================================================== */

#ifdef UWB_HOST_TEST
void uwb_radio_test_invoke_rx_ok(const dwt_cb_data_t *data)
{
    uwb_cb_rx_ok(data);
}

void uwb_radio_test_invoke_rx_error(const dwt_cb_data_t *data)
{
    uwb_cb_rx_error(data);
}
#endif
