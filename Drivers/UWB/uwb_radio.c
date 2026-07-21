/**
 * @file    uwb_radio.c
 * @brief   DWM3000 radio initialisation and IRQ handling.
 *
 * Hardware bindings (from shared_config.h):
 *   - SPI1  (PA4=CS, PA5=SCK, PA6=MISO, PA7=MOSI)
 *   - RSTN  (PB1)   — active-low reset
 *   - IRQ   (PB0)   — EXT0, falling-edge
 *   - WAKEUP(PB10)  — active-high wakeup pulse
 *
 * Two build modes, selected by UWB_STUB_MODE:
 *   - UWB_STUB_MODE defined: raw-SPI DEV_ID check only; no RF transmit.
 *   - UWB_STUB_MODE not defined: full Qorvo driver initialisation.
 */

#include "uwb_radio.h"
#include "uwb_twr.h"
#include "dw3000_port.h"
#include "deca_device_api.h"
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
 * Initialisation
 * ========================================================================== */

/**
 * @brief  Hardware reset, DEV_ID verification, and (in real mode) full
 *         Qorvo driver initialisation.
 */
bool uwb_radio_init(void)
{
    /* ---- 1. Hardware reset ---- */
    dw3000_spi_slow_rate();
    reset_DWIC();
    wakeup_device_with_io();

    /* ---- 2. DEV_ID check via raw SPI ---- */
    uint32_t dev_id = uwb_radio_read_dev_id();

    if (dev_id != DWT_DEVICE_ID) {
        radio_initialized = false;
        return false;
    }

#ifdef UWB_STUB_MODE
    /*
     * Stub mode: DEV_ID matched but we do NOT initialise the real Qorvo
     * driver.  All dwt_*() calls below will be no-op stubs that return
     * success without touching hardware.
     */
    printf("RADIO DRIVER: STUB / NO RF\r\n");
    radio_initialized = true;
    return true;

#else
    /*
     * Real mode: full Qorvo driver initialisation.
     * Every HAL/Qorvo call is checked — on failure we print what failed
     * and return false.
     */

    /* 4a. Load Qorvo driver (with firmware / microcode) */
    {
        int ret = dwt_initialise(DWT_LOADUCODE);
        if (ret != DWT_SUCCESS) {
            printf("dwt_initialise failed: %d\r\n", ret);
            radio_initialized = false;
            return false;
        }
    }

    /* 4b. Configure channel / PRF / preamble / data rate */
    {
        dwt_config_t config = (uwb_channel == 9) ? DWT_CH9_PRF64
                                                  : DWT_CH5_PRF64;
        if (dwt_configure(&config) != DWT_SUCCESS) {
            printf("dwt_configure failed\r\n");
            radio_initialized = false;
            return false;
        }
    }

    /* 4c. Set antenna delays (calibration values) */
    dwt_settxantennadelay(TX_ANT_DLY_DEFAULT);
    dwt_setrxantennadelay(RX_ANT_DLY_DEFAULT);

    /* 4d. PAN ID, short address, frame filtering */
    dwt_setpanid(0xDECA);
    dwt_setaddress16(TAG_SHORT_ADDR);
    dwt_enableframefilter(DWT_FF_DATA_EN);

    /* 4e. RX timeout */
    dwt_setrxtimeout(RX_TIMEOUT_UUS);

    /* 4f. DWM3000 interrupt mask:
     *   RXFCG = RX good frame, TFRS = TX done,
     *   ALL_RX_ERR = PHY header + frame check errors,
     *   ALL_RX_TO  = frame wait + preamble detect timeout */
    dwt_setinterrupt(SYS_STATUS_RXFCG_BIT_MASK
                     | SYS_STATUS_TXFRS_BIT_MASK
                     | SYS_STATUS_ALL_RX_ERR
                     | SYS_STATUS_ALL_RX_TO, 1);

    /* 4g. NVIC (belt-and-suspenders — already done in MX_GPIO_Init) */
    uwb_radio_enable_interrupts();

    /* 4h. Switch to full-speed SPI */
    dw3000_spi_fast_rate();

    printf("DWM3000: Ready (CH%d)\r\n", uwb_channel);

    radio_initialized = true;
    return true;
#endif
}

/* ==========================================================================
 * DEV_ID read — raw SPI access
 * ========================================================================== */

uint32_t uwb_radio_read_dev_id(void)
{
    uint8_t rx[4] = {0};
    uint8_t hdr    = 0x40;  /* Register 0x00 + read bit (bit 7 = 1) */

    dw3000_spi_read(&hdr, 1, rx, 4);

    return ((uint32_t)rx[3] << 24)
         | ((uint32_t)rx[2] << 16)
         | ((uint32_t)rx[1] << 8)
         |  (uint32_t)rx[0];
}

/* ==========================================================================
 * Channel configuration
 * ========================================================================== */

void uwb_radio_configure_channel(uint8_t channel)
{
    dwt_config_t config;

    if (channel == 5) {
        config = DWT_CH5_PRF64;
    } else if (channel == 9) {
        config = DWT_CH9_PRF64;
    } else {
        channel = 5;
        config = DWT_CH5_PRF64;
    }

    dwt_configure(&config);
    uwb_channel = channel;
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
 * IRQ processing
 * ========================================================================== */

void uwb_radio_process_irq(void)
{
    if (!radio_initialized) {
        return;
    }

    uint32_t status = dwt_read32bitreg(SYS_STATUS_ID);

    if (status & SYS_STATUS_RXFCG_BIT_MASK) {
        uint8_t  rx_buf[128];
        uint16_t rx_len = dwt_read32bitreg(RX_FINFO_ID) & RX_FINFO_RXFLEN_MASK;

        if (rx_len > sizeof(rx_buf)) {
            rx_len = sizeof(rx_buf);
        }

        dwt_readrxdata(rx_buf, rx_len, 0);

#ifdef TAG_MODE
        tag_twr_rx_handler(rx_buf, rx_len);
#else
        anchor_twr_rx_handler(rx_buf, rx_len);
#endif
    }

    if (status & SYS_STATUS_TXFRS_BIT_MASK) {
#ifdef TAG_MODE
        tag_twr_tx_done_handler();
#else
        anchor_twr_tx_done_handler();
#endif
    }

    if (status & (SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO)) {
#ifdef TAG_MODE
        tag_twr_error_handler();
#else
        anchor_twr_error_handler();
#endif
        dwt_rxenable(DWT_START_RX_IMMEDIATE);
    }

    dwt_write32bitreg(SYS_STATUS_ID, status);
}
