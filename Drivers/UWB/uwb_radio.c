/**
 * @file    uwb_radio.c
 * @brief   DWM3000 radio initialisation and IRQ handling.
 *
 * Uses the real Qorvo DW3000 driver (v08.02.02) via deca_compat.c layer.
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
#include "deca_platform.h"
#include "dw3000_deca_regs.h"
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

    if (dev_id != (uint32_t)DWT_DW3000_DEV_ID
        && dev_id != (uint32_t)DWT_QM33110_DEV_ID
        && dev_id != (uint32_t)DWT_DW3000_PDOA_DEV_ID
        && dev_id != (uint32_t)DWT_QM33120_PDOA_DEV_ID) {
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

    /* 3. Platform init — probe the real driver */
    if (deca_platform_init() != DWT_SUCCESS) {
        printf("deca_platform_init (dwt_probe) failed\r\n");
        radio_initialized = false;
        return false;
    }

    /* 4a. Initialise device (read OTP, etc.) */
    {
        int32_t ret = dwt_initialise(DWT_READ_OTP_PID | DWT_READ_OTP_LID
                                     | DWT_READ_OTP_BAT | DWT_READ_OTP_TMP);
        if (ret != DWT_SUCCESS) {
            printf("dwt_initialise failed: %ld\r\n", (long)ret);
            radio_initialized = false;
            return false;
        }
    }

    /* 4b. Configure channel / PRF / preamble / data rate */
    {
        dwt_config_t config = (uwb_channel == 9) ? cfg_ch9 : cfg_ch5;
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
    dwt_configureframefilter(DWT_FF_DATA_EN, 0);

    /* 4e. RX timeout (in ~1.0256 us units) */
    dwt_setrxtimeout((uint32_t)RX_TIMEOUT_UUS);

    /* 4f. DWM3000 interrupt mask:
     *   RXFCG = RX good frame, TXFRS = TX done,
     *   ALL_RX_ERR = PHY header + FCS + sync loss + SFD timeout + ARFE + CIA + CP errors,
     *   ALL_RX_TO  = frame wait + preamble detect + CP error timeouts */
    dwt_setinterrupt(DWT_INT_RXFCG_BIT_MASK
                     | DWT_INT_TXFRS_BIT_MASK
                     | (uint32_t)SYS_STATUS_ALL_RX_ERR
                     | (uint32_t)SYS_STATUS_ALL_RX_TO,
                     0U,
                     DWT_ENABLE_INT_ONLY);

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
    uint8_t hdr   = 0x40;  /* Register 0x00 + read bit (bit 7 = 1) */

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
        config = cfg_ch5;
    } else if (channel == 9) {
        config = cfg_ch9;
    } else {
        channel = 5;
        config = cfg_ch5;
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

    uint32_t status = uwb_reg_read32(SYS_STATUS_ID);

    if (status & DWT_INT_RXFCG_BIT_MASK) {
        uint8_t  rx_buf[128];
        uint16_t rx_len = uwb_reg_read32(RX_FINFO_ID) & RX_FINFO_RXFLEN_BIT_MASK;

        if (rx_len > sizeof(rx_buf)) {
            rx_len = (uint16_t)sizeof(rx_buf);
        }

        dwt_readrxdata(rx_buf, rx_len, 0);

#ifdef TAG_MODE
        tag_twr_rx_handler(rx_buf, rx_len);
#else
        anchor_twr_rx_handler(rx_buf, rx_len);
#endif
    }

    if (status & DWT_INT_TXFRS_BIT_MASK) {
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

    uwb_reg_write32(SYS_STATUS_ID, status);
}
