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
 * This implementation performs a raw-SPI DEV_ID check during init so the
 * radio can be verified even before the full Qorvo driver is integrated.
 * Once the real Qorvo driver is in place, the DEV_ID check should migrate
 * to dwt_initialise() and this file will pivot to use dwt_*() calls
 * exclusively.
 */

#include "uwb_radio.h"
#include "uwb_twr.h"
#include "dw3000_port.h"
#include "deca_device_api.h"
#include "main.h"

#include "stm32f1xx_hal.h"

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
 * @brief  Minimal hardware reset + slow-SPI DEV_ID read to confirm the
 *         DWM3000 is present and responding.
 */
bool uwb_radio_init(void)
{
    /* ---- 1. Hardware reset ---- */
    dw3000_spi_slow_rate();          /* 2.25 MHz — safe post-reset rate */
    reset_DWIC();                    /* RSTN low 10 ms, wait 15 ms       */

    /* ---- 2. Wakeup pulse (device may be in DEEPSLEEP) ---- */
    wakeup_device_with_io();

    /* ---- 3. DEV_ID check via raw SPI ---- */
    uint32_t dev_id = uwb_radio_read_dev_id();

    if (dev_id != DWT_DEVICE_ID) {
        /*
         * Real DWM3000 returns 0xDECA3000. A mismatch means:
         *   - No DWM3000 connected / SPI wiring fault
         *   - Device still in reset
         *   - Wrong SPI mode (should be mode 0, CPOL=0 CPHA=0)
         */
        radio_initialized = false;
        return false;
    }

    /*
     * ---- 4. Qorvo driver init (deferred until real driver is integrated) ----
     *
     * When the real Qorvo driver is available, replace the DEV_ID check
     * above with the full init sequence:
     *
     *   int ret = dwt_initialise(DWT_LOADUCODE);
     *   if (ret != 0) { ... }
     *
     *   dwt_setdblrxbuffmode(true);
     *   dwt_setpreambledetecttimeout(0);
     *   dwt_enableframefilter(DWT_FF_DATA_EN | DWT_FF_ACK_EN);
     *   dwt_setpanid(0xDECA);
     *
     * For now the stub dwt_initialise() always returns success.
     */

    radio_initialized = true;
    return true;
}

/* ==========================================================================
 * DEV_ID read — raw SPI access
 * ========================================================================== */

uint32_t uwb_radio_read_dev_id(void)
{
    uint8_t rx[4] = {0};

    /*
     * DWM3000 DEV_ID is at register address 0x00.
     * Bit 7 set = read transaction.
     * The dw3000_spi_read() function ORs 0x40 internally for the 1-byte
     * address case, so we pass the raw register address (0x00).
     *
     * The DWM3000 returns the 32-bit value in little-endian byte order.
     */
    dw3000_spi_read(0x00, rx, 4);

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
        /* Unsupported channel — default to channel 5. */
        channel = 5;
        config = DWT_CH5_PRF64;
    }

    /*
     * When the real Qorvo driver is present, dwt_configure() writes the
     * full register set for channel / PRF / preamble / data rate.
     * The stub does nothing but returns success.
     */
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
    /*
     * Configure PB0 as EXTI0 input (falling edge).
     *
     * The DWM3000 IRQ pin is active-high on the IC side but our board
     * may invert it. The exact edge is configured in the HAL MX init;
     * here we enable the NVIC and ensure the EXTI line is unmasked.
     *
     * In a typical CubeMX-generated project this is done in
     * HAL_MspInit() / MX_GPIO_Init(). We call HAL_NVIC_EnableIRQ()
     * as a safe belt-and-suspenders measure.
     */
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

    /*
     * Read the DWM3000 system event status register.
     * Each bit that is set indicates a pending event.
     */
    uint32_t status = dwt_read32bitreg(SYS_STATUS_ID);

    /*
     * RX good frame (CRC-OK, frame filter passed).
     * Read the frame data and dispatch to the role-specific TWR handler.
     */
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

    /*
     * TX frame sent.
     * Notify the TWR state machine so it can save the TX timestamp
     * and advance to the next exchange step.
     */
    if (status & SYS_STATUS_TXFRS_BIT_MASK) {
#ifdef TAG_MODE
        tag_twr_tx_done_handler();
#else
        anchor_twr_tx_done_handler();
#endif
    }

    /*
     * RX error or RX timeout — the receiver stopped unexpectedly.
     * Force TRX off and re-enable RX so the device is ready for the
     * next event / frame.
     */
    if (status & (SYS_STATUS_ALL_RX_ERR | SYS_STATUS_ALL_RX_TO)) {
#ifdef TAG_MODE
        tag_twr_error_handler();
#else
        anchor_twr_error_handler();
#endif
        dwt_rxenable(DWT_START_RX_IMMEDIATE);
    }

    /*
     * Clear all handled status bits by writing the status register
     * with the value we just read (write-1-to-clear semantics).
     */
    dwt_write32bitreg(SYS_STATUS_ID, status);
}
