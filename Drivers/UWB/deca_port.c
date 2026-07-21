/**
 * @file    deca_port.c
 * @brief   Qorvo DW3000 platform bridge — translates Qorvo SPI API calls into
 *          our dw3000_port.h primitives.
 *
 * These functions are the implementation side of the port contract that the
 * Qorvo `decawave-uwb-dw3000-c` driver expects.  The Qorvo driver sends raw
 * header bytes (1 or 3 bytes long) via writetospi() / readfromspi(), and we
 * forward them directly to the SPI layer without any lossy compression.
 */

#include "dw3000_port.h"        /* dw3000_spi_write, dw3000_spi_read, ...   */
#include "deca_device_api.h"    /* Qorvo type aliases (uint8, uint16, etc.) */

/* ==========================================================================
 * SPI access — Qorvo driver calls these to talk to DWM3000
 * ========================================================================== */

void writetospi(uint16 headerLength, const uint8 *headerBuffer,
                uint32 bodyLength, const uint8 *bodyBuffer)
{
    dw3000_spi_write(headerBuffer, headerLength, bodyBuffer, bodyLength);
}

void readfromspi(uint16 headerLength, const uint8 *headerBuffer,
                 uint32 readlength, uint8 *readBuffer)
{
    dw3000_spi_read(headerBuffer, headerLength, readBuffer, readlength);
}

/* ==========================================================================
 * Sleep / delay — thin wrappers around our port primitives
 * ========================================================================== */

void deca_sleep(unsigned int time_ms)
{
    dw3000_sleep_ms((uint32_t)time_ms);
}

void deca_usleep(unsigned int time_us)
{
    dw3000_delay_us((uint32_t)time_us);
}

/* ==========================================================================
 * Critical section — mutex lock/unlock for SPI transactions
 * ========================================================================== */

void deca_mtx_lock(void)
{
    dw3000_enter_critical();
}

void deca_mtx_unlock(void)
{
    dw3000_leave_critical();
}

/* ==========================================================================
 * Hardware reset
 * ========================================================================== */

void reset_DWIC(void)
{
    dw3000_reset_assert();
    dw3000_sleep_ms(10);
    dw3000_reset_deassert();
    dw3000_sleep_ms(15);
}

/* ==========================================================================
 * Wakeup pulse
 * ========================================================================== */

void wakeup_device_with_io(void)
{
    dw3000_wakeup_pulse();
}
