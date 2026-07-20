/**
 * @file    deca_port.c
 * @brief   Qorvo DW3000 platform bridge — translates Qorvo SPI API calls into
 *          our dw3000_port.h primitives.
 *
 * These functions are the implementation side of the port contract that the
 * Qorvo `decawave-uwb-dw3000-c` driver expects. When the real driver calls
 * writetospi(), our layer converts the Qorvo header/body format into the
 * dw3000_spi_write() signature.
 *
 * Qorvo SPI message format:
 *   - headerLength = 1 : single-byte register address (bit 7 cleared = write)
 *   - headerLength = 3 : extended addressing (bytes [0][1] = high addr, [2] = reg)
 *   - bodyLength / bodyBuffer : payload data
 *
 * For reads, bit 7 of the register address is set (0x40 for 1-byte,
 * 0x4000 for 2-byte extended).
 */

#include "dw3000_port.h"        /* dw3000_spi_write, dw3000_spi_read, ...   */
#include "deca_device_api.h"    /* Qorvo type aliases (uint8, uint16, etc.) */

/* ==========================================================================
 * SPI access — Qorvo driver calls these to talk to DWM3000
 * ========================================================================== */

void writetospi(uint16 headerLength, const uint8 *headerBuffer,
                uint32 bodyLength, const uint8 *bodyBuffer)
{
    if (headerLength == 1) {
        /*
         * Single-byte header: [0] = register address (sub-address space).
         * Bit 7 is cleared for write (already 0 in the register address).
         * Mask to 6-bit sub-address (0x00 - 0x3F).
         */
        dw3000_spi_write(headerBuffer[0] & 0x3Fu,
                         bodyBuffer, (uint16)bodyLength);
    } else if (headerLength == 3) {
        /*
         * 3-byte header: extended addressing mode.
         *   headerBuffer[0] = high byte of 14-bit register file ID
         *   headerBuffer[1] = low  byte of 14-bit register file ID
         *   headerBuffer[2] = register sub-address (6-bit)
         *
         * Combine into a single 16-bit header for our SPI layer.
         */
        uint16_t h = ((uint16_t)(headerBuffer[0] & 0x3Fu) << 8)
                   | (uint16_t)headerBuffer[2];
        dw3000_spi_write(h, bodyBuffer, (uint16)bodyLength);
    }
    /* headerLength == 0 and unsupported lengths are silently ignored.
     * The real Qorvo driver never issues them on DWM3000. */
}

void readfromspi(uint16 headerLength, const uint8 *headerBuffer,
                 uint32 readlength, uint8 *readBuffer)
{
    if (headerLength == 1) {
        /*
         * Single-byte header: [0] = register address.
         * Set bit 7 for read. Our dw3000_spi_read also sets 0x40 internally
         * for the 1-byte address, so we pass the raw address and let the
         * SPI layer OR-in the read bit.
         */
        dw3000_spi_read(headerBuffer[0] & 0x3Fu,
                        readBuffer, (uint16)readlength);
    } else if (headerLength == 3) {
        /*
         * 3-byte header: extended addressing.
         * Bit 7 of headerBuffer[2] = read flag is already set by the caller.
         * We strip it and pass the 16-bit header; dw3000_spi_read adds 0x4000
         * for reads on its end.
         */
        uint16_t h = ((uint16_t)(headerBuffer[0] & 0x3Fu) << 8)
                   | (uint16_t)(headerBuffer[2] & 0x3Fu);
        dw3000_spi_read(h, readBuffer, (uint16)readlength);
    }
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
    /*
     * DWM3000 reset sequence (per datasheet):
     *   1. Assert RSTN (low) for >= 10 ms
     *   2. De-assert RSTN (high)
     *   3. Wait >= 15 ms before SPI access
     */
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
    /*
     * DWM3000 WAKEUP pin: a high pulse wakes the device from SLEEP/DEEPSLEEP.
     * The dw3000_wakeup_pulse() implementation handles the ~100 us pulse width.
     */
    dw3000_wakeup_pulse();
}
