/**
 * @file    deca_port.c
 * @brief   Qorvo DW3000 platform bridge — sleep, delay, mutex, reset, wakeup.
 *
 * These are global functions that the real Qorvo DW3000 driver calls directly
 * by name (deca_sleep, deca_usleep, deca_mtx_lock/unlock, reset_DWIC,
 * wakeup_device_with_io).
 *
 * SPI access is handled separately in dw3000_driver/deca_platform.c via
 * the dwt_spi_s function pointer interface.
 */

#include "dw3000_port.h"
#include <stdint.h>

/* ==========================================================================
 * Critical section — SPI mutex (called by the real driver as decamutexon/off)
 * ========================================================================== */

int decamutexon(void)
{
    dw3000_enter_critical();
    return 0;
}

void decamutexoff(void)
{
    dw3000_leave_critical();
}

/* ==========================================================================
 * Sleep / delay — thin wrappers around our port primitives
 * ========================================================================== */

void deca_sleep(unsigned int time_ms)
{
    dw3000_sleep_ms((uint32_t)time_ms);
}

void deca_usleep(unsigned long time_us)
{
    dw3000_delay_us((uint32_t)time_us);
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
