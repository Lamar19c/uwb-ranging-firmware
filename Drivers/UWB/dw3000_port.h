/**
 * @file    dw3000_port.h
 * @brief   SPI adapter / platform abstraction layer for the DWM3000 UWB module.
 *
 * Provides SPI read/write primitives, GPIO control (CS, reset, wakeup),
 * delay functions, critical section helpers, and a system-tick wrapper.
 * All symbols are consumed by the DWM3000 driver (dw3000_hal.c / dw3000_spi.c).
 */

#ifndef DW3000_PORT_H
#define DW3000_PORT_H

#include "../../shared/shared_config.h"

/* SPI read/write */
void    dw3000_spi_write(uint16_t header, const uint8_t *data, uint16_t len);
void    dw3000_spi_read(uint16_t header, uint8_t *data, uint16_t len);
void    dw3000_spi_write_8(uint16_t header, uint8_t val);
uint8_t dw3000_spi_read_8(uint16_t header);

/* SPI rate switching */
void    dw3000_spi_slow_rate(void);
void    dw3000_spi_fast_rate(void);

/* GPIO control */
void    dw3000_cs_low(void);
void    dw3000_cs_high(void);
void    dw3000_reset_assert(void);
void    dw3000_reset_deassert(void);
void    dw3000_wakeup_pulse(void);

/* Delay */
void    dw3000_sleep_ms(uint32_t ms);
void    dw3000_delay_us(uint32_t us);

/* Critical section */
void    dw3000_enter_critical(void);
void    dw3000_leave_critical(void);

/* Tick */
uint32_t dw3000_port_tick_ms(void);

#endif
