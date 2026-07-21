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

#include <stddef.h>
#include <stdint.h>

#include "../../shared/shared_config.h"

/*
 * SPI read/write — raw header bytes.
 *
 * The header bytes are sent in order, exactly as provided, without any
 * lossy compression.  CS remains asserted for the entire header+body
 * sequence.  Both functions return 0 on success or -1 on error.
 */
int dw3000_spi_write(const uint8_t *header, size_t header_len,
                     const uint8_t *body,   size_t body_len);
int dw3000_spi_read (const uint8_t *header, size_t header_len,
                           uint8_t *body,   size_t body_len);

/* SPI rate switching */
void dw3000_spi_slow_rate(void);
void dw3000_spi_fast_rate(void);

/* GPIO control */
void dw3000_cs_low(void);
void dw3000_cs_high(void);
void dw3000_reset_assert(void);
void dw3000_reset_deassert(void);
void dw3000_wakeup_pulse(void);

/* Delay */
void dw3000_sleep_ms(uint32_t ms);
void dw3000_delay_us(uint32_t us);

/* Critical section */
void dw3000_enter_critical(void);
void dw3000_leave_critical(void);

/* Tick */
uint32_t dw3000_port_tick_ms(void);

#endif
