/**
 * @file    main.h (test stub)
 * @brief   Minimal stub shadowing Core/Inc/main.h for host-based radio tests.
 *
 * Provides just enough forward declarations so that uwb_radio.c compiles
 * without the full STM32 HAL. Not for use on actual hardware.
 */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Minimal HAL status type (from stm32f1xx_hal.h stub) */
#include "stm32f1xx_hal.h"

/* NVIC functions used by uwb_radio_enable_interrupts() */
#include "stm32f1xx_hal_cortex.h"

/* --------------------------------------------------------------------------
 * Peripheral handles — declared extern in real main.h, defined as dummy
 * void* pointers in tests/stubs/uwb_stubs.c.
 * -------------------------------------------------------------------------- */
extern void *huart2;
extern void *hi2c1;
extern void *hspi1;

/* --------------------------------------------------------------------------
 * Error_Handler — defined in tests/stubs/uwb_stubs.c.
 * -------------------------------------------------------------------------- */
void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
