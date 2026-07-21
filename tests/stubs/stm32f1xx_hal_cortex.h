/**
 * @file    stm32f1xx_hal_cortex.h (test stub)
 * @brief   Minimal stub for host-based radio tests.
 *
 * Provides NVIC function declarations used by uwb_radio_enable_interrupts().
 */

#ifndef STM32F1XX_HAL_CORTEX_STUB_H
#define STM32F1XX_HAL_CORTEX_STUB_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* --------------------------------------------------------------------------
 * IRQn_Type — minimal stand-in
 * -------------------------------------------------------------------------- */
typedef int IRQn_Type;

#define EXTI0_IRQn 6

/* --------------------------------------------------------------------------
 * NVIC stubs — implemented in tests/stubs/uwb_stubs.c
 * -------------------------------------------------------------------------- */
void HAL_NVIC_SetPriority(IRQn_Type IRQn, uint32_t PreemptPriority, uint32_t SubPriority);
void HAL_NVIC_EnableIRQ(IRQn_Type IRQn);

#ifdef __cplusplus
}
#endif

#endif /* STM32F1XX_HAL_CORTEX_STUB_H */
