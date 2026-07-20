/**
 * @file    stm32f1xx_hal.h
 * @brief   Minimal stub for host-compiled tests.
 *
 * Provides just enough type definitions so that shared_config.h compiles
 * without the full STM32 HAL. Not for use on actual hardware.
 */

#ifndef STM32F1XX_HAL_STUB_H
#define STM32F1XX_HAL_STUB_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Minimal HAL status type */
typedef int HAL_StatusTypeDef;

/* --------------------------------------------------------------------------
 * GPIO pin definitions — shared_config.h references these as compile-time
 * constants.  Since the host test never touches hardware we just #define
 * them to benign placeholder values.
 * -------------------------------------------------------------------------- */
#define GPIOA ((void *)0)
#define GPIOB ((void *)0)

#define GPIO_PIN_0   ((uint16_t)0x0001)
#define GPIO_PIN_1   ((uint16_t)0x0002)
#define GPIO_PIN_2   ((uint16_t)0x0004)
#define GPIO_PIN_3   ((uint16_t)0x0008)
#define GPIO_PIN_4   ((uint16_t)0x0010)
#define GPIO_PIN_5   ((uint16_t)0x0020)
#define GPIO_PIN_6   ((uint16_t)0x0040)
#define GPIO_PIN_7   ((uint16_t)0x0080)
#define GPIO_PIN_8   ((uint16_t)0x0100)
#define GPIO_PIN_9   ((uint16_t)0x0200)
#define GPIO_PIN_10  ((uint16_t)0x0400)
#define GPIO_PIN_11  ((uint16_t)0x0800)

/* --------------------------------------------------------------------------
 * USART / SPI / EXTI — not used by the protocol tests but referenced by
 * shared_config.h pin aliases.
 * -------------------------------------------------------------------------- */
#define USART1 ((void *)0)
#define USART2 ((void *)0)
#define SPI1   ((void *)0)

#define __I   volatile const
#define __O   volatile
#define __IO  volatile

#ifdef __cplusplus
}
#endif

#endif /* STM32F1XX_HAL_STUB_H */
