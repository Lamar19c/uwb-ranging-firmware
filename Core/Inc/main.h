/**
 * @file    main.h
 * @brief   Minimal main header for STM32F103CBT6 UWB firmware.
 *
 * Provides forward declarations for peripheral handles and shared
 * prototypes referenced across Core/Src modules.
 */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_cortex.h"
#include "stm32f1xx_hal_gpio.h"
#include "stm32f1xx_hal_dma.h"
#include "stm32f1xx_hal_uart.h"
#include "stm32f1xx_hal_spi.h"
#include "stm32f1xx_hal_i2c.h"
#include "stm32f1xx_hal_exti.h"
#include "stm32f1xx_hal_rcc.h"
#include "stm32f1xx_hal_flash.h"

/* ==========================================================================
 * Peripheral handles (defined in main.c)
 * ========================================================================== */

extern UART_HandleTypeDef huart2;
extern I2C_HandleTypeDef  hi2c1;
extern SPI_HandleTypeDef  hspi1;

/* ==========================================================================
 * Shared helpers
 * ========================================================================== */

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
