/**
 * @file    shared_config.h
 * @brief   Shared hardware and UWB configuration for tag and anchor firmware.
 *
 * This header is included by both tag and anchor builds. It defines pin
 * aliases, UWB timing parameters, and common device configuration values.
 *
 * Target: STM32F103CBT6 (Cortex-M3, 72MHz, 128KB Flash, 20KB SRAM)
 * UWB IC: DWM3000 via SPI1
 */

#ifndef SHARED_CONFIG_H
#define SHARED_CONFIG_H

#include "stm32f1xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* ==========================================================================
 * Pin aliases - DWM3000 UWB module (SPI1)
 * ========================================================================== */

#define DWM_CS_Port         GPIOA
#define DWM_CS_Pin          GPIO_PIN_4

#define DWM_IRQ_Port        GPIOB
#define DWM_IRQ_Pin         GPIO_PIN_0

#define DWM_RSTN_Port       GPIOB
#define DWM_RSTN_Pin        GPIO_PIN_1

#define DWM_WAKEUP_Port     GPIOB
#define DWM_WAKEUP_Pin      GPIO_PIN_10

/* SPI1 peripheral (PA5=SCK, PA6=MISO, PA7=MOSI) */
#define DWM_SPI             SPI1
#define DWM_SPI_SCK_Port    GPIOA
#define DWM_SPI_SCK_Pin     GPIO_PIN_5
#define DWM_SPI_MISO_Port   GPIOA
#define DWM_SPI_MISO_Pin    GPIO_PIN_6
#define DWM_SPI_MOSI_Port   GPIOA
#define DWM_SPI_MOSI_Pin    GPIO_PIN_7

/* ==========================================================================
 * Pin aliases - Status LEDs
 * ========================================================================== */

#define LED_RUN_Port        GPIOB
#define LED_RUN_Pin         GPIO_PIN_8

#define LED_UWB_Port        GPIOB
#define LED_UWB_Pin         GPIO_PIN_9

#define LED_FIX_Port        GPIOB
#define LED_FIX_Pin         GPIO_PIN_11

/* ==========================================================================
 * Pin aliases - Debug / Console UARTs
 * ========================================================================== */

/* USART2: $DIST data output (PA2=TX, PA3=RX), 115200 8N1 */
#define USART_DIST          USART2
#define USART_DIST_TX_Port  GPIOA
#define USART_DIST_TX_Pin   GPIO_PIN2
#define USART_DIST_RX_Port  GPIOA
#define USART_DIST_RX_Pin   GPIO_PIN3

/* USART1: Flight controller NMEA (PA9=TX, PA10=RX), 115200 8N1 */
#define USART_FC            USART1
#define USART_FC_TX_Port    GPIOA
#define USART_FC_TX_Pin     GPIO_PIN_9
#define USART_FC_RX_Port    GPIOA
#define USART_FC_RX_Pin     GPIO_PIN_10

/* ==========================================================================
 * UWB configuration
 * ========================================================================== */

/** UWB channel (DWM3000 supports channel 5 and 9) */
#define UWB_CHANNEL             5

/** Default antenna delay values (fine-tune per device for best accuracy) */
#define TX_ANT_DLY_DEFAULT      16385
#define RX_ANT_DLY_DEFAULT      16385

/* ==========================================================================
 * UWB ranging timing parameters (microseconds)
 *
 * These define the DS-TWR (Double-Sided Two-Way Ranging) timing budget.
 * All values are in microseconds (uus units as used by the DWM3000 driver).
 * ========================================================================== */

/** Delay from poll RX to response TX on the responder side */
#define POLL_RX_TO_RESP_TX_DLY_UUS      450

/** Delay from response RX to final TX on the initiator side */
#define RESP_RX_TO_FINAL_TX_DLY_UUS     500

/** Delay from final RX to report TX on the anchor side */
#define FINAL_RX_TO_REPORT_TX_DLY_UUS   450

/** Maximum time to wait for a response before declaring timeout */
#define RX_TIMEOUT_UUS                  600

/** Per-anchor deadline within the ranging round (milliseconds) */
#define PER_ANCHOR_DEADLINE_MS          10

/* ==========================================================================
 * Network topology
 * ========================================================================== */

/** Maximum number of anchors that can participate in ranging */
#define ANCHOR_COUNT            4

/** Tag short address (IEEE 802.15.4 short address format) */
#define TAG_SHORT_ADDR          0x0001

/** Default anchor ID (override in anchor/anchor_config.h) */
#ifndef ANCHOR_ID
#define ANCHOR_ID               1
#endif

/* ==========================================================================
 * Hardware constants
 * ========================================================================== */

/** System core clock frequency (Hz) */
#define SYSTEM_CLOCK_HZ         72000000

/** Flash size in bytes (128 KB) */
#define FLASH_SIZE              0x20000

/** SRAM size in bytes (20 KB) */
#define SRAM_SIZE               0x5000

/* ==========================================================================
 * Debug macros
 * ========================================================================== */

#ifdef NDEBUG
#define debug_printf(fmt, ...)
#define debug_putchar(c)
#else
#define debug_printf(fmt, ...)  /* User: wire to your serial printf */
#define debug_putchar(c)        /* User: wire to your serial putchar */
#endif

/* ==========================================================================
 * Global flag shared across ISR and main loop
 * ========================================================================== */

/** Set by EXTI0 ISR; polled / serviced by the main UWB task loop */
extern volatile bool uwb_irq_pending;

#endif /* SHARED_CONFIG_H */
