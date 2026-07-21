/**
 * @file    dw3000_port.c
 * @brief   SPI adapter / platform abstraction layer for the DWM3000 UWB module.
 *
 * Hardware bindings:
 *   - SPI:   SPI1 (PA4=CS, PA5=SCK, PA6=MISO, PA7=MOSI)
 *   - RSTN:  PB1  (open-drain: write 0 pulls low, write 1 releases)
 *   - WAKEUP: PB10 (active-high pulse)
 *   - IRQ:   PB0  (input, handled by EXTI in uwb_task / main)
 *
 * Dependencies: main.h (for hspi1), HAL, CMSIS.
 */

#include "dw3000_port.h"
#include "main.h"

#include "stm32f1xx_hal.h"

/* CMSIS core registers for DWT cycle counter */
#include "core_cm3.h"

/* SPI bounds */
#define DW3000_MAX_HEADER_LEN  16u
#define DW3000_MAX_BODY_LEN   256u

/* SPI transaction timeout (OS ticks) */
#define DW3000_SPI_TIMEOUT     10u

/* ==========================================================================
 * Local helpers
 * ========================================================================== */

/** Initialise DWT cycle counter once (idempotent). */
static void dwt_init(void)
{
    static bool initialized = false;
    if (!initialized) {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL      |= DWT_CTRL_CYCCNTENA_Msk;
        DWT->CYCCNT     = 0;
        initialized      = true;
    }
}

/* ==========================================================================
 * SPI read/write
 * ========================================================================== */

/**
 * @brief  Write header bytes followed by body bytes over SPI.
 * @return 0 on success, -1 on error (bad arguments or HAL failure).
 */
int dw3000_spi_write(const uint8_t *header, size_t header_len,
                     const uint8_t *body,   size_t body_len)
{
    if (header == NULL || header_len == 0 || header_len > DW3000_MAX_HEADER_LEN) {
        return -1;
    }
    if (body_len > DW3000_MAX_BODY_LEN) {
        return -1;
    }

    dw3000_enter_critical();
    dw3000_cs_low();

    HAL_StatusTypeDef rc;

    rc = HAL_SPI_Transmit(&hspi1, (uint8_t *)header, (uint16_t)header_len,
                          DW3000_SPI_TIMEOUT);
    if (rc != HAL_OK) {
        dw3000_cs_high();
        dw3000_leave_critical();
        return -1;
    }

    if (body != NULL && body_len > 0) {
        rc = HAL_SPI_Transmit(&hspi1, (uint8_t *)body, (uint16_t)body_len,
                              DW3000_SPI_TIMEOUT);
        if (rc != HAL_OK) {
            dw3000_cs_high();
            dw3000_leave_critical();
            return -1;
        }
    }

    dw3000_cs_high();
    dw3000_leave_critical();
    return 0;
}

/**
 * @brief  Send header bytes then read body bytes over SPI.
 * @return 0 on success, -1 on error (bad arguments or HAL failure).
 */
int dw3000_spi_read(const uint8_t *header, size_t header_len,
                    uint8_t *body,         size_t body_len)
{
    if (header == NULL || header_len == 0 || header_len > DW3000_MAX_HEADER_LEN) {
        return -1;
    }
    if (body == NULL || body_len == 0 || body_len > DW3000_MAX_BODY_LEN) {
        return -1;
    }

    dw3000_enter_critical();
    dw3000_cs_low();

    HAL_StatusTypeDef rc;

    rc = HAL_SPI_Transmit(&hspi1, (uint8_t *)header, (uint16_t)header_len,
                          DW3000_SPI_TIMEOUT);
    if (rc != HAL_OK) {
        dw3000_cs_high();
        dw3000_leave_critical();
        return -1;
    }

    rc = HAL_SPI_Receive(&hspi1, body, (uint16_t)body_len,
                         DW3000_SPI_TIMEOUT);
    if (rc != HAL_OK) {
        dw3000_cs_high();
        dw3000_leave_critical();
        return -1;
    }

    dw3000_cs_high();
    dw3000_leave_critical();
    return 0;
}

/* ==========================================================================
 * SPI rate switching
 * ========================================================================== */

void dw3000_spi_slow_rate(void)
{
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;  /* 72/32 = 2.25 MHz */
    HAL_SPI_Init(&hspi1);
}

void dw3000_spi_fast_rate(void)
{
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8;   /* 72/8 = 9 MHz */
    HAL_SPI_Init(&hspi1);
}

/* ==========================================================================
 * GPIO control
 * ========================================================================== */

void dw3000_cs_low(void)
{
    HAL_GPIO_WritePin(DWM_CS_Port, DWM_CS_Pin, GPIO_PIN_RESET);
}

void dw3000_cs_high(void)
{
    HAL_GPIO_WritePin(DWM_CS_Port, DWM_CS_Pin, GPIO_PIN_SET);
}

void dw3000_reset_assert(void)
{
    /* Open-drain: write 0 pulls line low */
    HAL_GPIO_WritePin(DWM_RSTN_Port, DWM_RSTN_Pin, GPIO_PIN_RESET);
}

void dw3000_reset_deassert(void)
{
    /* Open-drain: write 1 releases line (pulled high externally) */
    HAL_GPIO_WritePin(DWM_RSTN_Port, DWM_RSTN_Pin, GPIO_PIN_SET);
}

void dw3000_wakeup_pulse(void)
{
    HAL_GPIO_WritePin(DWM_WAKEUP_Port, DWM_WAKEUP_Pin, GPIO_PIN_SET);
    /* Busy-wait ~100 us via DWT */
    dwt_init();
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = (SYSTEM_CLOCK_HZ / 1000000) * 100;  /* 100 us */
    while ((DWT->CYCCNT - start) < ticks) { /* spin */ }
    HAL_GPIO_WritePin(DWM_WAKEUP_Port, DWM_WAKEUP_Pin, GPIO_PIN_RESET);
}

/* ==========================================================================
 * Delay
 * ========================================================================== */

void dw3000_sleep_ms(uint32_t ms)
{
    HAL_Delay(ms);
}

void dw3000_delay_us(uint32_t us)
{
    dwt_init();
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = (SYSTEM_CLOCK_HZ / 1000000) * us;
    while ((DWT->CYCCNT - start) < ticks) { /* spin */ }
}

/* ==========================================================================
 * Critical section (IRQ masking via PRIMASK) — nesting-safe
 * ========================================================================== */

static volatile uint32_t critical_nest           = 0;
static           uint32_t critical_saved_primask = 0;

void dw3000_enter_critical(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (critical_nest == 0) {
        critical_saved_primask = primask;
    }
    critical_nest++;
}

void dw3000_leave_critical(void)
{
    if (critical_nest > 0) {
        critical_nest--;
        if (critical_nest == 0) {
            __set_PRIMASK(critical_saved_primask);
        }
    }
}

/* ==========================================================================
 * System tick
 * ========================================================================== */

uint32_t dw3000_port_tick_ms(void)
{
    return HAL_GetTick();
}
