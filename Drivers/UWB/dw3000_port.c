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

/** Saved PRIMASK state for critical sections. */
static uint32_t critical_primask;

/* ==========================================================================
 * SPI read/write
 * ========================================================================== */

void dw3000_spi_write(uint16_t header, const uint8_t *data, uint16_t len)
{
    uint8_t hdr_buf[2];

    hdr_buf[0] = (uint8_t)(header & 0xFF);
    hdr_buf[1] = (uint8_t)((header >> 8) & 0xFF);

    /* Write bit = 0x00 in the MSB of the header byte (no OR needed). */
    dw3000_enter_critical();
    dw3000_cs_low();
    HAL_SPI_Transmit(&hspi1, hdr_buf, 2, HAL_MAX_DELAY);
    if (data != NULL && len > 0) {
        HAL_SPI_Transmit(&hspi1, (uint8_t *)data, len, HAL_MAX_DELAY);
    }
    dw3000_cs_high();
    dw3000_leave_critical();
}

void dw3000_spi_read(uint16_t header, uint8_t *data, uint16_t len)
{
    uint8_t hdr_buf[2];

    hdr_buf[0] = (uint8_t)(header & 0xFF)       | 0x40;  /* Read bit */
    hdr_buf[1] = (uint8_t)((header >> 8) & 0xFF);

    dw3000_enter_critical();
    dw3000_cs_low();
    HAL_SPI_Transmit(&hspi1, hdr_buf, 2, HAL_MAX_DELAY);
    if (data != NULL && len > 0) {
        HAL_SPI_Receive(&hspi1, data, len, HAL_MAX_DELAY);
    }
    dw3000_cs_high();
    dw3000_leave_critical();
}

void dw3000_spi_write_8(uint16_t header, uint8_t val)
{
    dw3000_spi_write(header, &val, 1);
}

uint8_t dw3000_spi_read_8(uint16_t header)
{
    uint8_t val = 0;
    dw3000_spi_read(header, &val, 1);
    return val;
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
 * Critical section (IRQ masking via PRIMASK)
 * ========================================================================== */

void dw3000_enter_critical(void)
{
    critical_primask = __get_PRIMASK();
    __disable_irq();
}

void dw3000_leave_critical(void)
{
    __set_PRIMASK(critical_primask);
}

/* ==========================================================================
 * System tick
 * ========================================================================== */

uint32_t dw3000_port_tick_ms(void)
{
    return HAL_GetTick();
}
