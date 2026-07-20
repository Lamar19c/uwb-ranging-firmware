/**
 * @file    main.c
 * @brief   Entry-point for STM32F103CBT6 UWB firmware.
 *
 * Brings up: 72 MHz system clock (8 MHz HSE), SPI1 (DWM3000), I2C1 (EEPROM),
 * USART2 (debug printf / $DIST), GPIO for LEDs + DWM control, EXTI0 for
 * DWM3000 IRQ, and SysTick. Then enters the superloop driving LED ticks,
 * UWB IRQ processing, and the role-specific (tag/anchor) main loop.
 */

#include "main.h"
#include <stdio.h>
#include "stm32f1xx_hal.h"
#include "../shared/shared_config.h"
#include "../Application/led_manager.h"
#include "../Drivers/UWB/uwb_radio.h"

/* Forward declarations — defined in tag/tag_main.c or anchor/anchor_main.c */
#ifdef TAG_MODE
void tag_main_init(void);
void tag_main_loop(void);
#else
void anchor_main_init(void);
void anchor_main_loop(void);
#endif

/* ==========================================================================
 * Private variables — peripheral handles
 * ========================================================================== */

UART_HandleTypeDef  huart2;
SPI_HandleTypeDef   hspi1;
I2C_HandleTypeDef   hi2c1;

/* DWM3000 IRQ flag — set by HAL_GPIO_EXTI_Callback, consumed in superloop */
volatile bool uwb_irq_pending = false;

/* ==========================================================================
 * Private function prototypes
 * ========================================================================== */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SPI1_Init(void);
static void MX_I2C1_Init(void);
static void MX_EXTI0_Init(void);
static void MX_SysTick_Init(void);

/* ==========================================================================
 * Entry point
 * ========================================================================== */

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    /* Peripheral initialisation — order matters for shared GPIO ports */
    MX_GPIO_Init();
    MX_SPI1_Init();
    MX_I2C1_Init();
    MX_USART2_UART_Init();
    MX_EXTI0_Init();
    MX_SysTick_Init();

    led_init();

    printf("=== UWB Firmware v1.0 ===\r\n");
#ifdef TAG_MODE
    printf("Role: TAG (M1)\r\n");
    tag_main_init();
#else
    printf("Role: ANCHOR\r\n");
    anchor_main_init();
#endif
    printf("SYSCLK: %lu Hz\r\n", HAL_RCC_GetSysClockFreq());

    /* ---- superloop ---- */
    while (1) {
        led_tick();

        /* Service UWB interrupt events */
        if (uwb_irq_pending) {
            uwb_irq_pending = false;
            uwb_radio_process_irq();
        }

#ifdef TAG_MODE
        tag_main_loop();
#else
        anchor_main_loop();
#endif
    }
}

/* ==========================================================================
 * System Clock: HSE 8 MHz -> PLL x9 -> 72 MHz
 * ========================================================================== */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* HSE oscillator (8 MHz external crystal) */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;
    HAL_RCC_OscConfig(&RCC_OscInitStruct);

    /* Bus dividers & PLL as system clock */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK
                                     | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1
                                     | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);
}

/* ==========================================================================
 * GPIO: LEDs (PB8/9/11), DWM_CS (PA4), DWM_RSTN (PB1, OD),
 *       DWM_WAKEUP (PB10), DWM_IRQ (PB0, input, EXTI managed separately)
 * ========================================================================== */

static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};

    /* ── Port B: LEDs (PB8, PB9, PB11) ── */
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin   = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_11;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_11, GPIO_PIN_RESET);

    /* ── Port B: DWM_RSTN (PB1, open-drain, release = high) ── */
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin   = GPIO_PIN_1;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_1, GPIO_PIN_SET);  /* released */

    /* ── Port B: DWM_WAKEUP (PB10, push-pull, default low) ── */
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin   = GPIO_PIN_10;
    HAL_GPIO_Init(GPIOB, &g);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, GPIO_PIN_RESET);

    /* ── Port B: DWM_IRQ (PB0, input, EXTI0 in MX_EXTI0_Init) ── */
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_NOPULL;
    g.Pin   = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &g);

    /* ── Port A: DWM_CS (PA4, push-pull, default high) ── */
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Pin   = GPIO_PIN_4;
    HAL_GPIO_Init(GPIOA, &g);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);  /* CS inactive */
}

/* ==========================================================================
 * SPI1: DWM3000 — Mode 0, 8-bit, MSB, 2.25 MHz, software NSS
 * GPIO PA5=SCK, PA6=MISO, PA7=MOSI handled by HAL_SPI_MspInit in hal_msp.c
 * ========================================================================== */

static void MX_SPI1_Init(void)
{
    hspi1.Instance               = SPI1;
    hspi1.Init.Mode              = SPI_MODE_MASTER;
    hspi1.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi1.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi1.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi1.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi1.Init.NSS               = SPI_NSS_SOFT;
    hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;  /* 72/32 = 2.25 MHz */
    hspi1.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi1.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi1.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi1.Init.CRCPolynomial     = 7;
    HAL_SPI_Init(&hspi1);
}

/* ==========================================================================
 * I2C1: EEPROM AT24C64 — 100 kHz standard, PB6=SCL, PB7=SDA
 * GPIO handled by HAL_I2C_MspInit in hal_msp.c
 * ========================================================================== */

static void MX_I2C1_Init(void)
{
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = 100000;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = 0;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;
    HAL_I2C_Init(&hi2c1);
}

/* ==========================================================================
 * EXTI0: PB0 rising edge — DWM3000 IRQ
 * ========================================================================== */

static void MX_EXTI0_Init(void)
{
    /* EXTI line is configured in stm32f1xx_hal_msp.c via the AFIO_EXTICR
     * register during HAL_GPIO_Init for PB0. Here we just enable/configure
     * the interrupt in NVIC. */
    HAL_NVIC_SetPriority(EXTI0_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

/* ==========================================================================
 * USART2: PA2 TX, PA3 RX, 115200-8N1
 * GPIO handled by HAL_UART_MspInit in hal_msp.c
 * ========================================================================== */

static void MX_USART2_UART_Init(void)
{
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 115200;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart2);
}

/* ==========================================================================
 * SysTick: 1 ms tick for HAL_GetTick()
 * ========================================================================== */

static void MX_SysTick_Init(void)
{
    SysTick_Config(SystemCoreClock / 1000);
}

/* ==========================================================================
 * Redirect printf to USART2 (newlib-nano _write)
 * ========================================================================== */

int _write(int fd, char *ptr, int len)
{
    (void)fd;
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, 100);
    return len;
}

/* ==========================================================================
 * Error handler
 * ========================================================================== */

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}

void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file; (void)line;
    __disable_irq();
    while (1) {
    }
}
