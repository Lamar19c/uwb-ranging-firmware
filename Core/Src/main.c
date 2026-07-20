/**
 * @file    main.c
 * @brief   Minimal main entry-point for STM32F103CBT6 UWB firmware.
 *
 * Brings up the system clock (72 MHz from 8 MHz HSE), GPIO for the three
 * software-controllable LEDs, USART2 (PA2 TX / PA3 RX, 115200-8N1) for
 * debug printf, and SysTick.  Then enters the superloop that drives
 * led_tick() each iteration.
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
 * Private variables
 * ========================================================================== */

UART_HandleTypeDef huart2;

/* ==========================================================================
 * Private function prototypes
 * ========================================================================== */

void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_SysTick_Init(void);

/* ==========================================================================
 * Entry point
 * ========================================================================== */

int main(void)
{
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_USART2_UART_Init();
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
 * GPIO: PB8 (LED_RUN), PB9 (LED_UWB), PB11 (LED_FIX)
 * ========================================================================== */

static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Pin   = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_11;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    /* All LEDs off at boot */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_11,
                      GPIO_PIN_RESET);
}

/* ==========================================================================
 * USART2: PA2 TX, PA3 RX, 115200-8N1
 * ========================================================================== */

static void MX_USART2_UART_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();

    /* PA2 = USART2 TX (alternate-function push-pull) */
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin   = GPIO_PIN_2;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA3 = USART2 RX (input floating) */
    GPIO_InitStruct.Pin  = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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
 * Redirect printf to USART2 (newlib-nano compatible)
 * ========================================================================== */

int _write(int fd, char *ptr, int len)
{
    (void)fd;
    HAL_UART_Transmit(&huart2, (uint8_t *)ptr, len, 100);
    return len;
}

/* ==========================================================================
 * Interrupt handlers
 * ========================================================================== */

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void Error_Handler(void)
{
    /* Disable interrupts and spin forever */
    __disable_irq();
    while (1) {
    }
}
