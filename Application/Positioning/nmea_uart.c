/**
 * nmea_uart.c — USART1 DMA NMEA output implementation
 *
 * PA9 = TX, 57600 8N1 (configurable via FC_NMEA_BAUD).
 * Uses DMA1 Channel 4 for non-blocking TX. DMA-busy guard prevents
 * buffer corruption. DMA errors trigger abort + return to IDLE.
 */
#include "nmea_uart.h"
#include "position_config.h"
#include <stdbool.h>
#include <string.h>

/* Direct HAL includes instead of main.h to avoid handle conflicts */
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_dma.h"

/* USART1 handle */
static UART_HandleTypeDef huart1;
static DMA_HandleTypeDef  hdma_usart1_tx;

/* DMA TX buffer — one sentence at a time */
static char  nmea_tx_buf[128];
static volatile bool nmea_dma_busy = false;

/* ==========================================================================
 * USART1 + DMA init
 * ========================================================================== */

void nmea_uart_init(void)
{
    /* GPIO: PA9 = USART1 TX (AF Push-Pull) */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin       = GPIO_PIN_9;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    /* USART1: configurable baud, 8N1 */
    __HAL_RCC_USART1_CLK_ENABLE();
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = FC_NMEA_BAUD;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    HAL_UART_Init(&huart1);

    /* DMA1 Channel 4 for USART1 TX */
    __HAL_RCC_DMA1_CLK_ENABLE();
    hdma_usart1_tx.Instance                 = DMA1_Channel4;
    hdma_usart1_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_usart1_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_usart1_tx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart1_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_usart1_tx.Init.Mode                = DMA_NORMAL;
    hdma_usart1_tx.Init.Priority            = DMA_PRIORITY_LOW;
    HAL_DMA_Init(&hdma_usart1_tx);
    __HAL_LINKDMA(&huart1, hdmatx, hdma_usart1_tx);

    /* Enable DMA1 Channel 4 interrupt */
    HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
}

/* ==========================================================================
 * Send one NMEA sentence (non-blocking, DMA).
 * If DMA is busy, the sentence is dropped — the next cycle will retry.
 * ========================================================================== */

void nmea_uart_send(const char *sentence)
{
    if (nmea_dma_busy) return;
    if (!sentence) return;

    size_t len = strlen(sentence);
    if (len == 0 || len >= sizeof(nmea_tx_buf)) return;

    /* Copy to DMA buffer */
    memcpy(nmea_tx_buf, sentence, len);

    nmea_dma_busy = true;
    if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)nmea_tx_buf, (uint16_t)len) != HAL_OK) {
        nmea_dma_busy = false;
    }
}

/* ==========================================================================
 * DMA TX complete callback — release the busy flag
 * ========================================================================== */

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        nmea_dma_busy = false;
    }
}

/* ==========================================================================
 * DMA TX error callback — abort and recover
 * ========================================================================== */

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        HAL_DMA_Abort(huart->hdmatx);
        nmea_dma_busy = false;
    }
}

/* ==========================================================================
 * DMA1 Channel 4 interrupt handler
 * ========================================================================== */

void DMA1_Channel4_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart1_tx);
}
