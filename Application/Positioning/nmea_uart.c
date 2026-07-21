#include "nmea_uart.h"
#include "position_config.h"
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_dma.h"

static UART_HandleTypeDef huart1;
static DMA_HandleTypeDef  hdma_usart1_tx;

#define TX_BUF_SZ 128
static char  tx_buf[TX_BUF_SZ];
static volatile bool dma_busy = false;

/* DMA chain: 4 sentence pointers, -1 when done */
static const char *chain[4];
static int chain_idx = -1;

/* ==========================================================================
 * Init — returns false if HAL setup fails
 * ========================================================================== */

bool nmea_uart_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin   = GPIO_PIN_9;
    g.Mode  = GPIO_MODE_AF_PP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &g);

    __HAL_RCC_USART1_CLK_ENABLE();
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = (uint32_t)FC_NMEA_BAUD;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        printf("NMEA: USART1 init FAILED\r\n");
        return false;
    }

    __HAL_RCC_DMA1_CLK_ENABLE();
    hdma_usart1_tx.Instance                 = DMA1_Channel4;
    hdma_usart1_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    hdma_usart1_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_usart1_tx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_usart1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart1_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_usart1_tx.Init.Mode                = DMA_NORMAL;
    hdma_usart1_tx.Init.Priority            = DMA_PRIORITY_LOW;
    if (HAL_DMA_Init(&hdma_usart1_tx) != HAL_OK) {
        printf("NMEA: DMA init FAILED\r\n");
        return false;
    }
    __HAL_LINKDMA(&huart1, hdmatx, hdma_usart1_tx);

    HAL_NVIC_SetPriority(DMA1_Channel4_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel4_IRQn);
    return true;
}

/* ==========================================================================
 * Start one DMA TX. Returns false if HAL fails.
 * ========================================================================== */

static bool start_dma_tx(const char *s)
{
    if (!s) return false;
    size_t len = strlen(s);
    if (len == 0 || len >= TX_BUF_SZ) return false;
    memcpy(tx_buf, s, len);
    if (HAL_UART_Transmit_DMA(&huart1, (uint8_t *)tx_buf, (uint16_t)len) != HAL_OK) {
        dma_busy = false; chain_idx = -1;
        return false;
    }
    return true;
}

/* ==========================================================================
 * Chain GGA → RMC → VTG → GSA via DMA completion callback
 * ========================================================================== */

void nmea_uart_send_all(const char *gga, const char *rmc,
                         const char *vtg, const char *gsa)
{
    if (dma_busy) return; /* chain still in progress — skip this cycle */

    chain[0] = gga; chain[1] = rmc; chain[2] = vtg; chain[3] = gsa;
    chain_idx = 0;
    dma_busy  = true;

    if (!start_dma_tx(chain[0])) return;
}

/* DMA complete → send next in chain */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;
    chain_idx++;
    if (chain_idx < 4) {
        if (!start_dma_tx(chain[chain_idx])) return;
    } else {
        dma_busy  = false;
        chain_idx = -1;
    }
}

/* DMA error → abort + reset, drop remainder */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;
    HAL_DMA_Abort(huart->hdmatx);
    dma_busy  = false;
    chain_idx = -1;
}

void DMA1_Channel4_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&hdma_usart1_tx);
}
