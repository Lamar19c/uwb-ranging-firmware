/**
 * nmea_uart.h — USART1 DMA NMEA output
 *
 * PA9 = USART1 TX → Flight Controller GPS RX
 * DMA1 Channel 4 used for non-blocking transmission.
 */
#ifndef NMEA_UART_H
#define NMEA_UART_H

#include <stdint.h>

void nmea_uart_init(void);
void nmea_uart_send(const char *sentence);

#endif /* NMEA_UART_H */
