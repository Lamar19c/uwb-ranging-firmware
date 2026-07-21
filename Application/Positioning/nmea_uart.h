/**
 * nmea_uart.h — USART1 DMA NMEA output (PA9 TX, 57600 bps)
 */
#ifndef NMEA_UART_H
#define NMEA_UART_H

#include <stdint.h>
#include <stdbool.h>

bool nmea_uart_init(void);
void nmea_uart_send_all(const char *gga, const char *rmc,
                         const char *vtg, const char *gsa);

#endif /* NMEA_UART_H */
