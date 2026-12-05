#ifndef __UART_H__
#define __UART_H__
#include <avr/io.h>
#include <stdint.h>

/* 9600 8N1 @ F_CPU = 2 MHz, U2X = 0:
 * baud = 2 000 000 / (16 * (UBRR + 1)) = 9615 Bd (+0.2 %).
 * PD0 = RXD, PD1 = TXD (задача 21 освободила их от сегментов). */
#define UART_BAUD_UBRR 12u
/* Кольцевой RX-буфер: 32 байта, один слот зарезервирован под full-check
 * (head == tail -> пусто), т.е. полезная ёмкость 31 байт. */
#define UART_RX_RING_SIZE 32u
#define UART_RX_RING_MASK (UART_RX_RING_SIZE - 1u)
/* Максимальная длина строки CLI без завершителя; лишнее до '\n' отбрасывается. */
#define UART_LINE_MAX 24u

void UartInit(void);
void UartSend(const char *p_str);
/* p_str — адрес в PROGMEM (pgm_read_byte): SRAM не тратится. */
void UartSendP(const char *p_str);
void UartSendBuf(const uint8_t *p_buf, uint8_t p_len);
/* Вызывать только из главного цикла: 1 = строка готова (UartLine()/UartLineOverflow()). */
uint8_t UartPollLine(void);
/* Task 46: незавершённые/новые RX-байты в кольце (гейт сна). */
uint8_t UartRxPending(void);
const char *UartLine(void);
/* 1 = последняя строка была длиннее UART_LINE_MAX (CLI ответит ER, задача 24). */
uint8_t UartLineOverflow(void);

#endif
