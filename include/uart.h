/**
 * @file  uart.h
 * @brief UART 9600 8N1: кольцевой приём, сборка строки, передача
 */
#ifndef __UART_H__
#define __UART_H__
#include <avr/io.h>
#include <stdint.h>

/* 9600 8N1 при F_CPU = 2 МГц, U2X = 0:
 * baud = 2 000 000 / (16 * (UBRR + 1)) = 9615 Bd (+0.2 %).
 * PD0 = RXD, PD1 = TXD (освобождены от сегментов индикатора). */
#define UART_BAUD_UBRR 12u /**< Делитель скорости для 9600 Bd. */
/* Кольцевой RX-буфер: 32 байта, один слот зарезервирован под full-check
 * (head == tail -> пусто), т.е. полезная ёмкость 31 байт. */
#define UART_RX_RING_SIZE 32u /**< Размер кольцевого буфера приёма. */
#define UART_RX_RING_MASK (UART_RX_RING_SIZE - 1u) /**< Маска индексов кольца. */
/* Максимальная длина строки CLI без завершителя; лишнее до '\n' отбрасывается. */
#define UART_LINE_MAX 24u /**< Максимальная длина команды, байт. */

/** @brief Инициализировать UART (9600 8N1, RX по прерыванию). */
void UartInit(void);
/**
 * @brief Отправить строку из SRAM
 * @param p_str строка с завершающим '\0'
 */
void UartSend(const char *p_str);
/**
 * @brief Отправить строку из PROGMEM
 * @param p_str адрес в PROGMEM (pgm_read_byte): SRAM не тратится
 */
void UartSendP(const char *p_str);
/**
 * @brief Отправить буфер заданной длины
 * @param p_buf байты
 * @param p_len длина
 */
void UartSendBuf(const uint8_t *p_buf, uint8_t p_len);
/**
 * @brief Собрать строку из кольца
 *
 * Вызывать только из главного цикла.
 *
 * @return 1, если строка готова (UartLine()/UartLineOverflow())
 */
uint8_t UartPollLine(void);
/**
 * @brief Есть ли необработанные RX-байты (гейт сна)
 * @return 1, если в кольце остались байты
 */
uint8_t UartRxPending(void);
/**
 * @brief Последняя собранная строка
 * @return указатель на буфер строки
 */
const char *UartLine(void);
/**
 * @brief Переполнялась ли последняя строка
 * @return 1, если строка была длиннее UART_LINE_MAX (CLI ответит ER)
 */
uint8_t UartLineOverflow(void);

#endif
