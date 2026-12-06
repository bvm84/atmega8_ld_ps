/**
 * @file  stub_uart.h
 * @brief Заглушка UART для CLI-тестов: входная строка и буфер вывода
 */
#ifndef TEST_UNIT_STUB_UART_H
#define TEST_UNIT_STUB_UART_H

#include <stdint.h>

/**
 * @brief Задать «принятую» строку для следующего CliPoll()
 * @param p_line строка без '\n'
 * @param p_overflow флаг переполнения (как UartLineOverflow())
 */
void StubUartSetLine(const char *p_line, uint8_t p_overflow);
/** @brief Очистить входную строку и накопленный вывод. */
void StubUartClear(void);
/** @brief Накопленный вывод UartSend/UartSendP/UartSendBuf (NUL-терминирован). */
const char *StubUartOut(void);

#endif /* TEST_UNIT_STUB_UART_H */
