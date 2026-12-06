/**
 * @file  stub_uart.c
 * @brief Реализация uart.h без src/uart.c: буфер вывода и входная строка
 *
 * CLI-тесты вызывают CliPoll() с заранее заданной строкой и проверяют
 * накопленный текст ответа. Кольцо приёма/передача UDRE не нужны — все
 * функции uart.h заменены простыми операциями над RAM-буферами.
 */
#include "stub_uart.h"

#include <stdint.h>
#include <string.h>

#include "uart.h"

/** @brief «Последняя принятая строка» для UartLine(). */
static char g_stubLine[UART_LINE_MAX + 1u];
/** @brief Флаг переполнения последней строки. */
static uint8_t g_stubOverflow;
/** @brief Накопленный вывод UartSend/UartSendP/UartSendBuf. */
static char g_stubOut[256];
/** @brief Текущая длина g_stubOut. */
static uint16_t g_stubOutLen;

/** @brief Добавить один символ в буфер вывода. */
static void StubPut(char p_c)
{
	if (g_stubOutLen + 1u < sizeof(g_stubOut)) {
		g_stubOut[g_stubOutLen++] = p_c;
		g_stubOut[g_stubOutLen] = '\0';
	}
}

/** @brief Задать входную строку и флаг переполнения. */
void StubUartSetLine(const char *p_line, uint8_t p_overflow)
{
	/* Новая команда — новый захват ответа. */
	g_stubOut[0] = '\0';
	g_stubOutLen = 0;
	if (p_line == NULL) {
		g_stubLine[0] = '\0';
	} else {
		strncpy(g_stubLine, p_line, sizeof(g_stubLine) - 1u);
		g_stubLine[sizeof(g_stubLine) - 1u] = '\0';
	}
	g_stubOverflow = p_overflow;
}

/** @brief Очистить вход и вывод. */
void StubUartClear(void)
{
	g_stubLine[0] = '\0';
	g_stubOverflow = 0;
	g_stubOut[0] = '\0';
	g_stubOutLen = 0;
}

/** @brief Накопленный вывод. */
const char *StubUartOut(void)
{
	return g_stubOut;
}

/** @brief Заглушка инициализации UART (на хосте не нужна). */
void UartInit(void)
{
}

/** @brief Заглушка отправки строки из SRAM. */
void UartSend(const char *p_str)
{
	while (*p_str != '\0') StubPut(*p_str++);
}

/** @brief Заглушка отправки строки из PROGMEM (на хосте — прямой доступ). */
void UartSendP(const char *p_str)
{
	while (*p_str != '\0') StubPut(*p_str++);
}

/** @brief Заглушка отправки буфера заданной длины. */
void UartSendBuf(const uint8_t *p_buf, uint8_t p_len)
{
	while (p_len--) StubPut((char)*p_buf++);
}

/** @brief Готовой строки нет: CLI-тесты задают её через StubUartSetLine(). */
uint8_t UartPollLine(void)
{
	return 0;
}

/** @brief Необработанных RX-байт в заглушке нет. */
uint8_t UartRxPending(void)
{
	return 0;
}

/** @brief «Последняя принятая строка» для CliPoll(). */
const char *UartLine(void)
{
	return g_stubLine;
}

/** @brief Флаг переполнения последней строки. */
uint8_t UartLineOverflow(void)
{
	return g_stubOverflow;
}
