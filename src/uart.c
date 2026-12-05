/**
 * @file  uart.c
 * @brief UART 9600 8N1: приём по прерыванию, передача опросом
 *
 * RX складывается в кольцевой буфер из прерывания, строка собирается в
 * главном цикле (UartPollLine). Передача блокирующая, по флагу UDRE:
 * строки короткие, задержка ~1 мс на байт допустима и не требует ISR.
 */
#include "uart.h"
#include <avr/interrupt.h>
#include <avr/pgmspace.h>

/* Кольцевой буфер: head пишет только ISR, tail — только главный цикл.
 * Переполнение: новый байт отбрасывается, если после head нет свободного
 * слота (next == tail). Счётчики 8-битные — обновление атомарно. */
static uint8_t g_uartRing[UART_RX_RING_SIZE]; /**< Кольцевой буфер принятых байт. */
static volatile uint8_t g_uartHead; /**< Индекс записи ISR (только растёт по маске). */
static volatile uint8_t g_uartTail; /**< Индекс чтения главного цикла. */

/* Сборщик строки (главный цикл). g_uartLastOverflow хранится отдельно,
 * чтобы CLI мог прочитать флаг уже после возврата UartPollLine(). */
static char g_uartLine[UART_LINE_MAX + 1u]; /**< Буфер текущей строки (с завершителем). */
static uint8_t g_uartLineLen; /**< Длина текущей незавершённой строки. */
static uint8_t g_uartLineOverflow; /**< Текущая строка переполнилась (до '\n'). */
static uint8_t g_uartLastOverflow; /**< Флаг переполнения последней готовой строки. */

/**
 * @brief Инициализация UART: 9600 8N1, RX по прерыванию
 *
 * URSEL обязателен: UCSRC делит адрес с UBRRH. Формат — 8 бит данных,
 * 1 стоп-бит, без чётности.
 */
void UartInit(void) {
	UBRRH = 0;
	UBRRL = UART_BAUD_UBRR;
	/* URSEL обязателен: UCSRC делит адрес с UBRRH. 8 бит, 1 стоп, без чётности. */
	UCSRC = _BV(URSEL) | _BV(UCSZ1) | _BV(UCSZ0);
	UCSRB = _BV(RXEN) | _BV(TXEN) | _BV(RXCIE);
}

/**
 * @brief Прерывание приёма: положить байт в кольцо
 *
 * При переполнении кольца байт отбрасывается молча: протокол CLI
 * восстанавливается по '\n'.
 */
ISR(USART_RXC_vect) {
	const uint8_t c = UDR;
	const uint8_t next = (uint8_t)((g_uartHead + 1u) & UART_RX_RING_MASK);

	if (next == g_uartTail) return; /* full: младший байт отбрасываем */
	g_uartRing[g_uartHead] = c;
	g_uartHead = next;
}

/**
 * @brief Достать байт из кольцевого буфера
 *
 * Вызывается только из главного цикла.
 *
 * @param p_byte приёмник байта
 * @return 1 — байт получен, 0 — буфер пуст
 */
static uint8_t Pop(uint8_t *p_byte) {
	const uint8_t tail = g_uartTail;

	if (tail == g_uartHead) return 0;
	*p_byte = g_uartRing[tail];
	g_uartTail = (uint8_t)((tail + 1u) & UART_RX_RING_MASK);
	return 1;
}

/**
 * @brief Есть ли необработанные байты в кольце приёма
 *
 * Любой оставшийся байт (включая '\n') означает, что главный цикл ещё
 * должен вызвать UartPollLine()/CliPoll(). head принадлежит ISR, tail —
 * главному циклу; оба 8-битные, читаются под cli() вызывающего.
 *
 * @return 1, если в кольце есть что читать
 */
uint8_t UartRxPending(void) {
	return (uint8_t)(g_uartHead != g_uartTail);
}

/**
 * @brief Собрать строку из кольца приёма
 *
 * CR игнорируется (CRLF терминала), LF завершает строку. Байты сверх
 * UART_LINE_MAX отбрасываются, флаг переполнения сохраняется для
 * UartLineOverflow().
 *
 * @return 1, если строка готова
 */
uint8_t UartPollLine(void) {
	uint8_t c;

	while (Pop(&c)) {
		if (c == '\r') continue; /* CRLF от терминала: CR игнорируем */
		if (c == '\n') {
			g_uartLine[g_uartLineLen] = '\0';
			g_uartLastOverflow = g_uartLineOverflow;
			g_uartLineLen = 0;
			g_uartLineOverflow = 0;
			return 1;
		}
		if (g_uartLineLen < UART_LINE_MAX) {
			g_uartLine[g_uartLineLen++] = (char)c;
		} else {
			g_uartLineOverflow = 1; /* лишние байты до '\n' отбрасываем */
		}
	}
	return 0;
}

/**
 * @brief Последняя собранная строка
 * @return указатель на буфер строки (действителен до следующего UartPollLine)
 */
const char *UartLine(void) {
	return g_uartLine;
}

/**
 * @brief Переполнялась ли последняя строка
 * @return 1, если строка была длиннее UART_LINE_MAX
 */
uint8_t UartLineOverflow(void) {
	return g_uartLastOverflow;
}

/**
 * @brief Отправить один байт
 *
 * Передача — опрос UDRE, без прерываний: строки короткие, вызов из
 * main, ~1 мс на байт при 9600 — приемлемая блокировка.
 *
 * @param p_byte байт для передачи
 */
static void Put(uint8_t p_byte) {
	while (!(UCSRA & _BV(UDRE))) {
	}
	UDR = p_byte;
}

/**
 * @brief Отправить строку из SRAM
 * @param p_str строка с завершающим '\0'
 */
void UartSend(const char *p_str) {
	while (*p_str) Put((uint8_t)*p_str++);
}

/*
 * Отправить строку из PROGMEM.
 *
 * Строки CLI (справка/OK/ER) не копируются в SRAM.
 *
 * p_str — адрес строки в PROGMEM.
 */
void UartSendP(const char *p_str) {
	char c;

	while ((c = (char)pgm_read_byte(p_str++)) != '\0') Put((uint8_t)c);
}

/*
 * Отправить буфер заданной длины: p_buf — байты, p_len — их число.
 */
void UartSendBuf(const uint8_t *p_buf, uint8_t p_len) {
	while (p_len--) Put(*p_buf++);
}
