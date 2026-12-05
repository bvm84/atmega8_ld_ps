#include "uart.h"
#include <avr/interrupt.h>
#include <avr/pgmspace.h>

/* Кольцевой буфер: head пишет только ISR, tail — только главный цикл.
 * Переполнение: новый байт отбрасывается, если после head нет свободного
 * слота (next == tail). Счётчики 8-битные — обновление атомарно. */
static uint8_t uartRing[UART_RX_RING_SIZE];
static volatile uint8_t uartHead;
static volatile uint8_t uartTail;

/* Сборщик строки (главный цикл). uartLastOverflow хранится отдельно,
 * чтобы CLI мог прочитать флаг уже после возврата UartPollLine(). */
static char uartLine[UART_LINE_MAX + 1u];
static uint8_t uartLineLen;
static uint8_t uartLineOverflow;
static uint8_t uartLastOverflow;

void UartInit(void) {
	UBRRH = 0;
	UBRRL = UART_BAUD_UBRR;
	/* URSEL обязателен: UCSRC делит адрес с UBRRH. 8 бит, 1 стоп, без чётности. */
	UCSRC = _BV(URSEL) | _BV(UCSZ1) | _BV(UCSZ0);
	UCSRB = _BV(RXEN) | _BV(TXEN) | _BV(RXCIE);
}

ISR(USART_RXC_vect) {
	const uint8_t c = UDR;
	const uint8_t next = (uint8_t)((uartHead + 1u) & UART_RX_RING_MASK);

	if (next == uartTail) return; /* full: младший байт отбрасываем */
	uartRing[uartHead] = c;
	uartHead = next;
}

/* Достаёт байт из кольца; 0 = пусто. Вызывается только из главного цикла. */
static uint8_t uart_pop(uint8_t *p_byte) {
	const uint8_t tail = uartTail;

	if (tail == uartHead) return 0;
	*p_byte = uartRing[tail];
	uartTail = (uint8_t)((tail + 1u) & UART_RX_RING_MASK);
	return 1;
}

/* Task 46: any bytes left in the ring (newline included) mean the main loop
 * still owes UartPollLine()/CliPoll() a pass. head is ISR-owned, tail is
 * main-owned; both are 8-bit, read under the caller's cli(). */
uint8_t UartRxPending(void) {
	return (uint8_t)(uartHead != uartTail);
}

uint8_t UartPollLine(void) {
	uint8_t c;

	while (uart_pop(&c)) {
		if (c == '\r') continue; /* CRLF от терминала: CR игнорируем */
		if (c == '\n') {
			uartLine[uartLineLen] = '\0';
			uartLastOverflow = uartLineOverflow;
			uartLineLen = 0;
			uartLineOverflow = 0;
			return 1;
		}
		if (uartLineLen < UART_LINE_MAX) {
			uartLine[uartLineLen++] = (char)c;
		} else {
			uartLineOverflow = 1; /* лишние байты до '\n' отбрасываем */
		}
	}
	return 0;
}

const char *UartLine(void) {
	return uartLine;
}

uint8_t UartLineOverflow(void) {
	return uartLastOverflow;
}

/* TX — поллинг UDRE, без прерываний (строки короткие, вызов из main;
 * ~1 мс на байт при 9600 — приемлемая блокировка). */
static void uart_put(uint8_t p_byte) {
	while (!(UCSRA & _BV(UDRE))) {
	}
	UDR = p_byte;
}

void UartSend(const char *p_str) {
	while (*p_str) uart_put((uint8_t)*p_str++);
}

/* PROGMEM-вариант: строки CLI (справка/OK/ER) не копируются в SRAM. */
void UartSendP(const char *p_str) {
	char c;

	while ((c = (char)pgm_read_byte(p_str++)) != '\0') uart_put((uint8_t)c);
}

void UartSendBuf(const uint8_t *p_buf, uint8_t p_len) {
	while (p_len--) uart_put(*p_buf++);
}
