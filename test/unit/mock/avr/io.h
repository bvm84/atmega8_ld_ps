/**
 * @file  avr/io.h
 * @brief Мок ATmega8 I/O для хостовых юнит-тестов (host-gcc)
 *
 * Подключается РАНЬШЕ системных include-ов (`-Itest/unit/mock` первым), чтобы
 * `<avr/io.h>` в этом проекте резолвился сюда. Определены только регистры,
 * которые реально использует прошивка, плюс имена битов к ним. Регистры —
 * обычные `volatile`-глобалы в RAM процесса: `SB/CB/VB` из board.h работают
 * с ними без изменений, а тесты могут читать/писать их напрямую.
 */
#ifndef TEST_UNIT_MOCK_AVR_IO_H
#define TEST_UNIT_MOCK_AVR_IO_H

#include <stdint.h>

/** @brief Маска бита (аналог avr-libc). */
#define _BV(bit) (1u << (bit))

/* Имена линий портов (ATmega8 PDIP). */
#define PB0 0 /**< Порт B, линия 0. */
#define PB1 1 /**< Порт B, линия 1. */
#define PB2 2 /**< Порт B, линия 2. */
#define PB3 3 /**< Порт B, линия 3. */
#define PB4 4 /**< Порт B, линия 4. */
#define PB5 5 /**< Порт B, линия 5. */
#define PB6 6 /**< Порт B, линия 6. */
#define PB7 7 /**< Порт B, линия 7. */
#define PC0 0 /**< Порт C, линия 0. */
#define PC1 1 /**< Порт C, линия 1. */
#define PC2 2 /**< Порт C, линия 2. */
#define PC3 3 /**< Порт C, линия 3. */
#define PC4 4 /**< Порт C, линия 4. */
#define PC5 5 /**< Порт C, линия 5. */
#define PC6 6 /**< Порт C, линия 6. */
#define PD0 0 /**< Порт D, линия 0. */
#define PD1 1 /**< Порт D, линия 1. */
#define PD2 2 /**< Порт D, линия 2. */
#define PD3 3 /**< Порт D, линия 3. */
#define PD4 4 /**< Порт D, линия 4. */
#define PD5 5 /**< Порт D, линия 5. */
#define PD6 6 /**< Порт D, линия 6. */
#define PD7 7 /**< Порт D, линия 7. */

/* Timer0 / TIMSK (ATmega8). */
#define TOIE0 0 /**< TIMSK: разрешение прерывания по переполнению Timer0. */
#define OCIE0 1 /**< TIMSK: разрешение прерывания по совпадению Timer0. */
#define CS00 0 /**< TCCR0: тактирование clk/1. */
#define CS01 1 /**< TCCR0: тактирование clk/8. */
#define CS02 2 /**< TCCR0: тактирование clk/64. */
#define WGM00 6 /**< TCCR0: режим ШИМ, младший бит. */
#define WGM01 3 /**< TCCR0: режим CTC. */

/* Timer1 (ATmega8, 16 бит). */
#define WGM10 0 /**< TCCR1A: младший бит режима. */
#define WGM11 1 /**< TCCR1A: режим, бит 1. */
#define COM1B0 4 /**< TCCR1A: OC1B, младший бит. */
#define COM1B1 5 /**< TCCR1A: OC1B, старший бит. */
#define COM1A0 6 /**< TCCR1A: OC1A, младший бит. */
#define COM1A1 7 /**< TCCR1A: OC1A, старший бит. */
#define CS10 0 /**< TCCR1B: тактирование clk/1. */
#define CS11 1 /**< TCCR1B: тактирование clk/8. */
#define CS12 2 /**< TCCR1B: тактирование clk/64. */
#define WGM12 3 /**< TCCR1B: режим CTC. */
#define WGM13 4 /**< TCCR1B: режим, бит 13. */
#define TOIE1 2 /**< TIMSK: разрешение переполнения Timer1. */
#define OCIE1A 4 /**< TIMSK: разрешение совпадения OCR1A. */
#define OCIE1B 3 /**< TIMSK: разрешение совпадения OCR1B. */

/* ADC (ATmega8). */
#define REFS0 6 /**< ADMUX: опорное напряжение, бит 0. */
#define REFS1 7 /**< ADMUX: опорное напряжение, бит 1. */
#define ADLAR 5 /**< ADMUX: выравнивание результата влево. */
#define ADEN 7 /**< ADCSRA: включение АЦП. */
#define ADSC 6 /**< ADCSRA: запуск преобразования. */
#define ADIF 4 /**< ADCSRA: флаг завершения. */
#define ADIE 3 /**< ADCSRA: разрешение прерывания АЦП. */
#define ADPS0 0 /**< ADCSRA: делитель, бит 0. */
#define ADPS1 1 /**< ADCSRA: делитель, бит 1. */
#define ADPS2 2 /**< ADCSRA: делитель, бит 2. */
#define ADC0 0 /**< ADMUX: канал 0. */
#define ADC1 1 /**< ADMUX: канал 1. */
#define ADC2 2 /**< ADMUX: канал 2. */
#define ADC3 3 /**< ADMUX: канал 3. */

/* USART (ATmega8). */
#define URSEL 7 /**< UCSRC/UBRRH: выбор UCSRC. */
#define UMSEL 6 /**< UCSRC: синхронный/асинхронный режим. */
#define UCSZ1 2 /**< UCSRC: размер слова, бит 1. */
#define UCSZ0 1 /**< UCSRC: размер слова, бит 0. */
#define RXCIE 7 /**< UCSRB: разрешение прерывания приёма. */
#define TXEN 3 /**< UCSRB: включение передатчика. */
#define RXEN 4 /**< UCSRB: включение приёмника. */
#define UDRE 5 /**< UCSRA: регистр данных пуст. */
#define RXC 7 /**< UCSRA: данные приняты. */

/* Сброс/режимы сна (ATmega8). */
#define WDRF 3 /**< MCUCSR: сброс по сторожевому таймеру. */
#define BORF 2 /**< MCUCSR: сброс по BOD. */
#define PORF 0 /**< MCUCSR: сброс по питанию. */
#define EXTRF 1 /**< MCUCSR: внешний сброс. */

/** @cond MOCK_AVR_REGISTERS */
/* Регистры, которые использует прошивка (определения — mock/avr/io.c). */
extern volatile uint8_t PORTB; /**< Порт B: данные. */
extern volatile uint8_t DDRB; /**< Порт B: направление. */
extern volatile uint8_t PINB; /**< Порт B: входные уровни. */
extern volatile uint8_t PORTC; /**< Порт C: данные. */
extern volatile uint8_t DDRC; /**< Порт C: направление. */
extern volatile uint8_t PINC; /**< Порт C: входные уровни. */
extern volatile uint8_t PORTD; /**< Порт D: данные. */
extern volatile uint8_t DDRD; /**< Порт D: направление. */
extern volatile uint8_t PIND; /**< Порт D: входные уровни. */
extern volatile uint8_t TCNT0; /**< Timer0: счётчик. */
extern volatile uint8_t TCCR0; /**< Timer0: управление. */
extern volatile uint8_t TIMSK; /**< Маска прерываний таймеров. */
extern volatile uint8_t TCCR1A; /**< Timer1: управление A. */
extern volatile uint8_t TCCR1B; /**< Timer1: управление B. */
extern volatile uint16_t TCNT1; /**< Timer1: счётчик (16 бит). */
extern volatile uint8_t OCR1AH; /**< Timer1: сравнение A, старший байт. */
extern volatile uint8_t OCR1AL; /**< Timer1: сравнение A, младший байт. */
extern volatile uint8_t OCR1BH; /**< Timer1: сравнение B, старший байт. */
extern volatile uint8_t OCR1BL; /**< Timer1: сравнение B, младший байт. */
extern volatile uint8_t ADMUX; /**< АЦП: мультиплексор/опора. */
extern volatile uint8_t ADCSRA; /**< АЦП: управление и статус. */
extern volatile uint16_t ADCW; /**< АЦП: результат преобразования (16 бит). */
extern volatile uint8_t UBRRH; /**< USART: делитель скорости, старший байт. */
extern volatile uint8_t UBRRL; /**< USART: делитель скорости, младший байт. */
extern volatile uint8_t UCSRA; /**< USART: статус. */
extern volatile uint8_t UCSRB; /**< USART: управление B. */
extern volatile uint8_t UCSRC; /**< USART: управление C. */
extern volatile uint8_t UDR; /**< USART: регистр данных. */
extern volatile uint8_t MCUCSR; /**< Статус сброса MCU. */
/** @endcond */

#endif /* TEST_UNIT_MOCK_AVR_IO_H */
