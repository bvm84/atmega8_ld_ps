/**
 * @file  avr/io.c
 * @brief Определения мок-регистров ATmega8 (одна RAM-копия на процесс)
 */
#include "avr/io.h"

volatile uint8_t PORTB;
volatile uint8_t DDRB;
volatile uint8_t PINB;
volatile uint8_t PORTC;
volatile uint8_t DDRC;
volatile uint8_t PINC;
volatile uint8_t PORTD;
volatile uint8_t DDRD;
volatile uint8_t PIND;
volatile uint8_t TCNT0;
volatile uint8_t TCCR0;
volatile uint8_t TIMSK;
volatile uint8_t TCCR1A;
volatile uint8_t TCCR1B;
volatile uint16_t TCNT1;
volatile uint8_t OCR1AH;
volatile uint8_t OCR1AL;
volatile uint8_t OCR1BH;
volatile uint8_t OCR1BL;
volatile uint8_t ADMUX;
volatile uint8_t ADCSRA;
volatile uint16_t ADCW;
volatile uint8_t UBRRH;
volatile uint8_t UBRRL;
volatile uint8_t UCSRA;
volatile uint8_t UCSRB;
volatile uint8_t UCSRC;
volatile uint8_t UDR;
volatile uint8_t MCUCSR;
