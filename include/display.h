#ifndef __DISPLAY_H__
#define __DISPLAY_H__

#include "board.h"
//Определяем тип семисегментного индикатора
#define common_anode 0
//Маска для транзисторов катодов на PORTB
#define CC2_CC3_MASK 0xC0
//Количество цифр в индикаторе
#define SCR_SIZE 3
//Определяем порты к которым пподключен семисегментный индиктор
//PD2..PD6 = сегменты c,b,a,f,g + PD7 = CA1; PC4/PC5 = сегменты d,e
#define LCD_PORT_1 PORTD
#define LCD_PORT_2 PORTB
#define LCD_PORT_C PORTC
#define SEG_LOW_MASK 0x30 /* PC4/PC5: младшие сегменты d,e */
struct divmod10_t {
	uint32_t quot;
	uint8_t rem;
};
/* SCR_D[] holds glyph *indices* into the PROGMEM table in src/display.c:
 * 0..9 are digits (written by utoa_fast_div), 10.. are the error mnemonics
 * E/o/c/V/p/t/n. The Timer0 ISR turns an index into the segment mask. */
enum {
	DISP_GLYPH_E = 10,
	DISP_GLYPH_O, /* строчная "o" */
	DISP_GLYPH_C, /* строчная "c" */
	DISP_GLYPH_V,
	DISP_GLYPH_P,
	DISP_GLYPH_T, /* строчная "t" (Etn/Eot) */
	DISP_GLYPH_N, /* строчная "n" */
	DISP_GLYPH_BLANK, /* пустой разряд (гашение ведущих нулей) */
	DISP_GLYPH_DASH, /* '-' (сегмент g): мнемоника E-- */
};
/* One multiplex step, called from the Timer0 overflow ISR (1 kHz per digit). */
void seg_isr(void);
char * utoa_fast_div(uint32_t value, char *buffer);
/* Error mnemonics on the 3-digit indicator: Eoc / Evo / Eop / Etn / Eot.
 * Writes SCR_D directly (bypasses utoa): the ISR multiplexes the frame as-is. */
void display_error_code(uint8_t deviceState);

//Если нужно мигания
//extern uint8_t blink;
//Вывод десятичного?
//void print_dec(int data);
//Массив цифр
//static uint8_t digit(uint8_t d);
#endif
