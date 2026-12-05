/**
 * @file  display.h
 * @brief Интерфейс динамической индикации: глифы, мультиплекс, ошибки
 */
#ifndef __DISPLAY_H__
#define __DISPLAY_H__

#include "board.h"
//Тип семисегментного индикатора
#define COMMON_ANODE 0 /**< 1 — общий анод, 0 — общий катод. */
//Маска транзисторов катодов на PORTB
#define CC2_CC3_MASK 0xC0 /**< PB6/PB7 — катоды CA2/CA3. */
//Количество цифр в индикаторе
#define SCR_SIZE 3 /**< Разрядов на индикаторе. */
//Порты семисегментного индикатора
//PD2..PD6 = сегменты c,b,a,f,g + PD7 = CA1; PC4/PC5 = сегменты d,e
#define LCD_PORT_1 PORTD /**< Сегменты PD2..PD6 и катод CA1 (PD7). */
#define LCD_PORT_2 PORTB /**< Катоды CA2/CA3 (PB6/PB7). */
#define LCD_PORT_C PORTC /**< Сегменты d,e на PC4/PC5. */
#define SEG_LOW_MASK 0x30 /**< PC4/PC5: младшие сегменты d,e. */
/** Результат быстрого деления: частное и остаток. */
struct DisplayDivMod10 {
	uint32_t quot; /**< Частное. */
	uint8_t rem; /**< Остаток 0..9. */
};
/* g_scrD[] хранит ИНДЕКСЫ глифов таблицы PROGMEM в src/display.c: 0..9 —
 * цифры (пишет DisplayUtoaFastDiv), 10.. — мнемоника ошибок E/o/c/V/p/t/n.
 * ISR Timer0 превращает индекс в маску сегментов. */
/** Индексы специальных глифов в таблице DIGITS[] (после цифр 0..9). */
enum DisplayGlyph {
	DISP_GLYPH_E = 10, /**< 'E'. */
	DISP_GLYPH_O, /**< строчная 'o'. */
	DISP_GLYPH_C, /**< строчная 'c'. */
	DISP_GLYPH_V, /**< 'V'. */
	DISP_GLYPH_P, /**< 'P'. */
	DISP_GLYPH_T, /**< строчная 't' (Etn/Eot). */
	DISP_GLYPH_N, /**< строчная 'n'. */
	DISP_GLYPH_BLANK, /**< пустой разряд (гашение ведущих нулей). */
	DISP_GLYPH_DASH, /**< '-' (сегмент g): мнемоника E--. */
};
/**
 * @brief Один шаг мультиплекса (вызывается из ISR Timer0, 1 кГц на разряд)
 */
void SegIsr(void);
/**
 * @brief Перевести число в глифы индикатора
 * @param value число
 * @param p_buffer буфер минимум на SCR_SIZE байт
 * @return указатель на первый записанный глиф
 */
char *DisplayUtoaFastDiv(uint32_t value, char *p_buffer);
/**
 * @brief Показать мнемонику ошибки (Eoc/Evo/Eop/Etn/Eot/E--)
 * @param deviceState состояние автомата
 */
void DisplayErrorCode(uint8_t deviceState);

#endif
