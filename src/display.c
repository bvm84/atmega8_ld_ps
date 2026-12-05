/**
 * @file  display.c
 * @brief Динамическая индикация 7-сегментного индикатора (ISR-мультиплекс)
 *
 * Кадр из трёх глифов лежит в g_scrD[] как ИНДЕКСЫ таблицы DIGITS[] из
 * PROGMEM; ISR Timer0 раз в ~1 мс выводит один разряд и переключает катод.
 * Сегменты разведены по PORTD (PD2..PD6), PORTC (PC4/PC5) и PD7/PB6/PB7
 * (катоды CA1..CA3). Модуль не знает физических единиц: главный цикл
 * заранее переводит число в глифы, ошибки — в мнемонику.
 */
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include "display.h"

/** Кадр индикатора: индексы глифов в DIGITS[], обновляется под ATOMIC. */
uint8_t g_scrD[SCR_SIZE];

inline static struct DisplayDivMod10 DivMod10(uint32_t n);
/* 0..9 и глифы ошибок (индексы DISP_GLYPH_* в display.h). Маски берутся из
 * leds7.h, поэтому полярность индикатора (COMMON_ANODE) учитывается здесь
 * же, а тест-обвязка декодирует ровно эти значения. */
const uint8_t DIGITS[] PROGMEM = {
	/**< Таблица глифов: 0..9, затем буквы ошибок. */
	DIGIT_0,
	DIGIT_1,
	DIGIT_2,
	DIGIT_3,
	DIGIT_4,
	DIGIT_5,
	DIGIT_6,
	DIGIT_7,
	DIGIT_8,
	DIGIT_9,
	CHAR_E,
	CHAR_O_LOWER,
	CHAR_C_LOWER,
	CHAR_V,
	CHAR_P,
	CHAR_T_LOWER,
	CHAR_N_LOWER,
	DIGIT_BLANK,
	CHAR_DASH,
};
/**
 * @brief Прочитать маску сегментов по индексу глифа
 * @param d индекс в DIGITS[] (0..9 — цифры, далее — буквы ошибок)
 * @return маска сегментов с учётом полярности индикатора
 */
static uint8_t Digit(uint8_t d) {
	return pgm_read_byte(&DIGITS[d]);
}
/** Текущий разряд мультиплексора (0..SCR_SIZE-1), сдвигается каждым тиком. */
static uint8_t g_segDigit;

/**
 * @brief Один шаг динамической индикации
 *
 * Вызывается из прерывания переполнения Timer0 примерно раз в 1 мс:
 * 1) гасит оба свободных катода (PB6/PB7) и сегменты PORTD/CA1,
 * 2) выставляет сегменты текущего разряда (PD2..PD6 и PC4/PC5; PD0/PD1 —
 *    линии UART и остаются входами), 3) включает его катод, 4) переходит к
 *    следующему разряду.
 * PORTB маскируется только ~CC2_CC3_MASK: PB1 (ШИМ ЛД) и подтяжки
 * PB3..PB5 должны пережить каждый шаг (иначе паразитная подсветка).
 * PORTC маскируется ~SEG_LOW_MASK, чтобы не трогать входы АЦП PC0..PC3.
 */
void SegIsr(void) {
	uint8_t d = g_segDigit;
	uint8_t pb = (uint8_t)(LCD_PORT_2 & (uint8_t)~CC2_CC3_MASK); /* cathodes off */

	LCD_PORT_2 = pb;
	LCD_PORT_1 = 0; /* PD2..PD6 segments + PD7 CA1 off */
	LCD_PORT_C = (uint8_t)(LCD_PORT_C & (uint8_t)~SEG_LOW_MASK); /* PC4/PC5 off */

	uint8_t segments = Digit(g_scrD[d]);
	LCD_PORT_C = (uint8_t)((LCD_PORT_C & (uint8_t)~SEG_LOW_MASK) |
			       (uint8_t)((segments & 0x03u) << 4));
	LCD_PORT_1 = (uint8_t)((segments & 0xFCu) | (d == 0 ? _BV(7) : 0)); /* PD7 = CA1 */
	if (d == 1)
		LCD_PORT_2 = (uint8_t)(pb | _BV(6)); /* PB6 = CA2 */
	else if (d == 2)
		LCD_PORT_2 = (uint8_t)(pb | _BV(7)); /* PB7 = CA3 */

	d++;
	if (d >= SCR_SIZE) d = 0;
	g_segDigit = d;
}
/*
 * Два пути «в десятичное» существуют осознанно и оба остаются. Этот
 * (DivMod10 + DisplayUtoaFastDiv) выдаёт ИНДЕКСЫ глифов 0..9 для
 * мультиплексора, ровно SCR_SIZE разрядов, без ASCII и без завершителя;
 * гашение ведущих нулей — в main.c (DisplayOut). В cli.c свой PutU16
 * (uint16, `% 10` -> ASCII, без фиксированной ширины). Общий код потребовал
 * бы режима/смещения ASCII и стоил бы дороже сэкономленных ~40 Б: выходы
 * семантически разные. Других вызовов DivMod10 нет (grep: только
 * display.c).
 */
/**
 * @brief Деление uint32 на 10 без библиотечной подпрограммы
 *
 * Частное считается умножением на 0.8 (серия сдвигов), остаток —
 * вычитанием; больше 9 — коррекция на единицу. Частное и остаток за один
 * проход, что и нужно форматтеру индикатора.
 *
 * @param n делимое
 * @return частное и остаток (0..9)
 */
inline static struct DisplayDivMod10 DivMod10(uint32_t n) {
	struct DisplayDivMod10 res;
	// умножаем на 0.8
	res.quot = n >> 1;
	res.quot += res.quot >> 1;
	res.quot += res.quot >> 4;
	res.quot += res.quot >> 8;
	res.quot += res.quot >> 16;
	uint32_t qq = res.quot;
	res.quot >>= 3; // делим на 8
	res.rem = (uint8_t)(n - ((res.quot << 1) + (qq & ~7ul))); // вычисляем остаток
	// корректируем остаток и частное
	if (res.rem > 9) {
		res.rem -= 10;
		res.quot++;
	}
	return res;
}
/*
 * Перевести число в глифы индикатора.
 *
 * Ровно SCR_SIZE разрядов, старшие дополняются нулём-глифом (гасит их
 * DisplayOut). Завершающий '\0' не пишется — это не строка, а кадр.
 *
 * value — число, p_buffer — буфер минимум на SCR_SIZE байт (пишется с
 * конца); возврат — указатель на первый записанный глиф.
 */
char *DisplayUtoaFastDiv(uint32_t value, char *p_buffer) {
	uint8_t i = 0;
	p_buffer += SCR_SIZE;
	// Ровно SCR_SIZE цифр: старшие разряды дополняются нулями
	while (i < SCR_SIZE) {
		struct DisplayDivMod10 res = DivMod10(value);
		*--p_buffer = res.rem;
		value = res.quot;
		i++;
	}
	return p_buffer;
}
/*
 * Показать мнемонику ошибки.
 *
 * Eoc (переток), Evo (перенапряжение), Eop (обрыв нагрузки), Etn (NTC1 вне
 * диапазона), Eot (перегрев ЛД), E-- (аномальный рестарт). Глифы пишутся
 * прямо в g_scrD, минуя utoa: мультиплексор выводит кадр как есть.
 * Кадр меняется целиком под ATOMIC — ISR может читать его в этот момент.
 *
 * deviceState — состояние автомата (LD_* / TEC_* / ABNORMAL_BOOT_ERROR).
 */
void DisplayErrorCode(uint8_t deviceState) {
	uint8_t glyph[SCR_SIZE];

	glyph[0] = DISP_GLYPH_E;
	switch (deviceState) {
		case LD_OVERVOLTAGE_ERROR: /* E v o */
			glyph[1] = DISP_GLYPH_V;
			glyph[2] = DISP_GLYPH_O;
			break;
		case LD_OPEN_ERROR: /* E o p */
			glyph[1] = DISP_GLYPH_O;
			glyph[2] = DISP_GLYPH_P;
			break;
		case TEC_SENSOR_ERROR: /* E t n */
			glyph[1] = DISP_GLYPH_T;
			glyph[2] = DISP_GLYPH_N;
			break;
		case TEC_OVERTEMP_ERROR: /* E o t */
			glyph[1] = DISP_GLYPH_O;
			glyph[2] = DISP_GLYPH_T;
			break;
		case ABNORMAL_BOOT_ERROR: /* E - - */
			glyph[1] = DISP_GLYPH_DASH;
			glyph[2] = DISP_GLYPH_DASH;
			break;
		case LD_OVERCURRENT_ERROR: /* E o c */
		default:
			glyph[1] = DISP_GLYPH_O;
			glyph[2] = DISP_GLYPH_C;
			break;
	}
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		for (uint8_t i = 0; i < SCR_SIZE; i++) g_scrD[i] = glyph[i];
	}
}