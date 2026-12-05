/**
 * @file  display.c
 * @brief Динамическая индикация 7-сегментного индикатора (ISR-мультиплекс)
 *
 * Кадр из трёх глифов лежит в SCR_D[] как ИНДЕКСЫ таблицы digits[] из
 * PROGMEM; ISR Timer0 раз в ~1 мс выводит один разряд и переключает катод.
 * Сегменты разведены по PORTD (PD2..PD6), PORTC (PC4/PC5) и PD7/PB6/PB7
 * (катоды CA1..CA3). Модуль не знает физических единиц: главный цикл
 * заранее переводит число в глифы, ошибки — в мнемонику.
 */
#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include "display.h"

/** Кадр индикатора: индексы глифов в digits[], обновляется под ATOMIC. */
uint8_t SCR_D[SCR_SIZE];

inline static struct divmod10_t divmodu10(uint32_t n);
/* 0..9 и глифы ошибок (индексы DISP_GLYPH_* в display.h). Маски берутся из
 * leds7.h, поэтому полярность индикатора (common_anode) учитывается здесь
 * же, а тест-обвязка декодирует ровно эти значения. */
const uint8_t digits[] PROGMEM = { /**< Таблица глифов: 0..9, затем буквы ошибок. */
	d_0,
	d_1,
	d_2,
	d_3,
	d_4,
	d_5,
	d_6,
	d_7,
	d_8,
	d_9,
	c_E,
	c_o,
	c_c,
	c_V,
	c_P,
	c_t,
	c_n,
	d_blank,
	c_dash,
};
/**
 * @brief Прочитать маску сегментов по индексу глифа
 * @param d индекс в digits[] (0..9 — цифры, далее — буквы ошибок)
 * @return маска сегментов с учётом полярности индикатора
 */
static uint8_t digit(uint8_t d) {
	return pgm_read_byte(&digits[d]);
}
/** Текущий разряд мультиплексора (0..SCR_SIZE-1), сдвигается каждым тиком. */
static uint8_t segDigit;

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
void seg_isr(void) {
	uint8_t d = segDigit;
	uint8_t pb = (uint8_t)(LCD_PORT_2 & (uint8_t)~CC2_CC3_MASK); /* cathodes off */

	LCD_PORT_2 = pb;
	LCD_PORT_1 = 0; /* PD2..PD6 segments + PD7 CA1 off */
	LCD_PORT_C = (uint8_t)(LCD_PORT_C & (uint8_t)~SEG_LOW_MASK); /* PC4/PC5 off */

	uint8_t segments = digit(SCR_D[d]);
	LCD_PORT_C = (uint8_t)((LCD_PORT_C & (uint8_t)~SEG_LOW_MASK) |
			       (uint8_t)((segments & 0x03u) << 4));
	LCD_PORT_1 = (uint8_t)((segments & 0xFCu) | (d == 0 ? _BV(7) : 0)); /* PD7 = CA1 */
	if (d == 1)
		LCD_PORT_2 = (uint8_t)(pb | _BV(6)); /* PB6 = CA2 */
	else if (d == 2)
		LCD_PORT_2 = (uint8_t)(pb | _BV(7)); /* PB7 = CA3 */

	d++;
	if (d >= SCR_SIZE) d = 0;
	segDigit = d;
}
/*
 * Два пути «в десятичное» существуют осознанно и оба остаются. Этот
 * (divmodu10 + utoa_fast_div) выдаёт ИНДЕКСЫ глифов 0..9 для
 * мультиплексора, ровно SCR_SIZE разрядов, без ASCII и без завершителя;
 * гашение ведущих нулей — в main.c (display_out). В cli.c свой cli_putu16
 * (uint16, `% 10` -> ASCII, без фиксированной ширины). Общий код потребовал
 * бы режима/смещения ASCII и стоил бы дороже сэкономленных ~40 Б: выходы
 * семантически разные. Других вызовов divmodu10 нет (grep: только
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
inline static struct divmod10_t divmodu10(uint32_t n) {
	struct divmod10_t res;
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
 * display_out). Завершающий '\0' не пишется — это не строка, а кадр.
 *
 * value — число, buffer — буфер минимум на SCR_SIZE байт (пишется с
 * конца); возврат — указатель на первый записанный глиф.
 */
char *utoa_fast_div(uint32_t value, char *buffer) {
	uint8_t i = 0;
	buffer += SCR_SIZE;
	// Ровно SCR_SIZE цифр: старшие разряды дополняются нулями
	while (i < SCR_SIZE) {
		struct divmod10_t res = divmodu10(value);
		*--buffer = res.rem;
		value = res.quot;
		i++;
	}
	return buffer;
}
/*
 * Показать мнемонику ошибки.
 *
 * Eoc (переток), Evo (перенапряжение), Eop (обрыв нагрузки), Etn (NTC1 вне
 * диапазона), Eot (перегрев ЛД), E-- (аномальный рестарт). Глифы пишутся
 * прямо в SCR_D, минуя utoa: мультиплексор выводит кадр как есть.
 * Кадр меняется целиком под ATOMIC — ISR может читать его в этот момент.
 *
 * deviceState — состояние автомата (LD_* / TEC_* / ABNORMAL_BOOT_ERROR).
 */
void display_error_code(uint8_t deviceState) {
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
		for (uint8_t i = 0; i < SCR_SIZE; i++) SCR_D[i] = glyph[i];
	}
}