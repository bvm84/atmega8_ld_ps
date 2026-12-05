#include <avr/io.h>
#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include "display.h"
uint8_t SCR_D[SCR_SIZE];

inline static struct divmod10_t divmodu10(uint32_t n);
/* 0..9 digits + error glyphs (indices DISP_GLYPH_* in display.h). Masks come
 * from leds7.h, so they follow the indicator polarity (common_anode) and the
 * harness decodes the very same values. */
const uint8_t digits[] PROGMEM = {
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
static uint8_t digit(uint8_t d) {
	return pgm_read_byte(&digits[d]);
}
static uint8_t segDigit;

/* One multiplex step, called from the Timer0 overflow ISR every ~1 ms:
 * 1) both spare cathodes off (PORTB6/7) and the PORTD segments/CA1 off,
 * 2) segments for the current digit split PD2..PD6 | PC4/PC5 (PD0/PD1 are
 *    UART pins now and stay inputs), 3) its cathode on, 4) advance.
 * PORTB is only ever masked with ~CC2_CC3_MASK: PB1 (PWM) and the PB3..PB5
 * pull-ups must survive every multiplex step (ghosting fix). PORTC is masked
 * with ~SEG_LOW_MASK so the ADC inputs PC0..PC3 are never touched. */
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
/* DELIBERATE DUPLICATE (flash task 35): two "to decimal" paths exist and both
 * stay. This one (divmodu10 + utoa_fast_div) produces GLYPH INDICES 0..9 for
 * the multiplexer, exactly SCR_SIZE digits, no ASCII, no terminator — the
 * blanking of leading digits lives in main.c (display_out). cli.c has its own
 * cli_putu16 (uint16, `% 10` -> ASCII, no fixed width). Sharing one routine
 * would need a mode flag/ASCII offset and would cost more than the ~40 B it
 * saves; the two are semantically different outputs, not copies of one
 * algorithm. divmodu10 has no other callers (grep: display.c only). */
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
char *utoa_fast_div(uint32_t value, char *buffer) {
	uint8_t i = 0;
	buffer += SCR_SIZE;
	// 3 байт достаточно, т.к. у нас индиатор с тремя цифрами
	//*--buffer = 0; //Завершающий нуль не нужен
	// Ровно SCR_SIZE цифр: старшие разряды дополняются нулями
	while (i < SCR_SIZE) {
		struct divmod10_t res = divmodu10(value);
		*--buffer = res.rem;
		value = res.quot;
		i++;
	}
	return buffer;
}
/* Error mnemonics: Eoc (overcurrent), Evo (overvoltage), Eop (open load),
 * Etn (NTC1 out of range), Eot (LD over-temperature), E-- (abnormal boot).
 * Writes glyph indices straight into SCR_D: the Timer0 multiplexer renders
 * them, no utoa involved. ATOMIC: the ISR may scan the frame mid-update. */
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