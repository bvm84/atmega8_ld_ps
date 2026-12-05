/*
 * CFile1.c
 *
 * Created: 03.12.2013 12:03:47
 *  15.12.2015
 Внес изменения в EncoderScan:
 static	uint8_t	EncVal=1; вместо EncVal=0;
 EncVal -= pgm_read_byte, а не EncVal += pgm_read_byte
 Иначе при вращении вправо значения уменьшались, а надо чтобы увеличивались.
 Также  EncoderButton теперь переключает режим отображения

 */ 
#include "board.h"
static uint8_t EncoderValue = 1;
//extern struct pt_sem button_sem;
//extern uint8_t EncoderValue;
// uint8_t ButtonState=BUTTON_ADC;

//void inline button_change_state(void);

const int8_t EncState[] PROGMEM =
{
	0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0
};

/*void inline button_change_state(void)
{
	if ((ButtonState==BUTTON_ON)||(ButtonState==BUTTON_LONG_ON)) ButtonState=BUTTON_OFF;
	else ButtonState=BUTTON_ON;
}
*/
uint8_t encoder_scan(void) {
	/* Rate-limit the quadrature read to 100 Hz. The superloop now runs at
	 * >>10 kHz; sampling the A/B levels every pass would turn one held phase
	 * into hundreds of steps per millisecond (and makes the value unusable).
	 * 100 Hz is ~10x faster than the old blocking-loop rate and keeps each
	 * displayed value stable for a full multiplex frame. */
	static uint32_t lastSampleMs;
	static uint8_t started;
	const uint32_t now = st_millis();

	if (started && (uint32_t)(now - lastSampleMs) < 10u) return EncoderValue;
	started = 1;
	lastSampleMs = now;

	uint8_t Enc=0;
	Enc += ((PIN(ENCPOLL_PORT) & ((1<<ENCPOLL_A_PIN)|(1<<ENCPOLL_B_PIN)))>>3);
	EncoderValue -= pgm_read_byte(&(EncState[Enc]));
	Enc <<= 2;
	Enc &= 0b00001111;
	if (EncoderValue < 1) EncoderValue = 1;
	if (EncoderValue > 254) EncoderValue = 254; //600 = 6A current
	return EncoderValue;
}
/* Called by main.c on the mode toggle: force the absolute position back to the
 * LD setpoint so the knob resumes from the current current (the TEC branch
 * edited the temperature, not the encoder counter). */
void encoder_set(uint8_t p_value) {
	if (p_value < 1) p_value = 1;
	if (p_value > 254) p_value = 254;
	EncoderValue = p_value;
}
/*
 * Non-blocking button with st_millis()-based debounce.
 *
 * A pressed level (0) is only accepted after it has been stable for
 * BUTTON_DEBOUNCE_MS; the press is reported once, on release, and classified by
 * the held duration (SHORT >= DEBOUNCE_MS, LONG >= BUTTON_LONG_MS). The main
 * loop never busy-waits on the button, so WDT and the 1 kHz tick keep running.
 */
uint8_t encoder_button(void) {
	static uint8_t rawPrev = 0;
	static uint8_t stableDown = 0;
	static uint32_t rawChangeMs = 0;
	static uint32_t pressStartMs = 0;

	const uint32_t now = st_millis();
	const uint8_t raw = ((PIN(ENCBUT_PORT) & (_BV(ENCBUT_PIN))) == 0) ? 1u : 0u;

	if (raw != rawPrev) {
		rawPrev = raw;
		rawChangeMs = now;
	}
	if ((now - rawChangeMs) < BUTTON_DEBOUNCE_MS)
		return BUTTON_NO_PRESS; /* debounce window still open */

	if (raw && !stableDown) {
		stableDown = 1;
		pressStartMs = rawChangeMs; /* duration starts at the first low level */
		return BUTTON_NO_PRESS;
	}
	if (!raw && stableDown) {
		const uint32_t held = rawChangeMs - pressStartMs;

		stableDown = 0;
		if (held >= BUTTON_LONG_MS) return BUTTON_LONG_PRESS;
		if (held >= BUTTON_DEBOUNCE_MS) return BUTTON_SHORT_PRESS;
	}
	return BUTTON_NO_PRESS;
}

/* проверить состояние кнопки
если нажата, увеличиваем счетчик и ждем 100мсек
если через 100мсек все еще нажата, увеличиваем счетчик еще
и так до 5 раз

Запускаем цикл с уловием есть 

 меняем состояние переменой кнопки
 
 */
/*int8_t	EncPollDelta( void )
{
	static	uint8_t	Enc=0;
	Enc <<= 2;
	Enc &= 0b00001111;
	Enc += PIN(ENCPOLL_PORT) & ((1<<ENCPOLL_A_PIN)|(1<<ENCPOLL_B_PIN));
	return pgm_read_byte(&(EncState[Enc]));
}
*/
