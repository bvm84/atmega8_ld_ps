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
/* The agree-mask implementation below is the N=2 case only; keep the board.h
 * knob and the code in sync (add per-pin counters if this ever needs >2). */
#if ENC_FILTER_SAMPLES != 2u
#error "encoder_scan implements the 2-sample persistence filter only"
#endif
static uint8_t EncoderValue = 1;
//extern struct pt_sem button_sem;
//extern uint8_t EncoderValue;
// uint8_t ButtonState=BUTTON_ADC;

//void inline button_change_state(void);

const int8_t EncState[] PROGMEM = {
	0, 1, -1, 0,
	-1, 0, 0, 1,
	1, 0, 0, -1,
	0, -1, 1, 0
};

/*void inline button_change_state(void)
{
	if ((ButtonState==BUTTON_ON)||(ButtonState==BUTTON_LONG_ON)) ButtonState=BUTTON_OFF;
	else ButtonState=BUTTON_ON;
}
*/
uint8_t encoder_scan(void) {
	/* Per-pin persistence filter (task 42). encoder_scan runs from the
	 * superloop, measured ~0.9 kHz on the 2 MHz ATmega8 (the 1 kHz control
	 * tick dominates a pass), so one sample is ~1.1 ms: the requested
	 * 1-2 ms filter is 2 samples, not 8-16. Each pin needs the same raw
	 * level on ENC_FILTER_SAMPLES consecutive scans before the bit is
	 * handed to the Gray decoder. A 0.1-1 ms contact glitch therefore
	 * never reaches prevLevel; the cost is ~1.1 ms of extra edge latency,
	 * which lowers the verified ceiling from 125 to ~100 detents/s (a
	 * 2 ms phase still yields at least one confirmed sample - see the
	 * scenario_encoder_direction fast case).
	 * 4-bit history quadrature decoder (classic quarter-step table).
	 * Index = (previous A/B level << 2) | current level, bit0 = B (PB3),
	 * bit1 = A (PB4); see EncPoll.h. The old level-only table counted a
	 * held level and, sampled at 100 Hz, summed +1/-1/0 over a real
	 * 4-phase detent -> net zero: a valid forward click moved nothing.
	 * Now every valid edge adds +/-1 quarter step and a full cycle
	 * (0->1->3->2->0) publishes exactly one count, while a second phase
	 * later reversed removes its quarter again. Double transitions
	 * (e.g. 00->11) and unchanged levels map to 0, so contact bounce is
	 * rejected as long as it does not cross the same edge repeatedly.
	 * No millisecond rate limit: an edge detector must not miss edges;
	 * the superloop polls far faster than a hand turns. */
	static uint8_t prevLevel;
	static int8_t quarter;
	static uint8_t stableLevel;
	static uint8_t rawPrev;
	const uint8_t raw = (uint8_t)((PIN(ENCPOLL_PORT) &
				       ((1 << ENCPOLL_A_PIN) | (1 << ENCPOLL_B_PIN))) >>
				      3);

	/* N=2 per-pin persistence: a bit is accepted only when the last two raw
	 * samples agree; a bit that just changed keeps its old stable value.
	 * Identical to two per-pin "consecutive equal samples" counters, but
	 * two bytes instead of four. */
	const uint8_t agree = (uint8_t)(~(raw ^ rawPrev) & 3u);
	stableLevel = (uint8_t)((stableLevel & (uint8_t)~agree) | (raw & agree));
	rawPrev = raw;

	const int8_t delta = (int8_t)pgm_read_byte(&(EncState[(prevLevel << 2) | stableLevel]));

	prevLevel = stableLevel;
	if (delta) {
		quarter = (int8_t)(quarter + delta);
		if (quarter >= 4) {
			quarter = (int8_t)(quarter - 4);
			if (EncoderValue < 254) EncoderValue++;
		} else if (quarter <= -4) {
			quarter = (int8_t)(quarter + 4);
			if (EncoderValue > 1) EncoderValue--;
		}
	}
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
