#include "board.h"
/* Millisecond counter, +1 per Timer0 overflow (~1 kHz) -> wraps after
 * ~49.7 days. WRAP-SAFE RULE: never compare st_millis() against an absolute
 * value; only unsigned differences "(uint32_t)(now - before)" are correct.
 * Kept file-static on purpose; the sim harness locates it by ELF symbol
 * (output/main.elf symtab) and rewinds it to test the overflow. */
volatile static uint32_t st_timer0_millis;
volatile static uint8_t st_controlTick;
/* Fan software PWM (task 41): 32 phases of the same 1 ms tick -> ~31 Hz.
 * fanDuty is written by fan_control() in the main loop; the ISR only reads it. */
volatile uint8_t fanDuty;
static uint8_t st_fanPwmPhase;

/* Timer0 overflow at ~1 kHz (clk/8, TCNT0 preload 6). One call per tick:
 * the 7-segment multiplexer advances one digit, st_millis() advances 1 ms and
 * the control tick flag is raised for the main loop. ISR work is kept short
 * (no delays, no loops over channels). */
ISR(TIMER0_OVF_vect) {
	TCNT0 = ST_CTC_HANDMADE; /* first: keep the ~1 kHz period tight */
	seg_isr();
	/* Fan PWM after seg_isr(): PORTC is read-modify-written with FAN_PWM_MASK,
	 * so the segment bits PC4/PC5 written above and the ADC inputs PC0..PC2
	 * are preserved. */
	st_fanPwmPhase = (uint8_t)((st_fanPwmPhase + 1) & (FAN_PWM_STEPS - 1));
	/* Branchless phase<duty: (phase-duty) is negative exactly for phase<duty;
	 * its bit 7 then reaches FAN_PWM_MASK through >>4 (values stay <=31 or
	 * wrap to 224..255, so bit 3 of >>4 is the sign). */
	PORTC = (uint8_t)((PORTC & (uint8_t)~FAN_PWM_MASK) |
			  ((uint8_t)((uint8_t)(st_fanPwmPhase - fanDuty) >> 4) &
			   FAN_PWM_MASK));
	st_timer0_millis++;
	st_controlTick = 1;
}
/* Wrap-safe: callers must use only unsigned differences (now - before). */
uint32_t st_millis(void) {
	uint32_t m;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
	{
		m = st_timer0_millis;
	}
	return m;
}
/* Raised in the Timer0 ISR only, cleared here only: no lost tick. */
uint8_t st_tick(void) {
	uint8_t tick;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
	{
		tick = st_controlTick;
		st_controlTick = 0;
	}
	return tick;
}
/* Task 46: peek without clearing, called with interrupts already disabled by
 * the sleep anti-race block (src/main.c). */
uint8_t st_tick_pending(void) {
	return st_controlTick;
}
