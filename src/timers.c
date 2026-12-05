#include "board.h"
/* Millisecond counter, +1 per Timer0 overflow (~1 kHz) -> wraps after
 * ~49.7 days. WRAP-SAFE RULE: never compare st_millis() against an absolute
 * value; only unsigned differences "(uint32_t)(now - before)" are correct.
 * Kept file-static on purpose; the sim harness locates it by ELF symbol
 * (output/main.elf symtab) and rewinds it to test the overflow. */
volatile static uint32_t st_timer0_millis;
volatile static uint8_t st_controlTick;

/* Timer0 overflow at ~1 kHz (clk/8, TCNT0 preload 6). One call per tick:
 * the 7-segment multiplexer advances one digit, st_millis() advances 1 ms and
 * the control tick flag is raised for the main loop. ISR work is kept short
 * (no delays, no loops over channels). */
ISR(TIMER0_OVF_vect) {
	TCNT0 = ST_CTC_HANDMADE; /* first: keep the ~1 kHz period tight */
	seg_isr();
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
