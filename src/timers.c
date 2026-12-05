/**
 * @file  timers.c
 * @brief Системный тик 1 кГц: миллисекунды, control-тик и ШИМ вентилятора
 *
 * Timer0 переполняется каждые ~1 мс (clk/8, предзагрузка TCNT0). В этом же
 * прерывании продвигается разряд индикатора и фаза программного ШИМ
 * вентилятора, поэтому отдельного таймера для них нет.
 */
#include "board.h"
/*
 * Счётчик миллисекунд: +1 за переполнение Timer0 (~1 кГц), переполняется
 * через ~49.7 сут. ПРАВИЛО ПЕРЕПОЛНЕНИЯ: сравнивать st_millis() с
 * абсолютным значением нельзя, корректна только беззнаковая разность
 * "(uint32_t)(now - before)".
 * Счётчик намеренно file-static: интеграционный тест находит его по
 * символу ELF (output/main.elf) и перематывает, чтобы проверить overflow.
 */
volatile static uint32_t st_timer0_millis; /**< Миллисекунды с запуска (переполнение через ~49.7 сут). */
volatile static uint8_t st_controlTick; /**< Флаг «пора выполнить control-такт», поднимает ISR. */
/* ШИМ вентилятора: 32 фазы того же тика 1 мс -> ~31 Гц.
 * fanDuty пишет fan_control() из главного цикла, ISR только читает. */
volatile uint8_t fanDuty; /**< Скважность вентилятора, 0..FAN_PWM_STEPS. */
static uint8_t st_fanPwmPhase; /**< Текущая фаза ШИМ вентилятора, 0..31. */

/**
 * @brief Прерывание переполнения Timer0 (~1 кГц)
 *
 * За тик: перезагрузка TCNT0 (держит период), шаг мультиплексора, фаза
 * ШИМ вентилятора, инкремент st_millis() и взвод control-тика. Работа ISR
 * держится короткой — без задержек и циклов по каналам.
 */
ISR(TIMER0_OVF_vect) {
	TCNT0 = ST_CTC_HANDMADE; /* первым делом: держим период ~1 кГц */
	seg_isr();
	/* ШИМ вентилятора после seg_isr(): PORTC меняется read-modify-write с
	 * FAN_PWM_MASK, поэтому записанные выше сегменты PC4/PC5 и входы АЦП
	 * PC0..PC2 сохраняются. */
	st_fanPwmPhase = (uint8_t)((st_fanPwmPhase + 1) & (FAN_PWM_STEPS - 1));
	/* Без ветвления phase<duty: (phase-duty) отрицательно ровно при
	 * phase<duty; его бит 7 через >>4 попадает в FAN_PWM_MASK (значения
	 * остаются <=31 либо заворачиваются в 224..255, поэтому бит 3 после
	 * >>4 — знак). */
	PORTC = (uint8_t)((PORTC & (uint8_t)~FAN_PWM_MASK) |
			  ((uint8_t)((uint8_t)(st_fanPwmPhase - fanDuty) >> 4) &
			   FAN_PWM_MASK));
	st_timer0_millis++;
	st_controlTick = 1;
}
/**
 * @brief Текущее значение счётчика миллисекунд
 *
 * Безопасно к переполнению только при использовании беззнаковой разности
 * (now - before) у вызывающего.
 *
 * @return миллисекунды с момента запуска
 */
uint32_t st_millis(void) {
	uint32_t m;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		m = st_timer0_millis;
	}
	return m;
}
/**
 * @brief Забрать control-тик (test-and-clear)
 *
 * Флаг поднимает только ISR Timer0, сбрасывает только этот вызов — тик не
 * теряется.
 *
 * @return 1, если с последнего вызова прошёл хотя бы один тик
 */
uint8_t st_tick(void) {
	uint8_t tick;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		tick = st_controlTick;
		st_controlTick = 0;
	}
	return tick;
}
/**
 * @brief Проверить control-тик, не сбрасывая флаг
 *
 * Вызывается с уже запрещёнными прерываниями из анти-гоночного блока сна
 * (src/main.c).
 *
 * @return 1, если тик ожидает обработки
 */
uint8_t st_tick_pending(void) {
	return st_controlTick;
}
