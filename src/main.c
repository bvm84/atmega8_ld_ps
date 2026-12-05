#include "board.h"
#include "eeprom_cfg.h"
#include "uart.h"
#include "cli.h"
#include <avr/sleep.h>
#include <avr/interrupt.h>
extern uint8_t SCR_D[SCR_SIZE];
static struct PID_DATA pidData; //структура ПИД
static struct PID_DATA pidTec; //ПИД петли TEC (пельтье), свои коэффициенты
static struct PID_DATA pidFan; //ПИД вентилятора (задача 41), NTC1, PC3 ШИМ
/* Task 36: both loops take their gains from the loaded g_cfg (EEPROM v3),
 * never from the static board.h constants. Called after every CLI gain
 * change too: pid_Init() also recomputes maxError/maxSumError and resets the
 * integrator, which is the right behaviour when the tuning changes. */
void PidApply(void) {
	pid_Init(g_cfg.ldP, g_cfg.ldI, g_cfg.ldD, &pidData);
	pid_Init(g_cfg.tecP, g_cfg.tecI, g_cfg.tecD, &pidTec);
}
/* Не static: CLI (src/cli.c) читает уставку/лимиты и пишет setLdI/maxLd*. */
device_cb deviceCb = {
	.deviceState = CONTROL_LD_CURRENT,
	.setLdI = 1u,
	.currentLdI = 0,
	.currentLdV = 0,
	.maxLdI = LD_MAX_CURRENT_MA,
	.maxLdV = LD_MAX_VOLTAGE_MV
};
/* Что сейчас реально выведено на индикатор (SCR_D обновляется только по
 * изменению: мультиплекс держит кадр из прерывания). */
static uint16_t shownValue;
static uint8_t shownValid;
/* Софт-старт: текущая цель ПИД. Стартует с 0 и каждый контроль-тик (точнее,
 * раз в LD_SETPOINT_RAMP_TICK_DIV тиков) подтягивается к deviceCb.setLdI,
 * поэтому ШИМ не прыгает на всю ступень энкодера. */
static uint16_t rampedSetLdI;
static uint8_t rampTickCount;
/* Режим редактирования (задача 29): 0 = ток ЛД, 1 = температура TEC.
 * Намеренно НЕ сохраняется в EEPROM: при каждом включении старт в LD (0)
 * — так зафиксировано в задаче 29 (экономия байт и предсказуемый boot).
 * LONG-нажатие в CONTROL переключает, SHORT игнорируется; в ошибках и
 * редакторах переключение недоступно. */
static uint8_t editMode;
/* TEC-уставка со своим slew (2 C/с, TEC_SETPOINT_RAMP_*): PID видит
 * rampedTecSetpoint, энкодер пишет цель g_cfg.tecSetpoint. */
static int16_t rampedTecSetpoint;
static uint16_t tecRampTickCount;
/* Положение энкодера на прошлом шаге правки TEC (правка относительная:
 * delta прибавляется к g_cfg.tecSetpoint, абсолютная шкала — только для ЛД). */
static uint8_t tecLastEnc;
/* Неблокирующие SET_MAX_*: момент входа (timeout) и база для энкодера. */
static uint32_t stateEnteredMs;
static uint8_t maxEditBaseEnc;
static uint16_t maxEditBaseVal;
/* Последнее применённое положение энкодера: setLdI переписывается только
 * при движении ручки, иначе уставка, заданная по UART (команда S), жила бы
 * один тик. Энкодер остаётся "последним писателем". Стартовая позиция
 * EncoderValue = 1: без синхронизации первый тик принял бы её за +1 клик
 * (и уставка стала бы равна encStepMa вместо 1 мА). */
static uint8_t encValueApplied = 1;
/* NTC1, целочисленная конверсия (TEC_C в board.h), обновляется каждый тик.
 * Не static: CLI (задача 30) показывает текущую температуру в отчёте R. */
int16_t tecTempC;
/* До первого усреднённого пакета АЦП adcTecTemp == 0: это не отказ датчика,
 * просто ещё нет измерения, поэтому Etn разрешён только после первого пакета. */
static uint8_t tecSampleSeen;
/* Последний усреднённый пакет АЦП: NTC1 обновляется только при приходе
 * пакета (adc_poll), поэтому и температура/годность считаются там же, а не
 * каждый 1 мс тик на неизменных counts (иначе 32-битное деление TEC_C
 * сжигало ~25 % тактов и не оставляло окна для сна, задача 46). */
static uint8_t ntcOkLast;
/* Петля TEC: счётчик прореживания (PID на 10 Гц) и признак исправного NTC1
 * на прошлом тике — фронт 0->1 сбрасывает интегратор (анти-windup). */
static uint8_t tecPidDiv;
static uint8_t tecSensorOk;
/* Вентилятор (задача 41): прореживание PID до 10 Гц. */
static uint8_t fanPidDiv;

/* Task 46: is there work a sleeping CPU would otherwise postpone? Checked
 * under cli() right before sleep_cpu(), so an event raised between the
 * polling pass above and the sleep instruction is not lost. All three flags
 * are 8-bit (atomic reads on AVR); the tick peek does not clear the flag.
 * No ADC/UART accessors existed before: adcReady and the UART ring are
 * file-static, so the flags are exported through tiny peeks.
 * NOTE on the motivation: this is NOT about consumption (the MCU is <0.1 %
 * of the system). Sleep stops the CPU so the main loop's digital noise
 * (instruction fetch, LED multiplex is in the ISR) is absent while the
 * precision shunt ADC converts. */
static uint8_t work_pending(void) {
	return (uint8_t)(st_tick_pending() || adc_pending() || UartRxPending());
}
/* Editor/EEPROM clamp: never 0 (a 0 limit would trip forever) and never
 * above the physical range (a stale huge value must not disable the
 * interlock). */
static uint16_t clamp_limit(uint16_t p_value, uint16_t p_max) {
	if (p_value < 1u) return 1u;
	if (p_value > p_max) return p_max;
	return p_value;
}

void display_out(uint16_t value) {
	uint8_t tmp[SCR_SIZE];

	utoa_fast_div((uint32_t)value, (char *)tmp);
	/* Ведущие нули не светятся: пустой глиф до первой значащей цифры.
	 * 0 -> "  0" (последний разряд виден), 25 -> " 25". */
	if (tmp[0] == 0) {
		tmp[0] = DISP_GLYPH_BLANK;
		if (tmp[1] == 0) tmp[1] = DISP_GLYPH_BLANK;
	}
	/* Мультиплекс читает SCR_D из ISR: меняем кадр целиком, без разрывов. */
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		for (uint8_t i = 0; i < SCR_SIZE; i++) SCR_D[i] = tmp[i];
	}
	shownValue = value;
	shownValid = 1;
}
void display(void) {
	/* Индикация следует рампе: пользователь видит текущую цель ПИД, а не
	 * мгновенное положение энкодера (как у реального CC-драйвера).
	 * В режиме TEC (editMode=1) — целевая температура в °C (целые). */
	display_out(editMode ? g_cfg.tecSetpoint : rampedSetLdI);
}
/* Ошибки показывают мнемонику (Eoc/Evo/Eop) в обход utoa. */
static void display_error(uint8_t state) {
	display_error_code(state);
	shownValid = 1;
	shownValue = 0xFFFFu; /* не число: следующий CONTROL обязан перерисовать */
}
/* Наивный slew-rate: движемся к уставке энкодера с ограниченной скоростью.
 * Границы — сама уставка (setLdI уже заклемплен 1..LD_ENC_MAX_MA). */
static void ramp_setpoint(void) {
	if (++rampTickCount < LD_SETPOINT_RAMP_TICK_DIV) return;
	rampTickCount = 0;
	if (rampedSetLdI < deviceCb.setLdI) {
		rampedSetLdI = (uint16_t)(rampedSetLdI + LD_SETPOINT_RAMP_MA_PER_TICK);
		if (rampedSetLdI > deviceCb.setLdI) rampedSetLdI = deviceCb.setLdI;
	} else if (rampedSetLdI > deviceCb.setLdI) {
		rampedSetLdI = (uint16_t)(rampedSetLdI - LD_SETPOINT_RAMP_MA_PER_TICK);
		if (rampedSetLdI < deviceCb.setLdI) rampedSetLdI = deviceCb.setLdI;
	}
}
/* TEC-уставка: 1 C / 500 тиков = 2 C/с. Цель — g_cfg.tecSetpoint (правится
 * энкодером в режиме TEC или CLI в задаче 30); PID получает rampedTecSetpoint. */
static void ramp_tec_setpoint(void) {
	if (++tecRampTickCount < TEC_SETPOINT_RAMP_TICK_DIV) return;
	tecRampTickCount = 0;
	if (rampedTecSetpoint < (int16_t)g_cfg.tecSetpoint) {
		rampedTecSetpoint = (int16_t)(rampedTecSetpoint + TEC_SETPOINT_RAMP_C_PER_TICK);
		if (rampedTecSetpoint > (int16_t)g_cfg.tecSetpoint)
			rampedTecSetpoint = (int16_t)g_cfg.tecSetpoint;
	} else if (rampedTecSetpoint > (int16_t)g_cfg.tecSetpoint) {
		rampedTecSetpoint = (int16_t)(rampedTecSetpoint - TEC_SETPOINT_RAMP_C_PER_TICK);
		if (rampedTecSetpoint < (int16_t)g_cfg.tecSetpoint)
			rampedTecSetpoint = (int16_t)g_cfg.tecSetpoint;
	}
}
/* dp (PB0) — индикатор режима: горит только в режиме TEC. PB0 — выход и
 * не трогается мультиплексом (seg_isr маскирует PB6/PB7), поэтому достаточно
 * PORTB-latch. ATOMIC: ISR тоже read-modify-write-ит PORTB (катоды/ШИМ). */
static void dp_set(uint8_t p_on) {
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		if (p_on)
			SB(PORTB, PB0);
		else
			CB(PORTB, PB0);
	}
}
/* LONG в CONTROL: LD <-> TEC. При возврате в LD абсолютная шкала энкодера
 * снова привязывается к текущей уставке тока (encoder_set), поэтому ни
 * уставка ЛД, ни показания не прыгают. */
static void toggle_edit_mode(uint8_t p_enc) {
	if (editMode == 0) {
		editMode = 1;
		tecLastEnc = p_enc;
		dp_set(1);
	} else {
		editMode = 0;
		encoder_set((uint8_t)deviceCb.setLdI);
		/* Позиция энкодера — uint8 (1..254), уставка может быть до 999:
		 * фиксируем фактическое (заклемпленное) положение, иначе CONTROL
		 * примет разницу за шаг тока (задача 44, дельта-правка). */
		encValueApplied = (uint8_t)(deviceCb.setLdI > 254u ? 254u
								   : deviceCb.setLdI);
		dp_set(0);
	}
	shownValid = 0; /* перерисовать кадр под новый режим */
}
/* CLI O (задача 30): тот же LONG-toggle, без дублирования логики. */
void EditModeToggle(void) {
	toggle_edit_mode(encoder_scan());
}
void pwm_output(uint8_t duty) {
	OCR1AH = 0;
	OCR1AL = duty;
}
/* TEC PWM (PB2/OC1B). «TEC выкл» снимает COM1B, а не пишет OCR1B=0: при
 * включённом COM1B нулевой OCR1B всё равно даёт datasheet-спайки ~0.4%
 * (заметка BACKLOG задачи 22). Без COM1B пин следует за PORTB-latch (0). */
static void tec_pwm(uint8_t duty) {
	if ((uint16_t)duty > g_cfg.tecMaxDuty)
		duty = (uint8_t)g_cfg.tecMaxDuty;
	if (duty == 0) {
		if (VB(TCCR1A, COM1B1) || VB(PORTB, PB2)) {
			CB(TCCR1A, COM1B1);
			/* The latch itself is forced to 0 (atomically: the segment
			 * ISR read-modify-writes PORTB for the CA2/CA3 cathodes). */
			ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
				CB(PORTB, PB2);
			}
		}
		OCR1BH = 0;
		OCR1BL = 0;
	} else {
		SB(TCCR1A, COM1B1);
		OCR1BH = 0;
		OCR1BL = duty;
	}
}
/* Петля TEC работает независимо от автомата ЛД: при ошибках ЛД ток нулевой,
 * но охлаждение должно жить (правильная семантика для лазера). Останавливает
 * её только отказ датчика NTC1 (Etn) — без измерения температуры PID не
 * запускается. Уставка — g_cfg.tecSetpoint через свой slew (задача 29),
 * кламп duty — g_cfg.tecMaxDuty. */
static void tec_control(uint8_t ntcOk) {
	if (!tecSampleSeen) return; /* ещё нет ни одного усреднённого пакета АЦП */
	if (!ntcOk) {
		tec_pwm(0);
		tecSensorOk = 0;
		return;
	}
	if (!tecSensorOk) { /* датчик вернулся: интегратор от прошлой жизни невалиден */
		pid_Reset_Integrator(&pidTec);
		tecPidDiv = TEC_PID_TICK_DIV; /* посчитать PID на ближайшем тике */
		tecSensorOk = 1;
	}
	if (++tecPidDiv < TEC_PID_TICK_DIV) return;
	tecPidDiv = 0;
	const int16_t setpoint = rampedTecSetpoint;
	const int16_t dutyMax = (int16_t)g_cfg.tecMaxDuty;
	/* Integral separation: вдали от уставки работает только P, иначе
	 * медленная тепловая петля накопит интеграл на подходе. */
	const int16_t err = (int16_t)(tecTempC - setpoint);
	if (err > TEC_INTEGRAL_BAND_C || err < -TEC_INTEGRAL_BAND_C)
		pid_Reset_Integrator(&pidTec);
	const int32_t sumBefore = pidTec.sumError;
	/* AVR221 считает (setpoint - processValue): при перегреве выход
	 * отрицательный, охлаждению нужен положительный duty — инвертируем. */
	const int16_t out = pid_Controller(setpoint, tecTempC, &pidTec);
	int16_t duty;
	if (out > 0) { /* ниже уставки: TEC выключен, интегратор не растим */
		duty = 0;
		pidTec.sumError = sumBefore;
	} else if (out < -dutyMax) { /* упёрлись в ограничение драйвера */
		duty = dutyMax;
		pidTec.sumError = sumBefore;
	} else {
		duty = (int16_t)(-out);
	}
	tec_pwm((uint8_t)duty);
}
/* Вентилятор (задача 41): третий PID на NTC1, выход — ШИМ PC3 (32 шага,
 * fanDuty/32). Контур живёт вне автомата ЛД (как TEC), кроме отказа NTC1.
 * Ошибка инвертирована (setpoint=T, process=setpoint): жарко -> положительный
 * выход -> больше duty. Гистерезис 1.5 C: ниже полосы вентилятор обесточен
 * (интегратор сброшен), внутри полосы PID не ниже полки fanMinDuty — так у
 * границы нет 1-тактового мигания. Рекомендация: fanSetpoint > tecSetpoint. */
static void fan_control(uint8_t ntcOk) {
	if (!ntcOk) { /* нет датчика/ещё нет пакета АЦП: вентилятор обесточен */
		fanDuty = 0;
		pid_Reset_Integrator(&pidFan);
		return;
	}
	if (++fanPidDiv < FAN_PID_TICK_DIV) return;
	fanPidDiv = 0;
	const int16_t setpoint = (int16_t)g_cfg.fanSetpoint;
	/* Гистерезис 1.5 C на целом датчике: T < setpoint-1.5 <=> T <= setpoint-2
	 * <=> T < setpoint-1 (для 30 C выключение ниже 28.5, т.е. при T<=28). */
	if (tecTempC < (int16_t)(setpoint - FAN_HYSTERESIS_C)) {
		fanDuty = 0;
		pid_Reset_Integrator(&pidFan);
		return;
	}
	/* percent -> 32 шага: pct*41/128 (= 0.3203*pct, без деления; 35 % -> 11,
	 * 20 % -> 6, 80 % -> 25). Полка в шагах, шкала совпадает с fanDuty. */
	const uint8_t minDuty =
		(uint8_t)(((uint16_t)g_cfg.fanMinDuty * 41u) >> 7);
	int16_t out = pid_Controller((int16_t)tecTempC, setpoint, &pidFan);
	if (out >= FAN_MAX_DUTY) { /* полка полного хода: интеграл сброшен */
		out = FAN_MAX_DUTY;
		pid_Reset_Integrator(&pidFan);
	}
	if (out < (int16_t)minDuty) out = (int16_t)minDuty;
	fanDuty = (uint8_t)out;
}
static void enter_state(uint8_t state) {
	deviceCb.deviceState = state;
	stateEnteredMs = st_millis();
	shownValid = 0; /* заставить главный цикл перерисовать кадр */
}
static void enter_set_max(uint8_t state) {
	enter_state(state);
	maxEditBaseEnc = encoder_scan(); /* текущее положение энкодера = база */
	maxEditBaseVal = (state == SET_MAX_CURENT) ? deviceCb.maxLdI : deviceCb.maxLdV;
}
/* Выход из любой ошибки — только плавный старт: рампа начинается с 0, чтобы
 * P-контроллер не вбросил полную ступень ШИМ в лазерный диод. Это осознанно
 * меняет поведение всех ошибок и закрывает BACKLOG «re-ramp on enable». */
static void enter_control_from_fault(void) {
	rampedSetLdI = 0;
	rampTickCount = 0;
	/* An abnormal boot leaves OC1A detached (safe boot); a deliberate
	 * acknowledgement re-attaches it while OCR1A is still 0. */
	SB(TCCR1A, COM1A1);
	enter_state(CONTROL_LD_CURRENT);
}
/* Правка лимита энкодером относительно момента входа; без блокировок. */
static void apply_set_max(uint8_t state, uint8_t enc) {
	int16_t delta = (int16_t)((int16_t)enc - (int16_t)maxEditBaseEnc);
	int32_t value = (int32_t)maxEditBaseVal + (int32_t)delta;

	if (value < 1) value = 1;
	/* Clamp per physical unit: mA for current, mV for voltage. A single
	 * 1023 clamp used to cut a 2500 mV voltage limit down to 1023 mV. */
	if (state == SET_MAX_CURENT) {
		if (value > (int32_t)LD_MAX_CURRENT_LIMIT_MA) value = (int32_t)LD_MAX_CURRENT_LIMIT_MA;
		deviceCb.maxLdI = (uint16_t)value;
	} else {
		if (value > (int32_t)LD_MAX_VOLTAGE_LIMIT_MV) value = (int32_t)LD_MAX_VOLTAGE_LIMIT_MV;
		deviceCb.maxLdV = (uint16_t)value;
	}
	display_out((uint16_t)value);
}
int main(void) {
	uint8_t encValue = 1;
	uint8_t btnEvent = BUTTON_NO_PRESS;
	adc_cb adcCurrentValues = { 0, 0, 0, 0 };
	//initiate ports
	DDRD = 0xFC; //PD2..PD6 сегменты + PD7 CA1; PD0/PD1 = UART (входы, без pull-up)
	DDRB = 0b11000111;
	SB(DDRB, PB2); /* PB2 = OC1B (TEC PWM): выход, как и было в DDRB=0b11000111 */
	//PB0 - dp (7-seg ), PB1 - PWM LD (OC1A), PB2 - TEC PWM (OC1B), PB3 - MOSI(Enc_left), PB4 - MISO (Enc_rigth), PB5 - SCK(Enc_but), PB6 - CA2, PB7 - CA3
	DDRC = 0b11111000; //PC4/PC5 = сегменты d,e; PC3 = Fan PWM (бывш. NTC2); PC0-PC2 - ADC входы
	//PA0 - CUR_MON, PA1 - V_MON, PA2 - NTC1, PA3 - NTC2 (свободен), PA4 - DS_IN_A/LD_PWM_OUT_A, PA5 - DS_IN_B/LD_PWM_OUT_B
	//AREF - 5v, or internal 2.56V
	PORTD = 0; // Ставим нули на семисегментнике; PD0/PD1 без pull-up
	PORTB = 0b00111000; // Ставим нули на семисегментнике
	PORTC = 0;

	/* WDT-гигиена и классификация ресета: прочитать и сбросить MCUCSR до
	 * разрешения собаки. После WDT-ресета флаг WDRF остаётся взведённым, а
	 * сам WDT перезапускается на минимальном интервале (~16 мс); если не
	 * сбросить флаг, следующее срабатывание происходит раньше, чем старт
	 * завершится — boot-loop. WDRF/BORF также означают аномальный ресет:
	 * лазер не включаем до подтверждения кнопкой. */
	uint8_t abnormalBoot = 0;
	{
		const uint8_t mcusr = MCUCSR;
		MCUCSR = 0;
		/* WDRF = bit 3 (watchdog), BORF = bit 2 (brown-out). PORF/EXTRF
		 * (power-on / external) are normal boots and keep the old path. */
		if (mcusr & (B(3) | B(2))) abnormalBoot = 1;
	}
	if (abnormalBoot) {
		pwm_output(0); /* ЛД-ток запрещён немедленно */
		deviceCb.deviceState = ABNORMAL_BOOT_ERROR;
	}

	/* Restore persisted limits; a bad magic/CRC (erased/first boot) falls
	 * back to the board.h defaults. Clamp even a valid record, so garbage
	 * that happens to pass the CRC cannot switch the interlocks off. */
	CfgLoad();
	deviceCb.maxLdI = clamp_limit(g_cfg.maxLdI, LD_MAX_CURRENT_LIMIT_MA);
	deviceCb.maxLdV = clamp_limit(g_cfg.maxLdV, LD_MAX_VOLTAGE_LIMIT_MV);
	/* TEC PID стартует прямо с конфигурированной уставки (без рампы от 0:
	 * охлаждать надо сразу), дальше slew ведёт rampedTecSetpoint. */
	rampedTecSetpoint = (int16_t)g_cfg.tecSetpoint;

	/* Timer0: overflow, clk/8, TCNT0 preload 6 -> ~1 kHz. Один разряд
	 * индикатора за тик (полный кадр ~3 мс), st_millis и control-тик — с
	 * того же тика. */
	TCCR0 = _BV(CS01);
	TCNT0 = ST_CTC_HANDMADE;
	SB(TIMSK, TOIE0); // Enable timer0 overflow interrupt

	TCCR1A = abnormalBoot ? 0b00000001 : 0b10000001; /* OC1A LD PWM (COM1A1) only on a normal boot; WGM10=1, 8 бит. COM1B1 включается только внутри tec_pwm при duty>0 */
	TCCR1B = 0b00001001; //clocked from CLK=8MHZ WGM12=1
	OCR1AH = 0;
	OCR1AL = abnormalBoot ? 0 : 127; /* abnormal: ЛД выключен до кнопки */
	OCR1BH = 0;
	OCR1BL = 0; /* TEC off: COM1B снят, PB2 держится PORTB-latch=0 (без спайков) */
	TCNT1 = 0;
	/* OCIE1A не нужен: ШИМ OC1A идёт от COM1A без ISR (иначе пустой ISR жёг ~25% CPU). */
	TIMSK |= _BV(TOIE0);

	adc_init(); //фоновая цепочка АЦП, ISR сам перезапускает преобразования
	/* Task 46: SM = 01 (ADC Noise Reduction) on ATmega8. The ADC chain is
	 * continuous (the ADC ISR re-arms ADSC), so a conversion is always in
	 * flight: sleep_cpu() is guaranteed to end on the next conversion
	 * complete (plus Timer0 1 kHz and RX, whichever comes first). The ADC
	 * noise canceler is active exactly while the core sleeps. */
	set_sleep_mode(SLEEP_MODE_ADC);
	PidApply(); //коэффициенты из g_cfg (EEPROM v3), board.h — только дефолты
	/* Вентилятор: коэффициенты фиксированы (board.h, tuning TBD), в EEPROM
	 * только уставка и полка. */
	pid_Init(FAN_P_FACTOR, FAN_I_FACTOR, FAN_D_FACTOR, &pidFan);
	UartInit(); //9600 8N1, RX-прерывание; после остальных init
	wdt_reset(); //сбрасываем собаку на всякий пожарный
	wdt_enable(WDTO_2S); //запускаем собаку с перидом 2с
	sei();

	stateEnteredMs = st_millis();
	shownValid = 0;

	/* Суперцикл без блокировок: забор готового усреднения АЦП, UART, и по
	 * тику 1 кГц — управление/интерлоки/состояния.
	 * Задача 46: между событиями ядро спит (ADC Noise Reduction) —
	 * ADC-ISR/Timer0/RX будят его.
	 * Энкодер и кнопка опрашиваются ровно раз в тик Timer0 (~1 мс), как
	 * старый суперцикл: agree-фильтр N=2 (src/EncPoll.c) рассчитан на
	 * такой период. Сэмпл на каждом пробуждении (несколько кГц) был бы
	 * вреден: он режет глитчи короче двух периодов, и механический
	 * дребезг 1-5 мс проходил бы в декодер. Сэмпл стоит в КОНЦЕ тика, а
	 * не сразу за ISR: момент выборки не привязан жёстко к фазе Timer0,
	 * поэтому дребезг контактов не может годами алиаситься в одну и ту же
	 * фазу 1 мс-сэмплера (иначе пара разных 0.15 мс всплесков читалась
	 * как устойчивый уровень). */
	while (1) {
		if (adc_poll(&adcCurrentValues)) {
			deviceCb.currentLdI = LD_MA(adcCurrentValues.adcLdI);
			deviceCb.currentLdV = LD_MV(adcCurrentValues.adcLdV);
			/* NTC1 -> градусы: только когда пришёл новый пакет (значение
			 * adcTecTemp между пакетами не меняется). ntcOk — сырые counts
			 * внутри исправного диапазона термистора. */
			const uint16_t ntcCounts = adcCurrentValues.adcTecTemp;
			ntcOkLast = (uint8_t)((ntcCounts >= NTC_CNT_MIN &&
					       ntcCounts <= NTC_CNT_MAX)
						      ? 1u
						      : 0u);
			tecTempC = TEC_C(ntcCounts);
			tecSampleSeen = 1; /* первый усреднённый пакет NTC получен */
		}

		/* UART-транспорт вычитывается всегда (буфер не переполняется). */
		if (UartPollLine()) CliPoll();

		if (!st_tick()) {
			/* Anti-race (avr-libc pattern): decision and sleep are atomic.
			 * An event that arrives after the pass above re-checks under
			 * cli() and aborts the sleep instead of waiting 1 ms for it. */
			cli();
			if (!work_pending()) {
				sleep_enable();
				sei();
				sleep_cpu();
				sleep_disable();
			} else {
				sei();
			}
			/* Fed on every wakeup (the ADC ISR wakes the core on every
			 * conversion): WDT 2 s has an enormous margin. */
			wdt_reset();
			continue;
		}

		const uint8_t event = btnEvent;
		btnEvent = BUTTON_NO_PRESS;

		/* NTC1 -> градусы обновлены в ветке adc_poll (см. выше); здесь
		 * используется последнее измерение. */
		const uint8_t ntcOk = ntcOkLast;

		switch (deviceCb.deviceState) {
			case CONTROL_LD_CURRENT: {
				/* LONG переключает режим правки LD <-> TEC; SHORT
				 * по-прежнему игнорируется. */
				if (event == BUTTON_LONG_PRESS) toggle_edit_mode(encValue);
				if (editMode == 0) {
					/* Задача 44: энкодер — относительная правка
					 * (позиция uint8 1..254), один клик =
					 * g_cfg.encStepMa мА, уставка 1..999
					 * (3-значный дисплей; maxLdI-лимит
					 * по-прежнему до 1023 мА). */
					if (encValue != encValueApplied) {
						const int16_t d =
							(int16_t)encValue -
							(int16_t)encValueApplied;
						int16_t s = (int16_t)deviceCb.setLdI +
							    (int16_t)(d * (int16_t)g_cfg.encStepMa);

						if (s < 1)
							s = 1;
						else if (s > (int16_t)LD_ENC_MAX_MA)
							s = (int16_t)LD_ENC_MAX_MA;
						deviceCb.setLdI = (uint16_t)s;
						encValueApplied = encValue;
					}
				} else if (encValue != encValueApplied) {
					/* TEC: относительная правка от g_cfg.tecSetpoint,
					 * кламп 5..60 (шкала энкодера абсолютная для ЛД
					 * и 1 клик = 1 C для температуры). */
					int16_t t = (int16_t)g_cfg.tecSetpoint +
						    ((int16_t)encValue - (int16_t)tecLastEnc);
					if (t < TEC_SETPOINT_LIMIT_MIN_C)
						t = TEC_SETPOINT_LIMIT_MIN_C;
					if (t > TEC_SETPOINT_LIMIT_MAX_C)
						t = TEC_SETPOINT_LIMIT_MAX_C;
					g_cfg.tecSetpoint = (uint16_t)t;
					tecLastEnc = encValue;
					encValueApplied = encValue;
				}
				ramp_setpoint(); // софт-старт: rampedSetLdI -> setLdI
				/* Interlocks in mA / mV (LD_MA / LD_MV).
				 * Фиксированный порядок приоритетов:
				 * OC -> OPEN -> OV -> EOT -> ETN. */
				if (deviceCb.currentLdI >= deviceCb.maxLdI) {
					pwm_output(0);
					enter_state(LD_OVERCURRENT_ERROR);
					break;
				}
				/* Обрыв ЛД: полное напряжение при ~0 токе. Порог ниже
				 * maxLdV, поэтому овернапряжение при рабочем токе ловится
				 * следующим интерлоком, а не этим. */
				if (deviceCb.currentLdV >= LD_OPEN_VOLTAGE_MV &&
				    deviceCb.currentLdI < LD_OPEN_CURRENT_MA) {
					pwm_output(0);
					enter_state(LD_OPEN_ERROR);
					break;
				}
				if (deviceCb.currentLdV >= deviceCb.maxLdV) {
					pwm_output(0);
					enter_state(LD_OVERVOLTAGE_ERROR);
					break;
				}
				/* Перегрев ЛД: NTC1 >= g_cfg.tecMaxTemp (дефолт 45 C,
				 * кламп 30..80 при загрузке). Значение температуры
				 * имеет смысл только при исправном датчике: при
				 * counts вне диапазона перегрева не объявляем, а
				 * уходим в Etn следующим интерлоком. */
				if (ntcOk && tecTempC >= (int16_t)g_cfg.tecMaxTemp) {
					pwm_output(0);
					enter_state(TEC_OVERTEMP_ERROR);
					break;
				}
				/* Отказ датчика NTC1: counts вне исправного диапазона
				 * (обрыв/КЗ) — температуру считать нельзя, ШИМ в 0. */
				if (!ntcOk && tecSampleSeen) {
					pwm_output(0);
					enter_state(TEC_SENSOR_ERROR);
					break;
				}
				int16_t pidOut = pid_Controller((int16_t)rampedSetLdI, (int16_t)deviceCb.currentLdI, &pidData);
				if (pidOut < 0) pidOut = 0;
				if (pidOut > 255) pidOut = 255;
				pwm_output((uint8_t)pidOut);
				/* Активная уставка на дисплее: мА (рампа) в LD,
				 * целые °C (цель) в TEC. */
				const uint16_t active = editMode ? g_cfg.tecSetpoint
								 : rampedSetLdI;
				if (!shownValid || shownValue != active) display();
				break;
			}
			case SET_MAX_CURENT: {
				apply_set_max(SET_MAX_CURENT, encValue);
				if ((event != BUTTON_NO_PRESS) ||
				    ((uint32_t)(st_millis() - stateEnteredMs) >= SET_MAX_TIMEOUT_MS)) {
					CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
					enter_control_from_fault(); //re-ramp: выходим из ошибки
				}
				break;
			}
			case SET_MAX_VOLTAGE: {
				apply_set_max(SET_MAX_VOLTAGE, encValue);
				if ((event != BUTTON_NO_PRESS) ||
				    ((uint32_t)(st_millis() - stateEnteredMs) >= SET_MAX_TIMEOUT_MS)) {
					CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
					enter_control_from_fault(); //re-ramp: выходим из ошибки
				}
				break;
			}
			case LD_OVERCURRENT_ERROR: {
				pwm_output(0);
				if (!shownValid) display_error(LD_OVERCURRENT_ERROR); /* Eoc */
				if (event != BUTTON_NO_PRESS) enter_set_max(SET_MAX_CURENT);
				break;
			}
			case LD_OVERVOLTAGE_ERROR: {
				pwm_output(0);
				if (!shownValid) display_error(LD_OVERVOLTAGE_ERROR); /* Evo */
				if (event != BUTTON_NO_PRESS) enter_set_max(SET_MAX_VOLTAGE);
				break;
			}
			case LD_OPEN_ERROR: {
				pwm_output(0);
				if (!shownValid) display_error(LD_OPEN_ERROR); /* Eop */
				if (event != BUTTON_NO_PRESS) enter_control_from_fault();
				break;
			}
			case TEC_SENSOR_ERROR: {
				pwm_output(0);
				if (!shownValid) display_error(TEC_SENSOR_ERROR); /* Etn */
				if (event != BUTTON_NO_PRESS) enter_control_from_fault();
				break;
			}
			case TEC_OVERTEMP_ERROR: {
				pwm_output(0);
				if (!shownValid) display_error(TEC_OVERTEMP_ERROR); /* Eot */
				if (event != BUTTON_NO_PRESS) enter_control_from_fault();
				break;
			}
			case ABNORMAL_BOOT_ERROR: {
				/* Любой ресет WDRF/BORF: ЛД запрещён, TEC-петля ниже живёт.
				 * Подтверждение кнопкой — re-ramp от 0 к прежней уставке. */
				pwm_output(0);
				if (!shownValid) display_error(ABNORMAL_BOOT_ERROR); /* E-- */
				if (event != BUTTON_NO_PRESS) enter_control_from_fault();
				break;
			}
			default: {
				enter_control_from_fault();
				break;
			}
		}
		/* Петля TEC — вне автомата ЛД (см. tec_control); свой slew уставки. */
		ramp_tec_setpoint();
		tec_control(ntcOk);
		fan_control(ntcOk);
		/* 1 kHz control tick: sample the knob/button once per tick at the
		 * same ~1 ms cadence as the old superloop (see the loop comment).
		 * At the end of the body the sample instant is not locked to the
		 * Timer0 ISR; the switch above uses the values from the previous
		 * tick (a 1 ms latency no input path can notice). */
		{
			const uint8_t btn = encoder_button();
			if (btn != BUTTON_NO_PRESS) btnEvent = btn;
			encValue = encoder_scan();
		}
		wdt_reset(); //переодически сбрасываем собаку чтобы не улетететь в ресет
	}
}
