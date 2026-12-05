/**
 * @file  main.c
 * @brief Автомат состояний драйвера ЛД: суперцикл, защиты, ПИД и сон
 *
 * Главный цикл событийный: между ADC-пакетом, control-тиком 1 кГц и
 * UART-байтами ядро спит в режиме ADC Noise Reduction (подавление
 * цифрового шума при прецизионном измерении). Вся срочная работа —
 * в прерываниях, главный цикл занимается автоматом состояний, защитами,
 * тремя петлями ПИД (ЛД, TEC, вентилятор) и индикацией.
 */
#include "board.h"
#include "eeprom_cfg.h"
#include "uart.h"
#include "cli.h"
#include <avr/sleep.h>
#include <avr/interrupt.h>
extern uint8_t g_scrD[SCR_SIZE];
static struct PID_DATA g_pidData; /**< Состояние ПИД петли тока ЛД. */
static struct PID_DATA g_pidTec; /**< Состояние ПИД петли TEC (Пельтье). */
static struct PID_DATA g_pidFan; /**< Состояние ПИД вентилятора (NTC1, ШИМ PC3). */
/**
 * @brief Пересчитать ПИД обеих регулируемых петель из g_cfg
 *
 * Обе петли берут коэффициенты из загруженной конфигурации (EEPROM), а не
 * из статических констант board.h. Вызывается и после каждой правки
 * коэффициентов через CLI: pid_Init() заодно пересчитывает
 * maxError/maxSumError и сбрасывает интегратор — верное поведение при
 * смене настройки.
 */
void PidApply(void) {
	pid_Init(g_cfg.ldP, g_cfg.ldI, g_cfg.ldD, &g_pidData);
	pid_Init(g_cfg.tecP, g_cfg.tecI, g_cfg.tecD, &g_pidTec);
}
/* Не static: CLI (src/cli.c) читает уставку/лимиты и пишет setLdI/maxLd*. */
/** Текущее состояние и уставки драйвера (общие с CLI). */
DeviceCb g_deviceCb = {
	.deviceState = CONTROL_LD_CURRENT,
	.setLdI = 1u,
	.currentLdI = 0,
	.currentLdV = 0,
	.maxLdI = LD_MAX_CURRENT_MA,
	.maxLdV = LD_MAX_VOLTAGE_MV
};
/* Что сейчас реально выведено на индикатор (g_scrD обновляется только по
 * изменению: мультиплекс держит кадр из прерывания). */
static uint16_t g_shownValue; /**< Число, которое сейчас на индикаторе. */
static uint8_t g_shownValid; /**< 1 — кадр действителен, перерисовка не нужна. */
/* Софт-старт: текущая цель ПИД. Стартует с 0 и каждый контроль-тик (точнее,
 * раз в LD_SETPOINT_RAMP_TICK_DIV тиков) подтягивается к g_deviceCb.setLdI,
 * поэтому ШИМ не прыгает на всю ступень энкодера. */
static uint16_t g_rampedSetLdI; /**< Текущая цель ПИД тока (после рампы), мА. */
static uint8_t g_rampTickCount; /**< Счётчик тиков до следующего шага рампы ЛД. */
/* Режим редактирования: 0 = ток ЛД, 1 = температура TEC.
 * Намеренно НЕ сохраняется в EEPROM: при каждом включении старт в ЛД (0) —
 * экономия байт и предсказуемая загрузка. Длинное нажатие в CONTROL
 * переключает, короткое игнорируется; в ошибках и редакторах переключение
 * недоступно. */
static uint8_t g_editMode; /**< 0 — правка тока ЛД, 1 — правка температуры TEC. */
/* TEC-уставка со своим slew (2 °C/с, TEC_SETPOINT_RAMP_*): ПИД видит
 * g_rampedTecSetpoint, энкодер пишет цель g_cfg.tecSetpoint. */
static int16_t g_rampedTecSetpoint; /**< Сглаженная уставка TEC для ПИД, °C. */
static uint16_t g_tecRampTickCount; /**< Счётчик тиков до следующего шага рампы TEC. */
/* Положение энкодера на прошлом шаге правки TEC (правка относительная:
 * delta прибавляется к g_cfg.tecSetpoint, абсолютная шкала — только для ЛД). */
static uint8_t g_tecLastEnc; /**< Позиция энкодера на прошлой правке TEC. */
/* Неблокирующие SET_MAX_*: момент входа (timeout) и база для энкодера. */
static uint32_t g_stateEnteredMs; /**< StMillis() входа в текущее состояние. */
static uint8_t g_maxEditBaseEnc; /**< Позиция энкодера на входе в редактор лимита. */
static uint16_t g_maxEditBaseVal; /**< Значение лимита на входе в редактор. */
/* Последнее применённое положение энкодера: setLdI переписывается только
 * при движении ручки, иначе уставка, заданная по UART (команда S), жила бы
 * один тик. Энкодер остаётся «последним писателем». Стартовая позиция
 * g_encoderValue = 1: без синхронизации первый тик принял бы её за +1 клик
 * (и уставка стала бы равна encStepMa вместо 1 мА). */
static uint8_t g_encValueApplied = 1; /**< Позиция энкодера, уже учтённая в уставке. */
/* NTC1, целочисленная конверсия (TEC_C в board.h), обновляется при приходе
 * пакета АЦП. Не static: CLI показывает текущую температуру в отчёте R. */
int16_t g_tecTempC; /**< Текущая температура NTC1, °C (может быть отрицательной). */
/* До первого усреднённого пакета АЦП adcTecTemp == 0: это не отказ датчика,
 * просто ещё нет измерения, поэтому Etn разрешён только после первого пакета. */
static uint8_t g_tecSampleSeen; /**< 1 — хотя бы один усреднённый пакет NTC получен. */
/* Последний усреднённый пакет АЦП: NTC1 обновляется только при приходе
 * пакета (AdcPoll), поэтому и температура/годность считаются там же, а не
 * каждый 1 мс тик на неизменных counts (иначе 32-битное деление TEC_C
 * сжигало ~25 % тактов и не оставляло окна для сна). */
static uint8_t g_ntcOkLast; /**< 1 — counts NTC1 в исправном диапазоне. */
/* Петля TEC: счётчик прореживания (ПИД на 10 Гц) и признак исправного NTC1
 * на прошлом тике — фронт 0->1 сбрасывает интегратор (анти-windup). */
static uint8_t g_tecPidDiv; /**< Счётчик прореживания ПИД TEC. */
static uint8_t g_tecSensorOk; /**< 1 — NTC1 был исправен на прошлой итерации. */
/* Вентилятор: прореживание ПИД до 10 Гц. */
static uint8_t g_fanPidDiv; /**< Счётчик прореживания ПИД вентилятора. */

/**
 * @brief Есть ли работа, которую спящее ядро иначе отложило бы
 *
 * Проверяется под cli() прямо перед sleep_cpu(), поэтому событие,
 * поднятое между проходом опроса и инструкцией сна, не теряется. Все три
 * флага 8-битные (на AVR читаются атомарно); проверка тика флаг не
 * сбрасывает. g_adcReady и кольцо UART — file-static, поэтому наружу отданы
 * крошечные «подглядыватели».
 *
 * О мотивации: дело НЕ в потреблении (MCU — <0.1 % системы). Сон
 * останавливает ядро, чтобы цифровой шум главного цикла (выборка команд;
 * мультиплекс индикатора — в прерывании) не мешал прецизионному АЦП
 * шунта.
 *
 * @return 1, если есть необработанное событие
 */
static uint8_t WorkPending(void) {
	return (uint8_t)(StTickPending() || AdcPending() || UartRxPending());
}
/**
 * @brief Ограничить лимит редактора/EEPROM
 *
 * Никогда не 0 (лимит 0 срабатывал бы вечно) и не выше физического
 * диапазона (устаревшее огромное значение не должно отключать защиту).
 *
 * @param p_value значение
 * @param p_max верхняя граница
 * @return значение в [1, p_max]
 */
static uint16_t ClampLimit(uint16_t p_value, uint16_t p_max) {
	if (p_value < 1u) return 1u;
	if (p_value > p_max) return p_max;
	return p_value;
}

/**
 * @brief Вывести число на индикатор
 *
 * Ведущие нули не светятся: пустой глиф до первой значащей цифры
 * (0 -> "  0", 25 -> " 25"). Кадр g_scrD меняется целиком под ATOMIC —
 * мультиплекс читает его из прерывания.
 *
 * @param value число для вывода
 */
void DisplayOut(uint16_t value) {
	uint8_t tmp[SCR_SIZE];

	DisplayUtoaFastDiv((uint32_t)value, (char *)tmp);
	/* Ведущие нули не светятся: пустой глиф до первой значащей цифры.
	 * 0 -> "  0" (последний разряд виден), 25 -> " 25". */
	if (tmp[0] == 0) {
		tmp[0] = DISP_GLYPH_BLANK;
		if (tmp[1] == 0) tmp[1] = DISP_GLYPH_BLANK;
	}
	/* Мультиплекс читает g_scrD из ISR: меняем кадр целиком, без разрывов. */
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		for (uint8_t i = 0; i < SCR_SIZE; i++) g_scrD[i] = tmp[i];
	}
	g_shownValue = value;
	g_shownValid = 1;
}
/**
 * @brief Показать активную уставку текущего режима
 *
 * Индикация следует рампе: пользователь видит текущую цель ПИД, а не
 * мгновенное положение энкодера (как у реального CC-драйвера). В режиме
 * TEC — целевая температура в °C (целые).
 */
void DisplayShow(void) {
	DisplayOut(g_editMode ? g_cfg.tecSetpoint : g_rampedSetLdI);
}
/**
 * @brief Показать мнемонику ошибки
 * @param state состояние автомата, задающее буквы Eoc/Evo/Eop/Etn/Eot/E--
 */
static void DisplayError(uint8_t state) {
	DisplayErrorCode(state);
	g_shownValid = 1;
	g_shownValue = 0xFFFFu; /* не число: следующий CONTROL обязан перерисовать */
}
/**
 * @brief Шаг софт-старта уставки тока ЛД
 *
 * Простой slew-rate: движение к уставке энкодера с ограниченной скоростью.
 * Границы — сама уставка (setLdI уже заклемплен 1..LD_ENC_MAX_MA).
 */
static void RampSetpoint(void) {
	if (++g_rampTickCount < LD_SETPOINT_RAMP_TICK_DIV) return;
	g_rampTickCount = 0;
	if (g_rampedSetLdI < g_deviceCb.setLdI) {
		g_rampedSetLdI = (uint16_t)(g_rampedSetLdI + LD_SETPOINT_RAMP_MA_PER_TICK);
		if (g_rampedSetLdI > g_deviceCb.setLdI) g_rampedSetLdI = g_deviceCb.setLdI;
	} else if (g_rampedSetLdI > g_deviceCb.setLdI) {
		g_rampedSetLdI = (uint16_t)(g_rampedSetLdI - LD_SETPOINT_RAMP_MA_PER_TICK);
		if (g_rampedSetLdI < g_deviceCb.setLdI) g_rampedSetLdI = g_deviceCb.setLdI;
	}
}
/**
 * @brief Шаг софт-старта уставки TEC
 *
 * 1 °C за 500 тиков = 2 °C/с. Цель — g_cfg.tecSetpoint (правится энкодером
 * в режиме TEC или через CLI); ПИД получает g_rampedTecSetpoint.
 */
static void RampTecSetpoint(void) {
	if (++g_tecRampTickCount < TEC_SETPOINT_RAMP_TICK_DIV) return;
	g_tecRampTickCount = 0;
	if (g_rampedTecSetpoint < (int16_t)g_cfg.tecSetpoint) {
		g_rampedTecSetpoint = (int16_t)(g_rampedTecSetpoint + TEC_SETPOINT_RAMP_C_PER_TICK);
		if (g_rampedTecSetpoint > (int16_t)g_cfg.tecSetpoint)
			g_rampedTecSetpoint = (int16_t)g_cfg.tecSetpoint;
	} else if (g_rampedTecSetpoint > (int16_t)g_cfg.tecSetpoint) {
		g_rampedTecSetpoint = (int16_t)(g_rampedTecSetpoint - TEC_SETPOINT_RAMP_C_PER_TICK);
		if (g_rampedTecSetpoint < (int16_t)g_cfg.tecSetpoint)
			g_rampedTecSetpoint = (int16_t)g_cfg.tecSetpoint;
	}
}
/**
 * @brief Включить/выключить точку индикатора режима TEC
 *
 * dp (PB0) горит только в режиме TEC. PB0 — выход и не трогается
 * мультиплексом (SegIsr маскирует PB6/PB7), поэтому достаточно
 * PORTB-latch. ATOMIC: прерывание тоже делает read-modify-write PORTB
 * (катоды/ШИМ).
 *
 * @param p_on 1 — точка горит
 */
static void DpSet(uint8_t p_on) {
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		if (p_on)
			SB(PORTB, PB0);
		else
			CB(PORTB, PB0);
	}
}
/**
 * @brief Переключить режим правки ЛД <-> TEC
 *
 * Длинное нажатие в CONTROL. При возврате в ЛД абсолютная шкала энкодера
 * снова привязывается к текущей уставке тока (EncoderSet), поэтому ни
 * уставка, ни показания не прыгают.
 *
 * @param p_enc текущая позиция энкодера
 */
static void ToggleEditMode(uint8_t p_enc) {
	if (g_editMode == 0) {
		g_editMode = 1;
		g_tecLastEnc = p_enc;
		DpSet(1);
	} else {
		g_editMode = 0;
		EncoderSet((uint8_t)g_deviceCb.setLdI);
		/* Позиция энкодера — uint8 (1..254), уставка может быть до 999:
		 * фиксируем фактическое (заклемпленное) положение, иначе CONTROL
		 * примет разницу за шаг тока (дельта-правка). */
		g_encValueApplied = (uint8_t)(g_deviceCb.setLdI > 254u ? 254u
								       : g_deviceCb.setLdI);
		DpSet(0);
	}
	g_shownValid = 0; /* перерисовать кадр под новый режим */
}
/**
 * @brief Переключить режим правки по команде CLI O
 *
 * Тот же toggle, что и длинное нажатие, без дублирования логики.
 */
void EditModeToggle(void) {
	ToggleEditMode(EncoderScan());
}
/**
 * @brief Задать скважность ШИМ тока ЛД (OC1A)
 * @param duty значение 0..255
 */
void PwmOutput(uint8_t duty) {
	OCR1AH = 0;
	OCR1AL = duty;
}
/**
 * @brief Задать скважность ШИМ TEC (PB2/OC1B)
 *
 * «TEC выкл» снимает COM1B, а не пишет OCR1B=0: при включённом COM1B
 * нулевой OCR1B всё равно даёт спайки ~0.4 % (по datasheet). Без COM1B
 * пин следует за PORTB-latch (0). Скважность клемпится g_cfg.tecMaxDuty.
 *
 * @param duty желаемая скважность 0..255
 */
static void TecPwm(uint8_t duty) {
	if ((uint16_t)duty > g_cfg.tecMaxDuty)
		duty = (uint8_t)g_cfg.tecMaxDuty;
	if (duty == 0) {
		if (VB(TCCR1A, COM1B1) || VB(PORTB, PB2)) {
			CB(TCCR1A, COM1B1);
			/* Сам latch тоже обнуляется (атомарно: ISR сегментов делает
			 * read-modify-write PORTB ради катодов CA2/CA3). */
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
/**
 * @brief Шаг петли TEC (Пельтье)
 *
 * Петля работает независимо от автомата ЛД: при ошибках ЛД ток нулевой, но
 * охлаждение должно жить (правильная семантика для лазера). Останавливает
 * её только отказ датчика NTC1 (Etn) — без измерения температуры ПИД не
 * запускается. Уставка — g_cfg.tecSetpoint через свой slew, кламп
 * скважности — g_cfg.tecMaxDuty.
 *
 * @param ntcOk 1, если NTC1 исправен
 */
static void TecControl(uint8_t ntcOk) {
	if (!g_tecSampleSeen) return; /* ещё нет ни одного усреднённого пакета АЦП */
	if (!ntcOk) {
		TecPwm(0);
		g_tecSensorOk = 0;
		return;
	}
	if (!g_tecSensorOk) { /* датчик вернулся: интегратор от прошлой жизни невалиден */
		pid_Reset_Integrator(&g_pidTec);
		g_tecPidDiv = TEC_PID_TICK_DIV; /* посчитать PID на ближайшем тике */
		g_tecSensorOk = 1;
	}
	if (++g_tecPidDiv < TEC_PID_TICK_DIV) return;
	g_tecPidDiv = 0;
	const int16_t setpoint = g_rampedTecSetpoint;
	const int16_t dutyMax = (int16_t)g_cfg.tecMaxDuty;
	/* Интегральное разделение: вдали от уставки работает только P, иначе
	 * медленная тепловая петля накопит интеграл на подходе. */
	const int16_t err = (int16_t)(g_tecTempC - setpoint);
	if (err > TEC_INTEGRAL_BAND_C || err < -TEC_INTEGRAL_BAND_C)
		pid_Reset_Integrator(&g_pidTec);
	const int32_t sumBefore = g_pidTec.sumError;
	/* AVR221 считает (setpoint - processValue): при перегреве выход
	 * отрицательный, охлаждению нужен положительный duty — инвертируем. */
	const int16_t out = pid_Controller(setpoint, g_tecTempC, &g_pidTec);
	int16_t duty;
	if (out > 0) { /* ниже уставки: TEC выключен, интегратор не растим */
		duty = 0;
		g_pidTec.sumError = sumBefore;
	} else if (out < -dutyMax) { /* упёрлись в ограничение драйвера */
		duty = dutyMax;
		g_pidTec.sumError = sumBefore;
	} else {
		duty = (int16_t)(-out);
	}
	TecPwm((uint8_t)duty);
}
/**
 * @brief Шаг петли вентилятора
 *
 * Третий ПИД на NTC1, выход — ШИМ PC3 (32 шага, g_fanDuty/32). Контур живёт
 * вне автомата ЛД (как TEC), кроме отказа NTC1. Ошибка инвертирована
 * (setpoint = T, process = setpoint): жарко -> положительный выход ->
 * больше скважности. Гистерезис 1.5 °C: ниже полосы вентилятор обесточен
 * (интегратор сброшен), внутри полосы ПИД не ниже полки fanMinDuty — так у
 * границы нет 1-тактового мигания. Рекомендация: fanSetpoint > tecSetpoint.
 *
 * @param ntcOk 1, если NTC1 исправен
 */
static void FanControl(uint8_t ntcOk) {
	if (!ntcOk) { /* нет датчика/ещё нет пакета АЦП: вентилятор обесточен */
		g_fanDuty = 0;
		pid_Reset_Integrator(&g_pidFan);
		return;
	}
	if (++g_fanPidDiv < FAN_PID_TICK_DIV) return;
	g_fanPidDiv = 0;
	const int16_t setpoint = (int16_t)g_cfg.fanSetpoint;
	/* Гистерезис 1.5 °C на целом датчике: T < setpoint-1.5 <=> T <= setpoint-2
	 * <=> T < setpoint-1 (для 30 °C выключение ниже 28.5, т.е. при T<=28). */
	if (g_tecTempC < (int16_t)(setpoint - FAN_HYSTERESIS_C)) {
		g_fanDuty = 0;
		pid_Reset_Integrator(&g_pidFan);
		return;
	}
	/* percent -> 32 шага: pct*41/128 (= 0.3203*pct, без деления; 35 % -> 11,
	 * 20 % -> 6, 80 % -> 25). Полка в шагах, шкала совпадает с g_fanDuty. */
	const uint8_t minDuty =
		(uint8_t)(((uint16_t)g_cfg.fanMinDuty * 41u) >> 7);
	int16_t out = pid_Controller((int16_t)g_tecTempC, setpoint, &g_pidFan);
	if (out >= FAN_MAX_DUTY) { /* полка полного хода: интеграл сброшен */
		out = FAN_MAX_DUTY;
		pid_Reset_Integrator(&g_pidFan);
	}
	if (out < (int16_t)minDuty) out = (int16_t)minDuty;
	g_fanDuty = (uint8_t)out;
}
/**
 * @brief Перейти в новое состояние автомата
 * @param state новое состояние (CONTROL_* / SET_MAX_* / *_ERROR)
 */
static void EnterState(uint8_t state) {
	g_deviceCb.deviceState = state;
	g_stateEnteredMs = StMillis();
	g_shownValid = 0; /* заставить главный цикл перерисовать кадр */
}
/**
 * @brief Войти в редактор лимита с привязкой базы к энкодеру
 * @param state SET_MAX_CURENT или SET_MAX_VOLTAGE
 */
static void EnterSetMax(uint8_t state) {
	EnterState(state);
	g_maxEditBaseEnc = EncoderScan(); /* текущее положение энкодера = база */
	g_maxEditBaseVal = (state == SET_MAX_CURENT) ? g_deviceCb.maxLdI : g_deviceCb.maxLdV;
}
/**
 * @brief Выйти из ошибки в рабочий режим с плавным стартом
 *
 * Выход из любой ошибки — только через рамку с 0, чтобы P-контроллер не
 * вбросил полную ступень ШИМ в лазерный диод. Это осознанно общее
 * поведение всех ошибок.
 */
static void EnterControlFromFault(void) {
	g_rampedSetLdI = 0;
	g_rampTickCount = 0;
	/* Аномальная загрузка оставляет OC1A отключённым (безопасный старт);
	 * осознанное подтверждение подключает его снова, пока OCR1A ещё 0. */
	SB(TCCR1A, COM1A1);
	EnterState(CONTROL_LD_CURRENT);
}
/**
 * @brief Применить правку лимита энкодером
 *
 * Правка относительна моменту входа в редактор, без блокировок. Кламп —
 * по физической единице: мА для тока, мВ для напряжения.
 *
 * @param state SET_MAX_CURENT или SET_MAX_VOLTAGE
 * @param enc текущая позиция энкодера
 */
static void ApplySetMax(uint8_t state, uint8_t enc) {
	int16_t delta = (int16_t)((int16_t)enc - (int16_t)g_maxEditBaseEnc);
	int32_t value = (int32_t)g_maxEditBaseVal + (int32_t)delta;

	if (value < 1) value = 1;
	/* Кламп по физической единице: мА для тока, мВ для напряжения. Единый
	 * кламп 1023 раньше срезал лимит 2500 мВ до 1023 мВ. */
	if (state == SET_MAX_CURENT) {
		if (value > (int32_t)LD_MAX_CURRENT_LIMIT_MA) value = (int32_t)LD_MAX_CURRENT_LIMIT_MA;
		g_deviceCb.maxLdI = (uint16_t)value;
	} else {
		if (value > (int32_t)LD_MAX_VOLTAGE_LIMIT_MV) value = (int32_t)LD_MAX_VOLTAGE_LIMIT_MV;
		g_deviceCb.maxLdV = (uint16_t)value;
	}
	DisplayOut((uint16_t)value);
}
/**
 * @brief Точка входа: инициализация железа и вечный суперцикл
 *
 * Порядок важен: классификация сброса и безопасное состояние драйвера —
 * до включения ШИМ; EEPROM — до первого использования лимитов; WDT — после
 * всех блокирующих инициализаций.
 *
 * @return не возвращает управление
 */
int main(void) {
	uint8_t encValue = 1;
	uint8_t btnEvent = BUTTON_NO_PRESS;
	AdcCb adcCurrentValues = { 0, 0, 0, 0 };
	//Инициализация портов
	DDRD = 0xFC; //PD2..PD6 сегменты + PD7 CA1; PD0/PD1 = UART (входы, без pull-up)
	DDRB = 0b11000111;
	SB(DDRB, PB2); /* PB2 = OC1B (ШИМ TEC): выход, как и было в DDRB=0b11000111 */
	//PB0 - dp (7-seg), PB1 - ШИМ ЛД (OC1A), PB2 - ШИМ TEC (OC1B), PB3 - MOSI(Enc_left), PB4 - MISO (Enc_rigth), PB5 - SCK(Enc_but), PB6 - CA2, PB7 - CA3
	DDRC = 0b11111000; //PC4/PC5 = сегменты d,e; PC3 = ШИМ вентилятора (бывш. NTC2); PC0-PC2 - входы АЦП
	//PA0 - CUR_MON, PA1 - V_MON, PA2 - NTC1, PA3 - NTC2 (свободен), PA4 - DS_IN_A/LD_PWM_OUT_A, PA5 - DS_IN_B/LD_PWM_OUT_B
	//AREF - 5 В или внутренний ИОН 2,56 В
	PORTD = 0; // Нули на семисегментнике; PD0/PD1 без pull-up
	PORTB = 0b00111000; // Нули на семисегментнике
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
		/* WDRF = бит 3 (сторожевой таймер), BORF = бит 2 (просадка
		 * питания). PORF/EXTRF (включение/внешний сброс) — нормальная
		 * загрузка, старый путь сохраняется. */
		if (mcusr & (B(3) | B(2))) abnormalBoot = 1;
	}
	if (abnormalBoot) {
		PwmOutput(0); /* ток ЛД запрещён немедленно */
		g_deviceCb.deviceState = ABNORMAL_BOOT_ERROR;
	}

	/* Восстановить сохранённые лимиты; неверные magic/CRC (стёртая EEPROM
	 * или первый запуск) откатывают на дефолты board.h. Клемпится даже
	 * валидная запись: мусор, случайно прошедший CRC, не должен отключать
	 * защиты. */
	CfgLoad();
	g_deviceCb.maxLdI = ClampLimit(g_cfg.maxLdI, LD_MAX_CURRENT_LIMIT_MA);
	g_deviceCb.maxLdV = ClampLimit(g_cfg.maxLdV, LD_MAX_VOLTAGE_LIMIT_MV);
	/* TEC PID стартует прямо с конфигурированной уставки (без рампы от 0:
	 * охлаждать надо сразу), дальше slew ведёт g_rampedTecSetpoint. */
	g_rampedTecSetpoint = (int16_t)g_cfg.tecSetpoint;

	/* Timer0: overflow, clk/8, TCNT0 preload 6 -> ~1 kHz. Один разряд
	 * индикатора за тик (полный кадр ~3 мс), StMillis и control-тик — с
	 * того же тика. */
	TCCR0 = _BV(CS01);
	TCNT0 = ST_CTC_HANDMADE;
	SB(TIMSK, TOIE0); // разрешить прерывание переполнения Timer0

	TCCR1A = abnormalBoot ? 0b00000001 : 0b10000001; /* OC1A ШИМ ЛД (COM1A1) только при нормальной загрузке; WGM10=1, 8 бит. COM1B1 включается только внутри TecPwm при duty>0 */
	TCCR1B = 0b00001001; //такт от CLK=8 МГц, WGM12=1
	OCR1AH = 0;
	OCR1AL = 0; /* ЛД выключен на старте: boot-калибровке нуля нужен ток 0 */
	OCR1BH = 0;
	OCR1BL = 0; /* TEC выкл: COM1B снят, PB2 держится PORTB-latch=0 (без спайков) */
	TCNT1 = 0;
	/* OCIE1A не нужен: ШИМ OC1A идёт от COM1A без ISR (иначе пустой ISR жёг ~25% CPU). */
	TIMSK |= _BV(TOIE0);

	AdcInit(); //фоновая цепочка АЦП, ISR сам перезапускает преобразования
	/* SM = 01 (ADC Noise Reduction) на ATmega8. Цепочка АЦП непрерывна
	 * (ISR снова взводит ADSC), поэтому преобразование всегда в полёте:
	 * sleep_cpu() гарантированно завершится на следующем окончании
	 * преобразования (или по Timer0 1 кГц, или по RX — что раньше).
	 * ADC Noise Canceler активен ровно пока ядро спит. */
	set_sleep_mode(SLEEP_MODE_ADC);
	PidApply(); //коэффициенты из g_cfg (EEPROM), board.h — только дефолты
	/* Вентилятор: коэффициенты фиксированы (board.h, настройка уточняется),
	 * в EEPROM только уставка и полка. */
	pid_Init(FAN_P_FACTOR, FAN_I_FACTOR, FAN_D_FACTOR, &g_pidFan);
	UartInit(); //9600 8N1, RX-прерывание; после остальных init
	wdt_reset(); //сбрасываем собаку на всякий случай
	wdt_enable(WDTO_2S); //запускаем собаку с периодом 2 с
	sei();

	g_stateEnteredMs = StMillis();
	g_shownValid = 0;

	/* Суперцикл без блокировок: забор готового усреднения АЦП, UART, и по
	 * тику 1 кГц — управление/защиты/состояния.
	 * Между событиями ядро спит (ADC Noise Reduction) — ADC-ISR/Timer0/RX
	 * будят его.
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
		if (AdcPoll(&adcCurrentValues)) {
			g_deviceCb.currentLdI = LD_MA(adcCurrentValues.adcLdI);
			g_deviceCb.currentLdV = LD_MV(adcCurrentValues.adcLdV);
			/* NTC1 -> градусы: только когда пришёл новый пакет (значение
			 * adcTecTemp между пакетами не меняется). ntcOk — сырые counts
			 * внутри исправного диапазона термистора. */
			const uint16_t ntcCounts = adcCurrentValues.adcTecTemp;
			g_ntcOkLast = (uint8_t)((ntcCounts >= NTC_CNT_MIN &&
						 ntcCounts <= NTC_CNT_MAX)
							? 1u
							: 0u);
			g_tecTempC = TEC_C(ntcCounts);
			g_tecSampleSeen = 1; /* первый усреднённый пакет NTC получен */
		}

		/* UART-транспорт вычитывается всегда (буфер не переполняется). */
		if (UartPollLine()) CliPoll();

		if (!StTick()) {
			/* Анти-гонка (паттерн avr-libc): решение и сон атомарны.
			 * Событие, пришедшее после прохода выше, перепроверяется под
			 * cli() и отменяет сон, не ожидая его 1 мс. */
			cli();
			if (!WorkPending()) {
				sleep_enable();
				sei();
				sleep_cpu();
				sleep_disable();
			} else {
				sei();
			}
			/* Кормим на каждом пробуждении (ADC-ISR будит ядро на каждом
			 * преобразовании): у WDT 2 с огромный запас. */
			wdt_reset();
			continue;
		}

		const uint8_t event = btnEvent;
		btnEvent = BUTTON_NO_PRESS;

		/* NTC1 -> градусы обновлены в ветке AdcPoll (см. выше); здесь
		 * используется последнее измерение. */
		const uint8_t ntcOk = g_ntcOkLast;

		switch (g_deviceCb.deviceState) {
			case CONTROL_LD_CURRENT: {
				/* Длинное нажатие переключает режим правки ЛД <-> TEC;
				 * короткое по-прежнему игнорируется. */
				if (event == BUTTON_LONG_PRESS) ToggleEditMode(encValue);
				if (g_editMode == 0) {
					/* Энкодер — относительная правка (позиция uint8
					 * 1..254), один клик = g_cfg.encStepMa мА,
					 * уставка 1..999 (3-значный дисплей; лимит
					 * maxLdI по-прежнему до 1023 мА). */
					if (encValue != g_encValueApplied) {
						const int16_t d =
							(int16_t)encValue -
							(int16_t)g_encValueApplied;
						int16_t s = (int16_t)g_deviceCb.setLdI +
							    (int16_t)(d * (int16_t)g_cfg.encStepMa);

						if (s < 1)
							s = 1;
						else if (s > (int16_t)LD_ENC_MAX_MA)
							s = (int16_t)LD_ENC_MAX_MA;
						g_deviceCb.setLdI = (uint16_t)s;
						g_encValueApplied = encValue;
					}
				} else if (encValue != g_encValueApplied) {
					/* TEC: относительная правка от g_cfg.tecSetpoint,
					 * кламп 5..60 (шкала энкодера абсолютная для ЛД
					 * и 1 клик = 1 C для температуры). */
					int16_t t = (int16_t)g_cfg.tecSetpoint +
						    ((int16_t)encValue - (int16_t)g_tecLastEnc);
					if (t < TEC_SETPOINT_LIMIT_MIN_C)
						t = TEC_SETPOINT_LIMIT_MIN_C;
					if (t > TEC_SETPOINT_LIMIT_MAX_C)
						t = TEC_SETPOINT_LIMIT_MAX_C;
					g_cfg.tecSetpoint = (uint16_t)t;
					g_tecLastEnc = encValue;
					g_encValueApplied = encValue;
				}
				/* Boot-калибровка нуля АЦП (ADC0/ADC1): пока ISR не
				 * закончил фазу, ШИМ ЛД держится в нуле — ток
				 * физически 0, и среднее измерение даёт честный
				 * offset тракта. Уставка и дисплей уже работают,
				 * рампа стартует с 0 после завершения фазы. */
				if (!g_adcZeroValid) {
					PwmOutput(0);
					const uint16_t active =
						g_editMode ? g_cfg.tecSetpoint
							   : g_deviceCb.setLdI;
					if (!g_shownValid || g_shownValue != active)
						DisplayOut(active);
					break;
				}
				RampSetpoint(); // софт-старт: g_rampedSetLdI -> setLdI
				/* Защиты в мА / мВ (LD_MA / LD_MV).
				 * Фиксированный порядок приоритетов:
				 * OC -> OPEN -> OV -> EOT -> ETN. */
				if (g_deviceCb.currentLdI >= g_deviceCb.maxLdI) {
					PwmOutput(0);
					EnterState(LD_OVERCURRENT_ERROR);
					break;
				}
				/* Обрыв ЛД: полное напряжение при ~0 токе. Порог ниже
				 * maxLdV, поэтому овернапряжение при рабочем токе ловится
				 * следующим интерлоком, а не этим. */
				if (g_deviceCb.currentLdV >= LD_OPEN_VOLTAGE_MV &&
				    g_deviceCb.currentLdI < LD_OPEN_CURRENT_MA) {
					PwmOutput(0);
					EnterState(LD_OPEN_ERROR);
					break;
				}
				if (g_deviceCb.currentLdV >= g_deviceCb.maxLdV) {
					PwmOutput(0);
					EnterState(LD_OVERVOLTAGE_ERROR);
					break;
				}
				/* Перегрев ЛД: NTC1 >= g_cfg.tecMaxTemp (дефолт 45 C,
				 * кламп 30..80 при загрузке). Значение температуры
				 * имеет смысл только при исправном датчике: при
				 * counts вне диапазона перегрева не объявляем, а
				 * уходим в Etn следующим интерлоком. */
				if (ntcOk && g_tecTempC >= (int16_t)g_cfg.tecMaxTemp) {
					PwmOutput(0);
					EnterState(TEC_OVERTEMP_ERROR);
					break;
				}
				/* Отказ датчика NTC1: counts вне исправного диапазона
				 * (обрыв/КЗ) — температуру считать нельзя, ШИМ в 0. */
				if (!ntcOk && g_tecSampleSeen) {
					PwmOutput(0);
					EnterState(TEC_SENSOR_ERROR);
					break;
				}
				int16_t pidOut = pid_Controller((int16_t)g_rampedSetLdI, (int16_t)g_deviceCb.currentLdI, &g_pidData);
				if (pidOut < 0) pidOut = 0;
				if (pidOut > 255) pidOut = 255;
				PwmOutput((uint8_t)pidOut);
				/* Активная уставка на дисплее: мА (рампа) в LD,
				 * целые °C (цель) в TEC. */
				const uint16_t active = g_editMode ? g_cfg.tecSetpoint
								   : g_rampedSetLdI;
				if (!g_shownValid || g_shownValue != active) DisplayShow();
				break;
			}
			case SET_MAX_CURENT: {
				ApplySetMax(SET_MAX_CURENT, encValue);
				if ((event != BUTTON_NO_PRESS) ||
				    ((uint32_t)(StMillis() - g_stateEnteredMs) >= SET_MAX_TIMEOUT_MS)) {
					CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
					EnterControlFromFault(); //re-ramp: выходим из ошибки
				}
				break;
			}
			case SET_MAX_VOLTAGE: {
				ApplySetMax(SET_MAX_VOLTAGE, encValue);
				if ((event != BUTTON_NO_PRESS) ||
				    ((uint32_t)(StMillis() - g_stateEnteredMs) >= SET_MAX_TIMEOUT_MS)) {
					CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
					EnterControlFromFault(); //re-ramp: выходим из ошибки
				}
				break;
			}
			case LD_OVERCURRENT_ERROR: {
				PwmOutput(0);
				if (!g_shownValid) DisplayError(LD_OVERCURRENT_ERROR); /* Eoc */
				if (event != BUTTON_NO_PRESS) EnterSetMax(SET_MAX_CURENT);
				break;
			}
			case LD_OVERVOLTAGE_ERROR: {
				PwmOutput(0);
				if (!g_shownValid) DisplayError(LD_OVERVOLTAGE_ERROR); /* Evo */
				if (event != BUTTON_NO_PRESS) EnterSetMax(SET_MAX_VOLTAGE);
				break;
			}
			case LD_OPEN_ERROR: {
				PwmOutput(0);
				if (!g_shownValid) DisplayError(LD_OPEN_ERROR); /* Eop */
				if (event != BUTTON_NO_PRESS) EnterControlFromFault();
				break;
			}
			case TEC_SENSOR_ERROR: {
				PwmOutput(0);
				if (!g_shownValid) DisplayError(TEC_SENSOR_ERROR); /* Etn */
				if (event != BUTTON_NO_PRESS) EnterControlFromFault();
				break;
			}
			case TEC_OVERTEMP_ERROR: {
				PwmOutput(0);
				if (!g_shownValid) DisplayError(TEC_OVERTEMP_ERROR); /* Eot */
				if (event != BUTTON_NO_PRESS) EnterControlFromFault();
				break;
			}
			case ABNORMAL_BOOT_ERROR: {
				/* Любой ресет WDRF/BORF: ЛД запрещён, TEC-петля ниже живёт.
				 * Подтверждение кнопкой — re-ramp от 0 к прежней уставке. */
				PwmOutput(0);
				if (!g_shownValid) DisplayError(ABNORMAL_BOOT_ERROR); /* E-- */
				if (event != BUTTON_NO_PRESS) EnterControlFromFault();
				break;
			}
			default: {
				EnterControlFromFault();
				break;
			}
		}
		/* Петля TEC — вне автомата ЛД (см. TecControl); свой slew уставки. */
		RampTecSetpoint();
		TecControl(ntcOk);
		FanControl(ntcOk);
		/* Control-тик 1 кГц: ручка и кнопка опрашиваются раз в тик с тем
		 * же периодом ~1 мс, что и старый суперцикл (см. комментарий к
		 * циклу). Выборка в конце тела не привязана к ISR Timer0; switch
		 * выше использует значения с прошлого тика (задержка 1 мс, которую
		 * не заметит ни один входной тракт). */
		{
			const uint8_t btn = EncoderButton();
			if (btn != BUTTON_NO_PRESS) btnEvent = btn;
			encValue = EncoderScan();
		}
		wdt_reset(); //периодически сбрасываем собаку, чтобы не уйти в сброс
	}
}
