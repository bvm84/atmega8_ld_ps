/**
 * @file  cli.c
 * @brief UART-команды поверх UartPollLine(): разбор, ответы, CSV-отчёт
 *
 * Формат: одна буква + число без пробелов ("S100"), лишнее — ER.
 *   ?        справка (одна строка A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:E:V:?)
 *   V        версия прошивки: "v" FW_VERSION "\n" (FW_VERSION из CFLAGS)
 *   R        CSV-статус: I(set) C(cur) V(mV) D(duty) S(state) L(maxI) (maxV)
 *            T(thr) X(tecSet) H(tecDuty) B(tecTemp)
 *   S<mA>    уставка ЛД 1..999 (g_deviceCb.setLdI, смягчается рампой)
 *   M<mA>    лимит тока 1..1023 + CfgSave
 *   N<mV>    лимит напряжения 1..3000 + CfgSave
 *   T<mA>    пороговый ток 0..254 в конфиг + CfgSave
 *   G<C>     уставка TEC 5..60 + CfgSave (режим правки не трогает; энкодер
 *            в TEC правит ту же цель live, без сохранения)
 *   O        переключить g_editMode ЛД/TEC (эквивалент длинного нажатия)
 *   K<duty>  кламп ШИМ TEC 1..255 + CfgSave
 *   J<C>     порог перегрева ЛД 30..80 + CfgSave
 *   F<C>     уставка вентилятора 20..60 + CfgSave
 *   H<%>     полка старта вентилятора 20..80 % + CfgSave
 *   E<mA>    шаг тока энкодера в режиме ЛД, 1..10 мА/клик + CfgSave
 *   A/B/C    ПИД ЛД: P/I/D 0..99 + CfgSave, применяется сразу (PidApply)
 *   U/W/Y    ПИД TEC: P/I/D 0..99 + CfgSave, применяется сразу (PidApply)
 *            (0 допустим для всех: pid_Init делит на factor+1)
 *
 * Числа: свой AsciiToU16 и десятичный вывод (без printf и strtol — flash
 * дорог). Деление на 10 — константа, GCC сворачивает его в
 * умножение/сдвиг (~30 тактов), libgcc не тянется.
 */
#include <avr/pgmspace.h>
#include <stdint.h>
#include "board.h"
#include "eeprom_cfg.h"
#include "uart.h"
#include "cli.h"

/** g_deviceCb живёт в main.c (не static, чтобы CLI видел уставку/лимиты). */
extern DeviceCb g_deviceCb;
/** Температура NTC1 из main.c (°C, может быть отрицательной) для поля B отчёта. */
extern int16_t g_tecTempC;
/** Переключение режима правки из main.c (общая реализация с длинным нажатием). */
extern void EditModeToggle(void);
/** Пересчёт ПИД обеих петель из g_cfg (main.c), вызывается после правки коэффициентов. */
extern void PidApply(void);

/* Единственные «настоящие» строки — в PROGMEM (UartSendP читает байты
 * через pgm_read_byte). CSV-отчёт собирается из одиночных символов-констант
 * и чисел, поэтому отдельных строк там нет. */
/** @cond CLI_PROGMEM_STRINGS */
/* Строка справки (команда ?), ответ на V, OK и ER — данные, не API. */
static const char CLI_HELP[] PROGMEM = "A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:E:V:Z:?\n";
static const char CLI_VER[] PROGMEM = "v" FW_VERSION "\n";
static const char CLI_OK[] PROGMEM = "OK\n";
static const char CLI_ERR[] PROGMEM = "ER\n";
/** @endcond */

/* За границы железа: S 999, M 1023, N 3000 — всё максимум 4 цифры,
 * поэтому 5+ цифр отвергаем без риска переполнения uint16_t. */
#define CLI_DIGITS_MAX 4u /**< Максимум цифр в аргументе команды. */

/* 64 B: самый длинный отчёт R ~55 символов, есть запас под будущие поля.
 * PutC() ограничивает запись sizeof(g_cliOut), поэтому переполнение
 * безопасно усекается. */
static char g_cliOut[64]; /**< Буфер сборки CSV-отчёта. */
static uint8_t g_cliLen; /**< Текущая длина g_cliOut. */

/**
 * @brief Добавить символ в буфер отчёта
 * @param p_c символ; при переполнении тихо отбрасывается
 */
static void PutC(char p_c) {
	if (g_cliLen < sizeof(g_cliOut)) g_cliOut[g_cliLen++] = p_c;
}

/**
 * @brief Вывести uint16 в десятичном виде
 *
 * Деление на 10 — умножением на обратную величину (52429/2^19): не тянет
 * общий __udivmodhi4 (~40 Б) только ради ASCII-форматтера. Помощник
 * 16x16->32 уже слинкован кодом ПИД.
 *
 * @param p_value число
 */
static void PutU16(uint16_t p_value) {
	char digits[5];
	uint8_t n = 0;

	do {
		/* /10 через обратную величину (52429/2^19): не тянет общий
		 * помощник __udivmodhi4 (~40 Б) только ради ASCII-форматтера.
		 * Помощник умножения 16x16->32 уже слинкован кодом ПИД. */
		const uint16_t q = (uint16_t)(((uint32_t)p_value * 52429u) >> 19);
		digits[n++] = (char)('0' + (p_value - q * 10u));
		p_value = q;
	} while (p_value != 0u);
	while (n != 0u) PutC(digits[--n]);
}

/**
 * @brief Вывести int16 в десятичном виде со знаком
 *
 * Температура NTC1 знаковая (TEC_C ниже 0 °C даёт минус) — поле B отчёта.
 *
 * @param p_value число
 */
static void PutI16(int16_t p_value) {
	if (p_value < 0) {
		PutC('-');
		PutU16((uint16_t)(-(int32_t)p_value));
	} else {
		PutU16((uint16_t)p_value);
	}
}

/**
 * @brief Разобрать десятичное число из строки
 *
 * "123" -> 123. Только цифры, минимум одна, максимум CLI_DIGITS_MAX;
 * иначе 0 (CLI ответит ER). Компактный цикл, без strtol.
 *
 * @param p_str строка после буквы команды
 * @param p_out приёмник значения (меняется только при успехе)
 * @return 1 при успехе, 0 при ошибке формата
 */
static uint8_t AsciiToU16(const char *p_str, uint16_t *p_out) {
	uint16_t value = 0;
	uint8_t digits = 0;

	if (*p_str == '\0') return 0;
	while (*p_str != '\0') {
		const char c = *p_str++;

		if (c < '0' || c > '9') return 0;
		if (++digits > CLI_DIGITS_MAX) return 0;
		value = (uint16_t)(value * 10u + (uint8_t)(c - '0'));
	}
	*p_out = value;
	return 1;
}

/**
 * @brief Собрать и отправить CSV-отчёт по команде R
 *
 * Отчёт собирается из одиночных символов и чисел в g_cliOut, затем уходит
 * одним UartSendBuf.
 */
static void CliReport(void) {
	g_cliLen = 0;
	PutC('I');
	PutU16(g_deviceCb.setLdI);
	PutC(' ');
	PutC('C');
	PutU16(g_deviceCb.currentLdI);
	PutC(' ');
	PutC('V');
	PutU16(g_deviceCb.currentLdV);
	PutC(' ');
	PutC('D');
	PutU16((uint16_t)OCR1AL);
	PutC(' ');
	PutC('S');
	PutU16(g_deviceCb.deviceState);
	PutC(' ');
	PutC('L');
	PutU16(g_deviceCb.maxLdI);
	PutC(' ');
	PutU16(g_deviceCb.maxLdV);
	PutC(' ');
	PutC('T');
	PutU16(g_cfg.ldThreshold);
	PutC(' ');
	PutC('X');
	PutU16(g_cfg.tecSetpoint);
	PutC(' ');
	PutC('H');
	PutU16((uint16_t)OCR1BL);
	PutC(' ');
	PutC('B');
	PutI16(g_tecTempC);
	PutC('\n');
	UartSendBuf((const uint8_t *)g_cliOut, g_cliLen);
}

/**
 * @brief Отчёт boot-калибровки нуля АЦП по команде Z
 *
 * Формат: `Z<zeroI> <zeroV> P<p2pI> <p2pV>[ !]\n` — знаковые offset
 * ADC0/ADC1 в counts, peak-to-peak калибровочной фазы и флаг `!`, если
 * |offset| вышел за ADC_ZERO_LIMIT (ноль принудительно 0). NTC1 в
 * калибровке не участвует. Отчёт собирается в общем буфере g_cliOut и не
 * попадает в R.
 */
static void CliZeroReport(void) {
	g_cliLen = 0;
	PutC('Z');
	PutI16((int16_t)g_adcZero[0]);
	PutC(' ');
	PutI16((int16_t)g_adcZero[1]);
	PutC(' ');
	PutC('P');
	PutU16(g_adcNoiseP2p[0]);
	PutC(' ');
	PutU16(g_adcNoiseP2p[1]);
	if (g_adcZeroSuspicious) {
		PutC(' ');
		PutC('!');
	}
	PutC('\n');
	UartSendBuf((const uint8_t *)g_cliOut, g_cliLen);
}

/**
 * @brief Проверить попадание значения в границы включительно
 * @param p_value проверяемое значение
 * @param p_min нижняя граница
 * @param p_max верхняя граница
 * @return 1, если p_min <= p_value <= p_max
 */
static uint8_t InRange(uint16_t p_value, uint16_t p_min, uint16_t p_max) {
	return (uint8_t)(p_value >= p_min && p_value <= p_max);
}

/**
 * @brief Разобрать готовую строку и выполнить команду
 *
 * Вызывать из главного цикла сразу после UartPollLine() == 1. Ответы:
 * OK / ER / справка / CSV-отчёт; пустая строка — молчание.
 */
void CliPoll(void) {
	const char *p_line = UartLine();
	const char cmd = p_line[0];
	const char *p_arg = p_line + 1;
	uint16_t value;

	if (UartLineOverflow()) {
		UartSendP(CLI_ERR);
		return;
	}
	if (cmd == '\0') return; /* пустая строка: тишина */

	switch (cmd) {
		case '?':
			if (p_arg[0] == '\0') {
				UartSendP(CLI_HELP);
				return;
			}
			break;
		case 'V':
			if (p_arg[0] == '\0') {
				UartSendP(CLI_VER);
				return;
			}
			break;
		case 'R':
			if (p_arg[0] == '\0') {
				CliReport();
				return;
			}
			break;
		case 'Z':
			if (p_arg[0] == '\0') {
				CliZeroReport();
				return;
			}
			break;
		case 'S':
			if (AsciiToU16(p_arg, &value) &&
			    InRange(value, 1u, LD_ENC_MAX_MA)) {
				g_deviceCb.setLdI = value; /* рампа смягчит ступень */
				UartSendP(CLI_OK);
				return;
			}
			break;
		case 'M':
			if (AsciiToU16(p_arg, &value) &&
			    InRange(value, 1u, LD_MAX_CURRENT_LIMIT_MA)) {
				g_deviceCb.maxLdI = value;
				CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
				UartSendP(CLI_OK);
				return;
			}
			break;
		case 'N':
			if (AsciiToU16(p_arg, &value) &&
			    InRange(value, 1u, LD_MAX_VOLTAGE_LIMIT_MV)) {
				g_deviceCb.maxLdV = value;
				CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
				UartSendP(CLI_OK);
				return;
			}
			break;
		case 'T':
			if (AsciiToU16(p_arg, &value) && InRange(value, 0u, 254u)) {
				g_cfg.ldThreshold = value;
				CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
				UartSendP(CLI_OK);
				return;
			}
			break;
		case 'G':
			/* Явная команда пользователя: в отличие от live-правки энкодером
		 * (без CfgSave), G сразу сохраняет уставку, чтобы она пережила
		 * reset. g_editMode не меняется — TEC-петля читает g_cfg каждый тик
		 * (slew в main.c). */
			if (AsciiToU16(p_arg, &value) &&
			    InRange(value, TEC_SETPOINT_LIMIT_MIN_C,
				    TEC_SETPOINT_LIMIT_MAX_C)) {
				g_cfg.tecSetpoint = value;
				CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
				UartSendP(CLI_OK);
				return;
			}
			break;
		case 'O':
			if (p_arg[0] == '\0') {
				EditModeToggle();
				UartSendP(CLI_OK);
				return;
			}
			break;
		case 'K':
			if (AsciiToU16(p_arg, &value) &&
			    InRange(value, TEC_DUTY_LIMIT_MIN, TEC_DUTY_LIMIT_MAX)) {
				g_cfg.tecMaxDuty = value;
				CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
				UartSendP(CLI_OK);
				return;
			}
			break;
		case 'J':
			if (AsciiToU16(p_arg, &value) &&
			    InRange(value, TEC_TEMP_LIMIT_MIN_C, TEC_TEMP_LIMIT_MAX_C)) {
				g_cfg.tecMaxTemp = value;
				CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
				UartSendP(CLI_OK);
				return;
			}
			break;
		case 'F':
		case 'H': {
			/* Вентилятор: F = уставка (°C), H = полка старта (%).
		 * Общий приём с CfgSave, границы выбираются по букве. */
			const uint16_t lo = (cmd == 'F') ? FAN_SETPOINT_LIMIT_MIN_C
							 : FAN_DUTY_LIMIT_MIN;
			const uint16_t hi = (cmd == 'F') ? FAN_SETPOINT_LIMIT_MAX_C
							 : FAN_DUTY_LIMIT_MAX;
			if (AsciiToU16(p_arg, &value) && InRange(value, lo, hi)) {
				if (cmd == 'F')
					g_cfg.fanSetpoint = value;
				else
					g_cfg.fanMinDuty = (uint8_t)value;
				CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
				UartSendP(CLI_OK);
				return;
			}
			break;
		}
		case 'E':
			/* Шаг энкодера: мА на детент в режиме ЛД, сохраняется и
		 * применяется на следующем щелчке (сброс live-состояния не нужен). */
			if (AsciiToU16(p_arg, &value) &&
			    InRange(value, LD_ENC_STEP_MA_MIN, LD_ENC_STEP_MA_MAX)) {
				g_cfg.encStepMa = (uint8_t)value;
				CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
				UartSendP(CLI_OK);
				return;
			}
			break;
		case 'A':
		case 'B':
		case 'C':
		case 'U':
		case 'W':
		case 'Y': {
			/* Коэффициенты ПИД, 0..PID_LIMIT: сохраняются и сразу
		 * применяются к обеим живым петлям (pid_Init заодно сбрасывает
		 * интегратор). Поля идут подряд int8 в g_cfg и в EEPROM
		 * (static_assert ниже), поэтому A/B/C -> 0/1/2 и U/W/Y -> 3/4/5:
		 * расстояние по ASCII прямо даёт индекс поля. */
			uint8_t idx;

			if (cmd <= 'C')
				idx = (uint8_t)(cmd - 'A');
			else
				idx = (uint8_t)(3u + ((cmd - 'U') >> 1));
			if (AsciiToU16(p_arg, &value) && value <= PID_LIMIT) {
				*(&g_cfg.ldP + idx) = (int8_t)value;
				CfgSave(g_deviceCb.maxLdI, g_deviceCb.maxLdV);
				PidApply();
				UartSendP(CLI_OK);
				return;
			}
			break;
		}
		default:
			break;
	}
	UartSendP(CLI_ERR);
}
