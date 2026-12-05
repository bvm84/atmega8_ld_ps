/*
 * cli.c — UART-команды поверх UartPollLine() (задача 24).
 *
 * Формат: одна буква + число без пробелов ("S100"), лишнее -> ER.
 *   ?        справка (одна строка A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:V:?)
 *   V        версия прошивки: "v" FW_VERSION "\n" (FW_VERSION из CFLAGS)
 *   R        CSV-статус: I<set> C<cur> V<mV> D<duty> S<state> L<maxI> <maxV>
 *            T<thr> X<tecSet> H<tecDuty> B<tecTemp>
 *   S<mA>    уставка ЛД 1..999 (в deviceCb.setLdI, смягчается рампой)
 *   M<mA>    лимит тока 1..1023 + CfgSave
 *   N<mV>    лимит напряжения 1..3000 + CfgSave
 *   T<mA>    пороговый ток 0..254 в конфиг + CfgSave
 *   G<C>     уставка TEC 5..60 + CfgSave (режим правки не трогает; энкодер
 *            в TEC правит ту же цель live, без сохранения)
 *   O        toggle editMode LD/TEC (эквивалент LONG-нажатия)
 *   K<duty>  кламп TEC PWM 1..255 + CfgSave
 *   J<C>     порог перегрева ЛД 30..80 + CfgSave
 *   F<C>     уставка вентилятора 20..60 + CfgSave (задача 41)
 *   H<%>     полка старта вентилятора 20..80 % + CfgSave
 *   E<mA>    шаг тока энкодера в режиме ЛД, 1..10 мА/клик + CfgSave
 *   A/B/C    PID ЛД: P/I/D 0..99 + CfgSave, применяется сразу (PidApply)
 *   U/W/Y    PID TEC: P/I/D 0..99 + CfgSave, применяется сразу (PidApply)
 *            (0 допустим для всех: pid_Init делит на factor+1)
 *
 * Числа: свой AsciiToU16 / десятичный вывод (без printf и без strtol —
 * flash дорог). Деление на 10 — константа, GCC сворачивает его в
 * умножение/сдвиг (~30 тактов), libgcc не тянется.
 */
#include <avr/pgmspace.h>
#include <stdint.h>
#include "board.h"
#include "eeprom_cfg.h"
#include "uart.h"
#include "cli.h"

/* deviceCb живёт в main.c (не static, чтобы CLI видел уставку/лимиты). */
extern device_cb deviceCb;
/* Экспорт из main.c для задачи 30: текущая температура NTC1 (°C, может быть
 * отрицательной) и toggle режима правки (общая реализация с LONG-кнопкой). */
extern int16_t tecTempC;
extern void EditModeToggle(void);
/* main.c: re-run pid_Init() for both loops from g_cfg (task 36). */
extern void PidApply(void);

/* Единственные "настоящие" строки — в PROGMEM (UartSendP читает байты
 * через pgm_read_byte). CSV-отчёт собирается из одиночных символов-констант
 * и чисел, поэтому отдельных строк там нет. */
static const char cli_help[] PROGMEM = "A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:E:V:?\n";
static const char cli_ver[] PROGMEM = "v" FW_VERSION "\n";
static const char cli_ok[] PROGMEM = "OK\n";
static const char cli_err[] PROGMEM = "ER\n";

/* За границы железа: S 999, M 1023, N 3000 — всё максимум 4 цифры,
 * поэтому 5+ цифр отвергаем без риска переполнения uint16_t. */
#define CLI_DIGITS_MAX 4u

/* 64 B: longest R-report is ~55 chars, headroom for future fields.
 * cli_putc() clamps at sizeof(cliOut), so overlong builds truncate safely. */
static char cliOut[64];
static uint8_t cliLen;

static void cli_putc(char p_c) {
	if (cliLen < sizeof(cliOut)) cliOut[cliLen++] = p_c;
}

static void cli_putu16(uint16_t p_value) {
	char digits[5];
	uint8_t n = 0;

	do {
		/* /10 by reciprocal (52429/2^19): avoids pulling in the generic
		 * __udivmodhi4 helper (~40 B) just for the ASCII formatter. The
		 * 16x16->32 multiply helper is already linked by the PID code. */
		const uint16_t q = (uint16_t)(((uint32_t)p_value * 52429u) >> 19);
		digits[n++] = (char)('0' + (p_value - q * 10u));
		p_value = q;
	} while (p_value != 0u);
	while (n != 0u) cli_putc(digits[--n]);
}

/* Температура NTC1 знаковая (TEC_C ниже 0 °C даёт минус): B-поле отчёта. */
static void cli_puti16(int16_t p_value) {
	if (p_value < 0) {
		cli_putc('-');
		cli_putu16((uint16_t)(-(int32_t)p_value));
	} else {
		cli_putu16((uint16_t)p_value);
	}
}

/* "123" -> 123. Только цифры, минимум одна, максимум CLI_DIGITS_MAX;
 * иначе 0 (ER). Компактный цикл, без strtol. */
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

static void CliReport(void) {
	cliLen = 0;
	cli_putc('I');
	cli_putu16(deviceCb.setLdI);
	cli_putc(' ');
	cli_putc('C');
	cli_putu16(deviceCb.currentLdI);
	cli_putc(' ');
	cli_putc('V');
	cli_putu16(deviceCb.currentLdV);
	cli_putc(' ');
	cli_putc('D');
	cli_putu16((uint16_t)OCR1AL);
	cli_putc(' ');
	cli_putc('S');
	cli_putu16(deviceCb.deviceState);
	cli_putc(' ');
	cli_putc('L');
	cli_putu16(deviceCb.maxLdI);
	cli_putc(' ');
	cli_putu16(deviceCb.maxLdV);
	cli_putc(' ');
	cli_putc('T');
	cli_putu16(g_cfg.ldThreshold);
	cli_putc(' ');
	cli_putc('X');
	cli_putu16(g_cfg.tecSetpoint);
	cli_putc(' ');
	cli_putc('H');
	cli_putu16((uint16_t)OCR1BL);
	cli_putc(' ');
	cli_putc('B');
	cli_puti16(tecTempC);
	cli_putc('\n');
	UartSendBuf((const uint8_t *)cliOut, cliLen);
}

static uint8_t cli_in_range(uint16_t p_value, uint16_t p_min, uint16_t p_max) {
	return (uint8_t)(p_value >= p_min && p_value <= p_max);
}

void CliPoll(void) {
	const char *line = UartLine();
	const char cmd = line[0];
	const char *arg = line + 1;
	uint16_t value;

	if (UartLineOverflow()) {
		UartSendP(cli_err);
		return;
	}
	if (cmd == '\0') return; /* пустая строка: тишина */

	switch (cmd) {
		case '?':
			if (arg[0] == '\0') {
				UartSendP(cli_help);
				return;
			}
			break;
		case 'V':
			if (arg[0] == '\0') {
				UartSendP(cli_ver);
				return;
			}
			break;
		case 'R':
			if (arg[0] == '\0') {
				CliReport();
				return;
			}
			break;
		case 'S':
			if (AsciiToU16(arg, &value) &&
			    cli_in_range(value, 1u, LD_ENC_MAX_MA)) {
				deviceCb.setLdI = value; /* рампа смягчит ступень */
				UartSendP(cli_ok);
				return;
			}
			break;
		case 'M':
			if (AsciiToU16(arg, &value) &&
			    cli_in_range(value, 1u, LD_MAX_CURRENT_LIMIT_MA)) {
				deviceCb.maxLdI = value;
				CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
				UartSendP(cli_ok);
				return;
			}
			break;
		case 'N':
			if (AsciiToU16(arg, &value) &&
			    cli_in_range(value, 1u, LD_MAX_VOLTAGE_LIMIT_MV)) {
				deviceCb.maxLdV = value;
				CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
				UartSendP(cli_ok);
				return;
			}
			break;
		case 'T':
			if (AsciiToU16(arg, &value) && cli_in_range(value, 0u, 254u)) {
				g_cfg.ldThreshold = value;
				CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
				UartSendP(cli_ok);
				return;
			}
			break;
		case 'G':
			/* Явная команда пользователя: в отличие от live-правки энкодером
		 * (без CfgSave), G сразу сохраняет уставку, чтобы она пережила
		 * reset. editMode не меняется — TEC-петля читает g_cfg каждый тик
		 * (slew в main.c). */
			if (AsciiToU16(arg, &value) &&
			    cli_in_range(value, TEC_SETPOINT_LIMIT_MIN_C,
					 TEC_SETPOINT_LIMIT_MAX_C)) {
				g_cfg.tecSetpoint = value;
				CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
				UartSendP(cli_ok);
				return;
			}
			break;
		case 'O':
			if (arg[0] == '\0') {
				EditModeToggle();
				UartSendP(cli_ok);
				return;
			}
			break;
		case 'K':
			if (AsciiToU16(arg, &value) &&
			    cli_in_range(value, TEC_DUTY_LIMIT_MIN, TEC_DUTY_LIMIT_MAX)) {
				g_cfg.tecMaxDuty = value;
				CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
				UartSendP(cli_ok);
				return;
			}
			break;
		case 'J':
			if (AsciiToU16(arg, &value) &&
			    cli_in_range(value, TEC_TEMP_LIMIT_MIN_C, TEC_TEMP_LIMIT_MAX_C)) {
				g_cfg.tecMaxTemp = value;
				CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
				UartSendP(cli_ok);
				return;
			}
			break;
		case 'F':
		case 'H': {
			/* Вентилятор (задача 41): F = уставка (C), H = полка старта (%).
		 * Общий приём с CfgSave, границы выбираются по букве. */
			const uint16_t lo = (cmd == 'F') ? FAN_SETPOINT_LIMIT_MIN_C
							 : FAN_DUTY_LIMIT_MIN;
			const uint16_t hi = (cmd == 'F') ? FAN_SETPOINT_LIMIT_MAX_C
							 : FAN_DUTY_LIMIT_MAX;
			if (AsciiToU16(arg, &value) && cli_in_range(value, lo, hi)) {
				if (cmd == 'F')
					g_cfg.fanSetpoint = value;
				else
					g_cfg.fanMinDuty = (uint8_t)value;
				CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
				UartSendP(cli_ok);
				return;
			}
			break;
		}
		case 'E':
			/* Encoder step (task 44): mA per LD detent, persisted + applied
		 * on the next click (no live-state reset needed). */
			if (AsciiToU16(arg, &value) &&
			    cli_in_range(value, LD_ENC_STEP_MA_MIN, LD_ENC_STEP_MA_MAX)) {
				g_cfg.encStepMa = (uint8_t)value;
				CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
				UartSendP(cli_ok);
				return;
			}
			break;
		case 'A':
		case 'B':
		case 'C':
		case 'U':
		case 'W':
		case 'Y': {
			/* PID gains (task 36), 0..PID_LIMIT: persisted and applied to both
		 * live loops immediately (pid_Init also resets the integrator).
		 * The fields are contiguous int8 in g_cfg and in EEPROM (static
		 * asserts below), so A/B/C -> 0/1/2 and U/W/Y -> 3/4/5: the ASCII
		 * distance maps straight onto the field index. */
			uint8_t idx;

			if (cmd <= 'C')
				idx = (uint8_t)(cmd - 'A');
			else
				idx = (uint8_t)(3u + ((cmd - 'U') >> 1));
			if (AsciiToU16(arg, &value) && value <= PID_LIMIT) {
				*(&g_cfg.ldP + idx) = (int8_t)value;
				CfgSave(deviceCb.maxLdI, deviceCb.maxLdV);
				PidApply();
				UartSendP(cli_ok);
				return;
			}
			break;
		}
		default:
			break;
	}
	UartSendP(cli_err);
}
