/**
 * @file  main.c
 * @brief Раннер юнит-тестов: список тестов, запуск, сводка
 */
#include "framework.h"

void test_tec_positive(void);
void test_tec_negative(void);
void test_tec_limits(void);
void test_tec_zero_negative(void);
void test_ld_mv(void);
void test_ld_scales(void);

void test_pid_p_only(void);
void test_pid_i_accumulate(void);
void test_pid_d_only(void);
void test_pid_p_limits(void);
void test_pid_antiwindup(void);
void test_pid_int16_saturation(void);
void test_pid_reset_integrator(void);
void test_pid_zero_coefficients(void);
void test_pid_init_formulas(void);

void test_enc_transition_table(void);
void test_enc_forward(void);
void test_enc_backward(void);
void test_enc_quarter_reversal(void);
void test_enc_double_transition(void);
void test_enc_debounce_filter(void);
void test_enc_position_clamps(void);
void test_enc_set(void);
void test_button_short_press(void);
void test_button_long_press(void);
void test_button_long_boundary(void);
void test_button_debounce_boundary(void);
void test_button_debounce_short(void);

void test_crc_reference(void);
void test_defaults(void);
void test_fallback_old_magic(void);
void test_bad_crc(void);
void test_clamps_garbage(void);
void test_roundtrip(void);
void test_layout(void);

void test_cli_help_version(void);
void test_cli_empty_bad(void);
void test_cli_s(void);
void test_cli_mn(void);
void test_cli_tgk(void);
void test_cli_jfhe(void);
void test_cli_pid(void);
void test_cli_o(void);
void test_cli_report(void);
void test_cli_zero(void);
void test_cli_overflow(void);

void test_framework_failure_exit(void);

/** @brief Список тестов: имя для отчёта + тело. */
static const TestCase g_tests[] = {
	{"TEC_C: положительные и 0 °C", test_tec_positive},
	{"TEC_C: отрицательные (trunc к нулю)", test_tec_negative},
	{"TEC_C: границы датчика 100/900", test_tec_limits},
	{"TEC_C: 0 °C и отрицательные границы", test_tec_zero_negative},
	{"LD_MV: отсчёты -> мВ", test_ld_mv},
	{"LD_MV/LD_MA: 0/1/1023", test_ld_scales},

	{"PID: только P", test_pid_p_only},
	{"PID: накопление I", test_pid_i_accumulate},
	{"PID: только D", test_pid_d_only},
	{"PID: клампы P/возврата", test_pid_p_limits},
	{"PID: анти-windup", test_pid_antiwindup},
	{"PID: насыщение int16/int32", test_pid_int16_saturation},
	{"PID: сброс интегратора", test_pid_reset_integrator},
	{"PID: нулевые коэффициенты", test_pid_zero_coefficients},
	{"PID: формулы pid_Init", test_pid_init_formulas},

	{"ENC: 16 переходов таблицы", test_enc_transition_table},
	{"ENC: вращение вперёд", test_enc_forward},
	{"ENC: вращение назад", test_enc_backward},
	{"ENC: реверс четверть-шагов", test_enc_quarter_reversal},
	{"ENC: двойной переход", test_enc_double_transition},
	{"ENC: фильтр дребезга", test_enc_debounce_filter},
	{"ENC: клампы 1..254", test_enc_position_clamps},
	{"ENC: EncoderSet", test_enc_set},
	{"BUTTON: короткое нажатие", test_button_short_press},
	{"BUTTON: длинное нажатие", test_button_long_press},
	{"BUTTON: граница LONG_MS", test_button_long_boundary},
	{"BUTTON: граница DEBOUNCE_MS", test_button_debounce_boundary},
	{"BUTTON: дребезг короче окна", test_button_debounce_short},

	{"EEPROM: эталон CRC-8/MAXIM", test_crc_reference},
	{"EEPROM: дефолты", test_defaults},
	{"EEPROM: старые magic 0xA6/0xA7/0xA8", test_fallback_old_magic},
	{"EEPROM: битый CRC", test_bad_crc},
	{"EEPROM: клампы мусора", test_clamps_garbage},
	{"EEPROM: roundtrip CfgSave/CfgLoad", test_roundtrip},
	{"EEPROM: раскладка 28 байт", test_layout},

	{"CLI: ?/V", test_cli_help_version},
	{"CLI: пустая строка/мусор", test_cli_empty_bad},
	{"CLI: S", test_cli_s},
	{"CLI: M/N", test_cli_mn},
	{"CLI: T/G/K", test_cli_tgk},
	{"CLI: J/F/H/E", test_cli_jfhe},
	{"CLI: ПИД A/B/C/U/W/Y", test_cli_pid},
	{"CLI: O", test_cli_o},
	{"CLI: R-отчёт", test_cli_report},
	{"CLI: Z-отчёт", test_cli_zero},
	{"CLI: переполнение строки", test_cli_overflow},

	{"FRAMEWORK: провал даёт exit 1", test_framework_failure_exit},
};

/** @brief Точка входа: прогнать все тесты и вернуть exit-код. */
int main(void)
{
	unsigned i;

	TestInit();
	for (i = 0; i < sizeof(g_tests) / sizeof(g_tests[0]); i++)
		TestRun(g_tests[i].name, g_tests[i].fn);
	return TestSummary();
}
