/**
 * @file  test_cli.c
 * @brief Юнит-тесты UART-CLI (src/cli.c) через заглушку uart.h
 *
 * Покрыты все команды и их ответы OK/ER, границы диапазонов и выход за них,
 * пустая строка, переполнение строки, неверная буква, отчёты R и Z и разбор
 * AsciiToU16 (в том числе >4 цифр). EEPROM — RAM-мок, UART — stub_uart.c,
 * зависимости main.c/АЦП — stubs.c.
 */
#include "framework.h"

#include <stdint.h>
#include <string.h>

#include "avr/eeprom.h"
#include "board.h"
#include "cli.h"
#include "eeprom_cfg.h"
#include "stub_uart.h"
#include "stubs.h"

/** @brief Выполнить команду и проверить точный ответ. */
#define EXPECT_CLI(line, expected)                                             \
	do {                                                                   \
		const char *l_line_ = (line);                                  \
		StubUartSetLine(l_line_, 0);                                   \
		CliPoll();                                                     \
		TestCheck(strcmp(StubUartOut(), (expected)) == 0, l_line_,      \
			  __FILE__, __LINE__);                                 \
	} while (0)

/** @brief Подготовить мок-EEPROM/глобалы и очистить UART-заглушку. */
static void CliPrepare(void)
{
	EeMockFill(0xFF);
	StubStubsReset();
	CfgLoad();
	StubUartClear();
}

/** @brief Справка и версия прошивки. */
void test_cli_help_version(void)
{
	CliPrepare();
	EXPECT_CLI("?", "A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:E:V:Z:?\n");
	EXPECT_CLI("V", "v" FW_VERSION "\n");
	EXPECT_CLI("?x", "ER\n");
	EXPECT_CLI("V1", "ER\n");
}

/** @brief Пустая строка молчит; неверная буква и мусор — ER. */
void test_cli_empty_bad(void)
{
	CliPrepare();
	StubUartSetLine("", 0);
	CliPoll();
	CHECK_EQ('\0', StubUartOut()[0]);
	EXPECT_CLI("Q", "ER\n");
	EXPECT_CLI("q", "ER\n");
	EXPECT_CLI("123", "ER\n");
	EXPECT_CLI("S", "ER\n");
	EXPECT_CLI("S1x", "ER\n");
}

/** @brief S: уставка ЛД 1..999, за границами и с плохим числом — ER. */
void test_cli_s(void)
{
	CliPrepare();
	EXPECT_CLI("S1", "OK\n");
	CHECK_EQ(1, g_deviceCb.setLdI);
	EXPECT_CLI("S100", "OK\n");
	CHECK_EQ(100, g_deviceCb.setLdI);
	EXPECT_CLI("S999", "OK\n");
	CHECK_EQ(999, g_deviceCb.setLdI);
	EXPECT_CLI("S0", "ER\n");
	EXPECT_CLI("S1000", "ER\n");
	EXPECT_CLI("S9999", "ER\n");
	EXPECT_CLI("S10000", "ER\n"); /* 5 цифр: защита AsciiToU16 */
	EXPECT_CLI("S-1", "ER\n");
	EXPECT_CLI("S", "ER\n");
}

/** @brief M/N: лимиты 1..1023 мА и 1..3000 мВ. */
void test_cli_mn(void)
{
	CliPrepare();
	EXPECT_CLI("M1", "OK\n");
	CHECK_EQ(1, g_deviceCb.maxLdI);
	EXPECT_CLI("M1023", "OK\n");
	CHECK_EQ(1023, g_deviceCb.maxLdI);
	EXPECT_CLI("M0", "ER\n");
	EXPECT_CLI("M1024", "ER\n");
	EXPECT_CLI("M9999", "ER\n");
	EXPECT_CLI("N1", "OK\n");
	CHECK_EQ(1, g_deviceCb.maxLdV);
	EXPECT_CLI("N3000", "OK\n");
	CHECK_EQ(3000, g_deviceCb.maxLdV);
	EXPECT_CLI("N0", "ER\n");
	EXPECT_CLI("N3001", "ER\n");
	EXPECT_CLI("N9999", "ER\n");
}

/** @brief T/G/K: порог, уставка TEC и кламп ШИМ. */
void test_cli_tgk(void)
{
	CliPrepare();
	EXPECT_CLI("T0", "OK\n");
	CHECK_EQ(0, g_cfg.ldThreshold);
	EXPECT_CLI("T254", "OK\n");
	CHECK_EQ(254, g_cfg.ldThreshold);
	EXPECT_CLI("T255", "ER\n");
	EXPECT_CLI("T999", "ER\n");

	EXPECT_CLI("G5", "OK\n");
	CHECK_EQ(5, g_cfg.tecSetpoint);
	EXPECT_CLI("G60", "OK\n");
	CHECK_EQ(60, g_cfg.tecSetpoint);
	EXPECT_CLI("G4", "ER\n");
	EXPECT_CLI("G61", "ER\n");

	EXPECT_CLI("K1", "OK\n");
	CHECK_EQ(1, g_cfg.tecMaxDuty);
	EXPECT_CLI("K255", "OK\n");
	CHECK_EQ(255, g_cfg.tecMaxDuty);
	EXPECT_CLI("K0", "ER\n");
	EXPECT_CLI("K256", "ER\n");
}

/** @brief J/F/H/E: перегрев, вентилятор и шаг энкодера. */
void test_cli_jfhe(void)
{
	CliPrepare();
	EXPECT_CLI("J30", "OK\n");
	CHECK_EQ(30, g_cfg.tecMaxTemp);
	EXPECT_CLI("J80", "OK\n");
	CHECK_EQ(80, g_cfg.tecMaxTemp);
	EXPECT_CLI("J29", "ER\n");
	EXPECT_CLI("J81", "ER\n");

	EXPECT_CLI("F20", "OK\n");
	CHECK_EQ(20, g_cfg.fanSetpoint);
	EXPECT_CLI("F60", "OK\n");
	CHECK_EQ(60, g_cfg.fanSetpoint);
	EXPECT_CLI("F19", "ER\n");
	EXPECT_CLI("F61", "ER\n");

	EXPECT_CLI("H20", "OK\n");
	CHECK_EQ(20, g_cfg.fanMinDuty);
	EXPECT_CLI("H80", "OK\n");
	CHECK_EQ(80, g_cfg.fanMinDuty);
	EXPECT_CLI("H19", "ER\n");
	EXPECT_CLI("H81", "ER\n");

	EXPECT_CLI("E1", "OK\n");
	CHECK_EQ(1, g_cfg.encStepMa);
	EXPECT_CLI("E10", "OK\n");
	CHECK_EQ(10, g_cfg.encStepMa);
	EXPECT_CLI("E0", "ER\n");
	EXPECT_CLI("E11", "ER\n");
}

/** @brief A/B/C/U/W/Y: шесть коэффициентов ПИД 0..99 и вызов PidApply. */
void test_cli_pid(void)
{
	CliPrepare();
	EXPECT_CLI("A0", "OK\n");
	CHECK_EQ(0, g_cfg.ldP);
	EXPECT_CLI("B50", "OK\n");
	CHECK_EQ(50, g_cfg.ldI);
	EXPECT_CLI("C99", "OK\n");
	CHECK_EQ(99, g_cfg.ldD);
	EXPECT_CLI("U7", "OK\n");
	CHECK_EQ(7, g_cfg.tecP);
	EXPECT_CLI("W2", "OK\n");
	CHECK_EQ(2, g_cfg.tecI);
	EXPECT_CLI("Y99", "OK\n");
	CHECK_EQ(99, g_cfg.tecD);
	CHECK_EQ(6, StubPidApplyCount());
	EXPECT_CLI("A100", "ER\n");
	CHECK_EQ(0, g_cfg.ldP);
	EXPECT_CLI("A-1", "ER\n");
	EXPECT_CLI("Wx", "ER\n");
	CHECK_EQ(6, StubPidApplyCount());
}

/** @brief O: переключение режима без аргумента; с аргументом — ER. */
void test_cli_o(void)
{
	CliPrepare();
	EXPECT_CLI("O", "OK\n");
	CHECK_EQ(1, StubEditToggleCount());
	EXPECT_CLI("O1", "ER\n");
	CHECK_EQ(1, StubEditToggleCount());
}

/** @brief R: CSV-отчёт — точные поля и формат, отрицательная температура. */
void test_cli_report(void)
{
	CliPrepare();
	g_deviceCb.setLdI = 123;
	g_deviceCb.currentLdI = 45;
	g_deviceCb.currentLdV = 678;
	g_deviceCb.deviceState = CONTROL_LD_CURRENT;
	g_deviceCb.maxLdI = 300;
	g_deviceCb.maxLdV = 2500;
	g_cfg.ldThreshold = 7;
	g_cfg.tecSetpoint = 25;
	g_tecTempC = -5;
	OCR1AL = 200;
	OCR1BL = 150;
	EXPECT_CLI("R", "I123 C45 V678 D200 S10 L300 2500 T7 X25 H150 B-5\n");
	EXPECT_CLI("R1", "ER\n");
}

/** @brief Z: zero/p2p калибровки АЦП и флаг подозрительности '!'. */
void test_cli_zero(void)
{
	CliPrepare();
	g_adcZero[0] = -3;
	g_adcZero[1] = 5;
	g_adcNoiseP2p[0] = 2;
	g_adcNoiseP2p[1] = 4;
	g_adcZeroSuspicious = 0;
	EXPECT_CLI("Z", "Z-3 5 P2 4\n");
	g_adcZeroSuspicious = 1;
	EXPECT_CLI("Z", "Z-3 5 P2 4 !\n");
	g_adcZero[0] = 63;
	g_adcZero[1] = -63;
	g_adcNoiseP2p[0] = 255;
	g_adcNoiseP2p[1] = 0;
	g_adcZeroSuspicious = 0;
	EXPECT_CLI("Z", "Z63 -63 P255 0\n");
	EXPECT_CLI("Z1", "ER\n");
}

/** @brief Переполнение строки (флаг UartLineOverflow) — ER до разбора. */
void test_cli_overflow(void)
{
	CliPrepare();
	StubUartSetLine("S100", 1);
	CliPoll();
	CHECK_TRUE(strcmp(StubUartOut(), "ER\n") == 0);
	CHECK_EQ(1, g_deviceCb.setLdI); /* команда не выполнилась */
}
