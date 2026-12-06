/**
 * @file  test_eeprom.c
 * @brief Юнит-тесты конфигурации EEPROM (src/eeprom_cfg.c)
 *
 * Эталон CRC-8/MAXIM ("123456789" = 0xA1), дефолты при стёртой/битой
 * EEPROM, откат для старых magic 0xA6/0xA7/0xA8, клампы мусорных полей с
 * валидным CRC, roundtrip CfgSave->CfgLoad и побайтовая раскладка 28 байт.
 */
#include "framework.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "avr/eeprom.h"
#include "board.h"
#include "eeprom_cfg.h"

/**
 * @brief Эталонный CRC-8/MAXIM (полином 0x8C отражённый, init 0)
 * @param p_data данные
 * @param p_len длина
 * @return CRC
 */
static uint8_t RefCrc8(const uint8_t *p_data, uint8_t p_len)
{
	uint8_t crc = 0;

	while (p_len--) {
		uint8_t bit;

		crc ^= *p_data++;
		for (bit = 0; bit < 8u; bit++) {
			crc = (crc & 0x01u) ? (uint8_t)((crc >> 1) ^ 0x8Cu)
					    : (uint8_t)(crc >> 1);
		}
	}
	return crc;
}

/**
 * @brief Записать сырую запись в начало мок-EEPROM
 * @param p_raw запись (28 байт)
 */
static void WriteRaw(const EepromCfg *p_raw)
{
	const uint8_t *p_bytes = (const uint8_t *)p_raw;
	uint8_t i;

	for (i = 0; i < sizeof(*p_raw); i++) EeMockBuf[i] = p_bytes[i];
}

/**
 * @brief Заполнить запись нулями, выставить magic и корректный CRC
 * @param p_raw запись
 * @param p_magic сигнатура
 */
static void RawSeal(EepromCfg *p_raw, uint8_t p_magic)
{
	p_raw->magic = p_magic;
	p_raw->crc = RefCrc8((const uint8_t *)p_raw,
			     (uint8_t)offsetof(EepromCfg, crc));
}

/** @brief Эталонный вектор CRC-8/MAXIM и совпадение с прошивкой (CfgSave). */
void test_crc_reference(void)
{
	static const uint8_t check[] = "123456789";

	CHECK_EQ(0xA1, RefCrc8(check, 9u));

	EeMockFill(0xFF);
	CfgLoad();
	CfgSave(456, 1234);
	CHECK_EQ(0xA9, EeMockBuf[0]);
	CHECK_EQ(RefCrc8(EeMockBuf, 27u), EeMockBuf[27]);
	/* CRC прошивки должен быть именно эталонным MAXIM. */
	CHECK_EQ(0xA1, RefCrc8(check, 9u));
}

/** @brief Стёртая (0xFF) и нулевая EEPROM дают дефолты board.h. */
void test_defaults(void)
{
	EeMockFill(0xFF);
	CfgLoad();
	CHECK_EQ(0, g_cfg.valid);
	CHECK_EQ(LD_MAX_CURRENT_MA, g_cfg.maxLdI);
	CHECK_EQ(LD_MAX_VOLTAGE_MV, g_cfg.maxLdV);
	CHECK_EQ(0, g_cfg.ldThreshold);
	CHECK_EQ(TEC_DEFAULT_SETPOINT_C, g_cfg.tecSetpoint);
	CHECK_EQ(TEC_DEFAULT_MAX_DUTY, g_cfg.tecMaxDuty);
	CHECK_EQ(TEC_DEFAULT_MAX_TEMP_C, g_cfg.tecMaxTemp);
	CHECK_EQ(P_FACTOR, g_cfg.ldP);
	CHECK_EQ(I_FACTOR, g_cfg.ldI);
	CHECK_EQ(D_FACTOR, g_cfg.ldD);
	CHECK_EQ(TEC_P_FACTOR, g_cfg.tecP);
	CHECK_EQ(TEC_I_FACTOR, g_cfg.tecI);
	CHECK_EQ(TEC_D_FACTOR, g_cfg.tecD);
	CHECK_EQ(FAN_DEFAULT_SETPOINT_C, g_cfg.fanSetpoint);
	CHECK_EQ(FAN_DEFAULT_MIN_DUTY, g_cfg.fanMinDuty);
	CHECK_EQ(LD_ENC_STEP_DEFAULT_MA, g_cfg.encStepMa);

	EeMockFill(0x00);
	CfgLoad();
	CHECK_EQ(0, g_cfg.valid);
	CHECK_EQ(LD_MAX_CURRENT_MA, g_cfg.maxLdI);
	CHECK_EQ(LD_MAX_VOLTAGE_MV, g_cfg.maxLdV);
}

/** @brief Старые magic 0xA6/0xA7/0xA8 с валидным CRC откатываются на дефолты. */
void test_fallback_old_magic(void)
{
	static const uint8_t magics[] = {0xA6u, 0xA7u, 0xA8u};
	uint8_t i;

	for (i = 0; i < sizeof(magics); i++) {
		EepromCfg raw;

		memset(&raw, 0, sizeof(raw));
		raw.maxLdI = 55u;
		RawSeal(&raw, magics[i]);
		WriteRaw(&raw);
		CfgLoad();
		CHECK_EQ(0, g_cfg.valid);
		CHECK_EQ(LD_MAX_CURRENT_MA, g_cfg.maxLdI);
	}
}

/** @brief Битая EEPROM (плохой CRC при верном magic) -> дефолты. */
void test_bad_crc(void)
{
	EepromCfg raw;

	memset(&raw, 0, sizeof(raw));
	RawSeal(&raw, EEPROM_CFG_MAGIC);
	raw.crc ^= 0x5Au;
	WriteRaw(&raw);
	CfgLoad();
	CHECK_EQ(0, g_cfg.valid);
	CHECK_EQ(LD_MAX_CURRENT_MA, g_cfg.maxLdI);
}

/** @brief Мусорные поля с валидным CRC клемпятся к пределам board.h. */
void test_clamps_garbage(void)
{
	EepromCfg raw;

	memset(&raw, 0, sizeof(raw));
	raw.maxLdI = 0u;
	raw.maxLdV = 0u;
	raw.ldThreshold = 999u;
	raw.tecSetpoint = 0u;
	raw.tecMaxDuty = 0u;
	raw.tecMaxTemp = 0u;
	raw.ldP = -5;
	raw.ldI = 120;
	raw.ldD = -1;
	raw.tecP = 99;
	raw.tecI = 100;
	raw.tecD = -128;
	raw.fanSetpoint = 0u;
	raw.fanMinDuty = 5u;
	raw.encStepMa = 0u;
	RawSeal(&raw, EEPROM_CFG_MAGIC);
	WriteRaw(&raw);
	CfgLoad();
	CHECK_EQ(1, g_cfg.valid);
	CHECK_EQ(1, g_cfg.maxLdI);
	CHECK_EQ(1, g_cfg.maxLdV);
	CHECK_EQ(254, g_cfg.ldThreshold);
	CHECK_EQ(TEC_SETPOINT_LIMIT_MIN_C, g_cfg.tecSetpoint);
	CHECK_EQ(TEC_DUTY_LIMIT_MIN, g_cfg.tecMaxDuty);
	CHECK_EQ(TEC_TEMP_LIMIT_MIN_C, g_cfg.tecMaxTemp);
	CHECK_EQ(0, g_cfg.ldP);
	CHECK_EQ(PID_LIMIT, g_cfg.ldI);
	CHECK_EQ(0, g_cfg.ldD);
	CHECK_EQ(99, g_cfg.tecP);
	CHECK_EQ(PID_LIMIT, g_cfg.tecI);
	CHECK_EQ(0, g_cfg.tecD);
	CHECK_EQ(FAN_SETPOINT_LIMIT_MIN_C, g_cfg.fanSetpoint);
	CHECK_EQ(FAN_DUTY_LIMIT_MIN, g_cfg.fanMinDuty);
	CHECK_EQ(LD_ENC_STEP_MA_MIN, g_cfg.encStepMa);

	memset(&raw, 0, sizeof(raw));
	raw.maxLdI = 5000u;
	raw.maxLdV = 9999u;
	raw.ldThreshold = 300u;
	raw.tecSetpoint = 100u;
	raw.tecMaxDuty = 1000u;
	raw.tecMaxTemp = 200u;
	raw.ldP = 100;
	raw.ldI = 100;
	raw.ldD = 100;
	raw.tecP = 100;
	raw.tecI = 100;
	raw.tecD = 100;
	raw.fanSetpoint = 100u;
	raw.fanMinDuty = 200u;
	raw.encStepMa = 50u;
	RawSeal(&raw, EEPROM_CFG_MAGIC);
	WriteRaw(&raw);
	CfgLoad();
	CHECK_EQ(LD_MAX_CURRENT_LIMIT_MA, g_cfg.maxLdI);
	CHECK_EQ(LD_MAX_VOLTAGE_LIMIT_MV, g_cfg.maxLdV);
	CHECK_EQ(254, g_cfg.ldThreshold);
	CHECK_EQ(TEC_SETPOINT_LIMIT_MAX_C, g_cfg.tecSetpoint);
	CHECK_EQ(TEC_DUTY_LIMIT_MAX, g_cfg.tecMaxDuty);
	CHECK_EQ(TEC_TEMP_LIMIT_MAX_C, g_cfg.tecMaxTemp);
	CHECK_EQ(PID_LIMIT, g_cfg.ldP);
	CHECK_EQ(PID_LIMIT, g_cfg.tecD);
	CHECK_EQ(FAN_SETPOINT_LIMIT_MAX_C, g_cfg.fanSetpoint);
	CHECK_EQ(FAN_DUTY_LIMIT_MAX, g_cfg.fanMinDuty);
	CHECK_EQ(LD_ENC_STEP_MA_MAX, g_cfg.encStepMa);
}

/** @brief Roundtrip: CfgSave -> CfgLoad возвращает те же значения. */
void test_roundtrip(void)
{
	EepromCfgData expect;

	EeMockFill(0xFF);
	CfgLoad();
	memset(&expect, 0, sizeof(expect));
	expect.maxLdI = 456;
	expect.maxLdV = 1234;
	expect.ldThreshold = 33;
	expect.tecSetpoint = 30;
	expect.tecMaxDuty = 180;
	expect.tecMaxTemp = 55;
	expect.ldP = 3;
	expect.ldI = 4;
	expect.ldD = 5;
	expect.tecP = 6;
	expect.tecI = 7;
	expect.tecD = 8;
	expect.fanSetpoint = 40;
	expect.fanMinDuty = 45;
	expect.encStepMa = 5;

	g_cfg = expect;
	CfgSave(expect.maxLdI, expect.maxLdV);
	memset(&g_cfg, 0, sizeof(g_cfg));
	CfgLoad();

	CHECK_EQ(1, g_cfg.valid);
	CHECK_EQ(expect.maxLdI, g_cfg.maxLdI);
	CHECK_EQ(expect.maxLdV, g_cfg.maxLdV);
	CHECK_EQ(expect.ldThreshold, g_cfg.ldThreshold);
	CHECK_EQ(expect.tecSetpoint, g_cfg.tecSetpoint);
	CHECK_EQ(expect.tecMaxDuty, g_cfg.tecMaxDuty);
	CHECK_EQ(expect.tecMaxTemp, g_cfg.tecMaxTemp);
	CHECK_EQ(expect.ldP, g_cfg.ldP);
	CHECK_EQ(expect.ldI, g_cfg.ldI);
	CHECK_EQ(expect.ldD, g_cfg.ldD);
	CHECK_EQ(expect.tecP, g_cfg.tecP);
	CHECK_EQ(expect.tecI, g_cfg.tecI);
	CHECK_EQ(expect.tecD, g_cfg.tecD);
	CHECK_EQ(expect.fanSetpoint, g_cfg.fanSetpoint);
	CHECK_EQ(expect.fanMinDuty, g_cfg.fanMinDuty);
	CHECK_EQ(expect.encStepMa, g_cfg.encStepMa);
}

/** @brief Раскладка v5: 28 байт, смещения полей и little-endian запись. */
void test_layout(void)
{
	EepromCfg raw;
	EepromCfgData cfg;

	CHECK_EQ(28, sizeof(EepromCfg));
	CHECK_EQ(0, offsetof(EepromCfg, magic));
	CHECK_EQ(1, offsetof(EepromCfg, maxLdI));
	CHECK_EQ(3, offsetof(EepromCfg, maxLdV));
	CHECK_EQ(5, offsetof(EepromCfg, ldThreshold));
	CHECK_EQ(7, offsetof(EepromCfg, tecSetpoint));
	CHECK_EQ(9, offsetof(EepromCfg, tecMaxDuty));
	CHECK_EQ(11, offsetof(EepromCfg, tecMaxTemp));
	CHECK_EQ(13, offsetof(EepromCfg, reserved));
	CHECK_EQ(14, offsetof(EepromCfg, ldP));
	CHECK_EQ(20, offsetof(EepromCfg, reserved2));
	CHECK_EQ(21, offsetof(EepromCfg, fanSetpoint));
	CHECK_EQ(23, offsetof(EepromCfg, fanMinDuty));
	CHECK_EQ(24, offsetof(EepromCfg, reserved3));
	CHECK_EQ(25, offsetof(EepromCfg, reserved4));
	CHECK_EQ(26, offsetof(EepromCfg, encStepMa));
	CHECK_EQ(27, offsetof(EepromCfg, crc));

	EeMockFill(0xFF);
	CfgLoad();
	memset(&cfg, 0, sizeof(cfg));
	cfg.ldThreshold = 0;
	cfg.tecSetpoint = 25;
	cfg.tecMaxDuty = 200;
	cfg.tecMaxTemp = 45;
	cfg.ldP = 2;
	cfg.fanSetpoint = 30;
	cfg.fanMinDuty = 35;
	cfg.encStepMa = 1;
	g_cfg = cfg;
	CfgSave(456, 1234);

	CHECK_EQ(0xA9, EeMockBuf[0]);
	CHECK_EQ(0xC8, EeMockBuf[1]); /* 456 = 0x01C8, little-endian */
	CHECK_EQ(0x01, EeMockBuf[2]);
	CHECK_EQ(0xD2, EeMockBuf[3]); /* 1234 = 0x04D2 */
	CHECK_EQ(0x04, EeMockBuf[4]);
	CHECK_EQ(0, EeMockBuf[13]); /* reserved-слоты пишутся нулём */
	CHECK_EQ(0, EeMockBuf[20]);
	CHECK_EQ(0, EeMockBuf[24]);
	CHECK_EQ(0, EeMockBuf[25]);
	CHECK_EQ(35, EeMockBuf[23]);
	CHECK_EQ(1, EeMockBuf[26]);
	CHECK_EQ(RefCrc8(EeMockBuf, 27u), EeMockBuf[27]);

	/* Прочитать обратно побайтно, как это делает CfgLoad. */
	{
		uint8_t i;

		for (i = 0; i < sizeof(raw); i++)
			((uint8_t *)&raw)[i] = EeMockBuf[i];
	}
	CHECK_EQ(456, raw.maxLdI);
	CHECK_EQ(1234, raw.maxLdV);
	CHECK_EQ(0xA9, raw.magic);
}
