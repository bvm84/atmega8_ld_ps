/**
 * @file  eeprom_cfg.c
 * @brief Конфигурация в EEPROM: загрузка с проверкой целостности и запись
 *
 * Хранятся лимиты ЛД (maxLdI/maxLdV), порог ldThreshold, поля TEC
 * (tecSetpoint/tecMaxDuty/tecMaxTemp), шесть коэффициентов ПИД петель ЛД и
 * TEC, уставка/полка вентилятора и шаг энкодера — формат v5. Одна
 * упакованная запись по адресу EEPROM_CFG_ADDR; раскладка байт — в
 * eeprom_cfg.h.
 *
 * CRC — CRC-8/MAXIM (Dallas/Maxim): отражённый полином 0x8C, init 0, без
 * финального XOR. Вместе с magic-байтом ловит и стёртую (нулевую), и
 * испорченную запись.
 */
#include <avr/eeprom.h>
#include <stddef.h>
#include "board.h"
#include "eeprom_cfg.h"

/** Активная конфигурация в SRAM (после CfgLoad — уже заклемпленная). */
EepromCfgData g_cfg;

/**
 * @brief CRC-8/MAXIM по массиву байт
 * @param p_data начало данных
 * @param p_len длина
 * @return контрольная сумма
 */
static uint8_t cfg_crc8(const uint8_t *p_data, uint8_t p_len) {
	uint8_t crc = 0;

	while (p_len--) {
		crc ^= *p_data++;
		for (uint8_t bit = 0; bit < 8; bit++)
			crc = (crc & 0x01u) ? (uint8_t)((crc >> 1) ^ 0x8Cu)
					    : (uint8_t)(crc >> 1);
	}
	return crc;
}

/**
 * @brief Прочитать запись EEPROM побайтно
 *
 * Структура упакована, но побайтное чтение через avr-libc остаётся
 * корректным даже при невыгодном выравнивании.
 *
 * @param p_raw приёмник сырой записи
 */
static void cfg_read_raw(EepromCfg *p_raw) {
	uint8_t *p = (uint8_t *)p_raw;

	for (uint8_t i = 0; i < sizeof(*p_raw); i++)
		p[i] = eeprom_read_byte((const uint8_t *)(EEPROM_CFG_ADDR + i));
}

/**
 * @brief Заклемпить 16-битное поле при загрузке
 *
 * Устаревшая запись не должна ни отключить защиту (0), ни выйти за
 * физический диапазон. Дефолты уже лежат внутри границ, поэтому CfgLoad()
 * клемпит все поля единообразно.
 *
 * @param p_value значение из EEPROM
 * @param p_min нижняя граница
 * @param p_max верхняя граница
 * @return значение в пределах [p_min, p_max]
 */
static uint16_t cfg_clamp(uint16_t p_value, uint16_t p_min, uint16_t p_max) {
	if (p_value < p_min) return p_min;
	if (p_value > p_max) return p_max;
	return p_value;
}

/**
 * @brief Заклемпить коэффициент ПИД
 *
 * Коэффициенты в EEPROM — int8: отрицательное или завышенное значение не
 * должно дойти до pid_Init() (делители — P+1 / I+1).
 *
 * @param p_value значение из EEPROM
 * @return значение в пределах 0..PID_LIMIT
 */
static int8_t cfg_clamp_pid(int8_t p_value) {
	if (p_value < 0) return 0;
	if (p_value > PID_LIMIT) return PID_LIMIT;
	return p_value;
}

/**
 * @brief Заполнить g_cfg заводскими значениями из board.h
 *
 * Используется, когда запись в EEPROM отсутствует или не прошла
 * magic/CRC-проверку.
 */
static void cfg_defaults(void) {
	g_cfg.maxLdI = LD_MAX_CURRENT_MA;
	g_cfg.maxLdV = LD_MAX_VOLTAGE_MV;
	g_cfg.ldThreshold = 0;
	g_cfg.tecSetpoint = TEC_DEFAULT_SETPOINT_C;
	g_cfg.tecMaxDuty = TEC_DEFAULT_MAX_DUTY;
	g_cfg.tecMaxTemp = TEC_DEFAULT_MAX_TEMP_C;
	g_cfg.ldP = P_FACTOR;
	g_cfg.ldI = I_FACTOR;
	g_cfg.ldD = D_FACTOR;
	g_cfg.tecP = TEC_P_FACTOR;
	g_cfg.tecI = TEC_I_FACTOR;
	g_cfg.tecD = TEC_D_FACTOR;
	g_cfg.fanSetpoint = FAN_DEFAULT_SETPOINT_C;
	g_cfg.fanMinDuty = FAN_DEFAULT_MIN_DUTY;
	g_cfg.encStepMa = LD_ENC_STEP_DEFAULT_MA;
	g_cfg.valid = 0;
}

/**
 * @brief Загрузить конфигурацию из EEPROM
 *
 * При неверной magic/CRC заполняет g_cfg дефолтами. Корректную запись всё
 * равно клемпит по пределам board.h: мусор, случайно прошедший CRC, не
 * должен отключать защиты.
 */
void CfgLoad(void) {
	EepromCfg raw;

	cfg_read_raw(&raw);
	if (raw.magic != EEPROM_CFG_MAGIC ||
	    raw.crc != cfg_crc8((const uint8_t *)&raw,
				(uint8_t)offsetof(EepromCfg, crc))) {
		cfg_defaults();
		return;
	}

	g_cfg.maxLdI = cfg_clamp(raw.maxLdI, 1u, LD_MAX_CURRENT_LIMIT_MA);
	g_cfg.maxLdV = cfg_clamp(raw.maxLdV, 1u, LD_MAX_VOLTAGE_LIMIT_MV);
	/* У порога пока нет аппаратного предела (резерв, 0..254 мА). */
	g_cfg.ldThreshold = cfg_clamp(raw.ldThreshold, 0u, 254u);
	g_cfg.tecSetpoint = cfg_clamp(raw.tecSetpoint, TEC_SETPOINT_LIMIT_MIN_C,
				      TEC_SETPOINT_LIMIT_MAX_C);
	g_cfg.tecMaxDuty = cfg_clamp(raw.tecMaxDuty, TEC_DUTY_LIMIT_MIN,
				     TEC_DUTY_LIMIT_MAX);
	g_cfg.tecMaxTemp = cfg_clamp(raw.tecMaxTemp, TEC_TEMP_LIMIT_MIN_C,
				     TEC_TEMP_LIMIT_MAX_C);
	/* Коэффициенты ПИД в EEPROM — int8, клемпятся все шесть одним циклом
	 * (цикл короче шести развёрнутых последовательностей min/max). */
	for (uint8_t i = 0; i < 6; i++)
		(&g_cfg.ldP)[i] = cfg_clamp_pid((&raw.ldP)[i]);
	/* Поля вентилятора (v4). Уставка намеренно независима от TEC:
	 * fanSetpoint > tecSetpoint — только рекомендация (см. board.h). */
	g_cfg.fanSetpoint = cfg_clamp(raw.fanSetpoint, FAN_SETPOINT_LIMIT_MIN_C,
				      FAN_SETPOINT_LIMIT_MAX_C);
	/* fanMinDuty — 8-битное поле: клемпим в 8-битной арифметике
	 * (cfg_clamp работает с 16 битами). */
	uint8_t minDuty = raw.fanMinDuty;
	if (minDuty < FAN_DUTY_LIMIT_MIN)
		minDuty = FAN_DUTY_LIMIT_MIN;
	else if (minDuty > FAN_DUTY_LIMIT_MAX)
		minDuty = FAN_DUTY_LIMIT_MAX;
	g_cfg.fanMinDuty = minDuty;
	/* Шаг энкодера (v5) — 8-битный: клемпим тоже в 8-битной арифметике. */
	uint8_t encStep = raw.encStepMa;
	if (encStep < LD_ENC_STEP_MA_MIN)
		encStep = LD_ENC_STEP_MA_MIN;
	else if (encStep > LD_ENC_STEP_MA_MAX)
		encStep = LD_ENC_STEP_MA_MAX;
	g_cfg.encStepMa = encStep;
	g_cfg.valid = 1;
}

/*
 * Сохранить конфигурацию в EEPROM.
 *
 * Пишет всю запись заново: лимиты ЛД берутся из аргументов, остальные поля
 * — из g_cfg. Используется eeprom_update_byte, поэтому неизменившиеся
 * байты не изнашиваются.
 *
 * maxLdI — лимит тока ЛД (мА), maxLdV — лимит напряжения ЛД (мВ).
 */
void CfgSave(uint16_t maxLdI, uint16_t maxLdV) {
	EepromCfg raw;
	const uint8_t *p = (const uint8_t *)&raw;

	raw.magic = EEPROM_CFG_MAGIC;
	raw.maxLdI = maxLdI;
	raw.maxLdV = maxLdV;
	raw.ldThreshold = g_cfg.ldThreshold;
	raw.tecSetpoint = g_cfg.tecSetpoint;
	raw.tecMaxDuty = g_cfg.tecMaxDuty;
	raw.tecMaxTemp = g_cfg.tecMaxTemp;
	raw.reserved = 0;
	for (uint8_t i = 0; i < 6; i++)
		(&raw.ldP)[i] = (&g_cfg.ldP)[i];
	raw.reserved2 = 0;
	raw.fanSetpoint = g_cfg.fanSetpoint;
	raw.fanMinDuty = g_cfg.fanMinDuty;
	raw.reserved3 = 0;
	raw.reserved4 = 0;
	raw.encStepMa = g_cfg.encStepMa;
	raw.crc = cfg_crc8(p, (uint8_t)offsetof(EepromCfg, crc));

	for (uint8_t i = 0; i < sizeof(raw); i++)
		eeprom_update_byte((uint8_t *)(EEPROM_CFG_ADDR + i), p[i]);

	g_cfg.maxLdI = maxLdI;
	g_cfg.maxLdV = maxLdV;
	g_cfg.valid = 1;
}
