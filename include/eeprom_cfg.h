/**
 * @file  eeprom_cfg.h
 * @brief Раскладка конфигурации в EEPROM (v5) и интерфейс CfgLoad/CfgSave
 */
#ifndef __EEPROM_CFG_H__
#define __EEPROM_CFG_H__
#include <stdint.h>
#include <stddef.h>

/* Блок конфигурации в начале EEPROM ATmega8.
 * Раскладка v5 (packed, little-endian, 28 байт):
 *   0: magic        = EEPROM_CFG_MAGIC (0xA9)
 *   1: maxLdI       (мА)
 *   3: maxLdV       (мВ)
 *   5: ldThreshold  (резерв, пока 0)
 *   7: tecSetpoint  (°C, уставка TEC)
 *   9: tecMaxDuty   (кламп ШИМ TEC)
 *  11: tecMaxTemp   (°C, порог перегрева ЛД)
 *  13: reserved     (старый CRC v2, пишется 0)
 *  14: ldP          (int8, 0..PID_LIMIT)
 *  15: ldI          (int8, 0..PID_LIMIT; 0 допустим, делитель I+1)
 *  16: ldD          (int8, 0..PID_LIMIT)
 *  17: tecP         (int8, 0..PID_LIMIT)
 *  18: tecI         (int8, 0..PID_LIMIT)
 *  19: tecD         (int8, 0..PID_LIMIT)
 *  20: reserved2    (CRC v3, оставлен как слот роста, пишется 0)
 *  21: fanSetpoint  (°C, уставка ПИД вентилятора)
 *  23: fanMinDuty   (% 20..80 от 32-шагового ШИМ вентилятора)
 *  24: reserved3    (слот роста, пишется 0)
 *  25: reserved4    (CRC v4, оставлен как слот роста, пишется 0)
 *  26: encStepMa    (u8, шаг энкодера ЛД 1..10 мА на детент)
 *  27: crc          CRC-8/MAXIM по байтам 0..26 (полином 0x8C отражённый, init 0)
 * Префикс v4 (байты 0..24) не менялся, вырос только хвост. Запись v4
 * (magic 0xA8), v3 (0xA7), v2 (0xA6), а также стёртая/битая EEPROM не
 * проходят проверку magic/CRC, поэтому CfgLoad() откатывается на безопасные
 * дефолты board.h (включая вентилятор 30 °C / 35 % и encStepMa 1). */
#define EEPROM_CFG_ADDR 0u /**< Адрес записи в EEPROM. */
#define EEPROM_CFG_MAGIC 0xA9u /**< Сигнатура актуальной версии записи. */

/** Сырая упакованная запись в EEPROM (байтовая раскладка — в комментарии выше). */
typedef struct __attribute__((packed)) eeprom_cfg {
	uint8_t magic; /**< Сигнатура EEPROM_CFG_MAGIC. */
	uint16_t maxLdI; /**< Лимит тока ЛД, мА. */
	uint16_t maxLdV; /**< Лимит напряжения ЛД, мВ. */
	uint16_t ldThreshold; /**< Пороговый ток (резерв). */
	uint16_t tecSetpoint; /**< Уставка TEC, °C. */
	uint16_t tecMaxDuty; /**< Кламп ШИМ TEC. */
	uint16_t tecMaxTemp; /**< Порог перегрева ЛД, °C. */
	uint8_t reserved; /**< Старый CRC v2, пишется 0. */
	int8_t ldP; /**< P петли ЛД. */
	int8_t ldI; /**< I петли ЛД. */
	int8_t ldD; /**< D петли ЛД. */
	int8_t tecP; /**< P петли TEC. */
	int8_t tecI; /**< I петли TEC. */
	int8_t tecD; /**< D петли TEC. */
	uint8_t reserved2; /**< Слот роста (CRC v3), пишется 0. */
	uint16_t fanSetpoint; /**< Уставка вентилятора, °C. */
	uint8_t fanMinDuty; /**< Полка старта вентилятора, %. */
	uint8_t reserved3; /**< Слот роста, пишется 0. */
	uint8_t reserved4; /**< Слот роста (CRC v4), пишется 0. */
	uint8_t encStepMa; /**< Шаг энкодера ЛД, мА на детент. */
	uint8_t crc; /**< CRC-8 записи. */
} EepromCfg; /**< Сырая запись конфигурации в EEPROM. */

_Static_assert(offsetof(EepromCfg, ldP) == 14, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, tecP) == 17, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, tecD) == 19, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, fanSetpoint) == 21, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, fanMinDuty) == 23, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, encStepMa) == 26, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, crc) == 27, "EEPROM config layout changed");
_Static_assert(sizeof(EepromCfg) == 28, "EEPROM config layout changed");

/* SRAM-копия активной конфигурации (при плохой EEPROM — дефолты).
 * Все значения уже заклемплены по пределам board.h силами CfgLoad(). */
/** Активная конфигурация в SRAM. */
typedef struct eeprom_cfg_data {
	uint16_t maxLdI; /**< Лимит тока ЛД, мА. */
	uint16_t maxLdV; /**< Лимит напряжения ЛД, мВ. */
	uint16_t ldThreshold; /**< Пороговый ток (резерв). */
	uint16_t tecSetpoint; /**< Уставка TEC, °C. */
	uint16_t tecMaxDuty; /**< Кламп ШИМ TEC. */
	uint16_t tecMaxTemp; /**< Порог перегрева ЛД, °C. */
	int8_t ldP; /**< P петли ЛД. */
	int8_t ldI; /**< I петли ЛД. */
	int8_t ldD; /**< D петли ЛД. */
	int8_t tecP; /**< P петли TEC. */
	int8_t tecI; /**< I петли TEC. */
	int8_t tecD; /**< D петли TEC. */
	uint16_t fanSetpoint; /**< Уставка ПИД вентилятора, °C. */
	uint8_t fanMinDuty; /**< Полка старта, % от 32-шагового ШИМ. */
	uint8_t encStepMa; /**< Шаг энкодера ЛД, мА на детент. */
	uint8_t valid; /**< 1 — значения пришли из записи с верными magic/CRC. */
} EepromCfgData;

/** Активная конфигурация (заполняется CfgLoad, правится CLI/энкодером). */
extern EepromCfgData g_cfg;

/* CfgLoad/CfgSave/cli.c обходят шесть коэффициентов как один блок. */
_Static_assert(offsetof(EepromCfgData, tecD) == offsetof(EepromCfgData, ldP) + 5,
	       "g_cfg PID block is not contiguous");
/* Поля вентилятора (v4): main.c и тест-обвязка читают их по этим смещениям. */
_Static_assert(offsetof(EepromCfgData, fanSetpoint) == 18, "g_cfg layout changed");
_Static_assert(offsetof(EepromCfgData, fanMinDuty) == 20, "g_cfg layout changed");
_Static_assert(offsetof(EepromCfgData, encStepMa) == 21, "g_cfg layout changed");
_Static_assert(offsetof(EepromCfgData, valid) == 22, "g_cfg layout changed");

/**
 * @brief Прочитать EEPROM, проверить целостность и заклемпить поля
 *
 * При неверных magic/CRC заполняет g_cfg дефолтами (300 мА / 2500 мВ / 0 /
 * 25 °C / 200 / 45 °C / 2-0-0 / 8-2-0 / вентилятор 30 °C-35 % / encStepMa 1).
 */
void CfgLoad(void);

/**
 * @brief Записать всю запись в EEPROM
 *
 * Лимиты ЛД берутся из аргументов, остальное — из g_cfg. Пишет через
 * eeprom_update_byte, поэтому неизменившиеся байты не изнашиваются.
 *
 * @param maxLdI лимит тока ЛД, мА
 * @param maxLdV лимит напряжения ЛД, мВ
 */
void CfgSave(uint16_t maxLdI, uint16_t maxLdV);

#endif
