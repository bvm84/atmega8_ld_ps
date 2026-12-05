#ifndef __EEPROM_CFG_H__
#define __EEPROM_CFG_H__
#include <stdint.h>

/* Persistent configuration block at the start of the ATmega8 EEPROM.
 * Layout (packed, little-endian, 8 bytes):
 *   0: magic        = EEPROM_CFG_MAGIC
 *   1: maxLdI       (mA)
 *   3: maxLdV       (mV)
 *   5: ldThreshold  (reserved, 0 for now)
 *   7: crc          CRC-8/MAXIM over bytes 0..6 (poly 0x8C reflected, init 0)
 * Unprogrammed/erased EEPROM is 0xFF (or 0x00 in simavr with no .eeprom
 * section): magic/CRC then fail and CfgLoad() returns the safe defaults. */
#define EEPROM_CFG_ADDR 0u
#define EEPROM_CFG_MAGIC 0xA5u

typedef struct __attribute__((packed)) eeprom_cfg {
	uint8_t magic;
	uint16_t maxLdI;
	uint16_t maxLdV;
	uint16_t ldThreshold;
	uint8_t crc;
} EepromCfg;

/* SRAM copy of the active configuration (load defaults when EEPROM is bad). */
typedef struct eeprom_cfg_data {
	uint16_t maxLdI;
	uint16_t maxLdV;
	uint16_t ldThreshold;
	uint8_t valid; /* 1 = values came from a CRC/magic-valid record */
} EepromCfgData;

extern EepromCfgData g_cfg;

/* Reads + validates EEPROM; on bad magic/CRC fills g_cfg with board.h
 * defaults (LD_MAX_CURRENT_MA / LD_MAX_VOLTAGE_MV / threshold 0). */
void CfgLoad(void);

/* Writes the record with eeprom_update_byte (no wear on unchanged bytes). */
void CfgSave(uint16_t maxLdI, uint16_t maxLdV);

#endif
