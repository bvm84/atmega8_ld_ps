#ifndef __EEPROM_CFG_H__
#define __EEPROM_CFG_H__
#include <stdint.h>
#include <stddef.h>

/* Persistent configuration block at the start of the ATmega8 EEPROM.
 * Layout v2 (packed, little-endian, 14 bytes):
 *   0: magic        = EEPROM_CFG_MAGIC (0xA6)
 *   1: maxLdI       (mA)
 *   3: maxLdV       (mV)
 *   5: ldThreshold  (reserved, 0 for now)
 *   7: tecSetpoint  (deg C, TEC setpoint)
 *   9: tecMaxDuty   (TEC PWM duty clamp)
 *  11: tecMaxTemp   (deg C, LD over-temperature trip)
 *  13: crc          CRC-8/MAXIM over bytes 0..12 (poly 0x8C reflected, init 0)
 * An old v1 record (magic 0xA5) or erased/garbage EEPROM fails the magic/CRC
 * check, so CfgLoad() falls back to the safe defaults. */
#define EEPROM_CFG_ADDR 0u
#define EEPROM_CFG_MAGIC 0xA6u

typedef struct __attribute__((packed)) eeprom_cfg {
	uint8_t magic;
	uint16_t maxLdI;
	uint16_t maxLdV;
	uint16_t ldThreshold;
	uint16_t tecSetpoint;
	uint16_t tecMaxDuty;
	uint16_t tecMaxTemp;
	uint8_t crc;
} EepromCfg;

_Static_assert(offsetof(EepromCfg, crc) == 13, "EEPROM config layout changed");
_Static_assert(sizeof(EepromCfg) == 14, "EEPROM config layout changed");

/* SRAM copy of the active configuration (load defaults when EEPROM is bad).
 * All values are already clamped to the board.h limits by CfgLoad(). */
typedef struct eeprom_cfg_data {
	uint16_t maxLdI;
	uint16_t maxLdV;
	uint16_t ldThreshold;
	uint16_t tecSetpoint;
	uint16_t tecMaxDuty;
	uint16_t tecMaxTemp;
	uint8_t valid; /* 1 = values came from a CRC/magic-valid record */
} EepromCfgData;

extern EepromCfgData g_cfg;

/* Reads + validates EEPROM and clamps every field to its board.h limit; on
 * bad magic/CRC fills g_cfg with the defaults (300 mA / 2500 mV / 0 /
 * 25 C / 200 / 45 C). */
void CfgLoad(void);

/* Writes the whole record (LD limits from the arguments, TEC fields from
 * g_cfg) with eeprom_update_byte (no wear on unchanged bytes). */
void CfgSave(uint16_t maxLdI, uint16_t maxLdV);

#endif
