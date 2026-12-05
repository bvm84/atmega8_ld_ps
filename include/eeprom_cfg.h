#ifndef __EEPROM_CFG_H__
#define __EEPROM_CFG_H__
#include <stdint.h>
#include <stddef.h>

/* Persistent configuration block at the start of the ATmega8 EEPROM.
 * Layout v4 (packed, little-endian, 26 bytes; task 41):
 *   0: magic        = EEPROM_CFG_MAGIC (0xA8)
 *   1: maxLdI       (mA)
 *   3: maxLdV       (mV)
 *   5: ldThreshold  (reserved, 0 for now)
 *   7: tecSetpoint  (deg C, TEC setpoint)
 *   9: tecMaxDuty   (TEC PWM duty clamp)
 *  11: tecMaxTemp   (deg C, LD over-temperature trip)
 *  13: reserved     (old v2 crc byte, written 0)
 *  14: ldP          (int8, 0..PID_LIMIT)
 *  15: ldI          (int8, 0..PID_LIMIT; 0 is legal, divides by I+1)
 *  16: ldD          (int8, 0..PID_LIMIT)
 *  17: tecP         (int8, 0..PID_LIMIT)
 *  18: tecI         (int8, 0..PID_LIMIT)
 *  19: tecD         (int8, 0..PID_LIMIT)
 *  20: reserved2    (v3 crc byte kept as a growth slot, written 0)
 *  21: fanSetpoint  (deg C, fan PID setpoint)
 *  23: fanMinDuty   (percent 20..80 of the 32-step fan PWM)
 *  24: reserved3    (growth slot, written 0)
 *  25: crc          CRC-8/MAXIM over bytes 0..24 (poly 0x8C reflected, init 0)
 * A v3 record (magic 0xA7), a v2 record (0xA6) or erased/garbage EEPROM fails
 * the magic/CRC check, so CfgLoad() falls back to the safe board.h defaults
 * (incl. fan 30 C / 35 %). */
#define EEPROM_CFG_ADDR 0u
#define EEPROM_CFG_MAGIC 0xA8u

typedef struct __attribute__((packed)) eeprom_cfg {
	uint8_t magic;
	uint16_t maxLdI;
	uint16_t maxLdV;
	uint16_t ldThreshold;
	uint16_t tecSetpoint;
	uint16_t tecMaxDuty;
	uint16_t tecMaxTemp;
	uint8_t reserved;
	int8_t ldP;
	int8_t ldI;
	int8_t ldD;
	int8_t tecP;
	int8_t tecI;
	int8_t tecD;
	uint8_t reserved2;
	uint16_t fanSetpoint;
	uint8_t fanMinDuty;
	uint8_t reserved3;
	uint8_t crc;
} EepromCfg;

_Static_assert(offsetof(EepromCfg, ldP) == 14, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, tecP) == 17, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, tecD) == 19, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, fanSetpoint) == 21, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, fanMinDuty) == 23, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfg, crc) == 25, "EEPROM config layout changed");
_Static_assert(sizeof(EepromCfg) == 26, "EEPROM config layout changed");

/* SRAM copy of the active configuration (load defaults when EEPROM is bad).
 * All values are already clamped to the board.h limits by CfgLoad(). */
typedef struct eeprom_cfg_data {
	uint16_t maxLdI;
	uint16_t maxLdV;
	uint16_t ldThreshold;
	uint16_t tecSetpoint;
	uint16_t tecMaxDuty;
	uint16_t tecMaxTemp;
	int8_t ldP;
	int8_t ldI;
	int8_t ldD;
	int8_t tecP;
	int8_t tecI;
	int8_t tecD;
	uint16_t fanSetpoint; /* v4: fan PID setpoint, deg C */
	uint8_t fanMinDuty;   /* v4: start floor, percent of the 32-step PWM */
	uint8_t valid;        /* 1 = values came from a CRC/magic-valid record */
} EepromCfgData;

extern EepromCfgData g_cfg;

/* CfgLoad/CfgSave/cli.c walk the six gains as one contiguous block. */
_Static_assert(offsetof(EepromCfgData, tecD) == offsetof(EepromCfgData, ldP) + 5,
	       "g_cfg PID block is not contiguous");
/* v4 fan fields: main.c and the sim harness read them at these offsets. */
_Static_assert(offsetof(EepromCfgData, fanSetpoint) == 18, "g_cfg layout changed");
_Static_assert(offsetof(EepromCfgData, fanMinDuty) == 20, "g_cfg layout changed");
_Static_assert(offsetof(EepromCfgData, valid) == 21, "g_cfg layout changed");

/* Reads + validates EEPROM and clamps every field to its board.h limit; on
 * bad magic/CRC fills g_cfg with the defaults (300 mA / 2500 mV / 0 /
 * 25 C / 200 / 45 C / 2-0-0 / 8-2-0). */
void CfgLoad(void);

/* Writes the whole record (LD limits from the arguments, everything else from
 * g_cfg) with eeprom_update_byte (no wear on unchanged bytes). */
void CfgSave(uint16_t maxLdI, uint16_t maxLdV);

#endif
