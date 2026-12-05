/*
 * eeprom_cfg.c
 *
 * Persistent limits (maxLdI / maxLdV / ldThreshold) with an integrity check.
 * One packed record at EEPROM_CFG_ADDR; see eeprom_cfg.h for the byte layout.
 *
 * CRC is CRC-8/MAXIM (Dallas/Maxim): reflected polynomial 0x8C, init 0,
 * no final XOR. It is deterministic and catches both all-zero (erased) and
 * corrupted records together with the magic byte.
 */
#include <avr/eeprom.h>
#include <stddef.h>
#include "board.h"
#include "eeprom_cfg.h"

EepromCfgData g_cfg;

static uint8_t cfg_crc8(const uint8_t *p_data, uint8_t p_len)
{
	uint8_t crc = 0;

	while (p_len--) {
		crc ^= *p_data++;
		for (uint8_t bit = 0; bit < 8; bit++)
			crc = (crc & 0x01u) ? (uint8_t)((crc >> 1) ^ 0x8Cu)
					    : (uint8_t)(crc >> 1);
	}
	return crc;
}

/* Read the packed record byte by byte: the struct is packed, but reading
 * through avr-libc keeps this valid even if the linker ever misaligns it. */
static void cfg_read_raw(EepromCfg *p_raw)
{
	uint8_t *p = (uint8_t *)p_raw;

	for (uint8_t i = 0; i < sizeof(*p_raw); i++)
		p[i] = eeprom_read_byte((const uint8_t *)(EEPROM_CFG_ADDR + i));
}

static void cfg_defaults(void)
{
	g_cfg.maxLdI = LD_MAX_CURRENT_MA;
	g_cfg.maxLdV = LD_MAX_VOLTAGE_MV;
	g_cfg.ldThreshold = 0;
	g_cfg.valid = 0;
}

void CfgLoad(void)
{
	EepromCfg raw;

	cfg_read_raw(&raw);
	if (raw.magic != EEPROM_CFG_MAGIC ||
	    raw.crc != cfg_crc8((const uint8_t *)&raw,
				(uint8_t)offsetof(EepromCfg, crc))) {
		cfg_defaults();
		return;
	}

	g_cfg.maxLdI = raw.maxLdI;
	g_cfg.maxLdV = raw.maxLdV;
	g_cfg.ldThreshold = raw.ldThreshold;
	g_cfg.valid = 1;
}

void CfgSave(uint16_t maxLdI, uint16_t maxLdV)
{
	EepromCfg raw;
	const uint8_t *p = (const uint8_t *)&raw;

	raw.magic = EEPROM_CFG_MAGIC;
	raw.maxLdI = maxLdI;
	raw.maxLdV = maxLdV;
	raw.ldThreshold = g_cfg.ldThreshold;
	raw.crc = cfg_crc8(p, (uint8_t)offsetof(EepromCfg, crc));

	for (uint8_t i = 0; i < sizeof(raw); i++)
		eeprom_update_byte((uint8_t *)(EEPROM_CFG_ADDR + i), p[i]);

	g_cfg.maxLdI = maxLdI;
	g_cfg.maxLdV = maxLdV;
	g_cfg.valid = 1;
}
