/*
 * eeprom_cfg.c
 *
 * Persistent configuration (maxLdI / maxLdV / ldThreshold, the TEC fields
 * tecSetpoint / tecMaxDuty / tecMaxTemp and the six PID gains of the LD and
 * TEC loops, the fan setpoint/start floor and the LD encoder step, EEPROM v5) with an integrity
 * check.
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

/* Read the packed record byte by byte: the struct is packed, but reading
 * through avr-libc keeps this valid even if the linker ever misaligns it. */
static void cfg_read_raw(EepromCfg *p_raw) {
	uint8_t *p = (uint8_t *)p_raw;

	for (uint8_t i = 0; i < sizeof(*p_raw); i++)
		p[i] = eeprom_read_byte((const uint8_t *)(EEPROM_CFG_ADDR + i));
}

/* Per-unit load-time clamp: a stale record must not disable an interlock
 * (0) and must not exceed the physical range. The defaults already sit
 * inside these bands, so CfgLoad() can clamp uniformly. */
static uint16_t cfg_clamp(uint16_t p_value, uint16_t p_min, uint16_t p_max) {
	if (p_value < p_min) return p_min;
	if (p_value > p_max) return p_max;
	return p_value;
}

/* PID gains are int8 in EEPROM: a negative or oversized value must not reach
 * pid_Init() (P+1 / I+1 are the divisors). */
static int8_t cfg_clamp_pid(int8_t p_value) {
	if (p_value < 0) return 0;
	if (p_value > PID_LIMIT) return PID_LIMIT;
	return p_value;
}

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
	/* Threshold has no reported limit yet (reserved, 0..254 mA). */
	g_cfg.ldThreshold = cfg_clamp(raw.ldThreshold, 0u, 254u);
	g_cfg.tecSetpoint = cfg_clamp(raw.tecSetpoint, TEC_SETPOINT_LIMIT_MIN_C,
				      TEC_SETPOINT_LIMIT_MAX_C);
	g_cfg.tecMaxDuty = cfg_clamp(raw.tecMaxDuty, TEC_DUTY_LIMIT_MIN,
				     TEC_DUTY_LIMIT_MAX);
	g_cfg.tecMaxTemp = cfg_clamp(raw.tecMaxTemp, TEC_TEMP_LIMIT_MIN_C,
				     TEC_TEMP_LIMIT_MAX_C);
	/* PID gains are int8 in EEPROM: clamp all six in one pass (loop keeps the
	 * code smaller than six unrolled min/max sequences). */
	for (uint8_t i = 0; i < 6; i++)
		(&g_cfg.ldP)[i] = cfg_clamp_pid((&raw.ldP)[i]);
	/* Fan fields (v4). The setpoint is independent of the TEC one on purpose;
	 * fanSetpoint > tecSetpoint is only a recommendation (see board.h). */
	g_cfg.fanSetpoint = cfg_clamp(raw.fanSetpoint, FAN_SETPOINT_LIMIT_MIN_C,
				      FAN_SETPOINT_LIMIT_MAX_C);
	/* fanMinDuty is 8-bit: clamp it in 8-bit arithmetic (cfg_clamp is 16-bit). */
	uint8_t minDuty = raw.fanMinDuty;
	if (minDuty < FAN_DUTY_LIMIT_MIN)
		minDuty = FAN_DUTY_LIMIT_MIN;
	else if (minDuty > FAN_DUTY_LIMIT_MAX)
		minDuty = FAN_DUTY_LIMIT_MAX;
	g_cfg.fanMinDuty = minDuty;
	/* Encoder step (v5) is 8-bit: clamp it in 8-bit arithmetic too. */
	uint8_t encStep = raw.encStepMa;
	if (encStep < LD_ENC_STEP_MA_MIN)
		encStep = LD_ENC_STEP_MA_MIN;
	else if (encStep > LD_ENC_STEP_MA_MAX)
		encStep = LD_ENC_STEP_MA_MAX;
	g_cfg.encStepMa = encStep;
	g_cfg.valid = 1;
}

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
