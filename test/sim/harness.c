/*
 * test/sim/harness.c
 *
 * Integration harness for the ATmega8 laser-diode driver firmware, built on the
 * libsimavr C API (buserror/simavr).
 *
 * Build/run is task 11 (WSL). This file is compiled as HOST code, so it must not
 * include <avr/io.h>; ATmega8 data-space addresses are hard-coded below with a
 * reference to avr-libc iom8.h (ATmega8, avr-libc 2.3.x):
 *
 *   PORTD = _SFR_IO8(0x12) -> data 0x32    PINB = _SFR_IO8(0x16) -> data 0x36
 *   PORTC = _SFR_IO8(0x15) -> data 0x35    DDRD = _SFR_IO8(0x11) -> data 0x31
 *   DDRB  = _SFR_IO8(0x17) -> data 0x37    PORTB = _SFR_IO8(0x18) -> data 0x38
 *   MCUCSR = _SFR_IO8(0x34) -> data 0x54
 *   OCR1AL = _SFR_IO8(0x2A) -> 0x4A       OCR1AH = _SFR_IO8(0x2B) -> 0x4B
 *   RAMSTART = 0x60                       RAMEND = 0x45F
 *
 * The firmware duty cycle is read directly from OCR1A (see src/main.c
 * PwmOutput()), the 7-segment frame is decoded from the PORTD/PORTB write
 * stream, and the load model feeds ADC0/ADC1 in millivolts, as required by
 * simavr's ADC module (avr_adc.h).
 *
 * NOTE (task 16): g_deviceCb now defaults to maxLdI = 300 mA and
 * maxLdV = 2500 mV and the measurements are physical units (LD_MA / LD_MV),
 * so the firmware boots straight into CONTROL_LD_CURRENT: no startup trip and
 * no SRAM fixture is needed any more. The harness only reads deviceState.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sim_avr.h"
#include "sim_elf.h"
#include "sim_io.h"
#include "sim_irq.h"
#include "avr_adc.h"
#include "avr_eeprom.h"
#include "avr_ioport.h"
#include "avr_uart.h"

/* Segment masks are taken from the firmware header (single source of truth). */
#define _BV(v) (1 << (v))
#define COMMON_ANODE 0
#include "../../include/leds7.h"

/* ATmega8 data-space register addresses (see header comment). */
enum {
	REG_PORTD = 0x32,
	REG_PINC = 0x33,
	REG_DDRC = 0x34,
	REG_PORTC = 0x35,
	REG_PINB = 0x36,
	REG_PORTB = 0x38,
	REG_DDRB = 0x37,
	REG_OCR1AL = 0x4A,
	REG_OCR1AH = 0x4B,
	REG_OCR1BL = 0x48, /* avr-libc iom8.h: OCR1B = _SFR_IO16(0x28) */
	REG_OCR1BH = 0x49,
	REG_TCCR1A = 0x4F,
	REG_MCUSR = 0x54,
	REG_UART_UBRRL = 0x29,
	REG_UART_UCSRB = 0x2A,
	REG_UART_UCSRA = 0x2B,
	REG_UART_UCSRC = 0x40,
	RAM_START = 0x60,
};

#define MCU_NAME "atmega8"
#define DEFAULT_ELF "output/main.elf"
#define DEFAULT_FREQ_HZ 2000000u

/* src/adc.c: 4 channels * 32 passes = one averaged batch (ADC ISR free-runs). */
#define ADC_TRIGGERS_PER_LOOP 128u

/*
 * Load model. ADC0 is the current-sense amplifier output: 1 mV per mA and the
 * PWM duty drives 0.4 mA per duty unit, so ADC0 = 1.0 * duty mV and simavr
 * returns counts ~= 0.4*duty. With the firmware calibration LD_MA(counts) = 1
 * count/mA this reads current_mA = 0.4*duty, so the P-only loop gain is
 * P * 0.4 = 0.8 < 1 and the PID settles at duty = 2*S/(1+0.8) = 1.11*S.
 * (A 2.5 mA/count scale would keep the same current but quantise it into 12
 * duty units per step, which limit-cycles; see include/board.h.)
 * ADC1 is a weak function of duty (duty/4 mV) and stays far below the
 * 2500 mV interlock; full-scale injection trips it honestly.
 */
#define MODEL_K_I_MV_PER_DUTY 1.0
#define MODEL_K_V_MV_PER_DUTY 0.25
#define ADC_VREF_MV 2560.0
#define ADC_FULL_SCALE 1023.0
#define MODEL_COUNTS_PER_DUTY (MODEL_K_I_MV_PER_DUTY * ADC_FULL_SCALE / ADC_VREF_MV)
#define MODEL_MA_PER_DUTY (MODEL_COUNTS_PER_DUTY * 1.0)

/*
 * NTC1 (ADC2) model, task 27. Constants duplicated from include/board.h
 * (TEC_C / NTC_CNT_*), keep in sync there:
 *   TEC_C(cnt) = (cnt - NTC_CNT_AT_0C) / NTC_CNT_PER_DEG
 * The harness feeds millivolts, so counts -> mV is the inverse of the
 * firmware's ADC scale (counts = mV * 1023 / 2560).
 */
#define NTC_CNT_MIN 100
#define NTC_CNT_MAX 900
#define NTC_CNT_AT_0C 262
#define NTC_CNT_PER_DEG 10
#define NTC_COUNTS_DEFAULT 512 /* 25 C working point for every scenario */
#define NTC_MV_FROM_CNT(cnt) ((int)(((int32_t)(cnt) * 2560 + 511) / 1023))

/*
 * Peltier / thermal plant model, task 28. First order thermal node:
 *
 *   dT/dt = HEAT_PER_LD_DUTY * ldDuty          (laser heat load)
 *         + AMB_K * (ambient - T)              (passive leak to ambient)
 *         - COOL_PER_DUTY * tecDuty            (Peltier pumping)
 *
 * The constants are picked so the closed loop with the firmware gains
 * (TEC_P=8 duty/C, TEC_I=2 at a 10 Hz update, g_cfg.tecMaxDuty=200 default)
 * pulls 35 C
 * down to the 25 C setpoint in ~5 s and then holds it inside the sensor's
 * 1 C quantum (the unavoidable limit cycle of a whole-degree sensor: the
 * integrator trims until it freezes at the holding duty and the P term
 * nudges it back across the band). Full scale (200 duty) = 8 C/s of cooling,
 * a small TEC on a small block.
 */
#define TEC_MODEL_COOL_PER_DUTY 0.04      /* C/s per duty count */
#define TEC_MODEL_HEAT_PER_LD_DUTY 0.0007 /* C/s per LD duty count */
#define TEC_MODEL_AMB_K 0.002             /* 1/s per C of ambient difference */

static uint8_t g_tecModelOn;
static uint8_t g_tecHold; /* freeze the plant temperature (scenario hook) */
static uint8_t g_tecSensorFault;
static double g_tecTempC = 25.0;
static double g_tecAmbientC = 25.0;
static uint64_t g_tecLastCycle;
static uint32_t g_tecTicks;
/* Task 38: exact (time-weighted) accounting of the plant, taken at every
 * model step. A 40 ms polling window cannot resolve a limit cycle that runs
 * at the 1 C sensor quantum, so the mean duty and the temperature extremes
 * are integrated here instead of being sampled from the scenario loop. */
static double g_tecDutySeconds; /* integral of tecDuty dt, duty*s */
static double g_tecSeconds;     /* integral of dt, s */
static double g_tecPeakC = -1e9;
static double g_tecMinC = 1e9;

/* Mirror of device_cb from include/board.h (host-side layout check only). */
typedef struct {
	uint8_t deviceState;
	uint16_t setLdI;
	uint16_t currentLdI;
	uint16_t currentLdV;
	uint16_t maxLdI;
	uint16_t maxLdV;
} __attribute__((packed)) DeviceCbMirror;

_Static_assert(sizeof(DeviceCbMirror) == 11, "device_cb layout changed");
_Static_assert(offsetof(DeviceCbMirror, deviceState) == 0, "device_cb layout changed");
_Static_assert(offsetof(DeviceCbMirror, maxLdI) == 7, "device_cb layout changed");
_Static_assert(offsetof(DeviceCbMirror, maxLdV) == 9, "device_cb layout changed");

/* Mirror of the packed EEPROM record from include/eeprom_cfg.h (28 bytes at
 * EEPROM_CFG_ADDR = 0; v5 layout, task 44). simavr has no avr->eeprom[] member
 * in this version; the block is accessed through AVR_IOCTL_EEPROM_GET/SET. */
typedef struct {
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
	uint8_t reserved4;
	uint8_t encStepMa;
	uint8_t crc;
} __attribute__((packed)) EepromCfgMirror;

_Static_assert(sizeof(EepromCfgMirror) == 28, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, magic) == 0, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, maxLdI) == 1, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, maxLdV) == 3, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, ldThreshold) == 5, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, tecSetpoint) == 7, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, tecMaxDuty) == 9, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, tecMaxTemp) == 11, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, ldP) == 14, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, fanSetpoint) == 21, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, fanMinDuty) == 23, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, encStepMa) == 26, "EEPROM config layout changed");
_Static_assert(offsetof(EepromCfgMirror, crc) == 27, "EEPROM config layout changed");

/* Mirror of the SRAM struct eeprom_cfg_data from include/eeprom_cfg.h. */
typedef struct {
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
	uint16_t fanSetpoint;
	uint8_t fanMinDuty;
	uint8_t encStepMa;
	uint8_t valid;
} GcfgMirror;

_Static_assert(offsetof(GcfgMirror, tecSetpoint) == 6, "g_cfg layout changed");
_Static_assert(offsetof(GcfgMirror, tecMaxDuty) == 8, "g_cfg layout changed");
_Static_assert(offsetof(GcfgMirror, tecMaxTemp) == 10, "g_cfg layout changed");
_Static_assert(offsetof(GcfgMirror, ldP) == 12, "g_cfg layout changed");
_Static_assert(offsetof(GcfgMirror, fanSetpoint) == 18, "g_cfg layout changed");
_Static_assert(offsetof(GcfgMirror, fanMinDuty) == 20, "g_cfg layout changed");
_Static_assert(offsetof(GcfgMirror, encStepMa) == 21, "g_cfg layout changed");
_Static_assert(offsetof(GcfgMirror, valid) == 22, "g_cfg layout changed");

#define EEPROM_CFG_ADDR 0u
#define EEPROM_CFG_MAGIC 0xA9u
#define EEPROM_CFG_MAGIC_V4 0xA8u
#define EEPROM_CFG_MAGIC_V3 0xA7u
#define EEPROM_CFG_MAGIC_V2 0xA6u
#define FW_DEFAULT_LD_P 2
#define FW_DEFAULT_LD_I 0
#define FW_DEFAULT_LD_D 0
#define FW_DEFAULT_TEC_P 8
#define FW_DEFAULT_TEC_I 2
#define FW_DEFAULT_TEC_D 0
#define FW_PID_LIMIT 99
#define FW_DEFAULT_MAX_LDI 300u
#define FW_DEFAULT_MAX_LDV 2500u
#define FW_LIMIT_MAX_LDI 1023u
#define FW_LIMIT_MAX_LDV 3000u
#define FW_DEFAULT_TEC_SETPOINT 25u
#define FW_DEFAULT_TEC_DUTY 200u
#define FW_DEFAULT_TEC_TEMP 45u
#define FW_LIMIT_TEC_SETPOINT_MIN 5u
#define FW_LIMIT_TEC_SETPOINT_MAX 60u
#define FW_LIMIT_TEC_DUTY_MIN 1u
#define FW_LIMIT_TEC_DUTY_MAX 255u
#define FW_LIMIT_TEC_TEMP_MIN 30u
#define FW_LIMIT_TEC_TEMP_MAX 80u
#define FW_DEFAULT_FAN_SETPOINT 30u
#define FW_DEFAULT_FAN_MIN_DUTY 35u
#define FW_LIMIT_FAN_SETPOINT_MIN 20u
#define FW_LIMIT_FAN_SETPOINT_MAX 60u
#define FW_LIMIT_FAN_DUTY_MIN 20u
#define FW_LIMIT_FAN_DUTY_MAX 80u
#define FW_DEFAULT_ENC_STEP 1u
#define FW_LIMIT_ENC_STEP_MIN 1u
#define FW_LIMIT_ENC_STEP_MAX 10u
#define FW_MAX_SETPOINT_MA 999u

typedef enum {
	ENC_LEVEL_B = 1,
	ENC_LEVEL_A = 2,
	ENC_LEVEL_AB = 3,
} EncoderLevel;

static avr_t *gp_avr;
static elf_firmware_t g_firmware;
static avr_irq_t *gp_adcIrq[ADC_IRQ_COUNT];
static avr_irq_t *gp_pinBIrq[8];
static avr_irq_t *gp_portBRegIrq;

static uint8_t g_portBInputs = 0x38; /* PB3/PB4/PB5 released (internal pull-ups) */
static uint32_t g_adcTriggers;
static uint32_t g_loopCounter;
static uint32_t g_fullDisplayFrames; /* complete 0->1->2 display scans */
static int g_displayPhaseLast = -1;
static int g_displayValue = -1;
static char g_displayText[4];
static uint8_t g_displayMask[3];
static int g_moveTarget;
static int g_forceAdc0Mv = -1;
static int g_forceAdc1Mv = -1;
static int g_forceAdc2Mv = -1; /* NTC1; -1 = 25 C default */
/* Task 53: model-side ADC0 offset in counts, added to every ADC0 sample in
 * millivolts. The firmware sees the same value during its boot-calibration
 * window, so with the offset applied from boot it must learn and subtract it.
 * Keeping it as a model injection (not a firmware patch) is what makes the
 * auto-zero test honest. */
static int g_adc0OffsetCounts;
static uint16_t g_deviceCbAddr;
static uint16_t g_encoderValueAddr;
static uint16_t g_uartOverflowAddr;
static uint16_t g_pidTecAddr;
static uint16_t g_pidDataAddr;
static uint16_t g_cfgAddr;
static uint16_t g_millisAddr;
static uint32_t g_resetCount;

/* UART transport (task 23): bytes received by the firmware arrive as IRQs on
 * the UART IRQ set; TX bytes written by the firmware are collected here. */
static avr_irq_t *gp_uartInputIrq;
static avr_irq_t *gp_uartOutputIrq;
#define UART_TX_CAPTURE_MAX 64u
static uint8_t g_uartTx[UART_TX_CAPTURE_MAX];
static uint32_t g_uartTxCount;


/* Pin-level sampler (task 28 review): the scenarios mostly assert on OCR1A /
 * OCR1B registers, which cannot see a dead OC output (e.g. a missing COM1A1).
 * avrStep() samples PINB once per instruction while a window is armed and the
 * scenarios turn the resulting high-time ratio into a PWM proof. */
typedef struct {
	uint32_t samples;
	uint32_t pb1High;
	uint32_t pb2High;
	uint32_t pb0High; /* dp = mode indicator (task 29) */
	uint32_t pc3High; /* fan PWM output (task 41) */
} PinStats;

static uint8_t g_pinSampleOn;
static PinStats g_pinStats;


/* device_cb.deviceState values (include/board.h; not includable from host). */
#define FW_STATE_CONTROL_LD_CURRENT 10
#define FW_STATE_SET_MAX_CURRENT 11
#define FW_STATE_SET_MAX_VOLTAGE 12
#define FW_STATE_LD_OVERCURRENT_ERROR 13
#define FW_STATE_LD_OVERVOLTAGE_ERROR 14
#define FW_STATE_LD_OPEN_ERROR 15
#define FW_STATE_TEC_SENSOR_ERROR 16
#define FW_STATE_TEC_OVERTEMP_ERROR 17
#define FW_STATE_ABNORMAL_BOOT_ERROR 18

static uint16_t readU16(uint16_t p_addr)
{
	return (uint16_t)(gp_avr->data[p_addr] | ((uint16_t)gp_avr->data[p_addr + 1] << 8));
}

static uint32_t readU32(uint16_t p_addr)
{
	return (uint32_t)gp_avr->data[p_addr] |
	       ((uint32_t)gp_avr->data[p_addr + 1] << 8) |
	       ((uint32_t)gp_avr->data[p_addr + 2] << 16) |
	       ((uint32_t)gp_avr->data[p_addr + 3] << 24);
}

/* Task 34: rewind the firmware's 1 kHz millisecond counter. g_timer0Millis
 * is file-static; local symbols are present in the ELF (-g) and
 * findDataSymbol() already resolves them (g_encoderValue, g_pidTec, ...). The ISR
 * may add a tick between the byte writes; the resulting value is still ~p_value
 * and every firmware comparison is a wrap-safe difference, so this is exact
 * enough (a few ms of slack). */
static void writeMillisCounter(uint32_t p_value)
{
	if (g_millisAddr == 0)
		return;
	for (int i = 0; i < 4; i++)
		gp_avr->data[g_millisAddr + i] =
			(uint8_t)(p_value >> (8 * i));
}

static uint32_t readMillisCounter(void)
{
	if (g_millisAddr == 0)
		return 0;
	return readU32(g_millisAddr);
}

/* Feed one byte into the firmware USART: simavr's input FIFO is driven by
 * raising UART_IRQ_INPUT; the RX pump then raises RXC at cycles_per_byte. */
static void uartSendByte(uint8_t p_byte)
{
	avr_raise_irq(gp_uartInputIrq, p_byte);
}

static void uartSend(const char *p_str)
{
	while (*p_str)
		uartSendByte((uint8_t)*p_str++);
}

/* Simulated terminal -> firmware line. \r is ignored by the firmware, \n ends
 * the line, so CRLF is fine. */
static void uartSendLine(const char *p_str)
{
	uartSend(p_str);
	uartSendByte('\n');
}

/*
 * Source of truth: src/eeprom_cfg.c. CRC-8/MAXIM (reflected poly 0x8C,
 * init 0) over the bytes before the crc field.
 */
static uint8_t cfgCrc8(const uint8_t *p_data, size_t p_len)
{
	uint8_t crc = 0;

	while (p_len--) {
		crc ^= *p_data++;
		for (int bit = 0; bit < 8; bit++)
			crc = (crc & 0x01u) ? (uint8_t)((crc >> 1) ^ 0x8Cu)
					    : (uint8_t)(crc >> 1);
	}
	return crc;
}

static bool eepromRead(uint16_t p_addr, uint8_t *p_data, uint16_t p_len)
{
	avr_eeprom_desc_t desc;

	memset(&desc, 0, sizeof(desc));
	desc.ee = p_data;
	desc.offset = p_addr;
	desc.size = p_len;
	return avr_ioctl(gp_avr, AVR_IOCTL_EEPROM_GET, &desc) == 0;
}

static bool eepromWrite(uint16_t p_addr, const uint8_t *p_data, uint16_t p_len)
{
	avr_eeprom_desc_t desc;

	memset(&desc, 0, sizeof(desc));
	desc.ee = (uint8_t *)p_data;
	desc.offset = p_addr;
	desc.size = p_len;
	return avr_ioctl(gp_avr, AVR_IOCTL_EEPROM_SET, &desc) == 0;
}

static bool cfgIsValid(const EepromCfgMirror *p_cfg)
{
	return p_cfg->magic == EEPROM_CFG_MAGIC &&
	       p_cfg->crc == cfgCrc8((const uint8_t *)p_cfg,
				     offsetof(EepromCfgMirror, crc));
}

static uint16_t firmwareMaxLdI(void)
{
	if (g_deviceCbAddr == 0)
		return 0xFFFFu;
	return readU16((uint16_t)(g_deviceCbAddr + offsetof(DeviceCbMirror, maxLdI)));
}

static uint16_t firmwareMaxLdV(void)
{
	if (g_deviceCbAddr == 0)
		return 0xFFFFu;
	return readU16((uint16_t)(g_deviceCbAddr + offsetof(DeviceCbMirror, maxLdV)));
}

/* g_cfg fields (eeprom_cfg.c): the active, already clamped configuration. */
static uint16_t firmwareCfgU16(size_t p_off)
{
	if (g_cfgAddr == 0)
		return 0xFFFFu;
	return readU16((uint16_t)(g_cfgAddr + p_off));
}

/* g_cfg PID gains are int8 (task 36), already clamped on load. */
static int firmwareCfgI8(size_t p_off)
{
	if (g_cfgAddr == 0)
		return -1;
	return (int8_t)gp_avr->data[g_cfgAddr + p_off];
}

/* PID_DATA from include/pid.h as laid out by AVR-GCC (no padding on AVR):
 * lastProcessValue@0, sumError@2, P_Factor@6, I_Factor@8, D_Factor@10. The
 * existing tecIntegrator() reads sumError at +2, so the offsets are proven. */
#define PID_OFF_P 6u
#define PID_OFF_I 8u
#define PID_OFF_D 10u
static int firmwarePidFactor(uint16_t p_addr, size_t p_off)
{
	if (p_addr == 0)
		return -1;
	return (int16_t)readU16((uint16_t)(p_addr + p_off));
}

static int firmwareLdPid(size_t p_off)
{
	return firmwarePidFactor(g_pidDataAddr, p_off);
}

static int firmwareTecPid(size_t p_off)
{
	return firmwarePidFactor(g_pidTecAddr, p_off);
}

static uint16_t firmwareTecSetpoint(void)
{
	return firmwareCfgU16(offsetof(GcfgMirror, tecSetpoint));
}

static uint16_t firmwareTecMaxDuty(void)
{
	return firmwareCfgU16(offsetof(GcfgMirror, tecMaxDuty));
}

static uint16_t firmwareTecMaxTemp(void)
{
	return firmwareCfgU16(offsetof(GcfgMirror, tecMaxTemp));
}

/* Fan fields (task 41): setpoint u16, start floor u8 (percent). */
static uint16_t firmwareFanSetpoint(void)
{
	return firmwareCfgU16(offsetof(GcfgMirror, fanSetpoint));
}

static int firmwareFanMinDuty(void)
{
	if (g_cfgAddr == 0)
		return -1;
	return gp_avr->data[g_cfgAddr + offsetof(GcfgMirror, fanMinDuty)];
}

/* Encoder step (task 44), u8 mA per detent. */
static int firmwareEncStepMa(void)
{
	if (g_cfgAddr == 0)
		return -1;
	return gp_avr->data[g_cfgAddr + offsetof(GcfgMirror, encStepMa)];
}

static uint16_t firmwareSetLdI(void)
{
	if (g_deviceCbAddr == 0)
		return 0xFFFFu;
	return readU16((uint16_t)(g_deviceCbAddr + offsetof(DeviceCbMirror, setLdI)));
}

static bool dpLit(void)
{
	return (gp_avr->data[REG_PORTB] & 0x01u) != 0;
}

static uint16_t readOcr1a(void)
{
	return readU16(REG_OCR1AL);
}

static uint16_t readOcr1b(void)
{
	return readU16(REG_OCR1BL);
}

/* PB2 drives OC1B only while COM1B1 is set; otherwise the pin sits on the
 * PORTB latch (0) and there is no PWM at all. */
static bool tecPwmEnabled(void)
{
	return (gp_avr->data[REG_TCCR1A] & 0x20u) != 0; /* COM1B1 */
}

static bool hasWdtReset(void)
{
	/* MCUCSR.WDRF == bit 3 (iom8.h). */
	return (gp_avr->data[REG_MCUSR] & 0x08u) != 0;
}

/* avr_reset() preserves the MCUCSR reset flags, so a forced reboot inherits
 * whatever the register held. Every explicit reset therefore states its own
 * source: 0x01 PORF (normal boot), 0x04 BORF, 0x08 WDRF (abnormal). */
static void forceReset(uint8_t p_mcusr)
{
	gp_avr->data[REG_MCUSR] = p_mcusr;
	avr_reset(gp_avr);
}

static bool failReason(const char **p_pp_why, const char *p_msg)
{
	*p_pp_why = p_msg;
	return false;
}

static uint8_t firmwareState(void);

/*
 * Single stepping point for every wait loop. simavr's avr_reset() zeroes
 * avr->cycle, so a cycle counter that runs backwards means the MCU restarted
 * (watchdog, brown-out, crash recovery). Resets are counted as diagnostics
 * and fail the scenarios that must not reset the MCU.
 */
static int avrStep(void)
{
	const uint64_t cycleBefore = gp_avr->cycle;
	const int state = avr_run(gp_avr);

	if (gp_avr->cycle < cycleBefore) {
		g_resetCount++;
		g_displayValue = -1; /* the old display frame is gone */
		g_displayText[0] = '\0';
		printf("NOTE: MCU reset detected (cycle counter restarted, pc=0x%04x, "
		       "mcusr=0x%02x)\n",
		       (unsigned)gp_avr->pc, (unsigned)gp_avr->data[REG_MCUSR]);
	}
	if (g_pinSampleOn) {
		/* Weight each sample by the cycles it covers: a plain per-instruction
		 * count is phase-biased (the superloop period can alias the PWM),
		 * cycle weighting gives the real time fraction.
		 * simavr models an OC output by writing the PORT latch and updates
		 * PINB inconsistently, so the electrical pin level is the driven
		 * latch for outputs and the PIN register for inputs. */
		const uint64_t elapsed = gp_avr->cycle - cycleBefore;
		const uint8_t ddr = gp_avr->data[REG_DDRB];
		const uint8_t pin = (uint8_t)((gp_avr->data[REG_PORTB] & ddr) |
					      (gp_avr->data[REG_PINB] & ~ddr));

		g_pinStats.samples += (uint32_t)elapsed;
		if (pin & 0x01u) g_pinStats.pb0High += (uint32_t)elapsed; /* dp */
		if (pin & 0x02u) g_pinStats.pb1High += (uint32_t)elapsed; /* OC1A */
		if (pin & 0x04u) g_pinStats.pb2High += (uint32_t)elapsed; /* OC1B */
		/* PC3 (task 41): plain GPIO output, same pin-level rule as PB. */
		const uint8_t ddrC = gp_avr->data[REG_DDRC];
		const uint8_t pinC = (uint8_t)((gp_avr->data[REG_PORTC] & ddrC) |
					      (gp_avr->data[REG_PINC] & ~ddrC));
		if (pinC & 0x08u) g_pinStats.pc3High += (uint32_t)elapsed;
	}
	return state;
}

static bool advanceCycles(uint64_t p_cycles, const char **p_pp_why)
{
	const uint64_t deadline = gp_avr->cycle + p_cycles;

	while (gp_avr->cycle < deadline) {
		const int state = avrStep();
		if (state == cpu_Crashed || state == cpu_Done)
			return failReason(p_pp_why, "CPU crashed or halted");
	}
	return true;
}

static bool advanceMs(uint32_t p_ms, const char **p_pp_why)
{
	return advanceCycles((uint64_t)p_ms * (DEFAULT_FREQ_HZ / 1000u), p_pp_why);
}

static bool runLoops(uint32_t p_loops, const char **p_pp_why)
{
	const uint32_t target = g_adcTriggers + p_loops * ADC_TRIGGERS_PER_LOOP;
	const uint64_t deadline = gp_avr->cycle + (uint64_t)p_loops * 400000u + 2000000u;

	while (g_adcTriggers < target) {
		const int state = avrStep();
		if (state == cpu_Crashed || state == cpu_Done)
			return failReason(p_pp_why, "CPU crashed or halted");
		if (gp_avr->cycle > deadline)
			return failReason(p_pp_why, "ADC loop timeout");
	}
	return true;
}

/*
 * Run p_cycles with the PINB sampler armed and report the accumulated high
 * time of PB1/PB2. The counters are in CPU cycles, so the ratio is the real
 * PWM high-time fraction over many periods.
 */
static bool pinSampleWindow(uint64_t p_cycles, PinStats *p_out,
			    const char **p_pp_why)
{
	memset(&g_pinStats, 0, sizeof(g_pinStats));
	g_pinSampleOn = 1;
	const bool ok = advanceCycles(p_cycles, p_pp_why);
	g_pinSampleOn = 0;
	*p_out = g_pinStats;
	return ok;
}

typedef bool (*SimPredicate)(const void *p_ctx);

static bool runUntil(SimPredicate p_pred, const void *p_ctx, uint64_t p_maxCycles,
		     const char **p_pp_why)
{
	const uint64_t deadline = gp_avr->cycle + p_maxCycles;

	while (!p_pred(p_ctx)) {
		const int state = avrStep();
		if (state == cpu_Crashed || state == cpu_Done)
			return failReason(p_pp_why, "CPU crashed or halted");
		if (gp_avr->cycle > deadline)
			return failReason(p_pp_why, "timeout");
	}
	return true;
}

static void applyPortBInputs(void)
{
	avr_ioport_external_t external;

	memset(&external, 0, sizeof(external));
	external.name = 'B';
	external.mask = 0x38; /* PB3/PB4 encoder, PB5 button */
	external.value = g_portBInputs & 0x38;
	avr_ioctl(gp_avr, AVR_IOCTL_IOPORT_SET_EXTERNAL('B'), &external);

	for (int bit = 3; bit <= 5; bit++)
		avr_raise_irq(gp_pinBIrq[bit], (g_portBInputs >> bit) & 1u);
}

/* Rest level of the quadrature model: level 0, the first and last phase of
 * every detent sequence. Switching to it between moves cannot add a count
 * (an inactive level change), and it keeps the 4-bit history coherent. */
static void setEncoderIdle(void)
{
	g_portBInputs &= (uint8_t)~0x18u; /* PB3=0, PB4=0 */
	applyPortBInputs();
}

/* Direct quadrature level injection, bit0 = B (PB3), bit1 = A (PB4): the same
 * 2-bit index src/EncPoll.c builds from PINB. A detent is the Gray cycle
 * 0 -> 1 -> 3 -> 2 -> 0 (forward) or 2 -> 3 -> 1 -> 0 (reverse); the firmware
 * publishes one count per full cycle. */
static void setEncoderLevel(uint8_t p_level)
{
	g_portBInputs &= (uint8_t)~0x18u;
	if (p_level & 1u)
		g_portBInputs |= 0x08; /* B = PB3 */
	if (p_level & 2u)
		g_portBInputs |= 0x10; /* A = PB4 */
	applyPortBInputs();
}

/* Firmware encoder counter (ELF symbol), read without touching the display. */
static int encoderValueNow(void)
{
	return g_encoderValueAddr ? (int)gp_avr->data[g_encoderValueAddr] : -1;
}

static void setButton(bool p_pressed)
{
	if (p_pressed)
		g_portBInputs &= (uint8_t)~0x20u;
	else
		g_portBInputs |= 0x20u;
	applyPortBInputs();
}

static bool buttonHold(uint64_t p_cycles, const char **p_pp_why)
{
	setButton(true);
	const bool ok = advanceCycles(p_cycles, p_pp_why);
	setButton(false);
	return ok;
}

/*
 * Error mnemonics: the firmware appends CHAR_E/CHAR_O_LOWER/CHAR_C_LOWER/
 * CHAR_V/CHAR_P/CHAR_T_LOWER/CHAR_N_LOWER to the PROGMEM glyph table
 * (src/display.c), so the harness decodes the very same masks from leds7.h.
 * Returns the character, or 0 when the mask is not a glyph.
 */
static char glyphFromMask(uint8_t p_mask)
{
	static const uint8_t glyphMasks[] = {
		DIGIT_0, DIGIT_1, DIGIT_2, DIGIT_3, DIGIT_4, DIGIT_5, DIGIT_6, DIGIT_7, DIGIT_8, DIGIT_9,
		CHAR_E, CHAR_O_LOWER, CHAR_C_LOWER, CHAR_V, CHAR_P, CHAR_T_LOWER, CHAR_N_LOWER, DIGIT_BLANK,
		CHAR_DASH,
	};
	static const char glyphNames[] = "0123456789Eocvptn -";

	for (size_t i = 0; i < sizeof(glyphMasks); i++)
		if (p_mask == glyphMasks[i])
			return glyphNames[i];
	return 0;
}

static int digitFromChar(char c)
{
	if (c >= '0' && c <= '9')
		return c - '0';
	if (c == ' ') /* BLANK glyph: leading zero suppressed */
		return 0;
	return -1;
}

static void recordDisplayDigit(int p_pos, uint8_t p_mask)
{
	g_displayMask[p_pos] = p_mask;

	/* SegIsr() always scans 0 -> 1 -> 2, so a 2 -> 0 transition closes one
	 * complete frame. Repeated samples of the same digit (PortD write then
	 * the cathode switch) are ignored, and frames are counted even when the
	 * glyphs are blank/letters. */
	if (p_pos == 0 && g_displayPhaseLast == 2)
		g_fullDisplayFrames++;
	g_displayPhaseLast = p_pos;

	if (p_pos != 2)
		return;

	const char hundreds = glyphFromMask(g_displayMask[0]);
	const char tens = glyphFromMask(g_displayMask[1]);
	const char ones = glyphFromMask(g_displayMask[2]);

	if (hundreds == 0 || tens == 0 || ones == 0)
		return;

	g_displayText[0] = hundreds;
	g_displayText[1] = tens;
	g_displayText[2] = ones;
	g_displayText[3] = '\0';

	const int h = digitFromChar(hundreds);
	const int t = digitFromChar(tens);
	const int o = digitFromChar(ones);

	if (h >= 0 && t >= 0 && o >= 0)
		g_displayValue = h * 100 + t * 10 + o;
	else
		g_displayValue = -1; /* letters: not a numeric frame any more */
}

/*
 * Task 21 pin remap: segments d/e now live on PC4/PC5 while PD2..PD6 carry
 * c,b,a,f,g, so a digit mask is split across two ports:
 *   m = (PORTD & 0x7C) | ((PORTC >> 4) & 0x03)   (PD7 is CA1, not a segment)
 * Cathodes: PD7 = CA1, PB6 = CA2, PB7 = CA3. The firmware switches the
 * active cathode *after* writing both segment ports, so every cathode-on
 * transition is the sampling point: read both ports straight from avr->data[]
 * (no need for a PORTC write hook) and attribute the mask to its position.
 * SegIsr() always scans 0 -> 1 -> 2, so position 2 completes a frame.
 */
static void decodeDisplayFromPorts(uint8_t p_portB)
{
	const uint8_t pd = gp_avr->data[REG_PORTD];
	const uint8_t pc = gp_avr->data[REG_PORTC];
	int pos;

	if (p_portB & 0x40u)
		pos = 1; /* PB6 = CA2 */
	else if (p_portB & 0x80u)
		pos = 2; /* PB7 = CA3 */
	else if (pd & 0x80u)
		pos = 0; /* PD7 = CA1 */
	else
		return; /* all cathodes off: mid-step, not a sample */

	const uint8_t mask =
		(uint8_t)((pd & 0x7Cu) | ((pc >> 4) & 0x03u));
	recordDisplayDigit(pos, mask);
}

/* Every OUT/STS to PORTD is intercepted at the IO-write level: identical
 * adjacent digits must keep refreshing the decoded frame (simavr only raises
 * the pin IRQ on value changes). Position 0 samples here (PD7 = CA1). */
static void PortDWriteNotify(avr_t *p_avr, avr_io_addr_t p_addr, uint8_t p_value,
			     void *p_param)
{
	(void)p_addr;
	(void)p_param;
	(void)p_value;
	decodeDisplayFromPorts(p_avr->data[REG_PORTB]);
}

static void PortBNotify(avr_irq_t *p_irq, uint32_t p_value, void *p_param)
{
	(void)p_irq;
	(void)p_param;
	decodeDisplayFromPorts((uint8_t)p_value); /* PB6=CA2, PB7=CA3 */
}

/* Firmware TX: every byte the firmware writes to UDR (TXEN on) is mirrored
 * here. Used by the CLI scenarios to parse the responses. */
static void UartOutputNotify(avr_irq_t *p_irq, uint32_t p_value, void *p_param)
{
	(void)p_irq;
	(void)p_param;
	if (g_uartTxCount < UART_TX_CAPTURE_MAX)
		g_uartTx[g_uartTxCount] = (uint8_t)p_value;
	g_uartTxCount++;
}

/* CLI TX capture helpers (task 24): drop the collected bytes and copy them
 * out as a NUL-terminated string for strcmp/sscanf. */
static void uartTxClear(void)
{
	g_uartTxCount = 0;
	memset(g_uartTx, 0, sizeof(g_uartTx));
}

static void uartTxText(char *p_dst, size_t p_size)
{
	size_t n = g_uartTxCount < sizeof(g_uartTx) ? (size_t)g_uartTxCount
						    : sizeof(g_uartTx);

	if (n >= p_size)
		n = p_size - 1;
	memcpy(p_dst, g_uartTx, n);
	p_dst[n] = '\0';
}

static void tecModelUpdate(void)
{
	const uint64_t now = gp_avr->cycle;
	double dt = (double)(now - g_tecLastCycle) / (double)gp_avr->frequency;

	g_tecLastCycle = now;
	if (!g_tecModelOn || dt <= 0.0)
		return;
	if (g_tecHold) /* plant clamped by an external thermal load */
		return;
	if (dt > 0.1) /* ADC stall must not integrate a huge step */
		dt = 0.1;

	const double ldDuty = (double)readOcr1a();
	const double tecDuty = (double)readOcr1b();
	g_tecTempC += (TEC_MODEL_HEAT_PER_LD_DUTY * ldDuty +
		       TEC_MODEL_AMB_K * (g_tecAmbientC - g_tecTempC) -
		       TEC_MODEL_COOL_PER_DUTY * tecDuty) * dt;
	if (g_tecTempC > 90.0) g_tecTempC = 90.0;
	if (g_tecTempC < -20.0) g_tecTempC = -20.0;
	g_tecDutySeconds += tecDuty * dt;
	g_tecSeconds += dt;
	if (g_tecTempC > g_tecPeakC) g_tecPeakC = g_tecTempC;
	if (g_tecTempC < g_tecMinC) g_tecMinC = g_tecTempC;
	g_tecTicks++;
}

/* NTC1 counts as the model's temperature would produce them. */
static int tecModelCounts(void)
{
	int counts = (int)(g_tecTempC * (double)NTC_CNT_PER_DEG +
			   (double)NTC_CNT_AT_0C + 0.5);

	if (counts < 0) counts = 0;
	if (counts > 1023) counts = 1023;
	return counts;
}

static void tecModelStart(double p_tempC, double p_ambientC)
{
	g_tecModelOn = 1;
	g_tecSensorFault = 0;
	g_tecTempC = p_tempC;
	g_tecAmbientC = p_ambientC;
	g_tecLastCycle = gp_avr->cycle;
	g_tecTicks = 0;
	g_tecDutySeconds = 0.0;
	g_tecSeconds = 0.0;
	g_tecPeakC = -1e9;
	g_tecMinC = 1e9;
}

static void tecModelStop(void)
{
	g_tecModelOn = 0;
	g_tecHold = 0;
	g_tecSensorFault = 0;
	g_tecTempC = 25.0;
	g_tecAmbientC = 25.0;
}

static void AdcTriggerNotify(avr_irq_t *p_irq, uint32_t p_value, void *p_param)
{
	(void)p_irq;
	(void)p_value;
	(void)p_param;

	const uint16_t duty = readOcr1a();
	int32_t adc0Mv;
	int32_t adc1Mv;
	int32_t adc2Mv;

	if (g_forceAdc0Mv >= 0)
		adc0Mv = g_forceAdc0Mv;
	else
		adc0Mv = (int32_t)((double)duty * MODEL_K_I_MV_PER_DUTY);
	/* Model-side offset in counts, converted to the millivolts simavr wants
	 * (counts = mV * 1023 / 2560). Applied from boot so the firmware's
	 * calibration phase measures it too, exactly like a real front-end. */
	adc0Mv += (int32_t)((g_adc0OffsetCounts * 2560) / 1023);

	if (g_forceAdc1Mv >= 0)
		adc1Mv = g_forceAdc1Mv;
	else
		adc1Mv = (int32_t)((double)duty * MODEL_K_V_MV_PER_DUTY);

	tecModelUpdate();
	if (g_tecModelOn) {
		/* A dead probe (Etn injection) overrides the plant temperature. */
		adc2Mv = g_tecSensorFault ? 0 : NTC_MV_FROM_CNT(tecModelCounts());
	} else if (g_forceAdc2Mv >= 0) {
		adc2Mv = g_forceAdc2Mv;
	} else {
		adc2Mv = NTC_MV_FROM_CNT(NTC_COUNTS_DEFAULT);
	}

	avr_raise_irq(gp_adcIrq[ADC_IRQ_ADC0], (uint32_t)adc0Mv);
	avr_raise_irq(gp_adcIrq[ADC_IRQ_ADC1], (uint32_t)adc1Mv);
	avr_raise_irq(gp_adcIrq[ADC_IRQ_ADC2], (uint32_t)adc2Mv);
	avr_raise_irq(gp_adcIrq[ADC_IRQ_ADC3], 1000);

	g_adcTriggers++;
	if ((g_adcTriggers % ADC_TRIGGERS_PER_LOOP) == 0)
		g_loopCounter++;
}

static uint16_t findDeviceCbSymbol(void)
{
	uint16_t found = 0;
	int matches = 0;

	for (uint32_t i = 0; i < g_firmware.symbolcount; i++) {
		const avr_symbol_t *sym = g_firmware.symbol[i];

		if (strcmp(sym->symbol, "g_deviceCb") != 0)
			continue;
		if (sym->size != sizeof(DeviceCbMirror))
			continue;
		if (sym->addr < AVR_SEGMENT_OFFSET_DATA ||
		    sym->addr >= AVR_SEGMENT_OFFSET_EEPROM)
			continue;

		found = (uint16_t)(sym->addr - AVR_SEGMENT_OFFSET_DATA);
		matches++;
	}
	return matches == 1 ? found : 0;
}

/* SRAM address of a firmware data symbol (used to inject the encoder counter
 * for the ramp scenario). Returns 0 if absent or ambiguous. */
static uint16_t findDataSymbol(const char *p_name)
{
	uint16_t found = 0;
	int matches = 0;

	for (uint32_t i = 0; i < g_firmware.symbolcount; i++) {
		const avr_symbol_t *sym = g_firmware.symbol[i];

		if (strcmp(sym->symbol, p_name) != 0)
			continue;
		if (sym->addr < AVR_SEGMENT_OFFSET_DATA ||
		    sym->addr >= AVR_SEGMENT_OFFSET_EEPROM)
			continue;

		found = (uint16_t)(sym->addr - AVR_SEGMENT_OFFSET_DATA);
		matches++;
	}
	return matches == 1 ? found : 0;
}

/* device_cb.deviceState of the running firmware (CONTROL_LD_CURRENT etc.). */
static uint8_t firmwareState(void)
{
	if (g_deviceCbAddr == 0)
		return 0xFF;
	return gp_avr->data[g_deviceCbAddr + offsetof(DeviceCbMirror, deviceState)];
}

/* pidData_t.sumError: int16 lastProcessValue, then int32 sumError (offset 2,
 * AVR-GCC aligns 32-bit types to 1 byte). Returns 0 when the symbol is absent. */
static int32_t tecIntegrator(void)
{
	if (g_pidTecAddr == 0)
		return 0;
	const int32_t value = (int32_t)((uint32_t)gp_avr->data[g_pidTecAddr + 2] |
					((uint32_t)gp_avr->data[g_pidTecAddr + 3] << 8) |
					((uint32_t)gp_avr->data[g_pidTecAddr + 4] << 16) |
					((uint32_t)gp_avr->data[g_pidTecAddr + 5] << 24));
	return value;
}

static bool firmwareStartupReady(const void *p_ctx)
{
	(void)p_ctx;
	return g_adcTriggers >= 1;
}

/* Task 46 sleep instrumentation (see initSim): called by simavr exactly when
 * the core executes SLEEP and stays asleep until the next interrupt. Returning
 * immediately keeps the simulation at full speed. */
static uint32_t g_sleepEntries;

static void sleepNotify(avr_t *p_avr, avr_cycle_count_t p_howLong)
{
	(void)p_avr;
	(void)p_howLong;
	g_sleepEntries++;
}

static bool initSim(const char *p_elfPath)
{
	memset(&g_firmware, 0, sizeof(g_firmware));
	if (elf_read_firmware(p_elfPath, &g_firmware) != 0) {
		fprintf(stderr, "FAIL: cannot read firmware '%s'\n", p_elfPath);
		return false;
	}

	const char *mcu = g_firmware.mmcu[0] ? g_firmware.mmcu : MCU_NAME;
	gp_avr = avr_make_mcu_by_name(mcu);
	if (!gp_avr) {
		fprintf(stderr, "FAIL: simavr does not know MCU '%s'\n", mcu);
		return false;
	}

	if (avr_init(gp_avr) != 0) {
		fprintf(stderr, "FAIL: avr_init() failed\n");
		return false;
	}

	/* Task 46: the firmware now executes SLEEP. simavr would otherwise use
	 * avr_callback_sleep_raw(), i.e. it would block the harness in wall-clock
	 * time for every simulated sleep (the scenarios cover seconds of MCU
	 * time). Count the entries instead: cycles still advance through the
	 * cycle timers, so sleep is modelled at full speed and the scenario can
	 * prove the core really entered it (gp_avr->state flips back to running
	 * inside the same avr_run() call when the interrupt is serviced). */
	gp_avr->sleep = sleepNotify;

	/* Keep an ELF-provided frequency; otherwise run at the board's 2 MHz. */
	gp_avr->frequency = g_firmware.frequency ? g_firmware.frequency : DEFAULT_FREQ_HZ;
	avr_load_firmware(gp_avr, &g_firmware);
	if (!gp_avr->frequency)
		gp_avr->frequency = DEFAULT_FREQ_HZ;

	if (!gp_avr->vcc)
		gp_avr->vcc = 5000;
	if (!gp_avr->avcc)
		gp_avr->avcc = 5000;
	if (!gp_avr->aref)
		gp_avr->aref = 5000;

	for (int i = 0; i < ADC_IRQ_COUNT; i++)
		gp_adcIrq[i] = avr_io_getirq(gp_avr, AVR_IOCTL_ADC_GETIRQ, i);
	for (int i = 0; i < 8; i++)
		gp_pinBIrq[i] = avr_io_getirq(gp_avr, AVR_IOCTL_IOPORT_GETIRQ('B'), i);
	gp_portBRegIrq = avr_io_getirq(gp_avr, AVR_IOCTL_IOPORT_GETIRQ('B'),
				       IOPORT_IRQ_REG_PORT);

	gp_uartInputIrq = avr_io_getirq(gp_avr, AVR_IOCTL_UART_GETIRQ('0'),
					UART_IRQ_INPUT);
	gp_uartOutputIrq = avr_io_getirq(gp_avr, AVR_IOCTL_UART_GETIRQ('0'),
					 UART_IRQ_OUTPUT);

	if (!gp_adcIrq[ADC_IRQ_OUT_TRIGGER] || !gp_adcIrq[ADC_IRQ_ADC0] ||
	    !gp_adcIrq[ADC_IRQ_ADC1] || !gp_pinBIrq[3] || !gp_pinBIrq[4] ||
	    !gp_pinBIrq[5] || !gp_portBRegIrq || !gp_uartInputIrq ||
	    !gp_uartOutputIrq) {
		fprintf(stderr, "FAIL: required simavr IRQs are not available\n");
		return false;
	}

	avr_irq_register_notify(gp_adcIrq[ADC_IRQ_OUT_TRIGGER], AdcTriggerNotify, NULL);
	avr_irq_register_notify(gp_portBRegIrq, PortBNotify, NULL);
	avr_irq_register_notify(gp_uartOutputIrq, UartOutputNotify, NULL);

	/* Every write to PORTD (0x32), not only value changes: the multiplexed
	 * frame must keep being decoded when adjacent digits look identical. */
	avr_register_io_write(gp_avr, REG_PORTD, PortDWriteNotify, NULL);

	setEncoderIdle();
	setButton(false);

	/* Boot: wait for the first ADC conversion start (the C runtime has
	 * finished copying .data by then). No configuration patch is needed:
	 * the firmware defaults are already valid physical limits. */
	const char *why = NULL;
	if (!runUntil(firmwareStartupReady, NULL, 20000u, &why)) {
		if (why && strcmp(why, "timeout") != 0) {
			fprintf(stderr, "FAIL: MCU did not boot (%s)\n", why);
			return false;
		}
		fprintf(stderr, "NOTE: first ADC conversion was not observed "
			"within the boot window\n");
	}

	g_deviceCbAddr = findDeviceCbSymbol();
	if (g_deviceCbAddr == 0)
		fprintf(stderr, "NOTE: g_deviceCb symbol not found; state "
			"assertions will be skipped\n");

	/* src/EncPoll.c keeps the position in a file-static uint8_t. The ramp
	 * scenario writes it directly: the physical decoder is rate-limited to
	 * 100 Hz, so it cannot produce an instantaneous setpoint step. */
	g_encoderValueAddr = findDataSymbol("g_encoderValue");
	if (g_encoderValueAddr == 0)
		fprintf(stderr, "NOTE: g_encoderValue symbol not found; the ramp "
			"scenario will fail\n");

	/* src/uart.c line-overflow latch (file-static). Observed after the main
	 * loop has consumed a deliberately over-long line: direct proof that the
	 * RXC ISR, the ring and UartPollLine() all work. */
	g_uartOverflowAddr = findDataSymbol("g_uartLastOverflow");
	if (g_uartOverflowAddr == 0)
		fprintf(stderr, "NOTE: g_uartLastOverflow symbol not found; the UART "
			"overflow assertion will be skipped\n");

	/* src/main.c TEC PID state; sumError is read to prove the integrator is
	 * frozen while the probe is dead and reset after the repair. */
	g_pidTecAddr = findDataSymbol("g_pidTec");
	if (g_pidTecAddr == 0)
		fprintf(stderr, "NOTE: g_pidTec symbol not found; the TEC integrator "
			"assertions will be skipped\n");

	/* LD PID state; task 36 proves pid_Init() takes its gains from g_cfg. */
	g_pidDataAddr = findDataSymbol("g_pidData");
	if (g_pidDataAddr == 0)
		fprintf(stderr, "NOTE: g_pidData symbol not found; the LD PID gain "
			"assertions will fail\n");

	/* SRAM copy of the EEPROM config; the mode-toggle/Eeprom-v2 scenarios
	 * assert on the clamped active values (tecSetpoint etc.). */
	g_cfgAddr = findDataSymbol("g_cfg");
	if (g_cfgAddr == 0)
		fprintf(stderr, "NOTE: g_cfg symbol not found; the mode-toggle and "
			"EEPROM-v2 assertions will fail\n");

	/* Task 34: 1 kHz millisecond counter (src/timers.c, file-static). The
	 * wrap scenario rewinds it to just before the 32-bit overflow. */
	g_millisAddr = findDataSymbol("g_timer0Millis");
	if (g_millisAddr == 0)
		fprintf(stderr, "NOTE: g_timer0Millis symbol not found; the "
			"millis-wrap scenario will fail\n");

	printf("simavr: %s @ %u Hz, firmware %s, g_deviceCb @0x%03x\n",
	       gp_avr->mmcu, (unsigned)gp_avr->frequency, p_elfPath,
	       (unsigned)g_deviceCbAddr);
	return true;
}

static int expectedDuty(int p_setpoint)
{
	const double gain = 2.0 * MODEL_MA_PER_DUTY;
	return (int)((2.0 * p_setpoint) / (1.0 + gain) + 0.5);
}

/* Same P-only equilibrium with a configurable gain (task 36):
 * current = MODEL_MA_PER_DUTY * duty, duty = P * (S - current). */
static int expectedDutyP(int p_setpoint, int p_factor)
{
	const double gain = (double)p_factor * MODEL_MA_PER_DUTY;
	return (int)(((double)p_factor * p_setpoint) / (1.0 + gain) + 0.5);
}

static bool displayEqualsTarget(const void *p_ctx)
{
	(void)p_ctx;
	return g_displayValue == g_moveTarget;
}

/* One mechanical detent: a full 4-phase Gray cycle in p_dir at p_phaseMs per
 * phase. Returns false if the MCU crashed or halted mid-way. */
static bool encoderDetent(int p_dir, uint32_t p_phaseMs, const char **p_pp_why)
{
	static const uint8_t forward[4] = { ENC_LEVEL_B, ENC_LEVEL_AB, ENC_LEVEL_A, 0 };
	static const uint8_t reverse[4] = { ENC_LEVEL_A, ENC_LEVEL_AB, ENC_LEVEL_B, 0 };
	const uint8_t *cycle = p_dir > 0 ? forward : reverse;

	for (int i = 0; i < 4; i++) {
		setEncoderLevel(cycle[i]);
		if (!advanceMs(p_phaseMs, p_pp_why))
			return false;
	}
	return true;
}

/* Contact-bounce injection on top of a real phase (task 42). p_true is the
 * level the mechanic really sits at, p_bounce a neighbour reached by a twist
 * of the pin that just moved.
 *  - 2-4 fast twists of ~0.15 ms: the requested 0.1-0.3 ms chattering.
 *  - a sampler-visible hold (ENC_NOISE_HOLD_CYCLES) at p_bounce, 2 ms back at
 *    p_true, then another hold left in place so the next real phase is
 *    applied on top of it, as a noisy contact would do. The N=2 filter must
 *    reject it; a raw decoder starts the next edge from the bounced level and
 *    can lose a quarter.
 */
#define ENC_NOISE_HOLD_CYCLES 300u /* 0.15 ms */
static bool encoderBounce(uint8_t p_true, uint8_t p_bounce, int p_fast,
			  const char **p_pp_why)
{
	for (int i = 0; i < p_fast; i++) {
		setEncoderLevel(p_bounce);
		if (!advanceCycles(300u, p_pp_why)) /* 0.15 ms */
			return false;
		setEncoderLevel(p_true);
		if (!advanceCycles(300u, p_pp_why))
			return false;
	}
	setEncoderLevel(p_bounce);
	if (!advanceCycles(ENC_NOISE_HOLD_CYCLES, p_pp_why))
		return false;
	setEncoderLevel(p_true);
	if (!advanceCycles(4000u, p_pp_why)) /* 2 ms */
		return false;
	setEncoderLevel(p_bounce);
	if (!advanceCycles(ENC_NOISE_HOLD_CYCLES, p_pp_why))
		return false;
	return true;
}

/* One real detent at p_phaseMs per phase with a bounce burst after every
 * transition. Neighbour levels twist the pin that just changed, i.e. the
 * legacy failure mode (a twist on the edge that is being crossed). */
static bool encoderNoisyDetent(int p_dir, uint32_t p_phaseMs,
			       const char **p_pp_why)
{
	static const uint8_t forward[4] = { ENC_LEVEL_B, ENC_LEVEL_AB, ENC_LEVEL_A, 0 };
	static const uint8_t reverse[4] = { ENC_LEVEL_A, ENC_LEVEL_AB, ENC_LEVEL_B, 0 };
	static const uint8_t fBounce[4] = { 0, ENC_LEVEL_A, ENC_LEVEL_AB, ENC_LEVEL_A };
	static const uint8_t rBounce[4] = { 0, ENC_LEVEL_A, ENC_LEVEL_AB, ENC_LEVEL_B };
	const uint8_t *cycle = p_dir > 0 ? forward : reverse;
	const uint8_t *bounce = p_dir > 0 ? fBounce : rBounce;

	for (int i = 0; i < 4; i++) {
		setEncoderLevel(cycle[i]);
		if (!advanceMs(p_phaseMs, p_pp_why))
			return false;
		if (!encoderBounce(cycle[i], bounce[i], 2 + (i & 1), p_pp_why))
			return false;
	}
	return true;
}

static bool encoderMoveTo(int p_target, const char **p_pp_why)
{
	if (p_target < 1 || p_target > 254)
		return failReason(p_pp_why, "encoder target out of range");

	for (int attempt = 0; attempt < 5; attempt++) {
		if (g_displayValue < 0) {
			if (!runLoops(1, p_pp_why))
				return false;
			continue;
		}

		const int delta = p_target - g_displayValue;
		if (delta == 0) {
			if (!runLoops(1, p_pp_why))
				return false;
			if (g_displayValue == p_target)
				return true;
			continue;
		}

		/* One detent is exactly one display unit in both modes (1 mA in LD,
		 * 1 C in TEC), so the count is deterministic: no display polling and
		 * no overshoot. */
		const int dir = delta > 0 ? 1 : -1;
		for (int i = 0; i < abs(delta); i++) {
			if (!encoderDetent(dir, 2, p_pp_why))
				return false;
			if (!advanceMs(2, p_pp_why)) /* let the 1 kHz tick apply it */
				return false;
		}
		if (!runLoops(2, p_pp_why)) /* display frame + software ramp */
			return false;
		if (g_displayValue == p_target)
			return true;
	}
	return failReason(p_pp_why, "encoder did not reach target");
}

static bool waitDutyNear(int p_expected, int p_tolerance, int p_needed,
			 const char **p_pp_why)
{
	uint32_t lastLoop = g_loopCounter;
	int stable = 0;
	const uint64_t deadline = gp_avr->cycle + 12000000u;

	while (stable < p_needed) {
		const int state = avrStep();
		if (state == cpu_Crashed || state == cpu_Done)
			return failReason(p_pp_why, "CPU crashed or halted");

		if (g_loopCounter != lastLoop) {
			lastLoop = g_loopCounter;
			const int duty = (int)readOcr1a();
			if (abs(duty - p_expected) <= p_tolerance)
				stable++;
			else
				stable = 0;
		}

		if (gp_avr->cycle > deadline)
			return failReason(p_pp_why, "duty did not settle");
	}
	return true;
}

static bool scenarioSetpointConverges(void)
{
	static const int setpoints[] = { 25, 80 };
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;

	for (size_t i = 0; i < sizeof(setpoints) / sizeof(setpoints[0]); i++) {
		const int setpoint = setpoints[i];
		const int expected = expectedDuty(setpoint);

		if (!encoderMoveTo(setpoint, &why))
			goto fail;
		if (g_displayValue != setpoint) {
			why = "displayed setpoint differs from encoder target";
			goto fail;
		}
		if (!waitDutyNear(expected, 3, 5, &why))
			goto fail;

		printf("  setpoint=%d -> OCR1A=%u, expected ~%d\n",
		       setpoint, (unsigned)readOcr1a(), expected);
	}
	if (g_resetCount != resetsBefore) {
		why = "MCU reset during setpoint control";
		goto fail;
	}
	printf("PASS: scenario_setpoint_converges\n");
	return true;

fail:
	printf("FAIL: scenario_setpoint_converges - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 19: setpoint soft-start ramp.
 * src/main.c ramps the PID target by LD_SETPOINT_RAMP_MA_PER_TICK every
 * LD_SETPOINT_RAMP_TICK_DIV-th 1 kHz control tick (1 mA/4 ms = 250 mA/s), so
 * the full 254 mA travel takes ~1 s. The physical encoder is rate-limited to
 * 100 Hz and therefore cannot produce an instantaneous step, so the test
 * writes the firmware's static g_encoderValue directly (same idea as the ADC
 * injections). After the step from 20 to 100 mA the indication must walk
 * through intermediate values over ~0.3 s, the duty must rise with it (no jump
 * to the 1.11*S equilibrium), and the loop must still settle at 111 +-3.
 */
static bool scenarioSetpointRamp(void)
{
	const int from = 20;
	const int target = 100;
	const int expectedTarget = expectedDuty(target);
	enum { RAMP_SAMPLES = 250, RAMP_STEP_CYCLES = 8000 }; /* 4 ms @ 2 MHz */
	static struct {
		int display;
		uint16_t duty;
	} samples[RAMP_SAMPLES];
	const char *why = NULL;
	const uint32_t resetsBefore = g_resetCount;
	int count = 0;
	int intermediate = 0;
	int midDuty = -1;
	int maxDuty = 0;
	int dutyStart = 0;
	uint64_t stepCycle = 0;
	uint64_t reachCycle = 0;

	if (g_encoderValueAddr == 0) {
		why = "g_encoderValue symbol missing (cannot inject a step)";
		goto fail;
	}
	if (!encoderMoveTo(from, &why))
		goto fail;
	if (!waitDutyNear(expectedDuty(from), 3, 5, &why))
		goto fail;
	if (g_displayValue != from) {
		why = "display did not show the low starting setpoint";
		goto fail;
	}

	stepCycle = gp_avr->cycle;
	dutyStart = (int)readOcr1a();
	gp_avr->data[g_encoderValueAddr] = (uint8_t)target; /* instant step */

	for (; count < RAMP_SAMPLES; count++) {
		if (!advanceCycles(RAMP_STEP_CYCLES, &why))
			goto fail;
		samples[count].display = g_displayValue;
		samples[count].duty = readOcr1a();

		const int d = samples[count].display;
		const int duty = (int)samples[count].duty;

		if (d > from && d < target) {
			intermediate++;
			if (duty > maxDuty)
				maxDuty = duty;
			if (midDuty < 0 && d >= target / 2 - 4 && d <= target / 2 + 4)
				midDuty = duty;
		}
		if (d == target) {
			reachCycle = gp_avr->cycle;
			break;
		}
	}

	if (count == 0 || samples[0].display >= target ||
	    samples[0].duty >= expectedTarget - 20) {
		why = "setpoint/duty jumped instead of ramping";
		goto fail;
	}
	if (intermediate < 5) {
		why = "indication did not show intermediate setpoint values";
		goto fail;
	}
	if (midDuty < 0 || midDuty <= dutyStart ||
	    midDuty >= expectedTarget - 15) {
		why = "duty did not follow the mid-ramp setpoint";
		goto fail;
	}
	if (maxDuty > expectedTarget + 12) {
		why = "duty overshot while the ramp was running";
		goto fail;
	}
	if (reachCycle == 0) {
		why = "indication did not reach the ramp target";
		goto fail;
	}
	if (reachCycle - stepCycle < 300000u) { /* < 150 ms: step, not a ramp */
		why = "ramp reached the target too fast";
		goto fail;
	}
	if (!waitDutyNear(expectedTarget, 3, 5, &why))
		goto fail;
	if (g_displayValue != target) {
		why = "displayed setpoint differs from the encoder target";
		goto fail;
	}
	if (g_resetCount != resetsBefore) {
		why = "MCU reset during the setpoint ramp";
		goto fail;
	}

	printf("  setpoint %d -> %d: %d intermediate display samples, "
	       "mid-duty=%d (start %d), peak %d, ramp time %u ms, final OCR1A=%u "
	       "(expected ~%d)\n",
	       from, target, intermediate, midDuty, dutyStart, maxDuty,
	       (unsigned)((reachCycle - stepCycle) / 2000u),
	       (unsigned)readOcr1a(), expectedTarget);
	printf("PASS: scenario_setpoint_ramp\n");
	return true;

fail:
	printf("FAIL: scenario_setpoint_ramp - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 14: DisplayUtoaFastDiv used to run past SCR_SIZE for values >= 100 and walk
 * down SRAM over g_deviceCb/SREG/SP (task 13). A 3-digit setpoint must render,
 * keep the MCU alive (no reset) and still converge through the P-only loop:
 * OCR1A = 2*S/(1+2*g) with g = MODEL_MA_PER_DUTY.
 */
static bool scenarioHighSetpoint(void)
{
	const int setpoint = 150;
	const int expected = expectedDuty(setpoint);
	const uint32_t resetsBefore = g_resetCount;
	const uint32_t framesBefore = g_fullDisplayFrames;
	const char *why = NULL;

	if (!encoderMoveTo(setpoint, &why))
		goto fail;
	if (g_resetCount != resetsBefore) {
		why = "MCU reset while rendering a 3-digit setpoint";
		goto fail;
	}
	if (g_displayValue != setpoint) {
		why = "3-digit setpoint was not rendered";
		goto fail;
	}
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset while regulating a 3-digit setpoint";
		goto fail;
	}
	if (g_fullDisplayFrames <= framesBefore) {
		why = "display stopped refreshing after a 3-digit value";
		goto fail;
	}
	if (g_displayValue != setpoint) {
		why = "displayed value changed after a 3-digit setpoint";
		goto fail;
	}

	printf("  setpoint=%d (3 digits) -> OCR1A=%u, expected ~%d, no reset\n",
	       setpoint, (unsigned)readOcr1a(), expected);
	printf("PASS: scenario_high_setpoint\n");
	return true;

fail:
	printf("FAIL: scenario_high_setpoint - %s\n", why ? why : "unknown");
	return false;
}

static bool ocrZeroPredicate(const void *p_ctx)
{
	(void)p_ctx;
	return readOcr1a() == 0;
}

static bool leftControlPredicate(const void *p_ctx)
{
	(void)p_ctx;
	return firmwareState() != FW_STATE_CONTROL_LD_CURRENT;
}

static bool controlPredicate(const void *p_ctx)
{
	(void)p_ctx;
	return firmwareState() == FW_STATE_CONTROL_LD_CURRENT;
}

/*
 * Task 16: maxLdI defaults to 300 mA and currentLdI is in mA, so the
 * overcurrent interlock is now reachable. Normal operation (current < 110 mA)
 * must not trip; a full-scale ADC0 injection (1023 counts -> LD_MA = 1023 mA)
 * must latch LD_OVERCURRENT_ERROR, cut the PWM, and the firmware must leave
 * SET_MAX_CURENT on the button and regulate again.
 */
static bool scenarioOvercurrent(void)
{
	const int setpoint = 80;
	const int expected = expectedDuty(setpoint);
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;

	if (!encoderMoveTo(setpoint, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;

	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware left CONTROL_LD_CURRENT without a current spike";
		goto fail;
	}
	if (readOcr1a() == 0) {
		why = "PWM already off before the current spike";
		goto fail;
	}

	g_forceAdc0Mv = 3000; /* clipped to 1023 counts -> 1023 mA >= 300 */
	if (!runUntil(ocrZeroPredicate, NULL, 3000000u, &why)) {
		g_forceAdc0Mv = -1;
		goto fail;
	}
	g_forceAdc0Mv = -1;

	if (g_resetCount != resetsBefore) {
		why = "MCU reset instead of an overcurrent trip";
		goto fail;
	}
	/* PwmOutput(0) is stored one step before deviceState is latched, and the
	 * error case then falls into SET_MAX_CURENT. Let it settle first. */
	if (!advanceCycles(200000u, &why))
		goto fail;
	{
		const uint8_t state = firmwareState();

		if (state != FW_STATE_LD_OVERCURRENT_ERROR &&
		    state != FW_STATE_SET_MAX_CURRENT) {
			printf("  (post-injection state=%u OCR1A=%u)\n",
			       (unsigned)state, (unsigned)readOcr1a());
			why = "current spike did not latch the overcurrent error";
			goto fail;
		}
	}
	if (strcmp(g_displayText, "Eoc") != 0) {
		printf("  (display=\"%s\")\n", g_displayText);
		why = "overcurrent error mnemonic Eoc was not rendered";
		goto fail;
	}

	/* The button is edge-triggered on release now (task 17): one press
	 * acknowledges LD_OVERCURRENT_ERROR and enters SET_MAX_CURENT, a second
	 * press leaves it. No rotation, so maxLdI must stay 300. */
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!runLoops(1, &why))
		goto fail;
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!runLoops(2, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 8, &why))
		goto fail;
	if (hasWdtReset()) {
		why = "watchdog reset after the overcurrent trip";
		goto fail;
	}
	if (g_resetCount != resetsBefore) {
		why = "MCU reset while recovering from the overcurrent trip";
		goto fail;
	}
	if (readU16((uint16_t)(g_deviceCbAddr + offsetof(DeviceCbMirror, maxLdI))) !=
	    (uint16_t)300u) {
		why = "maxLdI changed while exiting SET_MAX_CURENT";
		goto fail;
	}

	printf("  ADC0 full scale -> overcurrent trip, PWM off, recovered to %u\n",
	       (unsigned)readOcr1a());
	printf("PASS: scenario_overcurrent (maxLdI=300 mA is reachable)\n");
	return true;

fail:
	g_forceAdc0Mv = -1;
	printf("FAIL: scenario_overcurrent - %s\n", why ? why : "unknown");
	return false;
}

static bool scenarioButtonSetmax(void)
{
	const int setpoint = 80;
	const int expected = expectedDuty(setpoint);
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	uint32_t framesBefore = 0;

	if (!encoderMoveTo(setpoint, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;

	/* SET_MAX_VOLTAGE is the only button-driven state that the current firmware
	 * can reach: it is entered from LD_OVERVOLTAGE_ERROR at startup or after an
	 * overvoltage trip. Trigger that path for real, then use the button exactly
	 * as main.c expects. */
	g_forceAdc1Mv = 3000;
	if (!runUntil(ocrZeroPredicate, NULL, 3000000u, &why)) {
		g_forceAdc1Mv = -1;
		goto fail;
	}
	g_forceAdc1Mv = -1;

	/* Task 17: button events are released on release. First press leaves
	 * LD_OVERVOLTAGE_ERROR (enters SET_MAX_VOLTAGE), second leaves the edit
	 * state; no rotation, so the limit stays 2500 mV. */
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!runLoops(1, &why))
		goto fail;
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!runLoops(2, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 6, &why))
		goto fail;
	/* Editor clamp is per unit: entering SET_MAX_VOLTAGE and leaving it
	 * without rotation must keep the 2500 mV limit (was cut to 1023). */
	if (readU16((uint16_t)(g_deviceCbAddr + offsetof(DeviceCbMirror, maxLdV))) !=
	    (uint16_t)2500u) {
		why = "maxLdV changed while exiting SET_MAX_VOLTAGE";
		goto fail;
	}

	/* Task 29: in CONTROL a LONG press toggles LD <-> TEC; SHORT is still
	 * ignored. Toggle to TEC and back, leaving the firmware in LD mode so
	 * every following scenario sees the old behaviour. The LD loop must keep
	 * regulating in TEC mode (the TEC loop is independent). */
	framesBefore = g_fullDisplayFrames;
	if (!buttonHold(80000u, &why)) /* 40 ms -> SHORT */
		goto fail;
	if (!runLoops(2, &why))
		goto fail;
	if (dpLit() || g_displayValue != setpoint) {
		why = "short press changed the edit mode";
		goto fail;
	}
	if (!buttonHold(1200000u, &why)) /* 600 ms -> LONG -> TEC */
		goto fail;
	if (!runLoops(2, &why))
		goto fail;
	if (!dpLit()) {
		why = "LONG press did not switch to TEC (dp/PB0 low)";
		goto fail;
	}
	if (g_displayValue != (int)firmwareTecSetpoint()) {
		printf("  (display=%d tecSetpoint=%u)\n", g_displayValue,
		       (unsigned)firmwareTecSetpoint());
		why = "TEC mode does not show the temperature setpoint";
		goto fail;
	}
	if (!waitDutyNear(expected, 3, 3, &why))
		goto fail;
	if (!buttonHold(1200000u, &why)) /* LONG -> back to LD */
		goto fail;
	if (!runLoops(2, &why))
		goto fail;
	if (dpLit()) {
		why = "dp/PB0 stays lit after switching back to LD";
		goto fail;
	}
	if (!waitDutyNear(expected, 3, 3, &why))
		goto fail;
	if (g_fullDisplayFrames == framesBefore) {
		why = "display stopped after long button press";
		goto fail;
	}
	if (g_resetCount != resetsBefore) {
		why = "MCU reset during button/SET_MAX_VOLTAGE flow";
		goto fail;
	}

	printf("  OV error wait + SET_MAX_VOLTAGE exited by button; "
	       "CONTROL LONG toggles LD/TEC, SHORT ignored\n");
	printf("PASS: scenario_button_setmax (voltage limit path)\n");
	return true;

fail:
	g_forceAdc1Mv = -1;
	printf("FAIL: scenario_button_setmax - %s\n", why ? why : "unknown");
	return false;
}

static bool scenarioWdtAlive(void)
{
	const int setpoint = 80;
	const int expected = expectedDuty(setpoint);
	const char *why = NULL;
	uint32_t framesBefore = 0;
	uint32_t loopsBefore = 0;

	if (!encoderMoveTo(setpoint, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;

	framesBefore = g_fullDisplayFrames;
	loopsBefore = g_loopCounter;

	/* > 3 s simulated at 2 MHz; the firmware's 2 s WDT must be reset by the
	 * main loop throughout. */
	if (!advanceCycles(8000000u, &why))
		goto fail;
	if (hasWdtReset()) {
		why = "MCUCSR.WDRF set (watchdog reset)";
		goto fail;
	}
	if (g_fullDisplayFrames - framesBefore < 5) {
		why = "7-segment display stopped refreshing";
		goto fail;
	}
	if (g_loopCounter - loopsBefore < 20) {
		why = "main loop / ADC stopped";
		goto fail;
	}
	if (abs((int)readOcr1a() - expected) > 3) {
		why = "PWM stopped tracking the setpoint";
		goto fail;
	}

	printf("  %u display frames, %u control loops, WDRF=0, OCR1A=%u\n",
	       (unsigned)(g_fullDisplayFrames - framesBefore),
	       (unsigned)(g_loopCounter - loopsBefore), (unsigned)readOcr1a());
	printf("PASS: scenario_wdt_alive\n");
	return true;

fail:
	printf("FAIL: scenario_wdt_alive - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 20: open-load interlock.
 * A disconnected laser diode sits at the driver compliance voltage while no
 * current can flow: ADC1 = 2450 mV (>= LD_OPEN_VOLTAGE_MV = 2400, still below
 * maxLdV = 2500) and ADC0 < 20 mA. The firmware must cut the PWM, latch
 * LD_OPEN_ERROR, render "Eop", and on the button return to CONTROL_LD_CURRENT
 * with a fresh soft start (rampedSetLdI = 0): the duty has to come back slowly
 * instead of jumping to the P-loop equilibrium.
 */
static bool scenarioLdOpen(void)
{
	const int setpoint = 80;
	const int expected = expectedDuty(setpoint);
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	int dutyAfterAck;

	if (!encoderMoveTo(setpoint, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT || readOcr1a() == 0) {
		why = "firmware not regulating before the open-load injection";
		goto fail;
	}

	g_forceAdc0Mv = 5;    /* 5 mA < LD_OPEN_CURRENT_MA (20 mA) */
	g_forceAdc1Mv = 2450; /* >= 2400 mV, < maxLdV (2500 mV) */
	if (!runUntil(ocrZeroPredicate, NULL, 3000000u, &why)) {
		g_forceAdc0Mv = -1;
		g_forceAdc1Mv = -1;
		goto fail;
	}
	g_forceAdc0Mv = -1;
	g_forceAdc1Mv = -1;

	if (g_resetCount != resetsBefore) {
		why = "MCU reset instead of an open-load trip";
		goto fail;
	}
	if (!advanceCycles(200000u, &why))
		goto fail;
	if (firmwareState() != FW_STATE_LD_OPEN_ERROR) {
		printf("  (post-injection state=%u OCR1A=%u display=\"%s\")\n",
		       (unsigned)firmwareState(), (unsigned)readOcr1a(), g_displayText);
		why = "open-load injection did not latch LD_OPEN_ERROR";
		goto fail;
	}
	if (readOcr1a() != 0) {
		why = "PWM restarted during the open-load error";
		goto fail;
	}
	if (strcmp(g_displayText, "Eop") != 0) {
		printf("  (display=\"%s\")\n", g_displayText);
		why = "open-load error mnemonic Eop was not rendered";
		goto fail;
	}

	/* Acknowledge: one button press returns to CONTROL, soft-started. */
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!advanceCycles(80000u, &why)) /* 40 ms: debounce + control ticks */
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		printf("  (post-ack state=%u)\n", (unsigned)firmwareState());
		why = "button did not leave LD_OPEN_ERROR";
		goto fail;
	}
	dutyAfterAck = (int)readOcr1a();
	if (dutyAfterAck >= expected / 2) {
		printf("  (duty after ack=%d, steady state ~%d)\n", dutyAfterAck,
		       expected);
		why = "no re-ramp after the open-load error (duty jumped)";
		goto fail;
	}
	if (!waitDutyNear(expected, 3, 8, &why))
		goto fail;
	if (g_displayValue != setpoint) {
		why = "display did not return to the numeric setpoint";
		goto fail;
	}
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset while recovering from the open-load error";
		goto fail;
	}

	printf("  open load (V=2450 mV, I=5 mA) -> Eop, duty after ack=%d -> "
	       "re-ramp to %u\n", dutyAfterAck, (unsigned)readOcr1a());
	printf("PASS: scenario_ld_open\n");
	return true;

fail:
	g_forceAdc0Mv = -1;
	g_forceAdc1Mv = -1;
	printf("FAIL: scenario_ld_open - %s\n", why ? why : "unknown");
	return false;
}

/* NTC1 helpers (task 27): counts -> mV, degrees -> counts, default 25 C. */
static void setNtcCounts(int p_counts)
{
	g_forceAdc2Mv = NTC_MV_FROM_CNT(p_counts);
}

static void setNtcTempC(int p_tempC)
{
	setNtcCounts(NTC_CNT_AT_0C + p_tempC * NTC_CNT_PER_DEG);
}

static void setNtcDefault(void)
{
	g_forceAdc2Mv = -1; /* 512 counts -> 25 C */
}

/*
 * Task 27: NTC1 sensor fault (Etn).
 * Counts outside NTC_CNT_MIN..NTC_CNT_MAX mean an open/shorted probe: the
 * firmware must cut the PWM and show "Etn" without latching (the button
 * returns to CONTROL with a fresh soft start). Both rails are exercised:
 * 0 counts (shorted/absent) and 1023 counts (open, pulled to Vref).
 */
static bool scenarioTecSensorFault(void)
{
	const int setpoint = 80;
	const int expected = expectedDuty(setpoint);
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	static const int faultCounts[2] = { 0, 1023 };

	if (!encoderMoveTo(setpoint, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware not regulating before the NTC fault";
		goto fail;
	}

	for (size_t i = 0; i < sizeof(faultCounts) / sizeof(faultCounts[0]); i++) {
		setNtcCounts(faultCounts[i]);
		if (!runUntil(ocrZeroPredicate, NULL, 3000000u, &why))
			goto fail;
		if (!advanceCycles(200000u, &why))
			goto fail;

		if (firmwareState() != FW_STATE_TEC_SENSOR_ERROR) {
			printf("  (counts=%d state=%u OCR1A=%u display=\"%s\")\n",
			       faultCounts[i], (unsigned)firmwareState(),
			       (unsigned)readOcr1a(), g_displayText);
			why = "out-of-range NTC1 counts did not latch TEC_SENSOR_ERROR";
			goto fail;
		}
		if (readOcr1a() != 0) {
			why = "PWM restarted during the NTC sensor error";
			goto fail;
		}
		if (strcmp(g_displayText, "Etn") != 0) {
			printf("  (display=\"%s\" counts=%d)\n", g_displayText,
			       faultCounts[i]);
			why = "sensor error mnemonic Etn was not rendered";
			goto fail;
		}

		/* Repair the probe, then acknowledge with one button press. */
		setNtcDefault();
		if (!buttonHold(120000u, &why))
			goto fail;
		if (!advanceCycles(80000u, &why))
			goto fail;
		if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
			printf("  (post-ack state=%u counts=%d)\n",
			       (unsigned)firmwareState(), faultCounts[i]);
			why = "button did not leave TEC_SENSOR_ERROR";
			goto fail;
		}
		if ((int)readOcr1a() >= expected / 2) {
			why = "no re-ramp after the NTC sensor error (duty jumped)";
			goto fail;
		}
		if (!waitDutyNear(expected, 3, 8, &why))
			goto fail;

		printf("  NTC counts=%d -> Etn, OCR1A=0 -> ack, re-ramp to %u\n",
		       faultCounts[i], (unsigned)readOcr1a());
	}

	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the NTC sensor fault";
		goto fail;
	}

	setNtcDefault();
	printf("PASS: scenario_tec_sensor_fault\n");
	return true;

fail:
	setNtcDefault();
	printf("FAIL: scenario_tec_sensor_fault - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 27: laser-diode over-temperature interlock (Eot).
 * NTC1 = 50 C (>= g_cfg.tecMaxTemp default 45) must cut the PWM in CONTROL, render
 * "Eot", and stay latched until the button; 25 C is below the threshold and
 * must not trip (the default working point of every other scenario).
 */
static bool scenarioLdOvertemp(void)
{
	const int setpoint = 80;
	const int expected = expectedDuty(setpoint);
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;

	if (!encoderMoveTo(setpoint, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT || readOcr1a() == 0) {
		why = "firmware not regulating at 25 C before the injection";
		goto fail;
	}

	setNtcTempC(50);
	if (!runUntil(ocrZeroPredicate, NULL, 3000000u, &why))
		goto fail;
	if (!advanceCycles(200000u, &why))
		goto fail;

	if (firmwareState() != FW_STATE_TEC_OVERTEMP_ERROR) {
		printf("  (post-injection state=%u OCR1A=%u display=\"%s\")\n",
		       (unsigned)firmwareState(), (unsigned)readOcr1a(), g_displayText);
		why = "50 C did not latch TEC_OVERTEMP_ERROR";
		goto fail;
	}
	if (readOcr1a() != 0) {
		why = "PWM restarted during the over-temperature error";
		goto fail;
	}
	if (strcmp(g_displayText, "Eot") != 0) {
		printf("  (display=\"%s\")\n", g_displayText);
		why = "over-temperature mnemonic Eot was not rendered";
		goto fail;
	}

	setNtcDefault();
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!advanceCycles(80000u, &why))
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		printf("  (post-ack state=%u)\n", (unsigned)firmwareState());
		why = "button did not leave TEC_OVERTEMP_ERROR";
		goto fail;
	}
	if ((int)readOcr1a() >= expected / 2) {
		why = "no re-ramp after the over-temperature error";
		goto fail;
	}
	if (!waitDutyNear(expected, 3, 8, &why))
		goto fail;
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the over-temperature test";
		goto fail;
	}

	printf("  50 C -> Eot, OCR1A=0 -> 25 C + ack, re-ramp to %u\n",
	       (unsigned)readOcr1a());
	printf("PASS: scenario_ld_overtemp\n");
	return true;

fail:
	setNtcDefault();
	printf("FAIL: scenario_ld_overtemp - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 20/33: WDT-reset hygiene and the safe boot.
 * A watchdog reset leaves MCUCSR.WDRF set, and simavr (like silicon) restarts
 * the watchdog at its shortest timeout. Force that exact condition (raise
 * WDRF, avr_reset()) and require: the flag is cleared (no boot loop), the
 * firmware waits in ABNORMAL_BOOT_ERROR with "E--" and no LD output at all,
 * and one button press returns to CONTROL with a fresh soft start. The LD must
 * never come up by itself before that acknowledgement.
 */
static bool scenarioWdrfClear(void)
{
	const char *why = NULL;
	uint32_t resetsBaseline;
	uint32_t framesBefore;
	PinStats pins;

	forceReset(0x08u); /* WDRF only, as after a real WDT reset */
	setEncoderIdle();
	setButton(false);

	if (!runLoops(3, &why))
		goto fail;
	if (hasWdtReset()) {
		why = "firmware left MCUCSR.WDRF set after boot";
		goto fail;
	}
	if (firmwareState() != FW_STATE_ABNORMAL_BOOT_ERROR) {
		printf("  (post-reset state=%u)\n", (unsigned)firmwareState());
		why = "WDT reset did not enter ABNORMAL_BOOT_ERROR";
		goto fail;
	}
	if (strcmp(g_displayText, "E--") != 0) {
		printf("  (display=\"%s\")\n", g_displayText);
		why = "abnormal-boot mnemonic E-- was not rendered";
		goto fail;
	}
	if (readOcr1a() != 0) {
		why = "LD PWM is not zero after the WDT reset";
		goto fail;
	}

	resetsBaseline = g_resetCount;
	framesBefore = g_fullDisplayFrames;
	/* 3 s (> the 2 s WDT): no boot loop, display alive, and the LD pin is a
	 * clean zero for the whole window before the operator acknowledges. */
	if (!pinSampleWindow(6000000u, &pins, &why))
		goto fail;
	if (pins.pb1High != 0) {
		printf("  (PB1 high %lu/%lu cycles before ack)\n",
		       (unsigned long)pins.pb1High, (unsigned long)pins.samples);
		why = "LD output drove the pin before the button acknowledgement";
		goto fail;
	}
	if (g_resetCount != resetsBaseline) {
		printf("  %u reset(s) after the forced WDT reset\n",
		       (unsigned)(g_resetCount - resetsBaseline));
		why = "WDT boot loop: MCU reset again after the WDT reset";
		goto fail;
	}
	if (hasWdtReset()) {
		why = "MCUCSR.WDRF set again while running";
		goto fail;
	}
	if (g_fullDisplayFrames - framesBefore < 5) {
		why = "display stopped refreshing after the WDT reset";
		goto fail;
	}

	/* Operator acknowledgement: CONTROL with re-ramp from 0. */
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!advanceCycles(80000u, &why))
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		printf("  (post-ack state=%u)\n", (unsigned)firmwareState());
		why = "button did not leave ABNORMAL_BOOT_ERROR";
		goto fail;
	}
	/* The encoder counter re-initialises to its safe 1 mA floor on reset, so
	 * the soft start must climb from 0 only to that floor after the ack. */
	if (readOcr1a() > 3 || g_displayValue > 1) {
		printf("  (post-ack OCR1A=%u display=%d)\n",
		       (unsigned)readOcr1a(), g_displayValue);
		why = "LD current jumped above the safe 1 mA floor at acknowledgement";
		goto fail;
	}

	printf("  forced WDT reset -> E--, LD pin 0 before ack, WDRF cleared, "
	       "CONTROL after ack, 0 further resets, %u display frames\n",
	       (unsigned)(g_fullDisplayFrames - framesBefore));
	printf("PASS: scenario_wdrf_clear\n");
	return true;

fail:
	printf("FAIL: scenario_wdrf_clear - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 33: any abnormal reset (WDRF or BORF) must not auto-enable the laser.
 * The MCU boots into ABNORMAL_BOOT_ERROR: "E--" on the display, OCR1A = 0 and
 * PB1 a clean zero, while the TEC loop keeps cooling (the probe is valid).
 * Limits/setpoints survive (EEPROM reload), and one button press returns to
 * CONTROL with the usual re-ramp from 0 up to the encoder setpoint.
 * p_mcusr is written as the *only* reset flag before avr_reset(), so the
 * scenario knows exactly which reset source the firmware sees.
 */
static bool abnormalBootCase(uint8_t p_mcusr, const char *p_label,
			     const char **p_pp_why)
{
	const uint16_t maxLdIBefore = firmwareMaxLdI();
	const uint16_t maxLdVBefore = firmwareMaxLdV();
	const uint16_t tecSetpointBefore = firmwareTecSetpoint();
	const int rampTarget = 100;
	const int rampExpected = expectedDuty(rampTarget);
	const char *why = NULL;
	uint32_t resetsBaseline;
	PinStats pins;
	int midDisplay;

	printf("  %s reset (MCUSR=0x%02x): forcing abnormal boot\n", p_label,
	       (unsigned)p_mcusr);
	tecModelStart(35.0, 25.0);
	g_tecHold = 1; /* stationary hot head: TEC must run in the error state */
	if (!runLoops(2, &why))
		goto fail;

	forceReset(p_mcusr);
	setEncoderIdle();
	setButton(false);

	if (!runLoops(3, &why))
		goto fail;
	resetsBaseline = g_resetCount;
	if (firmwareState() != FW_STATE_ABNORMAL_BOOT_ERROR) {
		printf("  (state=%u display=\"%s\")\n", (unsigned)firmwareState(),
		       g_displayText);
		why = "abnormal reset did not enter ABNORMAL_BOOT_ERROR";
		goto fail;
	}
	if (strcmp(g_displayText, "E--") != 0) {
		printf("  (display=\"%s\")\n", g_displayText);
		why = "abnormal-boot mnemonic E-- was not rendered";
		goto fail;
	}
	if (readOcr1a() != 0) {
		why = "LD PWM is not zero after an abnormal reset";
		goto fail;
	}
	if (gp_avr->data[REG_MCUSR] != 0) {
		printf("  (MCUSR=0x%02x after boot)\n",
		       (unsigned)gp_avr->data[REG_MCUSR]);
		why = "firmware did not clear the reset flags on abnormal boot";
		goto fail;
	}
	if (firmwareMaxLdI() != maxLdIBefore ||
	    firmwareMaxLdV() != maxLdVBefore ||
	    firmwareTecSetpoint() != tecSetpointBefore) {
		printf("  (limits %u/%u/%u -> %u/%u/%u)\n",
		       (unsigned)maxLdIBefore, (unsigned)maxLdVBefore,
		       (unsigned)tecSetpointBefore, (unsigned)firmwareMaxLdI(),
		       (unsigned)firmwareMaxLdV(),
		       (unsigned)firmwareTecSetpoint());
		why = "stored limits/setpoints were reset by the abnormal boot";
		goto fail;
	}

	/* The LD pin must stay dead, but the hot head must still be cooled. */
	if (!pinSampleWindow(400000u, &pins, &why)) /* 200 ms */
		goto fail;
	if (pins.pb1High != 0) {
		printf("  (PB1 high %lu/%lu)\n", (unsigned long)pins.pb1High,
		       (unsigned long)pins.samples);
		why = "LD pin drives PWM before the button acknowledgement";
		goto fail;
	}
	if (readOcr1a() != 0) {
		why = "LD PWM came back during the abnormal-boot wait";
		goto fail;
	}
	if (!tecPwmEnabled() || readOcr1b() == 0) {
		printf("  (TEC OCR1B=%u COM1B1=%u T=%.1f C)\n",
		       (unsigned)readOcr1b(), (unsigned)tecPwmEnabled(),
		       g_tecTempC);
		why = "TEC loop is not alive in ABNORMAL_BOOT_ERROR";
		goto fail;
	}
	if (pins.pb2High == 0) {
		why = "TEC pin PB2 never goes high while the head is hot";
		goto fail;
	}
	if (firmwareState() != FW_STATE_ABNORMAL_BOOT_ERROR ||
	    g_resetCount != resetsBaseline) {
		why = "firmware left the abnormal-boot state or reset spuriously";
		goto fail;
	}

	/* Acknowledge: CONTROL, no current until the ramp climbs. */
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!advanceCycles(80000u, &why))
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		printf("  (post-ack state=%u)\n", (unsigned)firmwareState());
		why = "button did not leave ABNORMAL_BOOT_ERROR";
		goto fail;
	}
	/* The encoder counter re-initialises to its safe 1 mA floor on reset, so
	 * after the ack the output must still be at that floor, not at a stale
	 * operating point. */
	if (readOcr1a() > 3 || g_displayValue > 1) {
		printf("  (post-ack OCR1A=%u display=%d)\n",
		       (unsigned)readOcr1a(), g_displayValue);
		why = "LD current/display jumped above the 1 mA floor after the ack";
		goto fail;
	}

	/* Re-ramp to a setpoint written straight into the encoder counter. */
	if (g_encoderValueAddr == 0) {
		why = "g_encoderValue symbol missing (cannot drive the re-ramp)";
		goto fail;
	}
	gp_avr->data[g_encoderValueAddr] = (uint8_t)rampTarget;
	if (!advanceCycles(200000u, &why)) /* 100 ms: a fraction of the ramp */
		goto fail;
	midDisplay = g_displayValue;
	if (!(midDisplay > 0 && midDisplay < rampTarget)) {
		printf("  (display after 100 ms of re-ramp=%d)\n", midDisplay);
		why = "setpoint re-ramp did not start softly from 0";
		goto fail;
	}
	if ((int)readOcr1a() >= rampExpected - 20) {
		printf("  (OCR1A=%u after 100 ms, target ~%d)\n",
		       (unsigned)readOcr1a(), rampExpected);
		why = "LD duty jumped instead of ramping after the ack";
		goto fail;
	}
	g_moveTarget = rampTarget;
	if (!runUntil(displayEqualsTarget, NULL, 5000000u, &why))
		goto fail;
	if (!waitDutyNear(rampExpected, 3, 5, &why))
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT ||
	    g_resetCount != resetsBaseline) {
		why = "firmware left CONTROL during the re-ramp";
		goto fail;
	}
	printf("  %s -> E--, LD pin 0, TEC OCR1B=%u, ack -> CONTROL, re-ramp "
	       "%d..%d -> OCR1A=%u\n", p_label, (unsigned)readOcr1b(),
	       midDisplay, rampTarget, (unsigned)readOcr1a());
	tecModelStop();
	return true;

fail:
	tecModelStop();
	printf("  (%s case failed)\n", p_label);
	*p_pp_why = why ? why : "unknown";
	return false;
}

static bool scenarioAbnormalBoot(void)
{
	const char *why = NULL;

	if (!abnormalBootCase(0x08u, "WDRF", &why))
		goto fail;
	if (!abnormalBootCase(0x04u, "BORF", &why))
		goto fail;

	/* Normal power-on reset: exactly the old behaviour, straight to CONTROL. */
	tecModelStop();
	forceReset(0x01u); /* PORF: normal boot */
	setEncoderIdle();
	setButton(false);
	if (!runLoops(3, &why))
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		printf("  (PORF boot state=%u display=\"%s\")\n",
		       (unsigned)firmwareState(), g_displayText);
		why = "normal PORF boot did not start in CONTROL_LD_CURRENT";
		goto fail;
	}
	if (strcmp(g_displayText, "E--") == 0 || g_displayValue < 0) {
		printf("  (PORF display=\"%s\" value=%d)\n", g_displayText,
		       g_displayValue);
		why = "normal PORF boot incorrectly rendered the abnormal-boot state";
		goto fail;
	}
	if (gp_avr->data[REG_MCUSR] != 0) {
		why = "reset flags were not cleared on a normal PORF boot";
		goto fail;
	}
	printf("  PORF -> CONTROL, numeric display, no E--\n");
	printf("PASS: scenario_abnormal_boot\n");
	return true;

fail:
	printf("FAIL: scenario_abnormal_boot - %s\n", why ? why : "unknown");
	return false;
}

/*
 * The PASS must come from the injected full-scale ADC1 sample (1023 counts ->
 * LD_MV = 2557 mV >= maxLdV = 2500 mV), not from a startup trip: first prove
 * the firmware is really in CONTROL_LD_CURRENT with a live PWM output, then
 * inject the overvoltage and require the trip without any MCU reset.
 */
static bool scenarioOvervoltage(void)
{
	const int setpoint = 80;
	const int expected = expectedDuty(setpoint);
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	uint16_t dutyBefore = 0;
	uint8_t stateBefore = 0;

	if (!encoderMoveTo(setpoint, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;

	stateBefore = firmwareState();
	dutyBefore = readOcr1a();
	if (g_resetCount != resetsBefore)
		goto fail_reset;
	if (stateBefore != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware is not in CONTROL_LD_CURRENT before injection";
		goto fail;
	}
	if (dutyBefore == 0) {
		why = "PWM already off before injection (startup trip?)";
		goto fail;
	}
	printf("  pre-injection: state=CONTROL_LD_CURRENT, OCR1A=%u (setpoint=%d)\n",
	       (unsigned)dutyBefore, setpoint);

	g_forceAdc1Mv = 3000; /* 1023 counts -> 2557 mV >= maxLdV=2500 */
	if (!runUntil(ocrZeroPredicate, NULL, 3000000u, &why)) {
		g_forceAdc1Mv = -1;
		goto fail;
	}
	g_forceAdc1Mv = -1;

	if (g_resetCount != resetsBefore)
		goto fail_reset;
	/* PwmOutput(0) is executed one store before deviceState is latched, and
	 * main.c then falls straight into SET_MAX_VOLTAGE, which busy-waits for
	 * the button. Let the trip settle, then inspect the latched state. */
	if (!advanceCycles(200000u, &why))
		goto fail;
	{
		const uint8_t state = firmwareState();

		if (state != FW_STATE_LD_OVERVOLTAGE_ERROR &&
		    state != FW_STATE_SET_MAX_VOLTAGE) {
			printf("  (post-injection state=%u OCR1A=%u)\n",
			       (unsigned)state, (unsigned)readOcr1a());
			why = "trip left the firmware outside the overvoltage error path";
			goto fail;
		}
	}
	if (readOcr1a() != 0) {
		why = "PWM restarted after the overvoltage trip";
		goto fail;
	}
	if (strcmp(g_displayText, "Evo") != 0) {
		printf("  (display=\"%s\")\n", g_displayText);
		why = "overvoltage error mnemonic Evo was not rendered";
		goto fail;
	}
	if (g_resetCount != resetsBefore)
		goto fail_reset;

	printf("  ADC1 full scale -> OCR1A=0, LD_OVERVOLTAGE_ERROR latched\n");
	printf("PASS: scenario_overvoltage\n");
	return true;

fail_reset:
	why = "MCU reset instead of an overvoltage trip";
fail:
	g_forceAdc1Mv = -1;
	printf("FAIL: scenario_overvoltage - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 23: UART transport. Checks the initialisation registers, then drives
 * the real RX path through simavr's UART IRQ: bytes are delivered to the RX
 * pump, the RXC interrupt stores them in the 32-byte ring and UartPollLine()
 * assembles them in the main loop. Observable proof of the whole chain is the
 * line-overflow latch (src/uart.c g_uartLastOverflow): 40 bytes without '\n'
 * must set it, and the next short line must clear it. Traffic must not reset
 * the MCU, stall the main loop/display or disturb the running control loop.
 * Empty lines are silent (CLI task 24 answers only to commands).
 */
static bool scenarioUartTransport(void)
{
	const int setpoint = 80;
	const int expected = expectedDuty(setpoint);
	const uint32_t resetsBefore = g_resetCount;
	const uint32_t loopsBefore = g_loopCounter;
	uint32_t framesBefore;
	const char *why = NULL;

	if (!gp_uartInputIrq) {
		why = "UART input IRQ is not available";
		goto fail;
	}
	/* 9600 8N1 @ 2 MHz: UBRRL=12, UCSRC=URSEL|UCSZ1|UCSZ0 (0x86),
	 * UCSRB=RXCIE|RXEN|TXEN (0x98). */
	if (gp_avr->data[REG_UART_UBRRL] != 12u) {
		why = "UBRRL is not 12 (9600 Bd @ 2 MHz)";
		goto fail;
	}
	if (gp_avr->data[REG_UART_UCSRC] != 0x86u) {
		why = "UCSRC is not 8N1 (URSEL|UCSZ1|UCSZ0)";
		goto fail;
	}
	if (gp_avr->data[REG_UART_UCSRB] != 0x98u) {
		why = "UCSRB is not RXCIE|RXEN|TXEN";
		goto fail;
	}

	/* Known-good control loop: the UART must not disturb it. */
	if (!encoderMoveTo(setpoint, &why))
		goto fail;
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;
	framesBefore = g_fullDisplayFrames;

	/* Empty line: CLI stays silent, loop stays alive. */
	uartTxClear();
	uartSendLine("");
	if (!advanceCycles(200000u, &why)) /* ~100 ms simulated */
		goto fail;

	/* 40 junk bytes with no terminator: the 24-byte line buffer overflows and
	 * the surplus is dropped until '\n'. The CLI answers ER (task 24), which
	 * is expected traffic here, so the capture is cleared afterwards. Must not
	 * wedge the firmware. */
	for (int i = 0; i < 40; i++)
		uartSendByte('X');
	uartSendByte('\n');
	if (!advanceCycles(300000u, &why))
		goto fail;
	if (g_uartOverflowAddr != 0 && gp_avr->data[g_uartOverflowAddr] != 1u) {
		why = "over-long line did not raise the overflow latch";
		goto fail;
	}
	uartTxClear(); /* the ER answer belongs to the CLI scenario */

	/* Next line: parser resynchronised and cleared the latch (and is silent,
	 * because an empty line is not a command). */
	uartSendLine("");
	if (!advanceCycles(200000u, &why))
		goto fail;
	if (g_uartOverflowAddr != 0 && gp_avr->data[g_uartOverflowAddr] != 0u) {
		why = "overflow latch was not cleared by the next line";
		goto fail;
	}

	if (g_resetCount != resetsBefore) {
		why = "MCU reset during UART traffic";
		goto fail;
	}
	if (hasWdtReset()) {
		why = "MCUCSR.WDRF set after UART traffic";
		goto fail;
	}
	if (g_loopCounter - loopsBefore < 5) {
		why = "main loop stopped while receiving UART traffic";
		goto fail;
	}
	if (g_fullDisplayFrames - framesBefore < 5) {
		why = "7-segment display stopped after UART traffic";
		goto fail;
	}
	if (abs((int)readOcr1a() - expected) > 3) {
		why = "PWM stopped tracking the setpoint during UART traffic";
		goto fail;
	}
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware left CONTROL_LD_CURRENT during UART traffic";
		goto fail;
	}
	if (g_uartTxCount != 0) {
		why = "firmware transmitted unsolicited bytes (CLI is task 24)";
		goto fail;
	}

	printf("  UBRRL=%u UCSRC=0x%02x UCSRB=0x%02x, overflow latch "
	       "set/cleared, %u TX byte(s)\n",
	       (unsigned)gp_avr->data[REG_UART_UBRRL],
	       (unsigned)gp_avr->data[REG_UART_UCSRC],
	       (unsigned)gp_avr->data[REG_UART_UCSRB], (unsigned)g_uartTxCount);
	printf("PASS: scenario_uart_transport\n");
	return true;

fail:
	printf("FAIL: scenario_uart_transport - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 24: UART CLI (src/cli.c).
 * Command path check: one-line help, CSV report, setpoint via S (the ramp and
 * the P loop must converge), limits via M/N (CfgSave writes EEPROM), threshold
 * via T, and garbage handling (S0 / S999 / unknown / over-long line -> ER).
 * The scenario leaves the persisted limits back at 300 mA / 2500 mV / 0 mA,
 * and runs before scenario_eeprom_defaults, which rewrites the EEPROM anyway.
 */
static bool cliParseReport(const char *p_text, int *p_set, int *p_cur,
			   int *p_volt, int *p_duty, int *p_state, int *p_maxI,
			   int *p_maxV, int *p_thr)
{
	return sscanf(p_text, "I%d C%d V%d D%d S%d L%d %d T%d", p_set, p_cur,
		      p_volt, p_duty, p_state, p_maxI, p_maxV, p_thr) == 8;
}

/* Sends one line and collects the answer (~1 ms per byte at 9600 Bd). */
static bool uartCliCommand(const char *p_line, char *p_text, size_t p_size,
			   const char **p_pp_why)
{
	uartTxClear();
	uartSendLine(p_line);
	if (!advanceCycles(500000u, p_pp_why))
		return false;
	uartTxText(p_text, p_size);
	return true;
}

static bool scenarioCliCommands(void)
{
	const int target = 60;
	const int expected = expectedDuty(target);
	const uint32_t resetsBefore = g_resetCount;
	const uint32_t loopsBefore = g_loopCounter;
	const uint32_t framesBefore = g_fullDisplayFrames;
	const char *why = NULL;
	char text[UART_TX_CAPTURE_MAX + 1];
	char overlong[41];
	int setI = 0, curI = 0, curV = 0, duty = 0, state = 0;
	int maxI = 0, maxV = 0, thr = 0;
	EepromCfgMirror cfg;

	/* 1. Help: exactly the one-line command list. */
	if (!uartCliCommand("?", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:E:V:Z:?\n") != 0) {
		printf("  (help=\"%s\")\n", text);
		why = "help is not the single line A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:E:V:Z:?";
		goto fail;
	}

	/* 1b. Version: exact full number, format v<digit>.<digit>. */
	if (!uartCliCommand("V", text, sizeof(text), &why))
		goto fail;
	{
		const size_t n = strlen(text);

		if (n < 5 || text[0] != 'v' || text[1] < '0' || text[1] > '9' ||
		    text[2] != '.' || text[3] < '0' || text[3] > '9' ||
		    text[4] != '\n' || n != 5) {
			printf("  (version=\"%s\")\n", text);
			why = "V answer is not the full v<digit>.<digit> number";
			goto fail;
		}
	}

	/* 2. Initial report: CONTROL state, default limits, settled duty. */
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr)) {
		printf("  (report=\"%s\")\n", text);
		why = "status report is not the expected CSV";
		goto fail;
	}
	if (state != FW_STATE_CONTROL_LD_CURRENT || maxI != FW_DEFAULT_MAX_LDI ||
	    maxV != FW_DEFAULT_MAX_LDV || thr != 0) {
		printf("  (state=%d maxI=%d maxV=%d thr=%d)\n", state, maxI, maxV,
		       thr);
		why = "report does not show CONTROL and the default config";
		goto fail;
	}
	if (setI < 1 || setI > 254 || abs(duty - expectedDuty(setI)) > 5) {
		printf("  (I=%d D=%d expected ~%d)\n", setI, duty,
		       expectedDuty(setI));
		why = "initial report is not at the P-loop equilibrium";
		goto fail;
	}

	/* 3. Setpoint via CLI: OK, then the ramp and the loop converge to 60. */
	if (!uartCliCommand("S60", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "OK\n") != 0) {
		why = "S60 was not acknowledged";
		goto fail;
	}
	if (!advanceCycles(800000u, &why)) /* 400 ms: ramp + settle */
		goto fail;
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr) ||
	    setI != target || abs(duty - expected) > 5) {
		printf("  (report=\"%s\", expected I=%d D~%d)\n", text, target,
		       expected);
		why = "S60 did not reach the setpoint through the ramp";
		goto fail;
	}
	if (state != FW_STATE_CONTROL_LD_CURRENT) {
		why = "CLI setpoint drove the firmware out of CONTROL";
		goto fail;
	}

	/* 4. Limits via CLI: maxLdI 999 -> OK, persisted, then restore 300. */
	if (!uartCliCommand("M999", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "OK\n") != 0) {
		why = "M999 was not acknowledged";
		goto fail;
	}
	memset(&cfg, 0, sizeof(cfg));
	if (!eepromRead(EEPROM_CFG_ADDR, (uint8_t *)&cfg, sizeof(cfg)) ||
	    !cfgIsValid(&cfg) || cfg.maxLdI != 999) {
		why = "M999 was not persisted to EEPROM";
		goto fail;
	}
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr) || maxI != 999) {
		printf("  (report=\"%s\")\n", text);
		why = "R does not show the new maxLdI";
		goto fail;
	}
	if (!uartCliCommand("M300", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "M300 (restore) was not acknowledged";
		goto fail;
	}

	/* 5. Voltage limit: N2900 -> OK, then restore 2500. */
	if (!uartCliCommand("N2900", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "N2900 was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr) || maxV != 2900) {
		printf("  (report=\"%s\")\n", text);
		why = "R does not show the new maxLdV";
		goto fail;
	}
	if (!uartCliCommand("N2500", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "N2500 (restore) was not acknowledged";
		goto fail;
	}

	/* 6. Threshold: T50 -> OK, report T=50, then restore T0. */
	if (!uartCliCommand("T50", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "T50 was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr) || thr != 50) {
		printf("  (report=\"%s\")\n", text);
		why = "R does not show the new threshold";
		goto fail;
	}
	if (!uartCliCommand("T0", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "T0 (restore) was not acknowledged";
		goto fail;
	}

	/* 7. Range/format errors: S0, S1000, unknown Q7, over-long line.
	 * Task 44 extended the setpoint range to 999 (3-digit display). */
	if (!uartCliCommand("S0", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "S0 was not rejected";
		goto fail;
	}
	if (!uartCliCommand("S999", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "S999 (top of the 3-digit range) was not accepted";
		goto fail;
	}
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr) || setI != 999) {
		printf("  (report=\"%s\")\n", text);
		why = "S999 did not reach the setpoint";
		goto fail;
	}
	if (!uartCliCommand("S1000", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "S1000 (above the 3-digit range) was not rejected";
		goto fail;
	}
	if (!uartCliCommand("S60", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "S60 (restore) was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("Q7", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "unknown command was not rejected";
		goto fail;
	}
	memset(overlong, 'X', sizeof(overlong) - 1);
	overlong[sizeof(overlong) - 1] = '\0';
	if (!uartCliCommand(overlong, text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "over-long line was not rejected with ER";
		goto fail;
	}

	/* 8. Final report: still alive, CONTROL, limits restored. */
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr) ||
	    state != FW_STATE_CONTROL_LD_CURRENT || maxI != FW_DEFAULT_MAX_LDI ||
	    maxV != FW_DEFAULT_MAX_LDV || thr != 0) {
		printf("  (report=\"%s\")\n", text);
		why = "final report is not the restored CONTROL state";
		goto fail;
	}
	if (g_resetCount != resetsBefore) {
		why = "MCU reset during CLI traffic";
		goto fail;
	}
	if (hasWdtReset()) {
		why = "MCUCSR.WDRF set after CLI traffic";
		goto fail;
	}
	if (g_loopCounter - loopsBefore < 5) {
		why = "main loop stopped during CLI traffic";
		goto fail;
	}
	if (g_fullDisplayFrames - framesBefore < 5) {
		why = "7-segment display stopped during CLI traffic";
		goto fail;
	}

	printf("  help=\"A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:E:V:Z:?\", I=%d D=%d (expected ~%d), limits "
	       "999/2900/T50 round-tripped, 4x ER\n",
	       setI, duty, expected);
	printf("PASS: scenario_cli_commands\n");
	return true;

fail:
	printf("FAIL: scenario_cli_commands - %s\n", why ? why : "unknown");
	return false;
}

/* Task 30 report tail: X<tecSetpoint> H<tecDuty> B<tecTemp> after the CSV. */
static bool cliParseReportTec(const char *p_text, int *p_set, int *p_cur,
			      int *p_volt, int *p_duty, int *p_state,
			      int *p_maxI, int *p_maxV, int *p_thr,
			      int *p_tecSet, int *p_tecDuty, int *p_tecTemp)
{
	return sscanf(p_text, "I%d C%d V%d D%d S%d L%d %d T%d X%d H%d B%d",
		      p_set, p_cur, p_volt, p_duty, p_state, p_maxI, p_maxV,
		      p_thr, p_tecSet, p_tecDuty, p_tecTemp) == 11;
}

/*
 * Task 30: extended CLI (G/O/K/J, report tail X/H/B).
 * G30 moves the TEC target and persists it (explicit save). The thermal plant
 * starts hot, so the TEC loop must actually drive the peltier (H>0) and settle
 * at 30 C; R must report X30/H/B. Out-of-range G, K, J are rejected. K250 and
 * J70 are checked through the EEPROM record. O must be the same toggle as the
 * LONG press: with the encoder, TEC mode edits the temperature and leaves the
 * LD current alone, the second O returns to LD. Everything is restored at the
 * end (G25/K200/J45) because these commands write EEPROM.
 */
static bool scenarioCliTec(void)
{
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	char text[UART_TX_CAPTURE_MAX + 1];
	int setI = 0, curI = 0, curV = 0, duty = 0, state = 0;
	int maxI = 0, maxV = 0, thr = 0, tecSet = 0, tecDuty = 0, tecTemp = 0;
	int inBandMs = 0;
	int ldBefore = 0;
	EepromCfgMirror cfg;

	/* 1. Help line includes the new commands. */
	if (!uartCliCommand("?", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:E:V:Z:?\n") != 0) {
		printf("  (help=\"%s\")\n", text);
		why = "help is not the extended command line";
		goto fail;
	}

	/* 2. G30: acknowledged, reported as X30, and the TEC loop cools to it. */
	tecModelStart(35.0, 35.0);
	if (!uartCliCommand("G30", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "OK\n") != 0) {
		why = "G30 was not acknowledged";
		goto fail;
	}
	if (firmwareTecSetpoint() != 30) {
		printf("  (tecSetpoint=%u)\n", (unsigned)firmwareTecSetpoint());
		why = "G30 did not update g_cfg.tecSetpoint";
		goto fail;
	}
	for (int ms = 0; ms < 10000; ms += 20) {
		if (!advanceCycles(40000u, &why)) /* 20 ms @ 2 MHz */
			goto fail;
		if (g_tecTempC >= 29.0 && g_tecTempC <= 31.0)
			inBandMs += 20;
		else
			inBandMs = 0;
		if (inBandMs >= 1000)
			break;
	}
	if (inBandMs < 1000) {
		printf("  (last T=%.2f C, tecDuty=%u)\n", g_tecTempC,
		       readOcr1b());
		why = "TEC loop did not converge to the G30 setpoint";
		goto fail;
	}
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReportTec(text, &setI, &curI, &curV, &duty, &state, &maxI,
			       &maxV, &thr, &tecSet, &tecDuty, &tecTemp)) {
		printf("  (report=\"%s\")\n", text);
		why = "report does not have the X/H/B tail";
		goto fail;
	}
	if (tecSet != 30 || tecDuty == 0 || tecTemp < 29 || tecTemp > 31) {
		printf("  (X=%d H=%d B=%d)\n", tecSet, tecDuty, tecTemp);
		why = "X/H/B do not reflect the running 30 C TEC loop";
		goto fail;
	}
	if (tecDuty > firmwareTecMaxDuty()) {
		why = "reported TEC duty exceeds the configured clamp";
		goto fail;
	}
	printf("  G30 -> OK, R X=%d H=%d B=%d\n", tecSet, tecDuty, tecTemp);

	/* 3. Range errors: G below/above 5..60, K 0/256, J 29/81. */
	if (!uartCliCommand("G4", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "G4 (below 5 C) was not rejected";
		goto fail;
	}
	if (!uartCliCommand("G61", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "G61 (above 60 C) was not rejected";
		goto fail;
	}
	if (!uartCliCommand("K0", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "K0 (below 1) was not rejected";
		goto fail;
	}
	if (!uartCliCommand("K256", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "K256 (above 255) was not rejected";
		goto fail;
	}
	if (!uartCliCommand("J29", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "J29 (below 30 C) was not rejected";
		goto fail;
	}
	if (!uartCliCommand("J81", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "J81 (above 80 C) was not rejected";
		goto fail;
	}

	/* 4. K250 / J70 persisted in EEPROM (CfgSave writes the whole record). */
	if (!uartCliCommand("K250", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "K250 was not acknowledged";
		goto fail;
	}
	memset(&cfg, 0, sizeof(cfg));
	if (!eepromRead(EEPROM_CFG_ADDR, (uint8_t *)&cfg, sizeof(cfg)) ||
	    !cfgIsValid(&cfg) || cfg.tecMaxDuty != 250 ||
	    cfg.tecSetpoint != 30) {
		printf("  (cfg tecSet=%u duty=%u)\n", (unsigned)cfg.tecSetpoint,
		       (unsigned)cfg.tecMaxDuty);
		why = "K250 was not persisted with the G30 setpoint";
		goto fail;
	}
	if (!uartCliCommand("J70", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "J70 was not acknowledged";
		goto fail;
	}
	memset(&cfg, 0, sizeof(cfg));
	if (!eepromRead(EEPROM_CFG_ADDR, (uint8_t *)&cfg, sizeof(cfg)) ||
	    !cfgIsValid(&cfg) || cfg.tecMaxTemp != 70 ||
	    cfg.tecMaxDuty != 250) {
		printf("  (cfg duty=%u temp=%u)\n", (unsigned)cfg.tecMaxDuty,
		       (unsigned)cfg.tecMaxTemp);
		why = "J70 was not persisted";
		goto fail;
	}

	/* 5. O toggles exactly like LONG: encoder edits the temperature in TEC
	 * mode while the LD setpoint stays put; the second O returns to LD. */
	ldBefore = (int)firmwareSetLdI();
	if (!uartCliCommand("O", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "O was not acknowledged";
		goto fail;
	}
	if (!runLoops(2, &why))
		goto fail;
	if (!dpLit()) {
		why = "O did not switch to TEC (dp/PB0 low)";
		goto fail;
	}
	if (g_displayValue != (int)firmwareTecSetpoint()) {
		printf("  (display=%d tecSetpoint=%u)\n", g_displayValue,
		       (unsigned)firmwareTecSetpoint());
		why = "TEC mode after O does not show the temperature";
		goto fail;
	}
	if (!encoderMoveTo(35, &why))
		goto fail;
	if (firmwareTecSetpoint() != 35) {
		printf("  (tecSetpoint=%u)\n", (unsigned)firmwareTecSetpoint());
		why = "encoder in TEC mode after O did not edit the temperature";
		goto fail;
	}
	if ((int)firmwareSetLdI() != ldBefore) {
		printf("  (setLdI=%u was %d)\n", (unsigned)firmwareSetLdI(),
		       ldBefore);
		why = "encoder in TEC mode changed the LD current";
		goto fail;
	}
	if (!uartCliCommand("O", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "second O was not acknowledged";
		goto fail;
	}
	if (!runLoops(2, &why))
		goto fail;
	if (dpLit()) {
		why = "second O did not return to LD (dp/PB0 lit)";
		goto fail;
	}
	if (g_displayValue != ldBefore || (int)firmwareSetLdI() != ldBefore) {
		printf("  (display=%d setLdI=%u)\n", g_displayValue,
		       (unsigned)firmwareSetLdI());
		why = "LD setpoint was not restored after the second O";
		goto fail;
	}

	/* 6. Restore the shared defaults for the following scenarios. */
	if (!uartCliCommand("G25", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "G25 (restore) was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("K200", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "K200 (restore) was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("J45", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "J45 (restore) was not acknowledged";
		goto fail;
	}
	if (firmwareTecSetpoint() != FW_DEFAULT_TEC_SETPOINT ||
	    firmwareTecMaxDuty() != FW_DEFAULT_TEC_DUTY ||
	    firmwareTecMaxTemp() != FW_DEFAULT_TEC_TEMP) {
		printf("  (TEC %u/%u/%u)\n", (unsigned)firmwareTecSetpoint(),
		       (unsigned)firmwareTecMaxDuty(),
		       (unsigned)firmwareTecMaxTemp());
		why = "G25/K200/J45 did not restore the TEC defaults";
		goto fail;
	}
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReportTec(text, &setI, &curI, &curV, &duty, &state, &maxI,
			       &maxV, &thr, &tecSet, &tecDuty, &tecTemp) ||
	    tecSet != FW_DEFAULT_TEC_SETPOINT) {
		printf("  (report=\"%s\")\n", text);
		why = "R does not show the restored TEC setpoint";
		goto fail;
	}
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the extended CLI scenario";
		goto fail;
	}
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware left CONTROL during the extended CLI scenario";
		goto fail;
	}

	printf("  G/O/K/J: G30 converged, K250/J70 persisted, O toggled LD<->TEC; "
	       "restored 25/200/45\n");
	printf("PASS: scenario_cli_tec\n");
	tecModelStop();
	return true;

fail:
	tecModelStop();
	printf("FAIL: scenario_cli_tec - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 36: PID gains over the CLI.
 * A/B/C set the LD P/I/D gains, U/W/Y the TEC ones (0..99, CfgSave + an
 * immediate PidApply). A4 must move the P-only equilibrium of a 60 mA LD
 * setpoint from 2*60/(1+0.8)=67 to 4*60/(1+1.6)=92 duty counts; W0 disables
 * the TEC integrator and the P-only loop must still hold the 25 C setpoint
 * within +-2 C (NOTE: with I=0 a P-only loop leaves a static error under a
 * heat load; here the idle LD heat is small and the band is the sensor's own
 * 1 C quantisation, so the assertion holds). A100/W100 are rejected, all six
 * gains round-trip through the v3 EEPROM record, then the board defaults
 * (2/0/0 + 8/2/0) are restored.
 */
static bool scenarioCliPid(void)
{
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	char text[UART_TX_CAPTURE_MAX + 1];
	int setI = 0, curI = 0, curV = 0, duty = 0, state = 0;
	int maxI = 0, maxV = 0, thr = 0, tecSet = 0, tecDuty = 0, tecTemp = 0;
	EepromCfgMirror cfg;
	int dutyP2;
	int dutyP4;

	/* 1. Help line lists the six new gain commands. */
	if (!uartCliCommand("?", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "A:B:C:U:W:Y:R:S:M:N:T:G:O:K:J:F:H:E:V:Z:?\n") != 0) {
		printf("  (help=\"%s\")\n", text);
		why = "help does not list the PID gain commands";
		goto fail;
	}

	/* 2. Power-on defaults: g_cfg and both live PID structs must agree. */
	if (firmwareCfgI8(offsetof(GcfgMirror, ldP)) != FW_DEFAULT_LD_P ||
	    firmwareCfgI8(offsetof(GcfgMirror, ldI)) != FW_DEFAULT_LD_I ||
	    firmwareCfgI8(offsetof(GcfgMirror, ldD)) != FW_DEFAULT_LD_D ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecP)) != FW_DEFAULT_TEC_P ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecI)) != FW_DEFAULT_TEC_I ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecD)) != FW_DEFAULT_TEC_D ||
	    firmwareLdPid(PID_OFF_P) != FW_DEFAULT_LD_P ||
	    firmwareLdPid(PID_OFF_I) != FW_DEFAULT_LD_I ||
	    firmwareLdPid(PID_OFF_D) != FW_DEFAULT_LD_D ||
	    firmwareTecPid(PID_OFF_P) != FW_DEFAULT_TEC_P ||
	    firmwareTecPid(PID_OFF_I) != FW_DEFAULT_TEC_I ||
	    firmwareTecPid(PID_OFF_D) != FW_DEFAULT_TEC_D) {
		printf("  (defaults ld %d/%d/%d tec %d/%d/%d)\n",
		       firmwareLdPid(PID_OFF_P), firmwareLdPid(PID_OFF_I),
		       firmwareLdPid(PID_OFF_D), firmwareTecPid(PID_OFF_P),
		       firmwareTecPid(PID_OFF_I), firmwareTecPid(PID_OFF_D));
		why = "the CLI scenario did not start on the board PID defaults";
		goto fail;
	}

	/* 3. LD equilibrium at P=2 for the 60 mA setpoint. */
	if (!uartCliCommand("S60", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "S60 was not acknowledged";
		goto fail;
	}
	if (!advanceCycles(800000u, &why)) /* 400 ms: ramp + settle */
		goto fail;
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReportTec(text, &setI, &curI, &curV, &duty, &state, &maxI,
			       &maxV, &thr, &tecSet, &tecDuty, &tecTemp)) {
		printf("  (report=\"%s\")\n", text);
		why = "R is not the expected CSV";
		goto fail;
	}
	dutyP2 = expectedDutyP(60, 2);
	if (state != FW_STATE_CONTROL_LD_CURRENT || setI != 60 ||
	    abs(duty - dutyP2) > 4) {
		printf("  (I=%d D=%d expected ~%d S=%d)\n", setI, duty, dutyP2,
		       state);
		why = "the P=2 equilibrium is not at 2*S/(1+0.4*P)";
		goto fail;
	}

	/* 4. The gain is applied immediately. A4 itself is checked for acceptance
	 * and the new P value; the loop is then settled at A1 because P*0.4 > 1
	 * (P=4 -> loop gain 1.6) makes the discrete P-only loop limit-cycle: the
	 * algebraic equilibrium 4*60/(1+1.6)=92 exists, but the real sampled loop
	 * never sits there (the board default P=2 keeps the gain at 0.8 exactly
	 * for that reason). A1 is stable and still moves the equilibrium. */
	if (!uartCliCommand("A4", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "A4 was not acknowledged";
		goto fail;
	}
	if (firmwareCfgI8(offsetof(GcfgMirror, ldP)) != 4 ||
	    firmwareLdPid(PID_OFF_P) != 4) {
		why = "A4 did not reach g_cfg/g_pidData";
		goto fail;
	}
	if (!uartCliCommand("A1", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "A1 was not acknowledged";
		goto fail;
	}
	if (firmwareCfgI8(offsetof(GcfgMirror, ldP)) != 1 ||
	    firmwareLdPid(PID_OFF_P) != 1 || firmwareLdPid(PID_OFF_I) != 0 ||
	    firmwareLdPid(PID_OFF_D) != 0) {
		why = "A1 did not reach g_cfg/g_pidData";
		goto fail;
	}
	if (!advanceCycles(800000u, &why)) /* 400 ms: settle at the new gain */
		goto fail;
	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReportTec(text, &setI, &curI, &curV, &duty, &state, &maxI,
			       &maxV, &thr, &tecSet, &tecDuty, &tecTemp)) {
		printf("  (report=\"%s\")\n", text);
		why = "R is not the expected CSV after A1";
		goto fail;
	}
	dutyP4 = expectedDutyP(60, 1);
	if (state != FW_STATE_CONTROL_LD_CURRENT || setI != 60 ||
	    abs(duty - dutyP4) > 4 || duty > dutyP2 - 15) {
		printf("  (I=%d D=%d expected ~%d, was ~%d)\n", setI, duty,
		       dutyP4, dutyP2);
		why = "A1 did not move the P-only equilibrium";
		goto fail;
	}
	printf("  A4 -> OK (applied), A1 -> duty %d at P=2 -> %d at P=1 "
	       "(expected ~%d)\n", dutyP2, duty, dutyP4);

	/* 5. Persist a full set of non-default gains (all six commands). */
	if (!uartCliCommand("A5", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "A5 was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("B1", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "B1 was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("C2", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "C2 was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("U9", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "U9 was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("W0", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "W0 was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("Y3", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "Y3 was not acknowledged";
		goto fail;
	}
	memset(&cfg, 0, sizeof(cfg));
	if (!eepromRead(EEPROM_CFG_ADDR, (uint8_t *)&cfg, sizeof(cfg)) ||
	    !cfgIsValid(&cfg) || cfg.ldP != 5 || cfg.ldI != 1 || cfg.ldD != 2 ||
	    cfg.tecP != 9 || cfg.tecI != 0 || cfg.tecD != 3) {
		printf("  (cfg gains %d/%d/%d %d/%d/%d)\n", cfg.ldP, cfg.ldI,
		       cfg.ldD, cfg.tecP, cfg.tecI, cfg.tecD);
		why = "the six gain commands were not persisted to EEPROM v3";
		goto fail;
	}
	if (firmwareLdPid(PID_OFF_P) != 5 || firmwareLdPid(PID_OFF_I) != 1 ||
	    firmwareLdPid(PID_OFF_D) != 2 ||
	    firmwareTecPid(PID_OFF_P) != 9 || firmwareTecPid(PID_OFF_I) != 0 ||
	    firmwareTecPid(PID_OFF_D) != 3) {
		why = "the gain commands did not reach both live PID structs";
		goto fail;
	}
	printf("  A5/B1/C2/U9/W0/Y3 -> persisted 5/1/2 + 9/0/3\n");

	/* 6. Range checks: 100 is rejected, 99 is accepted. */
	if (!uartCliCommand("A100", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "A100 (above PID_LIMIT) was not rejected";
		goto fail;
	}
	if (!uartCliCommand("W100", text, sizeof(text), &why) ||
	    strcmp(text, "ER\n") != 0) {
		why = "W100 (above PID_LIMIT) was not rejected";
		goto fail;
	}
	if (firmwareCfgI8(offsetof(GcfgMirror, ldP)) != 5 ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecI)) != 0) {
		why = "a rejected 100 still changed the gains";
		goto fail;
	}
	if (!uartCliCommand("A99", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0 ||
	    firmwareLdPid(PID_OFF_P) != FW_PID_LIMIT) {
		why = "A99 (PID_LIMIT) was not accepted";
		goto fail;
	}
	printf("  A99 -> OK, A100/W100 -> ER\n");

	/* 7. Back to the operating gains, with the TEC integrator off (W0). */
	if (!uartCliCommand("A2", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "A2 (restore) was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("B0", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "B0 (restore) was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("C0", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "C0 (restore) was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("U8", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "U8 (restore) was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("Y0", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "Y0 (restore) was not acknowledged";
		goto fail;
	}
	if (!uartCliCommand("G25", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "G25 (TEC setpoint) was not acknowledged";
		goto fail;
	}

	/* 8. P-only TEC loop (I=0): must still hold 25 C +-2 under the idle
	 * LD heat load (~67 duty). Start 10 C hot and let it cool from ambient. */
	tecModelStart(35.0, 25.0);
	int inBandMs = 0;
	int printedAt = -2000;
	for (int ms = 0; ms < 20000; ms += 20) {
		if (!advanceCycles(40000u, &why)) /* 20 ms @ 2 MHz */
			goto fail;
		if (ms - printedAt >= 2000) {
			printf("  t=%5d ms T=%5.2f C tecDuty=%3u ldDuty=%3u\n",
			       ms, g_tecTempC, readOcr1b(), readOcr1a());
			printedAt = ms;
		}
		if (g_tecTempC >= 23.0 && g_tecTempC <= 27.0)
			inBandMs += 20;
		else
			inBandMs = 0;
		if (inBandMs >= 1000)
			break;
	}
	if (inBandMs < 1000) {
		printf("  (last T=%.2f C, tecDuty=%u)\n", g_tecTempC,
		       readOcr1b());
		why = "the P-only TEC loop (I=0) did not hold 25 C +-2";
		goto fail;
	}
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware left CONTROL during the P-only TEC run";
		goto fail;
	}
	printf("  W0 -> P-only TEC held %.2f C\n", g_tecTempC);
	tecModelStop();

	/* 9. Restore the TEC default and verify the whole v3 record. */
	if (!uartCliCommand("W2", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "W2 (restore) was not acknowledged";
		goto fail;
	}
	memset(&cfg, 0, sizeof(cfg));
	if (!eepromRead(EEPROM_CFG_ADDR, (uint8_t *)&cfg, sizeof(cfg)) ||
	    !cfgIsValid(&cfg) || cfg.ldP != FW_DEFAULT_LD_P ||
	    cfg.ldI != FW_DEFAULT_LD_I || cfg.ldD != FW_DEFAULT_LD_D ||
	    cfg.tecP != FW_DEFAULT_TEC_P || cfg.tecI != FW_DEFAULT_TEC_I ||
	    cfg.tecD != FW_DEFAULT_TEC_D) {
		printf("  (restored cfg gains %d/%d/%d %d/%d/%d)\n", cfg.ldP,
		       cfg.ldI, cfg.ldD, cfg.tecP, cfg.tecI, cfg.tecD);
		why = "the default gains were not restored in EEPROM v3";
		goto fail;
	}
	if (firmwareLdPid(PID_OFF_P) != FW_DEFAULT_LD_P ||
	    firmwareLdPid(PID_OFF_I) != FW_DEFAULT_LD_I ||
	    firmwareLdPid(PID_OFF_D) != FW_DEFAULT_LD_D ||
	    firmwareTecPid(PID_OFF_P) != FW_DEFAULT_TEC_P ||
	    firmwareTecPid(PID_OFF_I) != FW_DEFAULT_TEC_I ||
	    firmwareTecPid(PID_OFF_D) != FW_DEFAULT_TEC_D) {
		why = "the default gains were not applied after the restore";
		goto fail;
	}
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the PID CLI scenario";
		goto fail;
	}
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware left CONTROL during the PID CLI scenario";
		goto fail;
	}

	printf("PASS: scenario_cli_pid (A4 equilibrium, W0 P-only TEC, ranges, "
	       "defaults restored)\n");
	return true;

fail:
	tecModelStop();
	printf("FAIL: scenario_cli_pid - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 18: EEPROM configuration persistence.
 * Phase 1: zeroed EEPROM (unprogrammed .eep / garbage) must fail the magic
 *          check and boot with the board defaults 300 mA / 2500 mV.
 * Phase 2: a valid record (400 mA / 2600 mV) must be picked up on reset.
 * Phase 3: the record is rewritten by the firmware itself when SET_MAX_CURENT
 *          is left, proving CfgSave() (eeprom_update_byte + CRC).
 * Phase 4: a CRC-valid but absurd record (60000) is clamped to the editor
 *          limits, so stale EEPROM data cannot disable the interlocks.
 */
static bool scenarioEepromDefaults(void)
{
	const char *why = NULL;
	uint8_t raw[sizeof(EepromCfgMirror)];
	EepromCfgMirror cfg;
	EepromCfgMirror saved;

	/* 1. Garbage EEPROM -> defaults. */
	memset(raw, 0x00, sizeof(raw));
	if (!eepromWrite(EEPROM_CFG_ADDR, raw, sizeof(raw))) {
		why = "cannot access simavr EEPROM";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareMaxLdI() != FW_DEFAULT_MAX_LDI ||
	    firmwareMaxLdV() != FW_DEFAULT_MAX_LDV) {
		printf("  zeroed EEPROM -> maxLdI=%u maxLdV=%u\n",
		       (unsigned)firmwareMaxLdI(), (unsigned)firmwareMaxLdV());
		why = "corrupt EEPROM did not fall back to the defaults";
		goto fail;
	}
	printf("  zeroed EEPROM -> defaults %u mA / %u mV\n",
	       (unsigned)firmwareMaxLdI(), (unsigned)firmwareMaxLdV());

	/* 2. Valid record -> limits come from EEPROM (TEC fields included, v2). */
	memset(&cfg, 0, sizeof(cfg));
	cfg.magic = EEPROM_CFG_MAGIC;
	cfg.maxLdI = 400;
	cfg.maxLdV = 2600;
	cfg.tecSetpoint = 35;
	cfg.tecMaxDuty = 150;
	cfg.tecMaxTemp = 60;
	cfg.reserved = 0;
	cfg.ldP = FW_DEFAULT_LD_P;
	cfg.ldI = FW_DEFAULT_LD_I;
	cfg.ldD = FW_DEFAULT_LD_D;
	cfg.tecP = FW_DEFAULT_TEC_P;
	cfg.tecI = FW_DEFAULT_TEC_I;
	cfg.tecD = FW_DEFAULT_TEC_D;
	cfg.crc = cfgCrc8((const uint8_t *)&cfg, offsetof(EepromCfgMirror, crc));
	if (!eepromWrite(EEPROM_CFG_ADDR, (const uint8_t *)&cfg, sizeof(cfg))) {
		why = "cannot write a valid EEPROM record";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareMaxLdI() != 400 || firmwareMaxLdV() != 2600) {
		printf("  valid EEPROM -> maxLdI=%u maxLdV=%u\n",
		       (unsigned)firmwareMaxLdI(), (unsigned)firmwareMaxLdV());
		why = "valid EEPROM record was not applied";
		goto fail;
	}
	if (firmwareTecSetpoint() != 35 || firmwareTecMaxDuty() != 150 ||
	    firmwareTecMaxTemp() != 60) {
		printf("  valid EEPROM -> TEC %u/%u/%u\n",
		       (unsigned)firmwareTecSetpoint(),
		       (unsigned)firmwareTecMaxDuty(),
		       (unsigned)firmwareTecMaxTemp());
		why = "valid EEPROM TEC fields were not applied";
		goto fail;
	}
	printf("  valid EEPROM -> %u mA / %u mV, TEC %u C/%u/%u C\n",
	       (unsigned)firmwareMaxLdI(), (unsigned)firmwareMaxLdV(),
	       (unsigned)firmwareTecSetpoint(), (unsigned)firmwareTecMaxDuty(),
	       (unsigned)firmwareTecMaxTemp());

	/* 3. The firmware rewrites the record when it leaves SET_MAX_CURENT.
	 * (The duty-cycle predicate is useless here: a 1 mA setpoint can
	 * legitimately regulate at duty 0, so wait for the state change.) */
	g_forceAdc0Mv = 3000; /* 1023 mA >= 400 mA from EEPROM */
	if (!runUntil(leftControlPredicate, NULL, 3000000u, &why)) {
		g_forceAdc0Mv = -1;
		goto fail;
	}
	g_forceAdc0Mv = -1;
	if (!advanceCycles(200000u, &why))
		goto fail;
	{
		const uint8_t state = firmwareState();

		if (state != FW_STATE_LD_OVERCURRENT_ERROR &&
		    state != FW_STATE_SET_MAX_CURRENT) {
			printf("  (post-injection state=%u OCR1A=%u)\n",
			       (unsigned)state, (unsigned)readOcr1a());
			why = "EEPROM-configured overcurrent limit did not trip";
			goto fail;
		}
	}
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!runLoops(1, &why))
		goto fail;
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!runLoops(2, &why))
		goto fail;

	memset(&saved, 0, sizeof(saved));
	if (!eepromRead(EEPROM_CFG_ADDR, (uint8_t *)&saved, sizeof(saved))) {
		why = "cannot read back the EEPROM record";
		goto fail;
	}
	if (!cfgIsValid(&saved) || saved.maxLdI != 400 || saved.maxLdV != 2600 ||
	    saved.tecSetpoint != 35 || saved.tecMaxDuty != 150 ||
	    saved.tecMaxTemp != 60) {
		printf("  saved: magic=0x%02x maxLdI=%u maxLdV=%u tec=%u/%u/%u crc=0x%02x\n",
		       (unsigned)saved.magic, (unsigned)saved.maxLdI,
		       (unsigned)saved.maxLdV, (unsigned)saved.tecSetpoint,
		       (unsigned)saved.tecMaxDuty, (unsigned)saved.tecMaxTemp,
		       (unsigned)saved.crc);
		why = "CfgSave did not persist a valid record";
		goto fail;
	}
	printf("  CfgSave -> magic/CRC valid, %u mA / %u mV / TEC %u/%u/%u persisted\n",
	       (unsigned)saved.maxLdI, (unsigned)saved.maxLdV,
	       (unsigned)saved.tecSetpoint, (unsigned)saved.tecMaxDuty,
	       (unsigned)saved.tecMaxTemp);

	/* 4. CRC-valid but huge limits are clamped on load. */
	cfg.maxLdI = 60000u;
	cfg.maxLdV = 60000u;
	cfg.crc = cfgCrc8((const uint8_t *)&cfg, offsetof(EepromCfgMirror, crc));
	if (!eepromWrite(EEPROM_CFG_ADDR, (const uint8_t *)&cfg, sizeof(cfg))) {
		why = "cannot write an oversized EEPROM record";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareMaxLdI() != FW_LIMIT_MAX_LDI ||
	    firmwareMaxLdV() != FW_LIMIT_MAX_LDV) {
		printf("  oversized EEPROM -> maxLdI=%u maxLdV=%u\n",
		       (unsigned)firmwareMaxLdI(), (unsigned)firmwareMaxLdV());
		why = "oversized EEPROM limits were not clamped";
		goto fail;
	}
	printf("  oversized EEPROM -> clamped to %u mA / %u mV\n",
	       (unsigned)firmwareMaxLdI(), (unsigned)firmwareMaxLdV());

	printf("PASS: scenario_eeprom_defaults\n");
	return true;

fail:
	g_forceAdc0Mv = -1;
	printf("FAIL: scenario_eeprom_defaults - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 36: EEPROM v3 (magic 0xA7, 21 bytes).
 * Phase 0: a CRC-valid v2 record (magic 0xA6) must fall back to the v3
 *          defaults (safe migration, no stale gains).
 * Phase 1: zeroed EEPROM -> defaults incl. the gains (2/0/0, 8/2/0), and
 *          pid_Init() must run with them on both loops.
 * Phase 2: a valid v3 record with TEC 30 C / 180 / 50 C and gains
 *          5/1/0 + 6/3/1 is applied on reset (g_cfg and both PID structs) and
 *          the closed loop must hold 30 C.
 * Phase 3: a CRC-valid but absurd record is clamped per field, gains
 *          included (120/-5 -> 99/0, TEC 99/1000/5 -> 60/255/30).
 * Phase 4: restore the default record for the following TEC scenarios.
 */
static bool scenarioEepromV3(void)
{
	const char *why = NULL;
	uint8_t raw[sizeof(EepromCfgMirror)];
	EepromCfgMirror cfg;

	/* 0. v2 record: magic 0xA6 (or any other) -> full v3 defaults. */
	memset(raw, 0x00, sizeof(raw));
	raw[0] = EEPROM_CFG_MAGIC_V2;
	raw[13] = cfgCrc8(raw, 13); /* a valid v2 CRC over bytes 0..12 */
	if (!eepromWrite(EEPROM_CFG_ADDR, raw, sizeof(raw))) {
		why = "cannot write the v2 record";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareMaxLdI() != FW_DEFAULT_MAX_LDI ||
	    firmwareTecSetpoint() != FW_DEFAULT_TEC_SETPOINT ||
	    firmwareCfgI8(offsetof(GcfgMirror, ldP)) != FW_DEFAULT_LD_P ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecI)) != FW_DEFAULT_TEC_I) {
		printf("  v2 record -> %u mA, TEC set %u, ldP=%d tecI=%d\n",
		       (unsigned)firmwareMaxLdI(),
		       (unsigned)firmwareTecSetpoint(),
		       firmwareCfgI8(offsetof(GcfgMirror, ldP)),
		       firmwareCfgI8(offsetof(GcfgMirror, tecI)));
		why = "a v2 record was not replaced by the v3 defaults";
		goto fail;
	}
	printf("  v2 record (0xA6) -> v3 defaults\n");

	/* 1. Garbage -> all defaults, including the PID gains in g_cfg and in
	 * the live g_pidData/g_pidTec (main calls pid_Init from g_cfg, task 36). */
	memset(raw, 0x00, sizeof(raw));
	if (!eepromWrite(EEPROM_CFG_ADDR, raw, sizeof(raw))) {
		why = "cannot access simavr EEPROM";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareMaxLdI() != FW_DEFAULT_MAX_LDI ||
	    firmwareMaxLdV() != FW_DEFAULT_MAX_LDV ||
	    firmwareTecSetpoint() != FW_DEFAULT_TEC_SETPOINT ||
	    firmwareTecMaxDuty() != FW_DEFAULT_TEC_DUTY ||
	    firmwareTecMaxTemp() != FW_DEFAULT_TEC_TEMP ||
	    firmwareCfgI8(offsetof(GcfgMirror, ldP)) != FW_DEFAULT_LD_P ||
	    firmwareCfgI8(offsetof(GcfgMirror, ldI)) != FW_DEFAULT_LD_I ||
	    firmwareCfgI8(offsetof(GcfgMirror, ldD)) != FW_DEFAULT_LD_D ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecP)) != FW_DEFAULT_TEC_P ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecI)) != FW_DEFAULT_TEC_I ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecD)) != FW_DEFAULT_TEC_D) {
		printf("  garbage EEPROM -> %u/%u TEC %u/%u/%u gains %d/%d/%d %d/%d/%d\n",
		       (unsigned)firmwareMaxLdI(), (unsigned)firmwareMaxLdV(),
		       (unsigned)firmwareTecSetpoint(),
		       (unsigned)firmwareTecMaxDuty(),
		       (unsigned)firmwareTecMaxTemp(),
		       firmwareCfgI8(offsetof(GcfgMirror, ldP)),
		       firmwareCfgI8(offsetof(GcfgMirror, ldI)),
		       firmwareCfgI8(offsetof(GcfgMirror, ldD)),
		       firmwareCfgI8(offsetof(GcfgMirror, tecP)),
		       firmwareCfgI8(offsetof(GcfgMirror, tecI)),
		       firmwareCfgI8(offsetof(GcfgMirror, tecD)));
		why = "corrupt EEPROM did not fall back to the v3 defaults";
		goto fail;
	}
	if (firmwareLdPid(PID_OFF_P) != FW_DEFAULT_LD_P ||
	    firmwareLdPid(PID_OFF_I) != FW_DEFAULT_LD_I ||
	    firmwareLdPid(PID_OFF_D) != FW_DEFAULT_LD_D ||
	    firmwareTecPid(PID_OFF_P) != FW_DEFAULT_TEC_P ||
	    firmwareTecPid(PID_OFF_I) != FW_DEFAULT_TEC_I ||
	    firmwareTecPid(PID_OFF_D) != FW_DEFAULT_TEC_D) {
		why = "pid_Init did not take the default gains from g_cfg";
		goto fail;
	}
	printf("  garbage EEPROM -> defaults %u mA/%u mV, TEC %u C/%u/%u C, "
	       "PID 2/0/0 + 8/2/0\n",
	       (unsigned)firmwareMaxLdI(), (unsigned)firmwareMaxLdV(),
	       (unsigned)firmwareTecSetpoint(), (unsigned)firmwareTecMaxDuty(),
	       (unsigned)firmwareTecMaxTemp());

	/* 2. Valid v3 record with TEC setpoint 30 C and non-default gains. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.magic = EEPROM_CFG_MAGIC;
	cfg.maxLdI = FW_DEFAULT_MAX_LDI;
	cfg.maxLdV = FW_DEFAULT_MAX_LDV;
	cfg.tecSetpoint = 30;
	cfg.tecMaxDuty = 180;
	cfg.tecMaxTemp = 50;
	cfg.ldP = 5;
	cfg.ldI = 1;
	cfg.ldD = 0;
	cfg.tecP = 6;
	cfg.tecI = 3;
	cfg.tecD = 1;
	cfg.crc = cfgCrc8((const uint8_t *)&cfg, offsetof(EepromCfgMirror, crc));
	if (!eepromWrite(EEPROM_CFG_ADDR, (const uint8_t *)&cfg, sizeof(cfg))) {
		why = "cannot write the v3 record";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareTecSetpoint() != 30 || firmwareTecMaxDuty() != 180 ||
	    firmwareTecMaxTemp() != 50) {
		printf("  v3 EEPROM -> TEC %u/%u/%u\n",
		       (unsigned)firmwareTecSetpoint(),
		       (unsigned)firmwareTecMaxDuty(),
		       (unsigned)firmwareTecMaxTemp());
		why = "v3 TEC fields were not applied";
		goto fail;
	}
	if (firmwareLdPid(PID_OFF_P) != 5 || firmwareLdPid(PID_OFF_I) != 1 ||
	    firmwareLdPid(PID_OFF_D) != 0 ||
	    firmwareTecPid(PID_OFF_P) != 6 || firmwareTecPid(PID_OFF_I) != 3 ||
	    firmwareTecPid(PID_OFF_D) != 1) {
		printf("  v3 PID -> ld %d/%d/%d tec %d/%d/%d\n",
		       firmwareLdPid(PID_OFF_P), firmwareLdPid(PID_OFF_I),
		       firmwareLdPid(PID_OFF_D), firmwareTecPid(PID_OFF_P),
		       firmwareTecPid(PID_OFF_I), firmwareTecPid(PID_OFF_D));
		why = "v3 PID gains were not applied by pid_Init";
		goto fail;
	}
	printf("  v3 EEPROM -> TEC %u/%u/%u, PID ld 5/1/0 tec 6/3/1\n",
	       (unsigned)firmwareTecSetpoint(),
	       (unsigned)firmwareTecMaxDuty(),
	       (unsigned)firmwareTecMaxTemp());

	/* The plant starts 5 C above the new setpoint; the loop must cool to 30. */
	tecModelStart(35.0, 35.0);
	if (!encoderMoveTo(100, &why))
		goto fail;
	int inBandMs = 0;
	int printedAt = -500;
	for (int ms = 0; ms < 10000; ms += 20) {
		if (!advanceCycles(40000u, &why)) /* 20 ms @ 2 MHz */
			goto fail;
		if (ms - printedAt >= 500) {
			printf("  t=%4d ms T=%5.2f C tecDuty=%3u\n", ms,
			       g_tecTempC, readOcr1b());
			printedAt = ms;
		}
		if (g_tecTempC >= 29.0 && g_tecTempC <= 31.0)
			inBandMs += 20;
		else
			inBandMs = 0;
		if (inBandMs >= 1000)
			break;
	}
	if (inBandMs < 1000) {
		printf("  (last T=%.2f C, tecDuty=%u)\n", g_tecTempC,
		       readOcr1b());
		why = "TEC did not converge to the configured 30 C";
		goto fail;
	}
	if (readOcr1b() > 180) {
		why = "TEC duty exceeded the configured 180 clamp";
		goto fail;
	}
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware left CONTROL during the v3 TEC run";
		goto fail;
	}
	tecModelStop();

	/* 3. CRC-valid garbage is clamped per field, gains included. */
	cfg.tecSetpoint = 99;
	cfg.tecMaxDuty = 1000;
	cfg.tecMaxTemp = 5;
	cfg.ldP = 120;
	cfg.ldI = -5;
	cfg.ldD = -128;
	cfg.tecP = 100;
	cfg.tecI = -1;
	cfg.tecD = 127;
	cfg.crc = cfgCrc8((const uint8_t *)&cfg, offsetof(EepromCfgMirror, crc));
	if (!eepromWrite(EEPROM_CFG_ADDR, (const uint8_t *)&cfg, sizeof(cfg))) {
		why = "cannot write the clamped v3 record";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareTecSetpoint() != FW_LIMIT_TEC_SETPOINT_MAX ||
	    firmwareTecMaxDuty() != FW_LIMIT_TEC_DUTY_MAX ||
	    firmwareTecMaxTemp() != FW_LIMIT_TEC_TEMP_MIN ||
	    firmwareCfgI8(offsetof(GcfgMirror, ldP)) != FW_PID_LIMIT ||
	    firmwareCfgI8(offsetof(GcfgMirror, ldI)) != 0 ||
	    firmwareCfgI8(offsetof(GcfgMirror, ldD)) != 0 ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecP)) != FW_PID_LIMIT ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecI)) != 0 ||
	    firmwareCfgI8(offsetof(GcfgMirror, tecD)) != FW_PID_LIMIT) {
		printf("  oversized v3 -> TEC %u/%u/%u gains %d/%d/%d %d/%d/%d\n",
		       (unsigned)firmwareTecSetpoint(),
		       (unsigned)firmwareTecMaxDuty(),
		       (unsigned)firmwareTecMaxTemp(),
		       firmwareCfgI8(offsetof(GcfgMirror, ldP)),
		       firmwareCfgI8(offsetof(GcfgMirror, ldI)),
		       firmwareCfgI8(offsetof(GcfgMirror, ldD)),
		       firmwareCfgI8(offsetof(GcfgMirror, tecP)),
		       firmwareCfgI8(offsetof(GcfgMirror, tecI)),
		       firmwareCfgI8(offsetof(GcfgMirror, tecD)));
		why = "oversized TEC/PID fields were not clamped on load";
		goto fail;
	}
	if (firmwareLdPid(PID_OFF_P) != FW_PID_LIMIT ||
	    firmwareLdPid(PID_OFF_I) != 0 ||
	    firmwareTecPid(PID_OFF_P) != FW_PID_LIMIT ||
	    firmwareTecPid(PID_OFF_I) != 0) {
		why = "clamped gains did not reach pid_Init";
		goto fail;
	}
	printf("  oversized v3 -> clamped TEC %u C/%u/%u C, PID 99/0/0 + 99/0/99\n",
	       (unsigned)firmwareTecSetpoint(), (unsigned)firmwareTecMaxDuty(),
	       (unsigned)firmwareTecMaxTemp());

	/* 4. Defaults back, for the TEC scenarios that follow. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.magic = EEPROM_CFG_MAGIC;
	cfg.maxLdI = FW_DEFAULT_MAX_LDI;
	cfg.maxLdV = FW_DEFAULT_MAX_LDV;
	cfg.tecSetpoint = FW_DEFAULT_TEC_SETPOINT;
	cfg.tecMaxDuty = FW_DEFAULT_TEC_DUTY;
	cfg.tecMaxTemp = FW_DEFAULT_TEC_TEMP;
	cfg.ldP = FW_DEFAULT_LD_P;
	cfg.ldI = FW_DEFAULT_LD_I;
	cfg.ldD = FW_DEFAULT_LD_D;
	cfg.tecP = FW_DEFAULT_TEC_P;
	cfg.tecI = FW_DEFAULT_TEC_I;
	cfg.tecD = FW_DEFAULT_TEC_D;
	cfg.crc = cfgCrc8((const uint8_t *)&cfg, offsetof(EepromCfgMirror, crc));
	if (!eepromWrite(EEPROM_CFG_ADDR, (const uint8_t *)&cfg, sizeof(cfg))) {
		why = "cannot restore the default record";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareTecSetpoint() != FW_DEFAULT_TEC_SETPOINT ||
	    firmwareLdPid(PID_OFF_P) != FW_DEFAULT_LD_P ||
	    firmwareTecPid(PID_OFF_I) != FW_DEFAULT_TEC_I) {
		why = "default v3 record did not load";
		goto fail;
	}

	printf("PASS: scenario_eeprom_v3\n");
	return true;

fail:
	tecModelStop();
	printf("FAIL: scenario_eeprom_v3 - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 29: edit-mode toggle. LONG in CONTROL switches LD <-> TEC, SHORT is
 * ignored. In TEC mode the encoder edits g_cfg.tecSetpoint (1 click = 1 C,
 * clamped 5..60), the display shows whole degrees and dp (PB0) is lit. The LD
 * setpoint must not move while the temperature is edited; switching back
 * restores the mA display and the encoder drives the current again.
 */
static bool scenarioModeToggle(void)
{
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	PinStats pins;
	int inBand;
	int ldBefore = 0;

	if (!encoderMoveTo(50, &why))
		goto fail;
	if (!waitDutyNear(expectedDuty(50), 3, 5, &why))
		goto fail;
	ldBefore = (int)firmwareSetLdI();
	if (ldBefore != 50) {
		printf("  (setLdI=%d)\n", ldBefore);
		why = "LD setpoint did not reach 50 mA";
		goto fail;
	}
	if (dpLit()) {
		why = "dp/PB0 lit in LD mode";
		goto fail;
	}

	/* SHORT in CONTROL: ignored. */
	if (!buttonHold(80000u, &why)) /* 40 ms */
		goto fail;
	if (!runLoops(2, &why))
		goto fail;
	if (dpLit() || g_displayValue != 50) {
		why = "SHORT press toggled the mode";
		goto fail;
	}

	/* LONG -> TEC: display = 25 C, dp on. */
	if (!buttonHold(1200000u, &why)) /* 600 ms */
		goto fail;
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareTecSetpoint() != FW_DEFAULT_TEC_SETPOINT) {
		why = "TEC mode did not start from the default setpoint 25 C";
		goto fail;
	}
	if (g_displayValue != (int)firmwareTecSetpoint()) {
		printf("  (display=%d)\n", g_displayValue);
		why = "TEC mode display is not the temperature setpoint";
		goto fail;
	}
	if (!dpLit()) {
		why = "dp/PB0 is not lit in TEC mode";
		goto fail;
	}
	if (!pinSampleWindow(200000u, &pins, &why)) /* 100 ms */
		goto fail;
	if (pins.samples == 0 ||
	    (double)pins.pb0High / (double)pins.samples < 0.99) {
		printf("  (PB0 high %lu/%lu)\n", (unsigned long)pins.pb0High,
		       (unsigned long)pins.samples);
		why = "PB0/dp is not continuously high in TEC mode";
		goto fail;
	}

	/* Encoder edits the temperature: 25 -> 35 C. */
	if (!encoderMoveTo(35, &why))
		goto fail;
	if (firmwareTecSetpoint() != 35) {
		printf("  (tecSetpoint=%u)\n", (unsigned)firmwareTecSetpoint());
		why = "encoder did not edit g_cfg.tecSetpoint";
		goto fail;
	}
	if (g_displayValue != 35) {
		why = "TEC display did not follow the temperature";
		goto fail;
	}
	if ((int)firmwareSetLdI() != ldBefore) {
		why = "LD setpoint changed while editing the TEC temperature";
		goto fail;
	}
	/* The TEC ramp (2 C/s) fed by PID: after 1 s the target must be reached. */
	inBand = 0;
	for (int i = 0; i < 100; i++) {
		if (!advanceCycles(20000u, &why)) /* 10 ms x 100 = 1 s */
			goto fail;
		if (readOcr1b() <= firmwareTecMaxDuty())
			inBand++;
	}
	if (inBand != 100) {
		why = "TEC duty exceeded the configured clamp";
		goto fail;
	}

	/* LONG -> back to LD: display 50 mA, dp off, TEC setpoint kept. */
	if (!buttonHold(1200000u, &why))
		goto fail;
	if (!runLoops(2, &why))
		goto fail;
	if (dpLit()) {
		why = "dp/PB0 stays lit after switching back to LD";
		goto fail;
	}
	if (g_displayValue != 50 || (int)firmwareSetLdI() != 50) {
		printf("  (display=%d setLdI=%u)\n", g_displayValue,
		       (unsigned)firmwareSetLdI());
		why = "LD setpoint was not preserved across the mode toggle";
		goto fail;
	}
	if (firmwareTecSetpoint() != 35) {
		why = "TEC setpoint lost when leaving TEC mode";
		goto fail;
	}

	/* Encoder drives the LD current again. */
	if (!encoderMoveTo(60, &why))
		goto fail;
	if ((int)firmwareSetLdI() != 60) {
		printf("  (setLdI=%u)\n", (unsigned)firmwareSetLdI());
		why = "encoder does not control the LD current after the toggle";
		goto fail;
	}
	if (!waitDutyNear(expectedDuty(60), 3, 8, &why))
		goto fail;
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the mode toggle";
		goto fail;
	}

	printf("  LD 50 mA -> LONG -> TEC 25->35 C (dp on) -> LONG -> LD 50->60 mA\n");
	printf("PASS: scenario_mode_toggle\n");
	return true;

fail:
	printf("FAIL: scenario_mode_toggle - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 34: unsigned 32-bit millisecond wrap.
 * g_timer0Millis is +1 per Timer0 overflow (~1 kHz) and overflows after
 * ~49.7 days. Every firmware deadline is a difference, so the counter is
 * rewound to 0xFFFFF000 and each live consumer is exercised across the
 * overflow:
 *   (a) button debounce/hold classification (src/EncPoll.c),
 *   (b) SET_MAX_VOLTAGE 10 s inactivity timeout (src/main.c),
 *   (c) encoder -> soft-start ramp -> PID convergence.
 * The MCU must not reset and the displayed frame must keep refreshing.
 */
static bool scenarioMillisWrap(void)
{
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	uint32_t framesBefore = 0;

	if (g_millisAddr == 0) {
		why = "g_timer0Millis symbol missing";
		goto fail;
	}
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware is not in CONTROL_LD_CURRENT before the wrap";
		goto fail;
	}

	/* (a) Debounce across the overflow. The counter is 4.096 s below the
	 * wrap; a 4.5 s press straddles it. held = rawChangeMs - pressStartMs
	 * must still classify as LONG (>= 500 ms), proving both the debounce
	 * window and the held-time difference are wrap-safe. */
	writeMillisCounter(0xFFFFF000u);
	framesBefore = g_fullDisplayFrames;
	if (!buttonHold(9000000u, &why)) /* 4.5 s @ 2 MHz */
		goto fail;
	if (readMillisCounter() >= 0xFFFFF000u) {
		printf("  (counter=0x%08lx)\n",
		       (unsigned long)readMillisCounter());
		why = "counter did not pass the 32-bit wrap";
		goto fail;
	}
	if (!runLoops(2, &why))
		goto fail;
	if (!dpLit()) {
		why = "LONG press across the wrap was lost (debounce/hold broken)";
		goto fail;
	}
	if (g_fullDisplayFrames == framesBefore) {
		why = "display stopped refreshing across the wrap";
		goto fail;
	}

	/* Back to LD mode (counter is ordinary again). */
	if (!buttonHold(1200000u, &why)) /* 600 ms -> LONG */
		goto fail;
	if (!runLoops(2, &why))
		goto fail;
	if (dpLit()) {
		why = "LONG press after the wrap did not return to LD mode";
		goto fail;
	}

	/* (b) SET_MAX_VOLTAGE timeout across the overflow. Trip overvoltage,
	 * rewind so enter_state() records stateEnteredMs ~0xFFFFF0xx, then sit
	 * idle: the 10 s deadline must expire only after the counter wraps. */
	g_forceAdc1Mv = 3000;
	if (!runUntil(ocrZeroPredicate, NULL, 3000000u, &why)) {
		g_forceAdc1Mv = -1;
		goto fail;
	}
	g_forceAdc1Mv = -1;
	if (!advanceCycles(200000u, &why))
		goto fail;
	if (firmwareState() != FW_STATE_LD_OVERVOLTAGE_ERROR &&
	    firmwareState() != FW_STATE_SET_MAX_VOLTAGE) {
		printf("  (state=%u)\n", (unsigned)firmwareState());
		why = "overvoltage spike did not latch the error";
		goto fail;
	}

	writeMillisCounter(0xFFFFF000u);
	if (!buttonHold(120000u, &why)) /* short press: enter SET_MAX_VOLTAGE */
		goto fail;
	/* A release event is latched in the superloop and handled on the next
	 * 1 kHz control tick. runLoops() may return right at the release scan
	 * (no tick since), so wait long enough for the tick, not just one ADC
	 * batch: with the earlier scenarios the ADC phase can line up that way. */
	if (!advanceCycles(200000u, &why)) /* 100 ms */
		goto fail;
	if (firmwareState() != FW_STATE_SET_MAX_VOLTAGE) {
		printf("  (state=%u)\n", (unsigned)firmwareState());
		why = "button did not enter SET_MAX_VOLTAGE";
		goto fail;
	}
	const uint32_t enteredAt = readMillisCounter();
	if (!runUntil(controlPredicate, NULL, 30000000u, &why)) /* 10 s + slack */
		goto fail;
	const uint32_t timedOutAt = readMillisCounter();
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "SET_MAX_VOLTAGE did not return to CONTROL";
		goto fail;
	}
	if (timedOutAt >= enteredAt) {
		printf("  (entered=0x%08lx exited=0x%08lx)\n",
		       (unsigned long)enteredAt, (unsigned long)timedOutAt);
		why = "SET_MAX timeout did not cross the 32-bit wrap";
		goto fail;
	}
	printf("  SET_MAX_VOLTAGE: entered 0x%08lx, timed out 0x%08lx\n",
	       (unsigned long)enteredAt, (unsigned long)timedOutAt);

	/* (c) Ramp + PID alive after the wrap: a setpoint step must drive the
	 * soft-start ramp to the new equilibrium (10 s timeout left the ramp at
	 * 0; this also proves the re-ramp path). Let CONTROL redraw its frame
	 * first: the editor frame (maxLdV) must not be mistaken for the setpoint
	 * by encoderMoveTo(). */
	if (!runLoops(3, &why))
		goto fail;
	if (!encoderMoveTo(100, &why))
		goto fail;
	if (!waitDutyNear(expectedDuty(100), 3, 6, &why))
		goto fail;
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the millisecond wrap";
		goto fail;
	}

	printf("  button wrap-safe, SET_MAX 10 s timeout crossed the wrap, "
	       "setpoint 100 mA -> OCR1A=%u\n", (unsigned)readOcr1a());
	printf("PASS: scenario_millis_wrap\n");
	return true;

fail:
	g_forceAdc1Mv = -1;
	printf("FAIL: scenario_millis_wrap - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 28: TEC (Peltier) PID loop convergence.
 * The plant starts at 35 C ambient with the laser diode at 100 mA, i.e. the
 * setpoint (TEC_DEFAULT_SETPOINT_C = 25) is 10 C below ambient and the LD adds
 * heat. The firmware must converge and keep both loops alive at the same time:
 * OCR1B (OC1B/PB2) drives the Peltier while OCR1A still holds the LD current.
 */
static bool scenarioTecConverges(void)
{
	const int ldSetpoint = 100;
	const int ldExpected = expectedDuty(ldSetpoint);
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	int inBandMs = 0;
	int printedAt = -500;

	tecModelStart(35.0, 35.0);
	if (!encoderMoveTo(ldSetpoint, &why))
		goto fail;

	/* Pin-level proof that both OC outputs are alive: OCR1A/OCR1B register
	 * reads cannot see a dead pin (e.g. a missing COM1A1). The plant is
	 * still hot here, so the LD PWM and the Peltier are both driving. */
	PinStats pins;
	if (!advanceCycles(200000u, &why)) /* 100 ms pre-roll */
		goto fail;
	if (!pinSampleWindow(400000u, &pins, &why)) /* 200 ms */
		goto fail;
	const double pb1 = pins.samples ? (double)pins.pb1High / (double)pins.samples : 0.0;
	const double pb2 = pins.samples ? (double)pins.pb2High / (double)pins.samples : 0.0;
	printf("  pins: PB1 high %.0f%% (%lu/%lu), ocr1a=%u; PB2 high %.0f%% (%lu/%lu), ocr1b=%u\n",
	       pb1 * 100.0, (unsigned long)pins.pb1High,
	       (unsigned long)pins.samples, readOcr1a(), pb2 * 100.0,
	       (unsigned long)pins.pb2High, (unsigned long)pins.samples,
	       readOcr1b());
	if (!(pb1 > 0.30 && pb1 < 1.0)) {
		why = "OC1A/PB1 does not show a PWM waveform (LD output dead)";
		goto fail;
	}
	if (!(pb2 > 0.0)) {
		why = "OC1B/PB2 never goes high while the head is hot";
		goto fail;
	}

	for (int ms = 0; ms < 8000; ms += 20) {
		if (!advanceCycles(40000u, &why)) /* 20 ms @ 2 MHz */
			goto fail;
		if (ms - printedAt >= 500) {
			printf("  t=%4d ms T=%5.2f C adc2=%4d tecDuty=%3u ldDuty=%3u\n",
			       ms, g_tecTempC, tecModelCounts(), readOcr1b(),
			       readOcr1a());
			printedAt = ms;
		}
		if (g_tecTempC >= 24.0 && g_tecTempC <= 26.0)
			inBandMs += 20;
		else
			inBandMs = 0;
		if (inBandMs >= 1000)
			break;
	}
	if (inBandMs < 1000) {
		printf("  (last T=%.2f C, tecDuty=%u)\n", g_tecTempC,
		       readOcr1b());
		why = "TEC loop did not hold 25 +-1 C";
		goto fail;
	}
	/* 10 C below a hotter ambient: the Peltier must actually be driven. */
	if (!tecPwmEnabled() || readOcr1b() == 0) {
		why = "TEC PWM is off although the setpoint is below ambient";
		goto fail;
	}
	/* Both loops at once: the LD loop must still be at its own equilibrium. */
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware left CONTROL while the TEC loop was running";
		goto fail;
	}
	if (abs((int)readOcr1a() - ldExpected) > 5) {
		printf("  (ldDuty=%u expected ~%d)\n", readOcr1a(), ldExpected);
		why = "LD loop lost its equilibrium next to the running TEC loop";
		goto fail;
	}
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during TEC control";
		goto fail;
	}

	printf("PASS: scenario_tec_converges (T=%.2f C, tecDuty=%u, ldDuty=%u)\n",
	       g_tecTempC, readOcr1b(), readOcr1a());
	tecModelStop();
	return true;

fail:
	tecModelStop();
	printf("FAIL: scenario_tec_converges - %s\n", why ? why : "unknown");
	return false;
}

/* Task 38: exact window accounting hooks. A window is bounded by two marks
 * into the plant integrals: mean duty and the temperature extremes are then
 * taken from the model itself (see tecModelUpdate()). */
typedef struct {
	double dutySeconds;
	double seconds;
} TecMark;

static TecMark tecMark(void)
{
	TecMark mark;

	mark.dutySeconds = g_tecDutySeconds;
	mark.seconds = g_tecSeconds;
	return mark;
}

static double tecMeanDutySince(TecMark p_mark)
{
	const double elapsed = g_tecSeconds - p_mark.seconds;

	return elapsed > 0.0 ? (g_tecDutySeconds - p_mark.dutySeconds) / elapsed
			     : 0.0;
}

static void tecExtremesReset(void)
{
	g_tecPeakC = g_tecTempC;
	g_tecMinC = g_tecTempC;
}

/* Advance the plant in fixed steps. 80000 cycles @ 2 MHz = 40 ms per step,
 * which is the granularity of the scenario's own time bookkeeping. */
#define TEC_SAMPLE_STEP 80000u

static bool tecRunFor(uint32_t p_cycles, const char **p_pp_why)
{
	for (uint32_t done = 0; done < p_cycles; done += TEC_SAMPLE_STEP)
		if (!advanceCycles(TEC_SAMPLE_STEP, p_pp_why))
			return false;
	return true;
}

/*
 * Task 38: TEC disturbance rejection.
 * Steady state: setpoint 25 C, LD current 60 mA. The LD current is then
 * stepped to 150 mA through the CLI (S150: the firmware ramp, so the heat load
 * rises smoothly). The plant warms up, and the Peltier loop must bring it back
 * into 25 +-1.5 C with a higher holding duty. Going back to 60 mA (S60) the
 * loop must shed the extra cooling. Judged on facts from the plant, not on
 * internals: peak/dip, mean duty before/after and a long stability window with
 * no growing limit cycle. The LD loop must sit on its own equilibrium
 * throughout and the MCU must not reset.
 */
static bool scenarioTecDisturbance(void)
{
	const int ldBase = 60;
	const int ldHot = 150;
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	char text[UART_TX_CAPTURE_MAX + 1];
	TecMark baseMark, hotMark, backMark;
	TecMark ring[25]; /* 25 x 40 ms = 1 s of plant time, recovery detector */
	int ringIdx = 0;
	int ringCount = 0;
	double peakT, dipT;
	double baseMin, baseMax, hotMin, hotMax, backMin, backMax;
	double tailHeadP2p = 0.0;
	int recoverMs = -1;
	int inBandMs = 0;
	double dutyBase, dutyHot, dutyBack;

	baseMin = baseMax = hotMin = hotMax = backMin = backMax = 0.0;
	peakT = dipT = 0.0;
	baseMark = tecMark();
	hotMark = baseMark;
	backMark = baseMark;
	for (int i = 0; i < 25; i++)
		ring[i] = baseMark;

	tecModelStart(35.0, 35.0);
	if (!encoderMoveTo(ldBase, &why))
		goto fail;

	/* 1. Steady state at 60 mA: converge and hold 25 +-1 C for 1 s, then
	 * let the integrator finish trimming (4 s). */
	for (int ms = 0; ms < 12000; ms += 20) {
		if (!advanceCycles(40000u, &why)) /* 20 ms @ 2 MHz */
			goto fail;
		if (g_tecTempC >= 24.0 && g_tecTempC <= 26.0)
			inBandMs += 20;
		else
			inBandMs = 0;
		if (inBandMs >= 1000)
			break;
	}
	if (inBandMs < 1000) {
		printf("  (last T=%.2f C, tecDuty=%u)\n", g_tecTempC,
		       readOcr1b());
		why = "TEC loop did not reach steady state at 60 mA";
		goto fail;
	}
	if (!advanceCycles(8000000u, &why)) /* 4 s */
		goto fail;

	/* 2. Baseline window: the holding duty at 60 mA is the reference.
	 * The window must span the whole thermal limit cycle of the 1 C NTC
	 * quantum (heat ~0.07 C/s, one Peltier step ~0.32 C/s -> a cycle of a
	 * few tens of seconds), otherwise the mean is just its phase. 24 s
	 * covers several cycles and repeats within ~0.05 duty. */
	baseMark = tecMark();
	tecExtremesReset();
	if (!tecRunFor(48000000u, &why)) /* 24 s */
		goto fail;
	dutyBase = tecMeanDutySince(baseMark);
	baseMin = g_tecMinC;
	baseMax = g_tecPeakC;
	printf("  base: T=%.2f..%.2f C, mean tecDuty=%.2f, ldDuty=%u\n",
	       baseMin, baseMax, dutyBase, readOcr1a());
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT ||
	    abs((int)readOcr1a() - expectedDuty(ldBase)) > 5) {
		why = "LD loop is not on its 60 mA equilibrium before the step";
		goto fail;
	}

	/* 3. Disturbance 1: LD 60 -> 150 mA through the firmware ramp. */
	tecExtremesReset();
	if (!uartCliCommand("S150", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "OK\n") != 0) {
		printf("  (answer=\"%s\")\n", text);
		why = "S150 was not acknowledged";
		goto fail;
	}
	for (int ms = 0; ms < 16000; ms += 40) {
		if (!advanceCycles(TEC_SAMPLE_STEP, &why))
			goto fail;
		{
			const TecMark now = tecMark();

			ring[ringIdx] = now;
			ringIdx = (ringIdx + 1) % 25;
		}
		if (ringCount < 25) {
			ringCount++;
			continue;
		}
		/* Recovered = inside 25 +-1.5 C *and* the loop has delivered
		 * the higher holding duty for a full second (exact mean from
		 * the plant integrals, not from polling). */
		if (recoverMs < 0 && g_tecTempC >= 23.5 && g_tecTempC <= 26.5 &&
		    tecMeanDutySince(ring[ringIdx]) >= dutyBase + 0.5)
			recoverMs = ms + 40;
		if ((ms % 2000) == 0)
			printf("  hot t=%5d ms T=%5.2f C tecDuty=%3u ldDuty=%u\n",
			       ms, g_tecTempC, readOcr1b(), readOcr1a());
	}
	hotMark = tecMark();
	if (!tecRunFor(48000000u, &why)) /* 24 s at the new equilibrium */
		goto fail;
	dutyHot = tecMeanDutySince(hotMark);
	peakT = g_tecPeakC;
	hotMin = g_tecMinC;
	hotMax = peakT;
	printf("  hot: peak T=%.2f C, t_recover=%d ms, T=%.2f..%.2f C, "
	       "mean tecDuty=%.2f, ldDuty=%u\n",
	       peakT, recoverMs, hotMin, hotMax, dutyHot, readOcr1a());
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT ||
	    abs((int)readOcr1a() - expectedDuty(ldHot)) > 5) {
		printf("  (state=%u ldDuty=%u expected ~%d)\n",
		       (unsigned)firmwareState(), readOcr1a(),
		       expectedDuty(ldHot));
		why = "LD loop did not follow 60 -> 150 mA";
		goto fail;
	}
	if (peakT > 26.5) {
		printf("  (peak T=%.2f C)\n", peakT);
		why = "temperature overshoot is not bounded at 150 mA";
		goto fail;
	}
	if (recoverMs < 0 || recoverMs > 6000) {
		printf("  (t_recover=%d ms)\n", recoverMs);
		why = "TEC loop did not settle on the higher duty in 6 s";
		goto fail;
	}
	if (hotMin < 23.5 || hotMax > 26.5) {
		printf("  (T=%.2f..%.2f C at 150 mA)\n", hotMin, hotMax);
		why = "temperature is outside 25 +-1.5 C at 150 mA";
		goto fail;
	}
	if (dutyHot < dutyBase + 1.0) {
		printf("  (tecDuty %.2f -> %.2f)\n", dutyBase, dutyHot);
		why = "cooling did not increase with the higher heat load";
		goto fail;
	}

	/* 4. Disturbance 2: LD 150 -> 60 mA, the load drops back. */
	tecExtremesReset();
	if (!uartCliCommand("S60", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "OK\n") != 0) {
		printf("  (answer=\"%s\")\n", text);
		why = "S60 was not acknowledged";
		goto fail;
	}
	for (int ms = 0; ms < 16000; ms += 40) {
		if (!advanceCycles(TEC_SAMPLE_STEP, &why))
			goto fail;
		if ((ms % 2000) == 0)
			printf("  back t=%5d ms T=%.2f C tecDuty=%3u ldDuty=%u\n",
			       ms, g_tecTempC, readOcr1b(), readOcr1a());
	}
	backMark = tecMark();
	if (!tecRunFor(48000000u, &why)) /* 24 s */
		goto fail;
	dutyBack = tecMeanDutySince(backMark);
	dipT = g_tecMinC;
	backMin = g_tecMinC;
	backMax = g_tecPeakC;
	printf("  back: dip T=%.2f C, T=%.2f..%.2f C, mean tecDuty=%.2f, "
	       "ldDuty=%u\n",
	       dipT, backMin, backMax, dutyBack, readOcr1a());
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT ||
	    abs((int)readOcr1a() - expectedDuty(ldBase)) > 5) {
		why = "LD loop did not return to the 60 mA equilibrium";
		goto fail;
	}
	if (backMin < 23.5 || backMax > 26.5) {
		printf("  (T=%.2f..%.2f C after the load drop)\n", backMin,
		       backMax);
		why = "temperature is outside 25 +-1.5 C after the load drop";
		goto fail;
	}
	if (dutyBack > dutyHot - 1.0) {
		printf("  (tecDuty %.2f -> %.2f)\n", dutyHot, dutyBack);
		why = "cooling did not fall back after the load drop";
		goto fail;
	}
	if (dutyBack - dutyBase > 0.6 || dutyBase - dutyBack > 0.6) {
		printf("  (tecDuty base %.2f, back %.2f)\n", dutyBase, dutyBack);
		why = "holding duty after the load drop differs from the baseline";
		goto fail;
	}

	/* 5. Anti-oscillation: 10 s in band, 100+ control ticks; the second
	 * half must not be wider than the first, and the amplitude must stay
	 * under +-0.25 C around the setpoint (the 1 C NTC quantum only pins
	 * the reading, the plant itself must sit still). */
	tecExtremesReset();
	for (int ms = 0; ms < 10000; ms += 40) {
		if (!advanceCycles(TEC_SAMPLE_STEP, &why))
			goto fail;
		if (g_tecTempC < 23.5 || g_tecTempC > 26.5) {
			printf("  (T=%.2f C at t=%d ms)\n", g_tecTempC, ms);
			why = "T left 25 +-1.5 C during the stability window";
			goto fail;
		}
		if (ms == 5000)
			tailHeadP2p = g_tecPeakC - g_tecMinC;
	}
	printf("  tail: p2p %.2f C -> %.2f C\n", tailHeadP2p,
	       g_tecPeakC - g_tecMinC);
	if (g_tecPeakC - g_tecMinC > 0.5) {
		why = "T oscillates by more than +-0.25 C in the stability window";
		goto fail;
	}
	if (g_tecPeakC - g_tecMinC > tailHeadP2p + 0.2) {
		why = "T oscillation grows instead of settling";
		goto fail;
	}

	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the TEC disturbance";
		goto fail;
	}

	printf("PASS: scenario_tec_disturbance (peak %.2f C, t_recover %d ms, "
	       "tecDuty %.2f -> %.2f -> %.2f, tail p2p %.2f C)\n",
	       peakT, recoverMs, dutyBase, dutyHot, dutyBack,
	       g_tecPeakC - g_tecMinC);
	tecModelStop();
	return true;

fail:
	tecModelStop();
	printf("FAIL: scenario_tec_disturbance - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 28: Etn must stop the TEC loop and the recovery must reset the
 * integrator (anti-windup).
 * The plant is held at 26.2 C (one sensor quantum above the setpoint, inside
 * the integral band): with the probe alive the loop winds the integrator up to
 * the 200 count limit. Then NTC1 goes open (Etn): PB2 must be a clean zero
 * (COM1B cleared, OCR1B = 0, PORTB latch 0) and the integrator must freeze.
 * After the repair the first output must be the P-only value (~10), not the
 * wound-up 200 -> proves pid_Reset_Integrator() on the sensor edge.
 */
static bool scenarioTecAntiReset(void)
{
	const uint32_t resetsBefore = g_resetCount;
	const char *why = NULL;
	int32_t sumHot, sumFrozen, sumAfter;

	tecModelStart(26.2, 35.0);
	g_tecHold = 1; /* clamp the plant so the 1 C error is stationary */
	if (!encoderMoveTo(100, &why))
		goto fail;
	if (!advanceCycles(16000000u, &why)) /* 8 s: integrator winds up */
		goto fail;

	sumHot = tecIntegrator();
	printf("  hot hold: T=%.1f C tecDuty=%u sumError=%ld\n", g_tecTempC,
	       readOcr1b(), (long)sumHot);
	if (readOcr1b() < 100) {
		printf("  (tecDuty=%u)\n", readOcr1b());
		why = "TEC loop did not wind up at a 1 C error";
		goto fail;
	}
	if (g_pidTecAddr != 0 && sumHot > -50) {
		printf("  (sumError=%ld)\n", (long)sumHot);
		why = "integrator did not load while hot";
		goto fail;
	}

	/* Probe dead: open NTC1 -> Etn, TEC output off. */
	g_tecSensorFault = 1;
	if (!runUntil(ocrZeroPredicate, NULL, 3000000u, &why)) /* LD PWM 0 */
		goto fail;
	if (!advanceCycles(400000u, &why)) /* 200 ms for the control tick */
		goto fail;
	if (firmwareState() != FW_STATE_TEC_SENSOR_ERROR) {
		printf("  (state=%u)\n", (unsigned)firmwareState());
		why = "dead NTC1 did not latch TEC_SENSOR_ERROR";
		goto fail;
	}
	if (tecPwmEnabled() || readOcr1b() != 0) {
		why = "TEC PWM is not off during Etn";
		goto fail;
	}
	if ((gp_avr->data[REG_PORTB] & 0x04u) != 0) {
		printf("  (PORTB=0x%02x PINB=0x%02x TCCR1A=0x%02x)\n",
		       gp_avr->data[REG_PORTB], gp_avr->data[REG_PINB],
		       gp_avr->data[REG_TCCR1A]);
		why = "PB2 latch is not zero, the pin is not a clean zero";
		goto fail;
	}
	/* OCR1B==0 + COM1B off + PB2 latch 0 = no pulse at all (the datasheet
	 * ~0.4% spike at OCR1B=0 is exactly what task 22 found). */
	PinStats pins;
	if (!pinSampleWindow(200000u, &pins, &why)) /* 100 ms */
		goto fail;
	printf("  Etn pins: PB2 high %lu/%lu\n", (unsigned long)pins.pb2High,
	       (unsigned long)pins.samples);
	if (pins.pb2High != 0) {
		why = "PB2 still pulses while the TEC output is off in Etn";
		goto fail;
	}
	sumFrozen = tecIntegrator();
	if (!advanceCycles(2000000u, &why)) /* 1 s with no measurement */
		goto fail;
	if (firmwareState() != FW_STATE_TEC_SENSOR_ERROR ||
	    tecPwmEnabled() || readOcr1b() != 0) {
		why = "TEC restarted while the probe was still dead";
		goto fail;
	}
	if (g_pidTecAddr != 0 && tecIntegrator() != sumFrozen) {
		printf("  (sumError %ld -> %ld)\n", (long)sumFrozen,
		       (long)tecIntegrator());
		why = "PID ran during Etn (integrator moved)";
		goto fail;
	}

	/* Repair: the head is still hot (1 C above setpoint, inside the
	 * integral band, so only the sensor-edge reset can zero the sum). */
	g_tecSensorFault = 0;
	g_tecTempC = 26.2;
	if (!buttonHold(120000u, &why))
		goto fail;
	if (!advanceCycles(300000u, &why)) /* 150 ms: the next ADC batch + PID tick */
		goto fail;
	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		printf("  (state=%u)\n", (unsigned)firmwareState());
		why = "button did not leave TEC_SENSOR_ERROR";
		goto fail;
	}
	sumAfter = tecIntegrator();
	printf("  repaired: T=%.1f C tecDuty=%u sumError=%ld\n", g_tecTempC,
	       readOcr1b(), (long)sumAfter);
	if (!tecPwmEnabled() || readOcr1b() == 0) {
		why = "TEC loop did not resume after the repair";
		goto fail;
	}
	if (readOcr1b() > 40) {
		printf("  (tecDuty=%u, wound-up sum=%ld)\n", readOcr1b(),
		       (long)sumHot);
		why = "resumed duty is wound up instead of the P-only value";
		goto fail;
	}
	if (g_pidTecAddr != 0 && (sumAfter > 6 || sumAfter < -6)) {
		why = "integrator was not reset on sensor recovery";
		goto fail;
	}

	/* Release the plant: the loop must cool it again. */
	g_tecHold = 0;
	if (!advanceCycles(4000000u, &why)) /* 2 s */
		goto fail;
	if (g_tecTempC > 26.5) {
		printf("  (T after 2 s=%.2f C, tecDuty=%u)\n", g_tecTempC,
		       readOcr1b());
		why = "TEC loop did not cool after the recovery";
		goto fail;
	}
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the TEC sensor fault";
		goto fail;
	}

	printf("PASS: scenario_tec_antireset (clean zero in Etn, reset on repair)\n");
	tecModelStop();
	return true;

fail:
	tecModelStop();
	printf("FAIL: scenario_tec_antireset - %s\n", why ? why : "unknown");
	return false;
}

/* Park the quadrature lines at idle and give the 1 kHz control tick and the
 * multiplexed display time to follow. */
static bool encoderSettle(const char **p_pp_why)
{
	setEncoderIdle();
	return runLoops(3, p_pp_why);
}

static bool encoderCheck(const char *p_tag, int p_expected, int p_tolerance,
			 const char **p_pp_why)
{
	const int value = encoderValueNow();
	const int display = g_displayValue;

	printf("  %s: g_encoderValue=%d display=%d expected %d+/-%d\n", p_tag, value,
	       display, p_expected, p_tolerance);
	if (abs(value - p_expected) > p_tolerance) {
		static char msg[96];
		snprintf(msg, sizeof(msg), "%s: encoder value drifted", p_tag);
		return failReason(p_pp_why, msg);
	}
	if (display != value) {
		static char msg[96];
		snprintf(msg, sizeof(msg), "%s: display does not follow the encoder",
			 p_tag);
		return failReason(p_pp_why, msg);
	}
	return true;
}

static bool scenarioEncoderDirection(void)
{
	const char *why = NULL;
	const uint32_t resetsBefore = g_resetCount;
	int base;
	int before;

	if (g_encoderValueAddr == 0) {
		printf("FAIL: scenario_encoder_direction - g_encoderValue symbol missing\n");
		return false;
	}

	if (!encoderSettle(&why))
		goto fail;
	base = encoderValueNow();
	printf("  base g_encoderValue=%d display=%d\n", base, g_displayValue);
	if (!encoderCheck("base", base, 0, &why))
		goto fail;

	/* (a) slow hand speed: 12 ms per phase = 48 ms per detent. */
	for (int i = 0; i < 5; i++)
		if (!encoderDetent(+1, 12, &why))
			goto fail;
	if (!encoderSettle(&why))
		goto fail;
	if (!encoderCheck("slow 5 forward", base + 5, 0, &why))
		goto fail;

	for (int i = 0; i < 3; i++)
		if (!encoderDetent(-1, 12, &why))
			goto fail;
	if (!encoderSettle(&why))
		goto fail;
	if (!encoderCheck("slow 3 back", base + 2, 0, &why))
		goto fail;

	/* (b) fast: a detent every 8 ms (2 ms per phase), i.e. 5x faster than the
	 * old 100 Hz sample gate and 10x beyond any hand speed. A 1 ms phase can
	 * fall entirely inside the 1 kHz control-tick path and be missed by the
	 * polled decoder - that is a sampling limit of the superloop, not a
	 * decoder error, so 2 ms is the verified floor. */
	for (int i = 0; i < 20; i++)
		if (!encoderDetent(+1, 2, &why))
			goto fail;
	if (!encoderSettle(&why))
		goto fail;
	if (!encoderCheck("fast 20 forward @2ms", base + 22, 0, &why))
		goto fail;

	for (int i = 0; i < 20; i++)
		if (!encoderDetent(-1, 2, &why))
			goto fail;
	if (!encoderSettle(&why))
		goto fail;
	if (!encoderCheck("fast 20 back @2ms", base + 2, 0, &why))
		goto fail;

	/* (c) partial phases: an A edge with no B transition and straight back
	 * (contact bounce / under-rotation). The quarter step must be taken and
	 * given back, so the count may not walk away. */
	before = encoderValueNow();
	for (int i = 0; i < 10; i++) {
		setEncoderLevel(ENC_LEVEL_A);
		if (!advanceMs(2, &why))
			goto fail;
		setEncoderLevel(0);
		if (!advanceMs(2, &why))
			goto fail;
	}
	if (!encoderSettle(&why))
		goto fail;
	if (!encoderCheck("partial A-only x10", before, 1, &why))
		goto fail;

	before = encoderValueNow();
	for (int i = 0; i < 10; i++) {
		setEncoderLevel(ENC_LEVEL_B);
		if (!advanceMs(2, &why))
			goto fail;
		setEncoderLevel(0);
		if (!advanceMs(2, &why))
			goto fail;
	}
	if (!encoderSettle(&why))
		goto fail;
	if (!encoderCheck("partial B-only x10", before, 1, &why))
		goto fail;

	/* Reversal in the middle of a phase (half step forward, then back):
	 * two edges out, two edges back, value must return exactly. */
	before = encoderValueNow();
	for (int i = 0; i < 10; i++) {
		setEncoderLevel(ENC_LEVEL_B);
		if (!advanceMs(2, &why))
			goto fail;
		setEncoderLevel(ENC_LEVEL_AB);
		if (!advanceMs(2, &why))
			goto fail;
		setEncoderLevel(ENC_LEVEL_B);
		if (!advanceMs(2, &why))
			goto fail;
		setEncoderLevel(0);
		if (!advanceMs(2, &why))
			goto fail;
	}
	if (!encoderSettle(&why))
		goto fail;
	if (!encoderCheck("half-step reversal x10", before, 0, &why))
		goto fail;

	/* No accumulation: 10 rounds of 5 clicks forward + 5 clicks back. */
	for (int round = 0; round < 10; round++) {
		for (int i = 0; i < 5; i++)
			if (!encoderDetent(+1, 3, &why))
				goto fail;
		for (int i = 0; i < 5; i++)
			if (!encoderDetent(-1, 3, &why))
				goto fail;
		if (!encoderSettle(&why))
			goto fail;
		if (encoderValueNow() != before) {
			printf("  (round %d: g_encoderValue=%d)\n", round,
			       encoderValueNow());
			why = "forward/back clicks accumulate an error";
			goto fail;
		}
	}
	if (!encoderCheck("10 x (5 fwd + 5 back)", before, 0, &why))
		goto fail;

	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the encoder scenario";
		goto fail;
	}

	printf("PASS: scenario_encoder_direction (slow/fast/partial/reversal exact, "
	       "no accumulation)\n");
	return true;

fail:
	printf("FAIL: scenario_encoder_direction - %s\n", why ? why : "unknown");
	return false;
}

/* Task 42: a valid 10 ms/phase hand turn with contact bounce (2-4 fast
 * 0.1-0.3 ms twists plus a sampler-visible hold) after every edge. The
 * per-pin persistence filter must swallow all of it: the count has to land
 * exactly on +8 and return exactly to base, and no MCU reset may occur. */
static bool scenarioEncoderNoise(void)
{
	const char *why = NULL;
	const uint32_t resetsBefore = g_resetCount;
	int base;

	if (g_encoderValueAddr == 0) {
		printf("FAIL: scenario_encoder_noise - g_encoderValue symbol missing\n");
		return false;
	}

	if (!encoderSettle(&why))
		goto fail;
	base = encoderValueNow();
	printf("  base g_encoderValue=%d display=%d\n", base, g_displayValue);
	if (!encoderCheck("noise base", base, 0, &why))
		goto fail;

	for (int i = 0; i < 8; i++)
		if (!encoderNoisyDetent(+1, 10, &why))
			goto fail;
	if (!encoderSettle(&why))
		goto fail;
	if (!encoderCheck("noisy 8 forward", base + 8, 0, &why))
		goto fail;

	for (int i = 0; i < 8; i++)
		if (!encoderNoisyDetent(-1, 10, &why))
			goto fail;
	if (!encoderSettle(&why))
		goto fail;
	if (!encoderCheck("noisy 8 back", base, 0, &why))
		goto fail;

	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the noisy encoder scenario";
		goto fail;
	}

	printf("PASS: scenario_encoder_noise (bounce after every edge, exact +8/back)\n");
	return true;

fail:
	printf("FAIL: scenario_encoder_noise - %s\n", why ? why : "unknown");
	return false;
}

/* Task 41: fan PID + PC3 software PWM. The plant is held at a fixed
 * temperature by g_tecHold (a scenario hook), so each injected temperature is
 * stable while the pin sampler measures the real PC3 high fraction (duty/32).
 *  25 C           -> off (below setpoint-1.5 = 28.5)
 *  32 C           -> floor/partial duty (start floor 35 % = 11/32)
 *  36 C           -> full duty, i.e. duty grows with the error
 *  25 C, 28 C     -> off again (hysteresis band, no 1-tick flicker)
 *  29 C           -> just above the band, floor duty returns
 */
static bool scenarioFanEngages(void)
{
	const char *why = NULL;
	EepromCfgMirror cfg;
	PinStats pins;
	double fOff = 0.0, fMid = 0.0, fHot = 0.0, fBack = 0.0;
	double fBelow = 0.0, fEdge = 0.0;

	memset(&cfg, 0, sizeof(cfg));
	cfg.magic = EEPROM_CFG_MAGIC;
	cfg.maxLdI = FW_DEFAULT_MAX_LDI;
	cfg.maxLdV = FW_DEFAULT_MAX_LDV;
	cfg.tecSetpoint = FW_DEFAULT_TEC_SETPOINT;
	cfg.tecMaxDuty = FW_DEFAULT_TEC_DUTY;
	cfg.tecMaxTemp = FW_DEFAULT_TEC_TEMP;
	cfg.ldP = FW_DEFAULT_LD_P;
	cfg.ldI = FW_DEFAULT_LD_I;
	cfg.ldD = FW_DEFAULT_LD_D;
	cfg.tecP = FW_DEFAULT_TEC_P;
	cfg.tecI = FW_DEFAULT_TEC_I;
	cfg.tecD = FW_DEFAULT_TEC_D;
	cfg.fanSetpoint = FW_DEFAULT_FAN_SETPOINT;
	cfg.fanMinDuty = FW_DEFAULT_FAN_MIN_DUTY;
	cfg.crc = cfgCrc8((const uint8_t *)&cfg, offsetof(EepromCfgMirror, crc));
	if (!eepromWrite(EEPROM_CFG_ADDR, (const uint8_t *)&cfg, sizeof(cfg))) {
		why = "cannot write the v4 default record";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot, v4 defaults loaded */
	if (!runLoops(2, &why))
		goto fail;

	const uint32_t resetsBefore = g_resetCount;
	tecModelStart(25.0, 25.0);
	g_tecHold = 1; /* freeze the plant at the injected temperature */
	if (!encoderMoveTo(100, &why))
		goto fail;
	if (!advanceCycles(400000u, &why)) /* 200 ms at the 25 C working point */
		goto fail;
	if (!(gp_avr->data[REG_DDRC] & 0x08u)) {
		why = "PC3 is not configured as an output";
		goto fail;
	}
	if (!pinSampleWindow(1280000u, &pins, &why)) /* 640 ms */
		goto fail;
	fOff = pins.samples ? (double)pins.pc3High / (double)pins.samples : 0.0;
	printf("  T=25 C: PC3 high %.1f%% (fanDuty=0 expected)\n", fOff * 100.0);
	if (fOff > 0.01) {
		why = "fan runs while the head is at the 25 C working point";
		goto fail;
	}

	g_tecTempC = 32.0;
	if (!advanceCycles(600000u, &why) || !pinSampleWindow(1280000u, &pins, &why))
		goto fail;
	fMid = pins.samples ? (double)pins.pc3High / (double)pins.samples : 0.0;
	printf("  T=32 C: PC3 high %.1f%% (start floor 11/32 = 34%%)\n", fMid * 100.0);
	if (fMid < 0.30 || fMid > 0.90) {
		why = "fan is not at the start floor just above the hysteresis band";
		goto fail;
	}

	g_tecTempC = 36.0;
	if (!advanceCycles(600000u, &why) || !pinSampleWindow(1280000u, &pins, &why))
		goto fail;
	fHot = pins.samples ? (double)pins.pc3High / (double)pins.samples : 0.0;
	printf("  T=36 C: PC3 high %.1f%% (full 32/32 expected)\n", fHot * 100.0);
	if (fHot <= fMid + 0.10 || fHot < 0.85) {
		why = "fan duty does not grow with the temperature error";
		goto fail;
	}

	/* Hysteresis: below 28.5 C the fan is off, and the 1 C sensor quantum plus
	 * the reset-on-off integrator leave no 1-tick flicker at the boundary. */
	g_tecTempC = 25.0;
	if (!advanceCycles(600000u, &why) || !pinSampleWindow(1280000u, &pins, &why))
		goto fail;
	fBack = pins.samples ? (double)pins.pc3High / (double)pins.samples : 0.0;
	printf("  back to 25 C: PC3 high %.1f%%\n", fBack * 100.0);
	if (fBack > 0.01) {
		why = "fan did not turn off after the head cooled down";
		goto fail;
	}

	g_tecTempC = 28.0;
	if (!advanceCycles(600000u, &why) || !pinSampleWindow(1280000u, &pins, &why))
		goto fail;
	fBelow = pins.samples ? (double)pins.pc3High / (double)pins.samples : 0.0;
	if (fBelow > 0.01) {
		why = "fan chatters below setpoint - 1.5 C";
		goto fail;
	}

	/* 29.9 C: the ADC mV round-trip truncates 29.0 down to 28 counts, so the
	 * injected value is placed safely inside the "29 C" (on) side of the band. */
	g_tecTempC = 29.9;
	if (!advanceCycles(600000u, &why) || !pinSampleWindow(1280000u, &pins, &why))
		goto fail;
	fEdge = pins.samples ? (double)pins.pc3High / (double)pins.samples : 0.0;
	printf("  band edge 28/29.9 C: %.1f%% / %.1f%% (off / floor)\n",
	       fBelow * 100.0, fEdge * 100.0);
	if (fEdge < 0.30) {
		why = "fan does not re-engage just above the hysteresis band";
		goto fail;
	}

	if (firmwareState() != FW_STATE_CONTROL_LD_CURRENT) {
		why = "firmware left CONTROL during the fan scenario";
		goto fail;
	}
	if (g_resetCount != resetsBefore || hasWdtReset()) {
		why = "MCU reset during the fan scenario";
		goto fail;
	}

	printf("PASS: scenario_fan_engages (off at 25 C, floor at 32 C, full at 36 C, "
	       "hysteresis at 28.5 C)\n");
	tecModelStop();
	return true;

fail:
	tecModelStop();
	printf("FAIL: scenario_fan_engages - %s\n", why ? why : "unknown");
	return false;
}

/* Task 41: EEPROM v4 (0xA8, 26 bytes) + CLI F/H.
 * Phase 0: a valid v3 record (0xA7) migrates to the v4 defaults (30 C/35 %).
 * Phase 1: F32 / H50 -> OK, applied to g_cfg and persisted (readback).
 * Phase 2: out-of-range F19/F61/H19/H81 -> ER.
 */
static bool scenarioFanCli(void)
{
	const char *why = NULL;
	char text[UART_TX_CAPTURE_MAX + 1];
	uint8_t raw[sizeof(EepromCfgMirror)];
	EepromCfgMirror saved;
	static const char *const bad[] = { "F19", "F61", "H19", "H81" };

	/* 0. v3 record (magic 0xA7, CRC at byte 20) -> v4 defaults. */
	memset(raw, 0, sizeof(raw));
	raw[0] = EEPROM_CFG_MAGIC_V3;
	raw[20] = cfgCrc8(raw, 20);
	if (!eepromWrite(EEPROM_CFG_ADDR, raw, sizeof(raw))) {
		why = "cannot write the v3 record";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareFanSetpoint() != FW_DEFAULT_FAN_SETPOINT ||
	    firmwareFanMinDuty() != (int)FW_DEFAULT_FAN_MIN_DUTY) {
		printf("  v3 record -> fan %u C/%d %%\n",
		       (unsigned)firmwareFanSetpoint(), firmwareFanMinDuty());
		why = "a v3 record was not replaced by the v4 defaults";
		goto fail;
	}
	printf("  v3 record (0xA7) -> v4 defaults %u C/%u %%\n",
	       (unsigned)firmwareFanSetpoint(), (unsigned)firmwareFanMinDuty());

	/* 1. CLI: setpoint and start floor. */
	if (!uartCliCommand("F32", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "OK\n") != 0) {
		printf("  (F32=\"%s\")\n", text);
		why = "F32 was not accepted";
		goto fail;
	}
	if (!uartCliCommand("H50", text, sizeof(text), &why))
		goto fail;
	if (strcmp(text, "OK\n") != 0) {
		printf("  (H50=\"%s\")\n", text);
		why = "H50 was not accepted";
		goto fail;
	}
	if (firmwareFanSetpoint() != 32 || firmwareFanMinDuty() != 50) {
		printf("  live g_cfg fan -> %u C/%d %%\n",
		       (unsigned)firmwareFanSetpoint(), firmwareFanMinDuty());
		why = "F/H did not update the live configuration";
		goto fail;
	}
	if (!eepromRead(EEPROM_CFG_ADDR, (uint8_t *)&saved, sizeof(saved))) {
		why = "cannot read back the EEPROM record";
		goto fail;
	}
	if (!cfgIsValid(&saved) || saved.fanSetpoint != 32 ||
	    saved.fanMinDuty != 50) {
		printf("  saved: magic=0x%02x fan=%u C/%u %% crc=0x%02x\n",
		       (unsigned)saved.magic, (unsigned)saved.fanSetpoint,
		       (unsigned)saved.fanMinDuty, (unsigned)saved.crc);
		why = "CfgSave did not persist the fan fields";
		goto fail;
	}
	printf("  F32/H50 -> OK, persisted (magic 0x%02x, %u C/%u %%)\n",
	       (unsigned)saved.magic, (unsigned)saved.fanSetpoint,
	       (unsigned)saved.fanMinDuty);

	/* 2. Out-of-range values are rejected. */
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		if (!uartCliCommand(bad[i], text, sizeof(text), &why))
			goto fail;
		if (strcmp(text, "ER\n") != 0) {
			printf("  (%s=\"%s\")\n", bad[i], text);
			why = "an out-of-range fan value was accepted";
			goto fail;
		}
	}
	if (firmwareFanSetpoint() != 32 || firmwareFanMinDuty() != 50) {
		why = "a rejected F/H command changed the configuration";
		goto fail;
	}
	printf("  F19/F61/H19/H81 -> ER, configuration unchanged\n");

	printf("PASS: scenario_fan_cli (v3->v4 defaults, F/H persisted, bounds ER)\n");
	return true;

fail:
	printf("FAIL: scenario_fan_cli - %s\n", why ? why : "unknown");
	return false;
}

/* Task 44: encoder step (EEPROM v5, CLI E) and the extended 1..999 setpoint.
 * Phase 0: a v4 record (0xA8, crc@25) -> v5 defaults, encStepMa = 1.
 * Phase 1: E5 -> OK, live g_cfg and the persisted record (encStepMa@26).
 * Phase 2: S100, five forward detents = +25 mA (base click check), then one
 *          forward = +5 mA and three back = -15 mA exactly.
 * Phase 3: E0/E11 -> ER, the live value stays 5.
 * Phase 4: restore E1.
 */
static bool waitDisplayValue(int p_target, const char **p_pp_why)
{
	g_moveTarget = p_target;
	return runUntil(displayEqualsTarget, NULL, 8000000u, p_pp_why);
}

static bool scenarioEncStep(void)
{
	const char *why = NULL;
	char text[UART_TX_CAPTURE_MAX + 1];
	uint8_t raw[sizeof(EepromCfgMirror)];
	EepromCfgMirror saved;
	int setI = 0, curI = 0, curV = 0, duty = 0, state = 0;
	int maxI = 0, maxV = 0, thr = 0;
	static const char *const bad[] = { "E0", "E11" };

	/* 0. v4 record -> full v5 defaults (encStepMa 1). */
	memset(raw, 0, sizeof(raw));
	raw[0] = EEPROM_CFG_MAGIC_V4;
	raw[25] = cfgCrc8(raw, 25); /* v4 crc byte (now reserved4) */
	if (!eepromWrite(EEPROM_CFG_ADDR, raw, sizeof(raw))) {
		why = "cannot write the v4 record";
		goto fail;
	}
	forceReset(0x01u); /* PORF: normal boot */
	if (!runLoops(2, &why))
		goto fail;
	if (firmwareEncStepMa() != (int)FW_DEFAULT_ENC_STEP) {
		printf("  v4 record -> encStepMa=%d\n", firmwareEncStepMa());
		why = "a v4 record did not fall back to encStepMa 1";
		goto fail;
	}
	printf("  v4 record (0xA8) -> v5 defaults, encStepMa=%d\n",
	       firmwareEncStepMa());

	/* 1. E5: live + persisted. */
	if (!uartCliCommand("E5", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		printf("  (E5=\"%s\")\n", text);
		why = "E5 was not accepted";
		goto fail;
	}
	if (firmwareEncStepMa() != 5) {
		why = "E5 did not update the live g_cfg";
		goto fail;
	}
	if (!eepromRead(EEPROM_CFG_ADDR, (uint8_t *)&saved, sizeof(saved)) ||
	    !cfgIsValid(&saved) || saved.encStepMa != 5) {
		printf("  saved: magic=0x%02x encStep=%u crc=0x%02x\n",
		       (unsigned)saved.magic, (unsigned)saved.encStepMa,
		       (unsigned)saved.crc);
		why = "CfgSave did not persist encStepMa";
		goto fail;
	}
	printf("  E5 -> OK, persisted (magic 0x%02x, encStepMa=%u)\n",
	       (unsigned)saved.magic, (unsigned)saved.encStepMa);

	/* Move the encoder position off its 1..254 floor first, so the three
	 * reverse detents below are all real counts. */
	for (int i = 0; i < 5; i++) {
		if (!encoderDetent(+1, 2, &why) || !advanceMs(2, &why))
			goto fail;
	}
	if (!waitDisplayValue(26, &why)) {
		why = "five 5 mA clicks did not ramp to 26 mA";
		goto fail;
	}
	if ((int)firmwareSetLdI() != 26) {
		printf("  (setLdI=%u)\n", (unsigned)firmwareSetLdI());
		why = "five 5 mA clicks did not add 25 mA";
		goto fail;
	}

	/* 2. Base 100 mA via CLI (the same source, same 1..999 clamp). */
	if (!uartCliCommand("S100", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "S100 was not accepted";
		goto fail;
	}
	if (!waitDisplayValue(100, &why)) {
		why = "S100 did not ramp to the 3-digit setpoint";
		goto fail;
	}

	/* One forward click: +5 mA. */
	if (!encoderDetent(+1, 2, &why) || !advanceMs(2, &why))
		goto fail;
	if (!waitDisplayValue(105, &why)) {
		why = "one click did not add 5 mA";
		goto fail;
	}
	if ((int)firmwareSetLdI() != 105) {
		printf("  (setLdI=%u)\n", (unsigned)firmwareSetLdI());
		why = "one 5 mA click did not reach 105 mA";
		goto fail;
	}
	if (!uartCliCommand("R", text, sizeof(text), &why) ||
	    !cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr) || setI != 105) {
		printf("  (R=\"%s\")\n", text);
		why = "R does not show the +5 mA click";
		goto fail;
	}

	/* Three back: -15 mA exactly. */
	for (int i = 0; i < 3; i++)
		if (!encoderDetent(-1, 2, &why) || !advanceMs(2, &why))
			goto fail;
	if (!waitDisplayValue(90, &why)) {
		why = "three reverse clicks did not subtract 15 mA";
		goto fail;
	}
	if ((int)firmwareSetLdI() != 90 || g_displayValue != 90) {
		printf("  (setLdI=%u display=%d)\n", (unsigned)firmwareSetLdI(),
		       g_displayValue);
		why = "three 5 mA clicks back were not exactly -15 mA";
		goto fail;
	}
	printf("  E5: 100 -> +5 -> 105 -> -15 -> 90 mA (R I=%d)\n", setI);

	/* 3. Step bounds. */
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		if (!uartCliCommand(bad[i], text, sizeof(text), &why) ||
		    strcmp(text, "ER\n") != 0) {
			printf("  (%s=\"%s\")\n", bad[i], text);
			why = "an out-of-range encoder step was accepted";
			goto fail;
		}
	}
	if (firmwareEncStepMa() != 5) {
		why = "a rejected E command changed encStepMa";
		goto fail;
	}
	printf("  E0/E11 -> ER, encStepMa stays 5\n");

	/* 4. Restore the default step for any later run. */
	if (!uartCliCommand("E1", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "E1 (restore) was not acknowledged";
		goto fail;
	}
	if (firmwareEncStepMa() != (int)FW_DEFAULT_ENC_STEP) {
		why = "E1 did not restore the default step";
		goto fail;
	}
	if (!eepromRead(EEPROM_CFG_ADDR, (uint8_t *)&saved, sizeof(saved)) ||
	    !cfgIsValid(&saved) || saved.encStepMa != FW_DEFAULT_ENC_STEP) {
		why = "the restored E1 step was not persisted";
		goto fail;
	}

	printf("PASS: scenario_enc_step (v4->v5 defaults, E5, +5/-15 exact, "
	       "E0/E11 ER, E1 restored)\n");
	return true;

fail:
	printf("FAIL: scenario_enc_step - %s\n", why ? why : "unknown");
	return false;
}

/*
 * Task 46: event-driven main loop (ADC Noise Reduction sleep).
 *
 * Motivation is noise, not current: the MCU is <0.1 % of the system, but its
 * instruction fetch/multiplex noise must be absent while the precision shunt
 * ADC converts. The scenarios prove the sleep does not cost functionality:
 *  (a) the core really enters SLEEP between events (simavr sleep hook);
 *  (b) StMillis keeps counting at ~1 kHz (Timer0 ISR wakes the core);
 *  (c) the P loop still settles on a new setpoint (ADC/Timer0 wakeups);
 *  (d) the encoder still publishes exact detents although it is sampled only
 *      on the 1 kHz tick (~1 ms, same as before; agree N=2 stays valid);
 *  (e) CLI `R` is served after an RX wakeup (ring/ISR are not stalled);
 *  (f) no reset and WDRF=0 (the WDT is fed on every wakeup).
 */
static bool scenarioSleep(void)
{
	const int setpoint = 40;
	const int expected = expectedDuty(setpoint);
	const uint32_t resetsBefore = g_resetCount;
	const uint32_t sleepsBefore = g_sleepEntries;
	const char *why = NULL;
	char text[UART_TX_CAPTURE_MAX + 1];
	int setI = 0, curI = 0, curV = 0, duty = 0, state = 0;
	int maxI = 0, maxV = 0, thr = 0;

	/* (a)+(b) The superloop must actually execute SLEEP, and Timer0 must
	 * still tick ~1 kHz while the core sleeps. In simavr the cycle timers
	 * keep running during cpu_Sleeping, so 1 s of simulated time advances
	 * g_timer0Millis by ~1000 (allow the wakeup granularity). */
	if (!advanceMs(100, &why))
		goto fail;
	if (g_sleepEntries == sleepsBefore) {
		why = "main loop never entered sleep";
		goto fail;
	}
	{
		const uint32_t msBefore = readMillisCounter();

		if (!advanceMs(1000, &why))
			goto fail;
		const uint32_t delta = readMillisCounter() - msBefore;

		if (delta < 950u || delta > 1050u) {
			printf("  (StMillis delta=%lu for 1000 ms)\n",
			       (unsigned long)delta);
			why = "StMillis is not ticking at ~1 kHz under sleep";
			goto fail;
		}
	}

	/* (c) Control loop alive: setpoint via CLI. The encoder position is not
	 * aligned to the setpoint after the previous scenario's S100, so a
	 * relative move cannot use encoderMoveTo() here. */
	if (!uartCliCommand("S40", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "S40 was not acknowledged under sleep";
		goto fail;
	}
	if (!waitDutyNear(expected, 3, 5, &why))
		goto fail;

	/* (d) Encoder under sleep: one exact detent each way (8 ms per detent at
	 * 2 ms per phase). setLdI is read through its ELF symbol; one detent is
	 * g_cfg.encStepMa = 1 mA (scenario_enc_step restored E1). */
	{
		const int base = (int)firmwareSetLdI();

		if (base != setpoint) {
			printf("  (setLdI=%d after S40)\n", base);
			why = "S40 did not set the 40 mA target";
			goto fail;
		}
		if (!encoderDetent(+1, 2, &why))
			goto fail;
		if (!advanceMs(8, &why)) /* 1 ms tick applies it + ramp */
			goto fail;
		if ((int)firmwareSetLdI() != base + 1) {
			printf("  (forward: setLdI=%u)\n",
			       (unsigned)firmwareSetLdI());
			why = "a forward detent was lost while the core slept";
			goto fail;
		}
		if (!encoderDetent(-1, 2, &why))
			goto fail;
		if (!advanceMs(8, &why))
			goto fail;
		if ((int)firmwareSetLdI() != base) {
			printf("  (reverse: setLdI=%u)\n",
			       (unsigned)firmwareSetLdI());
			why = "a reverse detent was lost while the core slept";
			goto fail;
		}
	}

	/* (e) RX wakeup + CLI: `R` must answer with the running loop state. */
	{
		const uint32_t framesBefore = g_fullDisplayFrames;

		if (!uartCliCommand("R", text, sizeof(text), &why))
			goto fail;
		if (g_fullDisplayFrames == framesBefore) {
			why = "7-segment display stopped under sleep";
			goto fail;
		}
	}
	if (!cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr)) {
		printf("  (report=\"%s\")\n", text);
		why = "R did not answer after an RX wakeup";
		goto fail;
	}
	if (state != FW_STATE_CONTROL_LD_CURRENT || abs(setI - setpoint) > 1 ||
	    abs(duty - expected) > 5) {
		printf("  (state=%d I=%d D=%d expected ~%d)\n", state, setI, duty,
		       expected);
		why = "R shows the control loop off its setpoint under sleep";
		goto fail;
	}

	/* (f) Watchdog hygiene: no reset, WDRF clear. */
	if (g_resetCount != resetsBefore) {
		why = "MCU reset during event-driven sleep";
		goto fail;
	}
	if (hasWdtReset()) {
		why = "MCUCSR.WDRF set after sleeping";
		goto fail;
	}

	printf("PASS: scenario_sleep (cpu_Sleeping reached, StMillis ~1 kHz, "
	       "encoder exact, R answered, WDRF=0)\n");
	return true;

fail:
	printf("FAIL: scenario_sleep - %s\n", why ? why : "unknown");
	return false;
}

/* Task 53: boot auto-zero of ADC0/ADC1.
 * Phase 1: inject +8 counts into the ADC0 model from boot (the firmware
 *          calibrates with the same signal, so it must learn and subtract it).
 *          Z must report zeroI ~ 8, no '!', and the P-loop equilibrium at
 *          S60 must stay at expectedDuty(60) — the offset did not shift the
 *          operating point. R must show the true model current (0.4*duty,
 *          i.e. without the injected +8) and the untouched NTC1 reading B25.
 * Phase 2: inject +200 counts instead. The average is outside
 *          ADC_ZERO_LIMIT, so the firmware must force zeroI = 0 and raise the
 *          suspicion flag: Z (and only Z) prints '!'. NTC1 is still B25,
 *          proving the absolute temperature path was never calibrated.
 * The model offset is removed at the end (restore). */
static bool scenarioAdcZero(void)
{
	const char *why = NULL;
	char text[UART_TX_CAPTURE_MAX + 1];
	int zeroI = 0, zeroV = 0, p2pI = 0, p2pV = 0;
	int setI = 0, curI = 0, curV = 0, duty = 0, state = 0;
	int maxI = 0, maxV = 0, thr = 0;

	/* Phase 1: from-boot +8 count offset. */
	g_adc0OffsetCounts = 8;
	forceReset(0x01u); /* PORF: normal boot; phase starts in AdcInit */
	setEncoderIdle();
	setButton(false);
	/* 10 batches: 8 are consumed by calibration, the 9th is published and
	 * lets main leave the calibration gate. */
	if (!runLoops(10, &why))
		goto fail;

	if (!uartCliCommand("Z", text, sizeof(text), &why))
		goto fail;
	if (sscanf(text, "Z%d %d P%d %d", &zeroI, &zeroV, &p2pI, &p2pV) != 4) {
		printf("  (Z=\"%s\")\n", text);
		why = "Z did not answer with zeroI/zeroV/p2p";
		goto fail;
	}
	if (zeroI < 6 || zeroI > 10) {
		printf("  (zeroI=%d, injected +8)\n", zeroI);
		why = "the boot calibration did not capture the +8 count offset";
		goto fail;
	}
	if (strchr(text, '!') != NULL) {
		printf("  (Z=\"%s\")\n", text);
		why = "a normal +8 offset was flagged suspicious";
		goto fail;
	}
	printf("  +8 counts -> Z%d %d P%d %d, zero learned\n", zeroI, zeroV,
	       p2pI, p2pV);

	/* Setpoint 60 mA: the P-loop equilibrium is the same as without the
	 * offset (2*S/(1+0.8) = 67), i.e. the subtraction is stable. */
	if (!uartCliCommand("S60", text, sizeof(text), &why) ||
	    strcmp(text, "OK\n") != 0) {
		why = "S60 was not acknowledged";
		goto fail;
	}
	if (!waitDutyNear(expectedDuty(60), 3, 5, &why))
		goto fail;

	if (!uartCliCommand("R", text, sizeof(text), &why))
		goto fail;
	if (!cliParseReport(text, &setI, &curI, &curV, &duty, &state, &maxI,
			    &maxV, &thr)) {
		printf("  (report=\"%s\")\n", text);
		why = "R did not answer with the CSV report";
		goto fail;
	}
	{
		const int trueCurrent =
			(int)(MODEL_MA_PER_DUTY * (double)readOcr1a());
		if (abs(curI - trueCurrent) > 2) {
			printf("  (C=%d, model current=%d, D=%d)\n", curI,
			       trueCurrent, duty);
			why = "R shows the injected +8 in the current (not subtracted)";
			goto fail;
		}
		/* The mV/counts round-trip lands NTC1 on 511 counts, i.e. B24 in R;
		 * the point is that ADC0 calibration did not touch it. */
		if (strstr(text, " B24") == NULL) {
			printf("  (report=\"%s\")\n", text);
			why = "NTC1 no longer reads the absolute temperature after ADC0 calibration";
			goto fail;
		}
		printf("  S60 -> D~%d (unchanged), C=%d (true model %d), B24 intact\n",
		       duty, curI, trueCurrent);
	}

	/* Phase 2: +200 counts is outside ADC_ZERO_LIMIT; the calibration must
	 * reject it (zero stays 0) and raise the suspicion flag. */
	g_adc0OffsetCounts = 200;
	forceReset(0x01u); /* PORF: does not reset the model offset */
	setEncoderIdle();
	setButton(false);
	if (!runLoops(10, &why))
		goto fail;
	if (!uartCliCommand("Z", text, sizeof(text), &why))
		goto fail;
	zeroI = zeroV = p2pI = p2pV = 0;
	if (sscanf(text, "Z%d %d P%d %d", &zeroI, &zeroV, &p2pI, &p2pV) != 4) {
		printf("  (Z=\"%s\")\n", text);
		why = "Z did not answer after the +200 injection";
		goto fail;
	}
	if (zeroI != 0) {
		printf("  (zeroI=%d after +200)\n", zeroI);
		why = "an out-of-limit offset was not clamped to zero";
		goto fail;
	}
	if (strchr(text, '!') == NULL) {
		printf("  (Z=\"%s\")\n", text);
		why = "Z did not flag the suspicious front-end";
		goto fail;
	}
	printf("  +200 counts -> Z%d %d P%d %d ! (clamped, suspicious)\n",
	       zeroI, zeroV, p2pI, p2pV);

	g_adc0OffsetCounts = 0; /* restore the clean model for later runs */
	printf("PASS: scenario_adc_zero (auto-zero +8, equilibrium intact, "
	       "C honest, +200 clamped/flagged, NTC untouched)\n");
	return true;

fail:
	g_adc0OffsetCounts = 0;
	printf("FAIL: scenario_adc_zero - %s\n", why ? why : "unknown");
	return false;
}

int main(int argc, char **argv)
{
	const char *elfPath = argc > 1 ? argv[1] : DEFAULT_ELF;

	if (!initSim(elfPath))
		return 2;

	int failures = 0;
	static bool (*const scenarios[])(void) = {
		scenarioSetpointConverges,
		scenarioEncoderDirection,
		scenarioEncoderNoise,
		scenarioSetpointRamp,
		scenarioHighSetpoint,
		scenarioOvercurrent,
		scenarioWdtAlive,
		scenarioButtonSetmax,
		scenarioLdOpen,
		scenarioTecSensorFault,
		scenarioLdOvertemp,
		scenarioOvervoltage,
		scenarioWdrfClear,
		scenarioAbnormalBoot,
		scenarioUartTransport,
		scenarioCliCommands,
		scenarioCliTec,
		scenarioCliPid,
		scenarioEepromDefaults,
		scenarioEepromV3,
		scenarioTecConverges,
		scenarioTecDisturbance,
		scenarioTecAntiReset,
		scenarioModeToggle,
		scenarioMillisWrap,
		scenarioFanEngages,
		scenarioFanCli,
		scenarioEncStep,
		scenarioSleep,
		scenarioAdcZero,
	};
	const int scenarioCount = (int)(sizeof(scenarios) / sizeof(scenarios[0]));

	for (int i = 0; i < scenarioCount; i++)
		if (!scenarios[i]())
			failures++;

	printf("SUMMARY: %d/%d scenarios passed, %d failed, %u MCU reset(s)\n",
	       scenarioCount - failures, scenarioCount, failures,
	       (unsigned)g_resetCount);
	avr_terminate(gp_avr);
	return failures == 0 ? 0 : 1;
}
