#ifndef __BOARD_H__
#define __BOARD_H__
#include <avr/io.h>
#include <util/atomic.h>
#include <util/delay.h>
#include <avr/wdt.h>
#include <avr/sleep.h>
#include <avr/pgmspace.h>
#include <stdint.h>
#include "leds7.h"
#include "display.h"
#include "encpoll.h"
#include "pid.h"
#include "adc.h"
//Timers definitions
/* Timer0 is a plain 8-bit overflow timer on ATmega8 (no CTC/OCR0).
 * clk/8 -> 250 kHz, overflow every 256 ticks; preloading TCNT0 with 6 gives
 * 250 ticks per interrupt ~= 1 kHz. One digit is multiplexed per tick (full
 * frame ~3 ms); the same tick drives st_millis() and the control tick. */
#define ST_CTC_HANDMADE ((uint8_t) 6) // TImer0 preload: 256-6 = 250 ticks @ clk/8
/* SET_MAX_* edit timeouts (non-blocking). */
#define SET_MAX_TIMEOUT_MS 10000u
//PID parameters
/* Board defaults only (EEPROM v3 / task 36): the active gains live in g_cfg
 * and are passed to pid_Init() after CfgLoad(). The practical tuning range is
 * 0..PID_LIMIT; 0 is legal for every term (pid_Init divides by factor + 1). */
#define P_FACTOR 2
#define I_FACTOR 0
#define D_FACTOR 0
#define PID_LIMIT 99
/* TEC (Peltier) loop, separate from the LD loop (task 28). Slow thermal
 * plant, integer degrees from TEC_C(): P = 8 duty counts per 1 C of error,
 * I trims the steady-state offset (PID update is slowed down to 10 Hz by
 * TEC_PID_TICK_DIV). SCALING_FACTOR in pid.h stays 1, so the gains below are
 * duty counts directly. Tuning TBD on hardware. */
#define TEC_P_FACTOR 8
#define TEC_I_FACTOR 2
#define TEC_D_FACTOR 0
/* TEC configuration defaults (EEPROM v2, task 29). The active values live in
 * g_cfg; these are used only when the record is missing/corrupt. */
/* Driver protection: the Peltier current is not measured, so the duty is
 * capped well below full scale. */
#define TEC_DEFAULT_MAX_DUTY 200
#define TEC_DEFAULT_SETPOINT_C 25
/* Load-time clamps for the TEC fields (garbage EEPROM must stay safe). */
#define TEC_SETPOINT_LIMIT_MIN_C 5
#define TEC_SETPOINT_LIMIT_MAX_C 60
#define TEC_DUTY_LIMIT_MIN 1
#define TEC_DUTY_LIMIT_MAX 255
/* A 1 kHz PID on a 1 C-quantised, seconds-scale plant integrates far too
 * fast; the TEC loop is updated every 100th control tick (10 Hz). */
#define TEC_PID_TICK_DIV 100u
/* Integral separation band: outside +-1 C only the P term acts, so a cold or
 * hot start cannot wind the integrator up. The band matches the TEC_C
 * quantum (whole degrees). */
#define TEC_INTEGRAL_BAND_C 1
/* Setpoint soft-start ramp. The control branch runs on the Timer0 1 kHz tick
 * (src/timers.c: the tick flag is raised every 1 ms), so the ramp is applied
 * on every LD_SETPOINT_RAMP_TICK_DIV-th control tick:
 * 1 mA / 4 ms = 250 mA/s, i.e. the full 254 mA travel takes ~1.02 s. */
#define LD_SETPOINT_RAMP_MA_PER_TICK 1u
#define LD_SETPOINT_RAMP_TICK_DIV    4u
/* TEC setpoint soft-start (task 29): 1 C every 500 control ticks = 2 C/s, so a
 * full 5..60 C excursion takes ~27 s. Applied to rampedTecSetpoint; the encoder
 * writes the target g_cfg.tecSetpoint directly. */
#define TEC_SETPOINT_RAMP_C_PER_TICK 1
#define TEC_SETPOINT_RAMP_TICK_DIV   500u
/* Fan (task 41): PC3 (former NTC2 input) is now a software-PWM output.
 * The Timer0 ISR runs 32 phases at 1 kHz -> ~31 Hz, so fanDuty/32 is the high
 * fraction. PORTC is read-modify-written with FAN_PWM_MASK only: PC4/PC5
 * (segments d,e) and PC0..PC2 (ADC inputs) survive. ADC channel 3 stays in the
 * background chain on purpose; it now converts the driven pin, so adcTecI is
 * garbage - the field has no consumers (deliberate, see adc.c). */
#define FAN_PWM_STEPS 32
#define FAN_PWM_BIT 3
#define FAN_PWM_MASK ((uint8_t)(1u << FAN_PWM_BIT))
#define FAN_MAX_DUTY FAN_PWM_STEPS
/* Third PID on NTC1 (task 41): P=8 duty counts per 1 C, I trims the floor,
 * D off (tuning TBD). Same 10 Hz cadence as the TEC loop. Independent setpoint:
 * recommended above tecSetpoint (the Peltier must win below it), but not
 * enforced - the operator decides. */
#define FAN_P_FACTOR 8
#define FAN_I_FACTOR 1
#define FAN_D_FACTOR 0
#define FAN_PID_TICK_DIV 100u
#define FAN_DEFAULT_SETPOINT_C 30
#define FAN_SETPOINT_LIMIT_MIN_C 20
#define FAN_SETPOINT_LIMIT_MAX_C 60
#define FAN_DEFAULT_MIN_DUTY 35 /* percent -> 11/32 in the 32-step scale */
#define FAN_DUTY_LIMIT_MIN 20
#define FAN_DUTY_LIMIT_MAX 80
/* Fan turn-off band: 1.5 C below the setpoint. The NTC1 path is whole-degree,
 * so on the sensor quantum this is exactly "off while T < setpoint - 1"
 * (setpoint 30 C -> fan off at 28 C and below, on from 29 C). */
#define FAN_HYSTERESIS_C 1
/* Encoder contact persistence filter (task 42), consumed by src/EncPoll.c.
 * encoder_scan is called once per Timer0 control tick (task 46: the core
 * sleeps between events, but the knob is still sampled at ~1 kHz, the same
 * cadence as the old superloop), i.e. one sample ~1 ms. A per-pin level is
 * accepted only after ENC_FILTER_SAMPLES identical scans, so 2 samples =
 * ~1.1 ms of persistence (the low end of the 1-2 ms target). 8-16 samples
 * would mean 9-18 ms and would break a 2 ms phase. */
#define ENC_FILTER_MS 1u
#define ENC_FILTER_SAMPLES 2u
//Macros definitions
#define B(bit_no)         (1 << (bit_no))
#define CB(reg, bit_no)   (reg) &= ~B(bit_no)
#define SB(reg, bit_no)   (reg) |= B(bit_no)
#define VB(reg, bit_no)   ( (reg) & B(bit_no) )
#define TB(reg, bit_no)   (reg) ^= B(bit_no)

//LD definitions
/* LD_CURRENT_MAX/MIN, LD_VOLTAGE_MAX/MIN removed in the flash task 35: they
 * were leftovers from the pre-EEPROM limits and had no users (grep: only the
 * definitions themselves). The live limits are the config defaults/clamps
 * below (LD_MAX_CURRENT_MA, LD_MAX_VOLTAGE_MV, LD_MAX_*_LIMIT_*) plus g_cfg. */
/* TB() (toggle bit) has no users either but stays: it is part of the generic
 * B/CB/SB/VB bit helper set, not a refactor orphan. */

/* ADC -> physical units (integer only, calibration to be refined on hardware).
 * Internal 2.56 V reference: 1 count = 2.5 mV.
 * Current sense (shunt + amplifier): 1 count = 1 mA, i.e. 2.5 mV per mA.
 * Voltage sense: 1 count = 2.5 mV.
 * Both macros saturate at 1023 counts -> 1023 mA / 2557 mV.
 *
 * NOTE on the scale: a coarser 0.4 counts/mA (= 2.5 mA per count) would make
 * the P-only loop (P_FACTOR=2) run at unity gain between 2.5 mA steps and
 * 12 duty units per step, which limit-cycles instead of settling. With
 * 1 counts/mA the loop gain is 2*0.4 = 0.8 and the 1 mA quantum maps to 2.5
 * duty units, so the controller converges. */
#define CUR_CNT_PER_MA 1u
#define VOLT_MV_X2_PER_CNT 5u /* 2.5 mV per count, stored doubled */
#define LD_MA(cnt) ((uint16_t)((uint16_t)(cnt) / CUR_CNT_PER_MA))
#define LD_MV(cnt) ((uint16_t)(((uint16_t)(cnt) * VOLT_MV_X2_PER_CNT) / 2u))
/* Interlock defaults, physical units (reachable by an ADC full-scale fault). */
#define LD_MAX_CURRENT_MA 300u
#define LD_MAX_VOLTAGE_MV 2500u
/* Editor clamps per unit: current in mA, voltage in mV (ADC full scale ~2557 mV,
 * so the voltage limit must not be clamped by the current range). */
#define LD_MAX_CURRENT_LIMIT_MA 1023u
#define LD_MAX_VOLTAGE_LIMIT_MV 3000u
/* Encoder current step (task 44): one LD-mode detent moves the setpoint by
 * encStepMa mA, persisted in EEPROM v5. The step itself is clamped 1..10 at
 * load and by the CLI; the setpoint range stays 1..999 mA (the 3-digit
 * display), while the maxLdI interlock still accepts up to 1023 mA. */
#define LD_ENC_STEP_MA_MIN 1
#define LD_ENC_STEP_MA_MAX 10
#define LD_ENC_STEP_DEFAULT_MA 1
#define LD_ENC_MAX_MA 999u
/* Open-load interlock (LD_OPEN_ERROR): a laser diode that is disconnected (or
 * has an open bond wire) sits at the driver's compliance voltage while no
 * current can flow. The voltage threshold is just below LD_MAX_VOLTAGE_MV so a
 * plain full-scale overvoltage still trips the voltage interlock, while the
 * 2400..maxLdV band at ~0 mA identifies an open load. */
#define LD_OPEN_VOLTAGE_MV 2400u
#define LD_OPEN_CURRENT_MA 20u

/* NTC1 (PA2) -> TEC/LD temperature, integer linear model (calibration to be
 * refined on hardware: replace the two constants with the measured curve).
 * counts 262 -> 0 C, 10 counts per degree, so 512 counts -> 25 C.
 * TEC_C() is signed: below 262 counts the result is negative (e.g. 102 ->
 * -16 C), which the over-temperature interlock simply treats as "cold".
 * The linear map is only trusted inside NTC_CNT_MIN..NTC_CNT_MAX; anything
 * outside means an open/shorted probe (Etn). */
#define NTC_CNT_MIN 100u
#define NTC_CNT_MAX 900u
#define NTC_CNT_AT_0C 262
#define NTC_CNT_PER_DEG 10
#define TEC_C(cnt) ((int16_t)(((int32_t)(int16_t)(cnt) - (int32_t)NTC_CNT_AT_0C) / \
			      (int32_t)NTC_CNT_PER_DEG))
/* Over-temperature trip for the laser diode (NTC1 >= g_cfg.tecMaxTemp, default
 * 45 C; EEPROM v2 / task 29). Clamped at load to 30..80 C. */
#define TEC_DEFAULT_MAX_TEMP_C 45
#define TEC_TEMP_LIMIT_MIN_C 30
#define TEC_TEMP_LIMIT_MAX_C 80

#define CONTROL_LD_CURRENT      10
#define SET_MAX_CURENT          11
#define SET_MAX_VOLTAGE         12
#define LD_OVERCURRENT_ERROR    13
#define LD_OVERVOLTAGE_ERROR    14
#define LD_OPEN_ERROR           15
#define TEC_SENSOR_ERROR        16
#define TEC_OVERTEMP_ERROR      17
/* Boot after an abnormal reset (MCUCSR.WDRF or BORF): LD current stays off
 * until the operator acknowledges with a button press (then re-ramp from 0). */
#define ABNORMAL_BOOT_ERROR     18

typedef struct device_cb {
    uint8_t deviceState;
    uint16_t setLdI;
    uint16_t currentLdI;
	uint16_t currentLdV;
    uint16_t maxLdI;
    uint16_t maxLdV;
} device_cb;

uint32_t st_millis(void);
/* Test-and-clear of the 1 kHz control tick (raised only in TIMER0_COMP ISR). */
uint8_t st_tick(void);
/* Task 46: peek the tick flag without clearing it (sleep work_pending). */
uint8_t st_tick_pending(void);
/* Fan PWM duty (0..FAN_PWM_STEPS), consumed by the Timer0 ISR (task 41).
 * Single byte: the main loop writes it directly (atomic on AVR). */
extern volatile uint8_t fanDuty;
ISR(TIMER0_OVF_vect);

#endif