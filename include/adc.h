/**
 * @file  adc.h
 * @brief Интерфейс фоновой цепочки АЦП (усреднение за 32 прохода)
 */
#ifndef __ADC_H__
#define __ADC_H__
#include "board.h"
//Определения АЦП
#define N_CHANNELS 4 /**< Число опрашиваемых каналов АЦП. */
#define ADC_MAX 1024 /**< Полная шкала 10-битного АЦП. */

/** Снимок усреднённых значений по каналам в «сырых» counts. */
typedef struct AdcCb {
	uint16_t adcLdI; /**< Канал 0: ток ЛД (counts за вычетом нуля). */
	uint16_t adcLdV; /**< Канал 1: напряжение ЛД (counts за вычетом нуля). */
	uint16_t adcTecTemp; /**< Канал 2: NTC1, абсолютные counts (без вычета). */
	uint16_t adcTecI; /**< Канал 3: бывший NTC2/выход ШИМ вентилятора, мусор. */
} AdcCb;

/** Результаты boot-калибровки нуля (RAM, пересчитываются на каждом старте). */
extern volatile int16_t g_adcZero[2]; /**< Offset ADC0/ADC1, counts (может быть < 0). */
extern volatile uint8_t g_adcNoiseP2p[2]; /**< Peak-to-peak калибровочных батчей ADC0/ADC1, counts. */
extern volatile uint8_t g_adcZeroValid; /**< 1 — калибровка завершена, offset применён. */
extern volatile uint8_t g_adcZeroSuspicious; /**< 1 — |zero| превысил ADC_ZERO_LIMIT, zero обнулён. */

/**
 * @brief Запустить непрерывную цепочку по 4 каналам
 *
 * ADC-ISR сам перезапускает ADSC.
 */
void AdcInit(void);
/**
 * @brief Забрать готовый пакет усреднения (неблокирующе)
 * @param p_out приёмник снимка
 * @return 1, если опубликован новый пакет за 32 прохода
 */
uint8_t AdcPoll(AdcCb *p_out);
/**
 * @brief Проверить готовность пакета без потребления (гейт сна)
 * @return 1, если пакет опубликован и ещё не забран
 */
uint8_t AdcPending(void);

#endif