/**
 * @file  adc.c
 * @brief Фоновая цепочка АЦП: одно преобразование за прерывание
 *
 * ISR оцифровывает по одному каналу за прерывание, ведёт мультиплексор
 * 0->1->2->3->0 и в конце каждого преобразования снова взводит ADSC —
 * цепочка идёт непрерывно, без участия главного цикла. Значения
 * накапливаются в 32-битных суммах по каналам. После 32 полных проходов
 * по четырём каналам пакет публикуется в g_adcBatch[], поднимается
 * g_adcReady, а главный цикл через AdcPoll() снимает снимок и делит на 32.
 *
 * Правила гонок: g_adcSums/g_adcBatch пишет только ISR; g_adcReady поднимает
 * только ISR, сбрасывает только главный цикл (внутри ATOMIC_BLOCK вместе
 * со снимком).
 */
#include "board.h"
static volatile uint32_t g_adcSums[N_CHANNELS]; /**< Накопители сумм по каналам (пишет ISR). */
static volatile uint32_t g_adcBatch[N_CHANNELS]; /**< Опубликованный пакет для главного цикла. */
static volatile uint8_t g_adcCounter; /**< Канал, преобразуемый сейчас. */
static volatile uint8_t g_adcPass; /**< Число завершённых проходов по 4 каналам, 0..31. */
static volatile uint8_t g_adcReady; /**< Опубликован пакет усреднения за 32 прохода. */

/**
 * @brief Инициализация АЦП и запуск непрерывной цепочки
 *
 * Опорное напряжение — внутренний ИОН 2,56 В, выравнивание вправо, старт с
 * ADC0. ADC Noise Canceler включается самим входом в сон ADC Noise
 * Reduction (SM=01 + SE); MCUCR.SE здесь не взводится — его ставит и
 * снимает sleep_enable()/sleep_disable() вокруг sleep_cpu(), иначе SE
 * оставался бы взведён в активном режиме.
 */
void AdcInit(void) {
	ADMUX = 0b11000000; //опорное напряжение от внутреннего ИОН (2,56V), выравнивание вправо (ADLAR=0), ADC0
	ADCSRA = 0b10001111; //ADEN, прерывание от АЦП, делитель 128
	g_adcCounter = 0;
	g_adcPass = 0;
	g_adcReady = 0;
	ADCSRA |= (_BV(ADSC)); //первый запуск; далее цепочку перезапускает ISR
}

/**
 * @brief Прерывание ADC: накопление отсчёта и перезапуск цепочки
 *
 * Читает ADCW текущего канала, переключает мультиплексор на следующий и
 * снова взводит ADSC. Раз в 32 прохода публикует пакет.
 */
ISR(ADC_vect) {
	const uint8_t ch = g_adcCounter;
	g_adcSums[ch] += ADCW; //читаем значение текущего канала
	g_adcCounter = (uint8_t)((ch + 1) & 0b11); //следующий канал, wrap 0..3
	if (g_adcCounter == 0) {
		g_adcPass++;
		if (g_adcPass >= 32) { //32 полных прохода: публикуем усреднение
			g_adcPass = 0;
			for (uint8_t i = 0; i < N_CHANNELS; i++) {
				g_adcBatch[i] = g_adcSums[i];
				g_adcSums[i] = 0;
			}
			g_adcReady = 1;
		}
	}
	ADMUX = (uint8_t)((ADMUX & (uint8_t)~15) | g_adcCounter); //подключаем следующий канал
	ADCSRA |= (_BV(ADSC)); //перезапуск преобразования
}

/**
 * @brief Проверить готовность пакета, не сбрасывая флаг
 *
 * Флаг поднимает только ADC-ISR, это один байт — чтение атомарно.
 * Потребителем остаётся AdcPoll().
 *
 * @return 1, если пакет опубликован и ещё не забран
 */
uint8_t AdcPending(void) {
	return g_adcReady;
}

/*
 * Забрать готовый пакет усреднения.
 *
 * Снимок g_adcBatch[] копируется под ATOMIC_BLOCK: ISR не должен переписать
 * пакет посередине. Деление на 32 (сдвиг на 5) выполняется здесь, в
 * контексте главного цикла.
 *
 * p_out — приёмник снимка АЦП в «сырых» counts; возврат 1, если пакет был
 * готов и скопирован, иначе 0.
 */
uint8_t AdcPoll(AdcCb *p_out) {
	uint32_t sums[N_CHANNELS];
	uint8_t ready;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
		ready = g_adcReady;
		if (ready) {
			for (uint8_t i = 0; i < N_CHANNELS; i++) sums[i] = g_adcBatch[i];
			g_adcReady = 0;
		}
	}
	if (!ready) return 0;

	p_out->adcLdI = (uint16_t)(sums[0] >> 5);
	p_out->adcLdV = (uint16_t)(sums[1] >> 5);
	p_out->adcTecTemp = (uint16_t)(sums[2] >> 5);
	/* Канал 3 (PC3) — выход ШИМ вентилятора: АЦП по-прежнему его
	 * оцифровывает, но значение бессмысленно. Поле никем не потребляется
	 * (grep: adcTecI только здесь и в adc.h), цепочку намеренно не меняем. */
	p_out->adcTecI = (uint16_t)(sums[3] >> 5);
	return 1;
}
