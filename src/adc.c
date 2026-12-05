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
 * Boot-калибровка нуля (спринт 10): первые ADC_CAL_BATCHES батчей после
 * AdcInit не отдаются потребителю. AdcPoll() в контексте главного цикла
 * копит средние и min/max ТОЛЬКО ADC0/ADC1 (ADC2 — абсолютная температура
 * NTC1, ADC3 мёртв), затем считает среднее (g_adcZero[]), peak-to-peak
 * (g_adcNoiseP2p[]) и взводит g_adcZeroValid. Пока флаг не взведён, main
 * держит ШИМ ЛД выключенным: физический ток ЛД равен нулю, поэтому
 * среднее — честный offset тракта. Счётная часть вынесена из ISR, чтобы
 * его задержка не сбивала Timer0 1 кГц. Хранение — RAM per-boot: offset
 * плывёт с температурой платы, EEPROM не изнашивается.
 *
 * Правила гонок: g_adcSums/g_adcBatch/g_adcReady трогает только ISR
 * (g_adcReady сбрасывает главный цикл внутри ATOMIC_BLOCK вместе со
 * снимком). g_adcZero/g_adcNoiseP2p/g_adcZeroValid пишет AdcPoll() один
 * раз, пока g_adcZeroValid==0; дальше они неизменны — читателю достаточно
 * проверить валидность.
 */
#include "board.h"
static volatile uint32_t g_adcSums[N_CHANNELS]; /**< Накопители сумм по каналам (пишет ISR). */
static volatile uint32_t g_adcBatch[N_CHANNELS]; /**< Опубликованный пакет для главного цикла. */
static volatile uint8_t g_adcCounter; /**< Канал, преобразуемый сейчас. */
static volatile uint8_t g_adcPass; /**< Число завершённых проходов по 4 каналам, 0..31. */
static volatile uint8_t g_adcReady; /**< Опубликован пакет усреднения за 32 прохода. */
/* Калибровка нуля: суммы и min/max только по первым двум каналам.
 * Счётчики трогает AdcPoll() (главный цикл), ISR их не касается — поэтому
 * не volatile. */
static uint16_t g_adcCalSums[2]; /**< Суммы средних ADC0/ADC1 по батчам (8*1023). */
/* p2p считается по средним калибровочных батчей (как требует задача), а не
 * по каждому отсчёту: min/max обновляются раз в 32 прохода. */
static uint16_t g_adcCalMin[2] = { ADC_MAX, ADC_MAX }; /**< Минимум батчей ADC0/ADC1. */
static uint16_t g_adcCalMax[2]; /**< Максимум батчей ADC0/ADC1. */
static uint8_t g_adcCalBatches; /**< Число накопленных калибровочных батчей. */

volatile int16_t g_adcZero[2]; /**< Offset ADC0/ADC1, counts (знаковый). */
volatile uint8_t g_adcNoiseP2p[2]; /**< Peak-to-peak калибровочных батчей, counts. */
volatile uint8_t g_adcZeroValid; /**< 1 — калибровка завершена. */
volatile uint8_t g_adcZeroSuspicious; /**< 1 — |zero| превысил ADC_ZERO_LIMIT. */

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
	/* Накопители калибровки (.bss/.data) уже обнулены C-рантаймом на этом
	 * же старте; AdcInit вызывается один раз за загрузку. */
	ADCSRA |= (_BV(ADSC)); //первый запуск; далее цепочку перезапускает ISR
}

/**
 * @brief Прерывание ADC: накопление отсчёта и перезапуск цепочки
 *
 * Читает ADCW текущего канала, переключает мультиплексор на следующий и
 * снова взводит ADSC. Раз в 32 прохода публикует батч; калибровку нуля
 * обрабатывает AdcPoll() в контексте главного цикла — ISR остаётся
 * коротким (его задержка тормозит Timer0 1 кГц).
 */
ISR(ADC_vect) {
	const uint8_t ch = g_adcCounter;

	g_adcSums[ch] += ADCW; //значение текущего канала
	g_adcCounter = (uint8_t)((ch + 1) & 0b11); //следующий канал, wrap 0..3
	if (g_adcCounter == 0) {
		g_adcPass++;
		if (g_adcPass >= 32) { //32 полных прохода: публикуем батч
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

/**
 * @brief Накопить один калибровочный батч и завершить фазу
 *
 * Вызывается из AdcPoll() в контексте главного цикла. Средние ADC0/ADC1
 * батча суммируются (8*1023 помещается в uint16), min/max средних дают
 * peak-to-peak. На последнем батче среднее становится offset; выход за
 * ADC_ZERO_LIMIT — неисправный фронт-енд (или диод не подключён), тогда
 * zero принудительно 0 и взводится g_adcZeroSuspicious.
 *
 * @param p_sums снимок g_adcBatch[] (суммы 32 проходов по каналам)
 */
static void AdcCalibrateBatch(const uint32_t *p_sums) {
	const uint16_t avg0 = (uint16_t)(p_sums[0] >> 5);
	const uint16_t avg1 = (uint16_t)(p_sums[1] >> 5);

	g_adcCalSums[0] += avg0;
	g_adcCalSums[1] += avg1;
	if (avg0 < g_adcCalMin[0]) g_adcCalMin[0] = avg0;
	if (avg0 > g_adcCalMax[0]) g_adcCalMax[0] = avg0;
	if (avg1 < g_adcCalMin[1]) g_adcCalMin[1] = avg1;
	if (avg1 > g_adcCalMax[1]) g_adcCalMax[1] = avg1;

	if (++g_adcCalBatches < ADC_CAL_BATCHES) return;

	/* /8 батчей с округлением; p2p — разброс средних. */
	const uint16_t z0 = (uint16_t)((g_adcCalSums[0] + 4u) >> 3);
	const uint16_t z1 = (uint16_t)((g_adcCalSums[1] + 4u) >> 3);
	uint16_t pp0 = (uint16_t)(g_adcCalMax[0] - g_adcCalMin[0]);
	uint16_t pp1 = (uint16_t)(g_adcCalMax[1] - g_adcCalMin[1]);

	if (pp0 > 255u) pp0 = 255u;
	if (pp1 > 255u) pp1 = 255u;
	g_adcNoiseP2p[0] = (uint8_t)pp0;
	g_adcNoiseP2p[1] = (uint8_t)pp1;
	if (z0 > ADC_ZERO_LIMIT) {
		g_adcZero[0] = 0;
		g_adcZeroSuspicious = 1;
	} else {
		g_adcZero[0] = (int16_t)z0;
	}
	if (z1 > ADC_ZERO_LIMIT) {
		g_adcZero[1] = 0;
		g_adcZeroSuspicious = 1;
	} else {
		g_adcZero[1] = (int16_t)z1;
	}
	g_adcZeroValid = 1;
}

/*
 * Забрать готовый пакет усреднения.
 *
 * Снимок g_adcBatch[] копируется под ATOMIC_BLOCK: ISR не должен переписать
 * пакет посередине. Деление на 32 (сдвиг на 5) выполняется здесь, в
 * контексте главного цикла. Из ADC0/ADC1 вычитается boot-калибровка нуля с
 * клампом >=0 (счётчик не может уйти в минус); NTC1 (ADC2) публикуется
 * как есть — у него абсолютная шкала.
 *
 * p_out — приёмник снимка АЦП в «сырых» counts; возврат 1, если пакет был
 * готов и скопирован, иначе 0. Во время boot-калибровки пакеты только
 * накапливаются (возврат 0), потребителю они не отдаются.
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

	if (!g_adcZeroValid) {
		/* Boot-калибровка: батч идёт в накопитель, потребитель его не
		 * получает. Пока фаза не закончена, main держит ШИМ выключенным. */
		AdcCalibrateBatch(sums);
		return 0;
	}

	int16_t ldI = (int16_t)(sums[0] >> 5) - g_adcZero[0];
	int16_t ldV = (int16_t)(sums[1] >> 5) - g_adcZero[1];

	if (ldI < 0) ldI = 0;
	if (ldV < 0) ldV = 0;
	p_out->adcLdI = (uint16_t)ldI;
	p_out->adcLdV = (uint16_t)ldV;
	p_out->adcTecTemp = (uint16_t)(sums[2] >> 5); /* NTC1: без вычета нуля */
	/* Канал 3 (PC3) — выход ШИМ вентилятора: АЦП по-прежнему его
	 * оцифровывает, но значение бессмысленно. Поле никем не потребляется
	 * (grep: adcTecI только здесь и в adc.h), цепочку намеренно не меняем. */
	p_out->adcTecI = (uint16_t)(sums[3] >> 5);
	return 1;
}
