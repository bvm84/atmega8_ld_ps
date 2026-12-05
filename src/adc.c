#include "board.h"
/*
 * Background ADC chain (non-blocking).
 *
 * The ADC ISR converts one channel per interrupt, walks mux 0->1->2->3->0 and
 * re-arms ADSC at the end (free-run, one channel at a time). Each conversion is
 * accumulated into a uint32 sum per channel. After 32 full 4-channel passes the
 * batch is published to adcBatch[] and adcReady is raised; the main loop polls
 * with adc_poll() and does the /32 in main context.
 *
 * Race rules: adcSums/adcBatch are written in the ISR only; adcReady is set in
 * the ISR only and cleared in the main loop only (inside ATOMIC_BLOCK together
 * with the snapshot copy).
 */
static volatile uint32_t adcSums[N_CHANNELS];
static volatile uint32_t adcBatch[N_CHANNELS];
static volatile uint8_t AdcCounter; /* channel being converted now */
static volatile uint8_t AdcPass;    /* completed 4-channel passes, 0..31 */
static volatile uint8_t adcReady;   /* 32-pass average batch published */

void adc_init(void) {
	ADMUX = 0b11000000; //опорное напряжение от внутреннего ИОН (2,56V), выравнивание вправо (ADLAR=0), ADC0
	ADCSRA = 0b10001111; //ADEN, прерывание от АЦП, делитель 128
	/* Задача 46: ADC Noise Canceler включается самим входом в ADC Noise
	 * Reduction sleep (SM=01 + SE). MCUCR.SE здесь не взводится: его
	 * ставит/снимает sleep_enable()/sleep_disable() вокруг sleep_cpu(),
	 * иначе SE оставался бы взведён в активном режиме. */
	AdcCounter = 0;
	AdcPass = 0;
	adcReady = 0;
	ADCSRA |= (_BV(ADSC)); //первый запуск; далее цепочку перезапускает ISR
}

ISR(ADC_vect) {
	const uint8_t ch = AdcCounter;
	adcSums[ch] += ADCW; //читаем значение текущего канала
	AdcCounter = (uint8_t)((ch + 1) & 0b11); //следующий канал, wrap 0..3
	if (AdcCounter == 0) {
		AdcPass++;
		if (AdcPass >= 32) { //32 полных прохода -> усреднение
			AdcPass = 0;
			for (uint8_t i = 0; i < N_CHANNELS; i++) {
				adcBatch[i] = adcSums[i];
				adcSums[i] = 0;
			}
			adcReady = 1;
		}
	}
	ADMUX = (uint8_t)((ADMUX & (uint8_t)~15) | AdcCounter); //подключаем следующий канал
	ADCSRA |= (_BV(ADSC)); //перезапуск преобразования
}

/* Task 46: sleep gate peek. Set only in the ADC ISR, single byte -> atomic;
 * no clear, adc_poll() stays the only consumer. */
uint8_t adc_pending(void) {
	return adcReady;
}

uint8_t adc_poll(adc_cb *out) {
	uint32_t sums[N_CHANNELS];
	uint8_t ready;
	ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
	{
		ready = adcReady;
		if (ready) {
			for (uint8_t i = 0; i < N_CHANNELS; i++) sums[i] = adcBatch[i];
			adcReady = 0;
		}
	}
	if (!ready) return 0;

	out->adcLdI = (uint16_t)(sums[0] >> 5);
	out->adcLdV = (uint16_t)(sums[1] >> 5);
	out->adcTecTemp = (uint16_t)(sums[2] >> 5);
	/* Канал 3 (PC3) с задачи 41 — выход ШИМ вентилятора: АЦП по-прежнему его
	 * оцифровывает, но значение бессмысленно. Поле никем не потребляется
	 * (grep: adcTecI только здесь и в adc.h), цепочку намеренно не меняем. */
	out->adcTecI = (uint16_t)(sums[3] >> 5);
	return 1;
}
/* функция инициализации АЦП и нахождения уровня шума, передумал делать, может в будущем пригодится

uint8_t ADC_init(void)
{
	uint16_t ADC_SUMM=0, prev_timer=st_millis();
	ADMUX=0b01101111; //опорное напряжение с AVCC (5V), выравнивание по левому краю (читаем только ADCH), 
	//0  -  не используется в atmega8,1111 - посадить вход АЦП на землю, чтобы найти шумы
	ADCSR=0b10000011;//enable ФВс+prescaler 128=>ADC freq =8MHz/128=62.5kHz
	for (uint8_t i=0;i<32;i++)
	{
		ADCSR|=(_BV(6)); //запустить однократное преобразование АЦП
		while(((ADCSR&(_BV(4)))>>4)!=1)
		{
			;
		}
		ADCSR|=(_BV(4));//сбрасываем флаг окончания преобразования АЦП запись 1 в бит 4
		ADC_SUMM+=ADCH;
		
	}
	ADMUX=0b01100001; //присоединить АЦП к входу ADC0;
	ADCSR=0b10001011; //частота преобразоания 62,5кГц, запустить АЦП, включить прерывания от АЦП
	return ADC_SUMM>>5; //усреднение результата шума, деление на 32 пятью сдвигами враво
}
*/
