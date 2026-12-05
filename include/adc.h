#ifndef __ADC_H__
#define __ADC_H__
#include "board.h"
//ADC definitions
#define N_CHANNELS 4
#define ADC_MAX 1024

typedef struct adc_cb {
	uint16_t adcLdI;
    uint16_t adcLdV;
	uint16_t adcTecTemp;
    uint16_t adcTecI;
} adc_cb;

/* Start the free-running 4-channel chain (ADC ISR re-arms ADSC). */
void adc_init(void);
/* Non-blocking: returns 1 when a new 32-pass average batch is published. */
uint8_t adc_poll(adc_cb *out);
/* Task 46: batch published and not yet consumed (sleep work_pending peek). */
uint8_t adc_pending(void);

#endif