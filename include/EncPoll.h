#ifndef ENCPOLL_H_
#define ENCPOLL_H_

#define ENCPOLL_PORT B
#define ENCPOLL_A_PIN 4
#define ENCPOLL_B_PIN 3
#define ENCBUT_PORT B
#define ENCBUT_PIN 5

#define PIN_(port)  PIN  ## port
#define PIN(port)  PIN_(port)

#define BUTTON_ADC 0
#define BUTTON_ENC 1
#define BUTTON_PID 2
#define BOUNCE 3.
#define BUTTON_NO_PRESS 0
#define BUTTON_SHORT_PRESS 1
#define BUTTON_LONG_PRESS 2
#define BUT_MASK 16
/* Non-blocking debounce (ms, st_millis based): a press is reported on release,
 * SHORT if held >= DEBOUNCE_MS, LONG if held >= LONG_MS. */
#define BUTTON_DEBOUNCE_MS 20u
#define BUTTON_LONG_MS 500u

uint8_t encoder_scan(void);
void encoder_set(uint8_t p_value);
uint8_t encoder_button(void);



#endif /* ENCPOLL_H_ */