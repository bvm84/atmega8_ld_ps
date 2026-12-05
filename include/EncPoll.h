/**
 * @file  EncPoll.h
 * @brief Пины энкодера/кнопки, коды событий кнопки и интерфейс опроса
 */
#ifndef ENCPOLL_H_
#define ENCPOLL_H_

#define ENCPOLL_PORT B /**< Порт линий энкодера. */
#define ENCPOLL_A_PIN 4 /**< Пин линии A (PB4/MISO). */
#define ENCPOLL_B_PIN 3 /**< Пин линии B (PB3/MOSI). */
#define ENCBUT_PORT B /**< Порт кнопки энкодера. */
#define ENCBUT_PIN 5 /**< Пин кнопки (PB5/SCK). */

#define PIN_(port) PIN##port /**< Склейка имени регистра PINx. */
#define PIN(port) PIN_(port) /**< Регистр PIN указанного порта. */

#define BUTTON_ADC 0 /**< Устаревший код источника (не используется). */
#define BUTTON_ENC 1 /**< Устаревший код источника (не используется). */
#define BUTTON_PID 2 /**< Устаревший код источника (не используется). */
#define BOUNCE 3. /**< Устаревшая константа дребезга (не используется). */
#define BUTTON_NO_PRESS 0 /**< События нет. */
#define BUTTON_SHORT_PRESS 1 /**< Короткое нажатие (отпущено раньше BUTTON_LONG_MS). */
#define BUTTON_LONG_PRESS 2 /**< Длинное нажатие (удержание >= BUTTON_LONG_MS). */
#define BUT_MASK 16 /**< Устаревшая маска бита кнопки (не используется). */
/* Неблокирующий антидребезг (мс, на st_millis): событие выдаётся на
 * отпускании, SHORT при удержании >= DEBOUNCE_MS, LONG при >= LONG_MS. */
#define BUTTON_DEBOUNCE_MS 20u /**< Окно антидребезга, мс. */
#define BUTTON_LONG_MS 500u /**< Порог длинного нажатия, мс. */

/**
 * @brief Опросить энкодер (фильтр + квадратурный декодер)
 * @return положение 1..254
 */
uint8_t encoder_scan(void);
/**
 * @brief Принудительно задать положение энкодера
 * @param p_value положение, клемпится в 1..254
 */
void encoder_set(uint8_t p_value);
/**
 * @brief Опросить кнопку энкодера без блокировки
 * @return BUTTON_NO_PRESS / BUTTON_SHORT_PRESS / BUTTON_LONG_PRESS
 */
uint8_t encoder_button(void);


#endif /* ENCPOLL_H_ */