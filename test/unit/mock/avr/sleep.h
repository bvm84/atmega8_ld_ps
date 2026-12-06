/**
 * @file  avr/sleep.h
 * @brief Мок режимов сна: set_sleep_mode/sleep_* — пустые инлайны
 */
#ifndef TEST_UNIT_MOCK_AVR_SLEEP_H
#define TEST_UNIT_MOCK_AVR_SLEEP_H

#include <stdint.h>

#define SLEEP_MODE_IDLE 0 /**< Режим Idle. */
#define SLEEP_MODE_ADC 1 /**< Режим ADC Noise Reduction. */
#define SLEEP_MODE_PWR_DOWN 2 /**< Режим Power-down. */
#define SLEEP_MODE_PWR_SAVE 3 /**< Режим Power-save. */
#define SLEEP_MODE_STANDBY 6 /**< Режим Standby. */
#define SLEEP_MODE_EXT_STANDBY 7 /**< Режим Extended Standby. */

/**
 * @brief Выбрать режим сна (на хосте no-op).
 * @param mode SLEEP_MODE_*
 */
static inline void set_sleep_mode(uint8_t mode)
{
	(void)mode;
}

/** @brief Разрешить сон (на хосте no-op). */
static inline void sleep_enable(void)
{
}

/** @brief Запретить сон (на хосте no-op). */
static inline void sleep_disable(void)
{
}

/** @brief Уснуть (на хосте no-op — не блокируем тест). */
static inline void sleep_cpu(void)
{
}

#endif /* TEST_UNIT_MOCK_AVR_SLEEP_H */
