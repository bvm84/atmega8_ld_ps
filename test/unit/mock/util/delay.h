/**
 * @file  util/delay.h
 * @brief Мок busy-wait задержек: на хосте ничего не ждём
 */
#ifndef TEST_UNIT_MOCK_UTIL_DELAY_H
#define TEST_UNIT_MOCK_UTIL_DELAY_H

/**
 * @brief Задержка в миллисекундах (на хосте no-op).
 * @param ms время, мс
 */
static inline void _delay_ms(double ms)
{
	(void)ms;
}

/**
 * @brief Задержка в микросекундах (на хосте no-op).
 * @param us время, мкс
 */
static inline void _delay_us(double us)
{
	(void)us;
}

#endif /* TEST_UNIT_MOCK_UTIL_DELAY_H */
