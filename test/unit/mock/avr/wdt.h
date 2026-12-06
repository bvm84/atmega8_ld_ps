/**
 * @file  avr/wdt.h
 * @brief Мок сторожевого таймера: все операции — пустые инлайны
 */
#ifndef TEST_UNIT_MOCK_AVR_WDT_H
#define TEST_UNIT_MOCK_AVR_WDT_H

#include <stdint.h>

#define WDTO_15MS 0 /**< Предделитель WDT 15 мс. */
#define WDTO_30MS 1 /**< Предделитель WDT 30 мс. */
#define WDTO_60MS 2 /**< Предделитель WDT 60 мс. */
#define WDTO_120MS 3 /**< Предделитель WDT 120 мс. */
#define WDTO_250MS 4 /**< Предделитель WDT 250 мс. */
#define WDTO_500MS 5 /**< Предделитель WDT 500 мс. */
#define WDTO_1S 6 /**< Предделитель WDT 1 с. */
#define WDTO_2S 7 /**< Предделитель WDT 2 с. */

/**
 * @brief Сбросить WDT (на хосте no-op).
 */
static inline void wdt_reset(void)
{
}

/**
 * @brief Включить WDT (на хосте no-op).
 * @param timeout предделитель WDTO_*
 */
static inline void wdt_enable(uint8_t timeout)
{
	(void)timeout;
}

/**
 * @brief Выключить WDT (на хосте no-op).
 */
static inline void wdt_disable(void)
{
}

#endif /* TEST_UNIT_MOCK_AVR_WDT_H */
