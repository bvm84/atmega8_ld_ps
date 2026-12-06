/**
 * @file  util/atomic.h
 * @brief Мок ATOMIC_BLOCK: на хосте критическая секция не нужна
 *
 * `ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { ... }` раскрывается в обычный блок.
 * Однопоточный тест исполняет код последовательно, прерываний нет.
 */
#ifndef TEST_UNIT_MOCK_UTIL_ATOMIC_H
#define TEST_UNIT_MOCK_UTIL_ATOMIC_H

#include <avr/interrupt.h>

/** @brief Состояние «восстановить SREG» (на хосте не используется). */
#define ATOMIC_RESTORESTATE 0
/** @brief Состояние «оставить прерывания включёнными». */
#define ATOMIC_FORCEON 0
/** @brief Критическая секция без реального запрета прерываний. */
#define ATOMIC_BLOCK(state) /* пусто: тело остаётся обычным блоком */

#endif /* TEST_UNIT_MOCK_UTIL_ATOMIC_H */
