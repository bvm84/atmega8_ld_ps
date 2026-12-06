/**
 * @file  avr/interrupt.h
 * @brief Мок прерываний: ISR-функции и cli/sei на хосте
 *
 * `ISR(vector)` раскрывается в обычную функцию `void vector(void)`, поэтому
 * один и тот же исходник компилируется без avr-libc. `cli()`/`sei()` — no-op.
 */
#ifndef TEST_UNIT_MOCK_AVR_INTERRUPT_H
#define TEST_UNIT_MOCK_AVR_INTERRUPT_H

/** @brief Вектор прерывания как обычная функция без аргументов. */
#define ISR(vector) void vector(void)
/** @brief Пустой ISR (на хосте — синоним ISR). */
#define EMPTY_INTERRUPT(vector) ISR(vector)

/** @brief Запретить прерывания (на хосте no-op). */
#define cli() ((void)0)
/** @brief Разрешить прерывания (на хосте no-op). */
#define sei() ((void)0)
/** @brief Вернуться из прерывания (на хосте no-op). */
#define reti() ((void)0)

/** @brief Объявить/определить ISR с указанным именем вектора. */
#define ISR_BLOCK

#endif /* TEST_UNIT_MOCK_AVR_INTERRUPT_H */
