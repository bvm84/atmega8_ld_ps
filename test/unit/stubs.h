/**
 * @file  stubs.h
 * @brief Управляемые заглушки зависимостей прошивки для юнит-тестов
 *
 * Тестируемые модули (src/cli.c, src/EncPoll.c) обращаются к глобалам и
 * функциям main.c: состоянию драйвера, времени, применению ПИД и
 * результатам калибровки АЦП. Здесь объявлены заглушки и тестовые сеттеры,
 * чтобы тест мог задавать время и проверять число вызовов.
 */
#ifndef TEST_UNIT_STUBS_H
#define TEST_UNIT_STUBS_H

#include <stdint.h>

#include "board.h"
#include "adc.h"

/** @brief Состояние драйвера, которое читает/пишет CLI (заглушка main.c). */
extern DeviceCb g_deviceCb;
/** @brief Температура NTC1 для поля B отчёта R (заглушка main.c). */
extern int16_t g_tecTempC;

/** @brief Вернуть все заглушки в исходное состояние (дефолты board.h). */
void StubStubsReset(void);
/**
 * @brief Задать значение StMillis() для теста
 * @param p_now новое время, мс
 */
void StubTimeSet(uint32_t p_now);
/** @brief Текущее значение управляемого StMillis(), мс. */
uint32_t StubTimeGet(void);
/** @brief Сколько раз вызывался EditModeToggle() с прошлого сброса. */
uint32_t StubEditToggleCount(void);
/** @brief Сколько раз вызывался PidApply() с прошлого сброса. */
uint32_t StubPidApplyCount(void);

#endif /* TEST_UNIT_STUBS_H */
