/**
 * @file  stubs.c
 * @brief Заглушки main.c/АЦП для хостовых юнит-тестов
 *
 * В прошивке g_deviceCb, g_tecTempC, StMillis(), EditModeToggle() и PidApply()
 * живут в main.c, а g_adcZero[]/g_adcNoiseP2p[]/флаги — в adc.c. Эти файлы в
 * юнит-тесты не линкуются: здесь их минимальные управляемые версии. Время
 * задаётся из теста, а переключение режима и применение ПИД только считают
 * вызовы (проверяются CLI-тестами).
 */
#include "stubs.h"

#include <stdint.h>

DeviceCb g_deviceCb;
int16_t g_tecTempC;

volatile int16_t g_adcZero[2];
volatile uint8_t g_adcNoiseP2p[2];
volatile uint8_t g_adcZeroValid;
volatile uint8_t g_adcZeroSuspicious;

/** @brief Управляемое время StMillis(), мс. */
static uint32_t g_stubTime;
/** @brief Счётчик вызовов EditModeToggle(). */
static uint32_t g_stubEditToggle;
/** @brief Счётчик вызовов PidApply(). */
static uint32_t g_stubPidApply;

/** @brief Заглушка счётчика 1 кГц: значение задаёт тест. */
uint32_t StMillis(void)
{
	return g_stubTime;
}

/** @brief Задать время StMillis() из теста. */
void StubTimeSet(uint32_t p_now)
{
	g_stubTime = p_now;
}

/** @brief Текущее управляемое время. */
uint32_t StubTimeGet(void)
{
	return g_stubTime;
}

/** @brief Заглушка переключения режима ЛД/TEC (считает вызовы). */
void EditModeToggle(void)
{
	g_stubEditToggle++;
}

/** @brief Заглушка пересчёта ПИД из g_cfg (считает вызовы). */
void PidApply(void)
{
	g_stubPidApply++;
}

/** @brief Число вызовов EditModeToggle(). */
uint32_t StubEditToggleCount(void)
{
	return g_stubEditToggle;
}

/** @brief Число вызовов PidApply(). */
uint32_t StubPidApplyCount(void)
{
	return g_stubPidApply;
}

/** @brief Вернуть заглушки в исходное состояние. */
void StubStubsReset(void)
{
	g_deviceCb.deviceState = CONTROL_LD_CURRENT;
	g_deviceCb.setLdI = 1u;
	g_deviceCb.currentLdI = 0u;
	g_deviceCb.currentLdV = 0u;
	g_deviceCb.maxLdI = LD_MAX_CURRENT_MA;
	g_deviceCb.maxLdV = LD_MAX_VOLTAGE_MV;
	g_tecTempC = 0;
	g_adcZero[0] = 0;
	g_adcZero[1] = 0;
	g_adcNoiseP2p[0] = 0;
	g_adcNoiseP2p[1] = 0;
	g_adcZeroValid = 0;
	g_adcZeroSuspicious = 0;
	g_stubEditToggle = 0;
	g_stubPidApply = 0;
}
