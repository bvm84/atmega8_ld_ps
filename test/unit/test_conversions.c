/**
 * @file  test_conversions.c
 * @brief Дым-тесты макросов конверсии board.h: TEC_C() и LD_MV()
 *
 * Проверяют целочисленную арифметику заголовочных макросов без линковки
 * прошивочных модулей (board.h — header-only для этих макросов).
 */
#include "framework.h"

#include "board.h"

/** @brief TEC_C: 512 отсчётов = 25 °C, 262 отсчёта = 0 °C. */
void test_tec_positive(void)
{
	CHECK_EQ(25, TEC_C(512));
	CHECK_EQ(0, TEC_C(262));
}

/** @brief TEC_C отрицателен ниже 262; деление C усекает к нулю. */
void test_tec_negative(void)
{
	CHECK_EQ(-16, TEC_C(102));
}

/** @brief TEC_C на границах исправного диапазона 100..900. */
void test_tec_limits(void)
{
	CHECK_EQ(-16, TEC_C(NTC_CNT_MIN));
	CHECK_EQ(63, TEC_C(NTC_CNT_MAX));
}

/** @brief LD_MV: 1 отсчёт = 2.5 мВ, результат округляется вниз. */
void test_ld_mv(void)
{
	CHECK_EQ(0, LD_MV(0));
	CHECK_EQ(2500, LD_MV(1000));
	CHECK_EQ(2557, LD_MV(1023));
}
