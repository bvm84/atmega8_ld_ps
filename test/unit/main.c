/**
 * @file  main.c
 * @brief Раннер юнит-тестов: список тестов, запуск, сводка
 */
#include "framework.h"

void test_tec_positive(void);
void test_tec_negative(void);
void test_tec_limits(void);
void test_ld_mv(void);

/** @brief Список тестов: имя для отчёта + тело. */
static const TestCase g_tests[] = {
	{"TEC_C: положительные и 0 °C", test_tec_positive},
	{"TEC_C: отрицательные (trunc к нулю)", test_tec_negative},
	{"TEC_C: границы датчика 100/900", test_tec_limits},
	{"LD_MV: отсчёты -> мВ", test_ld_mv},
};

/** @brief Точка входа: прогнать все тесты и вернуть exit-код. */
int main(void)
{
	unsigned i;

	TestInit();
	for (i = 0; i < sizeof(g_tests) / sizeof(g_tests[0]); i++)
		TestRun(g_tests[i].name, g_tests[i].fn);
	return TestSummary();
}
