/**
 * @file  framework.c
 * @brief Реализация мини-фреймворка: счётчики, PASS/FAIL-вывод, сводка
 */
#include "framework.h"

#include <stdio.h>

unsigned g_testChecks;
unsigned g_testFailed;
unsigned g_totalChecks;
unsigned g_totalFailed;
unsigned g_testsRun;
unsigned g_testsFailed;

/** @brief Сбросить счётчики перед прогоном. */
void TestInit(void)
{
	g_testChecks = 0;
	g_testFailed = 0;
	g_totalChecks = 0;
	g_totalFailed = 0;
	g_testsRun = 0;
	g_testsFailed = 0;
}

/**
 * @brief Зарегистрировать провал одной проверки.
 * @param detail описание проверки
 * @param file файл с CHECK
 * @param line строка с CHECK
 */
static void TestFail(const char *detail, const char *file, int line)
{
	g_testFailed++;
	printf("  FAIL %s:%d: %s\n", file, line, detail);
}

/** @brief Учесть результат проверки и напечатать провал с деталями. */
void TestCheck(int ok, const char *detail, const char *file, int line)
{
	g_testChecks++;
	if (!ok) TestFail(detail, file, line);
}

/** @brief Проверка равенства целых; при провале печатает expected/actual. */
void TestCheckEq(long long expected, long long actual, const char *detail,
		 const char *file, int line)
{
	g_testChecks++;
	if (expected != actual) {
		printf("  FAIL %s:%d: %s (expected %lld, got %lld)\n", file, line,
		       detail, expected, actual);
		g_testFailed++;
	}
}

/** @brief Проверка диапазона; при провале печатает значение и границы. */
void TestCheckRange(long long value, long long lo, long long hi,
		    const char *detail, const char *file, int line)
{
	g_testChecks++;
	if (value < lo || value > hi) {
		printf("  FAIL %s:%d: %s (value %lld, range %lld..%lld)\n", file,
		       line, detail, value, lo, hi);
		g_testFailed++;
	}
}

/** @brief Выполнить тест, напечатать PASS/FAIL и накопить итоги. */
void TestRun(const char *name, TestFn fn)
{
	g_testChecks = 0;
	g_testFailed = 0;
	fn();
	g_testsRun++;
	g_totalChecks += g_testChecks;
	g_totalFailed += g_testFailed;
	if (g_testFailed != 0) {
		g_testsFailed++;
		printf("[FAIL] %s (%u checks, %u failed)\n", name, g_testChecks,
		       g_testFailed);
	} else {
		printf("[PASS] %s (%u checks)\n", name, g_testChecks);
	}
}

/** @brief Сводка прогона; exit-код 0 только при непустом наборе без провалов. */
int TestSummary(void)
{
	printf("\nSummary: %u tests, %u checks, %u failed\n", g_testsRun,
	       g_totalChecks, g_totalFailed);
	if (g_testsRun == 0 || g_totalChecks == 0 || g_totalFailed != 0) {
		printf("UNIT TEST RESULT: FAIL\n");
		return 1;
	}
	printf("UNIT TEST RESULT: PASS\n");
	return 0;
}
