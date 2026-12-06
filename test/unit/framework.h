/**
 * @file  framework.h
 * @brief Мини-фреймворк юнит-тестов прошивки (host-gcc): CHECK-макросы и отчёт
 *
 * Каркас рассчитан на хостовую сборку (WSL/gcc), поэтому не зависит от
 * avr-libc. Каждый тест — функция `void test_xxx(void)`. Проверки внутри неё
 * считаются макросами `CHECK_*`; раннер печатает PASS/FAIL по тесту, а в
 * конце — сводку и exit-код (0 только если все проверки прошли).
 */
#ifndef TEST_UNIT_FRAMEWORK_H
#define TEST_UNIT_FRAMEWORK_H

/** @brief Указатель на тестовую функцию (аргументов и результата нет). */
typedef void (*TestFn)(void);

/** @brief Элемент списка тестов раннера. */
typedef struct TestCase {
	const char *name; /**< Имя теста для вывода. */
	TestFn fn; /**< Тело теста. */
} TestCase;

/** @brief Счётчики одной текущей проверки/теста (сбрасываются в TestRun). */
extern unsigned g_testChecks; /**< Проверок в текущем тесте. */
extern unsigned g_testFailed; /**< Проваленных проверок в текущем тесте. */
extern unsigned g_totalChecks; /**< Проверок за весь прогон. */
extern unsigned g_totalFailed; /**< Проваленных проверок за весь прогон. */
extern unsigned g_testsRun; /**< Запущенных тестов. */
extern unsigned g_testsFailed; /**< Тестов с хотя бы одной ошибкой. */

/** @brief Сбросить глобальные счётчики перед прогоном. */
void TestInit(void);
/** @brief Выполнить один тест и напечатать его PASS/FAIL. */
void TestRun(const char *name, TestFn fn);
/** @brief Напечатать сводку; вернуть exit-код процесса (0 = всё прошло). */
int TestSummary(void);

/**
 * @brief Учесть результат одной проверки.
 * @param ok результат условия (0 = провал)
 * @param detail текст проверки (выражение/ожидание)
 * @param file файл, где стоит CHECK
 * @param line строка, где стоит CHECK
 */
void TestCheck(int ok, const char *detail, const char *file, int line);
/**
 * @brief Проверить равенство двух целых (приводит к long long).
 * @param expected ожидаемое значение
 * @param actual фактическое значение
 * @param detail текст проверки
 * @param file файл, где стоит CHECK
 * @param line строка, где стоит CHECK
 */
void TestCheckEq(long long expected, long long actual, const char *detail,
		 const char *file, int line);
/**
 * @brief Проверить попадание значения в замкнутый диапазон [lo; hi].
 * @param value проверяемое значение
 * @param lo нижняя граница включительно
 * @param hi верхняя граница включительно
 * @param detail текст проверки
 * @param file файл, где стоит CHECK
 * @param line строка, где стоит CHECK
 */
void TestCheckRange(long long value, long long lo, long long hi,
		    const char *detail, const char *file, int line);

/** @brief Проверить истинность условия. */
#define CHECK_TRUE(cond) \
	TestCheck((cond) ? 1 : 0, #cond, __FILE__, __LINE__)
/** @brief Проверить `expected == actual` (целые, включая отрицательные). */
#define CHECK_EQ(expected, actual) \
	TestCheckEq((long long)(expected), (long long)(actual), \
		    #expected " == " #actual, __FILE__, __LINE__)
/** @brief Проверить `lo <= value <= hi`. */
#define CHECK_RANGE(value, lo, hi) \
	TestCheckRange((long long)(value), (long long)(lo), (long long)(hi), \
		       #value " in [" #lo "; " #hi "]", __FILE__, __LINE__)

#endif /* TEST_UNIT_FRAMEWORK_H */
