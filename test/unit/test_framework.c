/**
 * @file  test_framework.c
 * @brief Meta-тест мини-фреймворка: провальная проверка даёт exit-код 1
 *
 * В дочернем процессе (fork) прогоняется один заведомо провальный тест;
 * родитель проверяет через waitpid, что ребёнок завершился нормально
 * (WIFEXITED) с кодом 1 (WEXITSTATUS). Это покрывает failure-ветки
 * framework.c (TestFail/TestSummary), которые иначе не исполняются.
 */
#include "framework.h"

#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <unistd.h>

/** @brief Тело заведомо провального теста для дочернего процесса. */
static void FailingTest(void)
{
	CHECK_EQ(1, 2);
	CHECK_TRUE(0);
	CHECK_RANGE(1, 2, 3);
}

/** @brief Провальная проверка -> TestSummary() возвращает 1. */
void test_framework_failure_exit(void)
{
	pid_t pid;
	int status = 0;

	/* Сбросить буфер родителя ДО fork: иначе дочерний freopen("/dev/null")
	 * сбросит унаследованную копию буфера в исходный stdout и весь лог
	 * предыдущих тестов напечатается второй раз. */
	fflush(NULL);
	pid = fork();
	CHECK_TRUE(pid >= 0);
	if (pid == 0) {
		/* Вывод ребёнка не нужен и не должен засорять отчёт. */
		(void)freopen("/dev/null", "w", stdout);
		TestInit();
		TestRun("meta failure", FailingTest);
		/* exit (не _exit): gcov должен учесть failure-ветки framework.c;
		 * libgcov сливает счётчики ребёнка и родителя. */
		exit(TestSummary());
	}
	if (pid > 0) {
		CHECK_EQ(pid, waitpid(pid, &status, 0));
		CHECK_TRUE(WIFEXITED(status));
		CHECK_EQ(1, WEXITSTATUS(status));
	}
}
