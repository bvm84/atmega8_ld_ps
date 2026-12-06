/**
 * @file  test_pid.c
 * @brief Юнит-тесты ПИД-регулятора AVR221 (src/pid.c)
 *
 * Покрыты P/I/D-члены, отрицательные ошибки, клампы MAX_INT/maxError и
 * анти-windup интегратора (насыщение sumError и выхода), переполнение
 * int16/int32 при возврате, сброс интегратора, нулевые коэффициенты и
 * расчёт пределов pid_Init().
 */
#include "framework.h"

#include "pid.h"

/** @brief Только P: выход = P_Factor * error, I/D выключены. */
void test_pid_p_only(void)
{
	pidData_t pid;

	pid_Init(2, 0, 0, &pid);
	CHECK_EQ(20, pid_Controller(100, 90, &pid));
	CHECK_EQ(-20, pid_Controller(90, 100, &pid));
	CHECK_EQ(0, pid_Controller(50, 50, &pid));
}

/** @brief I накапливает ошибку; отрицательная ошибка вычитает из суммы. */
void test_pid_i_accumulate(void)
{
	pidData_t pid;

	pid_Init(0, 1, 0, &pid);
	CHECK_EQ(10, pid_Controller(100, 90, &pid));
	CHECK_EQ(20, pid_Controller(100, 90, &pid));
	CHECK_EQ(10, pid_Controller(100, 110, &pid));
	CHECK_EQ(10, pid.sumError);
}

/** @brief D считает изменение процесса: первый шаг от 0, затем приращения. */
void test_pid_d_only(void)
{
	pidData_t pid;

	pid_Init(0, 0, 1, &pid);
	CHECK_EQ(-10, pid_Controller(100, 10, &pid));
	CHECK_EQ(0, pid_Controller(100, 10, &pid));
	CHECK_EQ(-10, pid_Controller(100, 20, &pid));
}

/** @brief Кламп P-члена на maxError и возврата в ±MAX_INT. */
void test_pid_p_limits(void)
{
	pidData_t pid;

	pid_Init(2, 0, 0, &pid);
	/* maxError = MAX_INT / (P+1) = 32767 / 3 = 10922. */
	CHECK_EQ(10922, pid.maxError);
	CHECK_EQ(21844, pid_Controller(10922, 0, &pid)); /* ровно на границе */
	CHECK_EQ(32767, pid_Controller(10923, 0, &pid)); /* выше — кламп */
	CHECK_EQ(-21844, pid_Controller(-10922, 0, &pid));
	CHECK_EQ(-32767, pid_Controller(-10923, 0, &pid));
}

/** @brief Анти-windup: интегратор и выход насыщаются в обе стороны. */
void test_pid_antiwindup(void)
{
	pidData_t pid;

	pid_Init(0, 1, 0, &pid);
	pid.maxSumError = 5; /* маленький предел, чтобы насытить за один шаг */
	CHECK_EQ(32767, pid_Controller(10, 0, &pid));
	CHECK_EQ(5, pid.sumError); /* сумма прижата к maxSumError */
	CHECK_EQ(32767, pid_Controller(10, 0, &pid));
	CHECK_EQ(5, pid.sumError);
	pid.sumError = -5;
	CHECK_EQ(-32767, pid_Controller(-10, 0, &pid));
	CHECK_EQ(-5, pid.sumError);
}

/** @brief Переполнение int32-интегратора не выходит за int16-выход. */
void test_pid_int16_saturation(void)
{
	pidData_t pid;

	pid_Init(0, 1, 0, &pid);
	/* maxSumError = MAX_I_TERM / (I+1) = MAX_I_TERM / 2. */
	pid.sumError = MAX_I_TERM;
	CHECK_EQ(32767, pid_Controller(1, 0, &pid));
	CHECK_EQ(MAX_I_TERM / 2, pid.sumError); /* сумма прижата к maxSumError */
	pid.sumError = -MAX_I_TERM;
	CHECK_EQ(-32767, pid_Controller(-1, 0, &pid));
	CHECK_EQ(-MAX_I_TERM / 2, pid.sumError);
	pid_Reset_Integrator(&pid);
	CHECK_EQ(0, pid_Controller(0, 0, &pid));
}

/** @brief pid_Reset_Integrator обнуляет только накопленную сумму. */
void test_pid_reset_integrator(void)
{
	pidData_t pid;

	pid_Init(0, 1, 0, &pid);
	CHECK_EQ(10, pid_Controller(100, 90, &pid));
	pid_Reset_Integrator(&pid);
	CHECK_EQ(0, pid.sumError);
	CHECK_EQ(10, pid_Controller(100, 90, &pid)); /* сумма началась заново */
}

/** @brief Нулевые коэффициенты: выход 0, но сумма ошибок копится. */
void test_pid_zero_coefficients(void)
{
	pidData_t pid;

	pid_Init(0, 0, 0, &pid);
	CHECK_EQ(MAX_INT, pid.maxError);
	CHECK_EQ(MAX_I_TERM, pid.maxSumError);
	CHECK_EQ(0, pid_Controller(100, -100, &pid));
	CHECK_EQ(200, pid.sumError);
	CHECK_EQ(0, pid_Controller(-100, 100, &pid));
	CHECK_EQ(0, pid.sumError);
}

/** @brief pid_Init считает maxError/maxSumError и обнуляет состояние. */
void test_pid_init_formulas(void)
{
	pidData_t pid;

	pid.sumError = 123;
	pid.lastProcessValue = 456;
	pid_Init(99, 4, 1, &pid);
	CHECK_EQ(0, pid.sumError);
	CHECK_EQ(0, pid.lastProcessValue);
	CHECK_EQ(99, pid.P_Factor);
	CHECK_EQ(4, pid.I_Factor);
	CHECK_EQ(1, pid.D_Factor);
	CHECK_EQ(MAX_INT / 100, pid.maxError);
	CHECK_EQ(MAX_I_TERM / 5, pid.maxSumError);
}
