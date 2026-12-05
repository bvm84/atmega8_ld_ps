/**
 * @file  pid.c
 * @brief Дискретный ПИД-регулятор AVR221 (Atmel) для трёх петель
 *
 * Целочисленная реализация AppNote AVR221: P/I/D с защитой от переполнения
 * и ограничением интегратора. Коэффициенты приходят из EEPROM (g_cfg), один
 * экземпляр PID_DATA обслуживает одну петлю. Оригинальная лицензионная
 * шапка Atmel сохранена ниже без изменений.
 */
/*This file has been prepared for Doxygen automatic documentation generation.*/
/*! \file *********************************************************************
 *
 * \brief General PID implementation for AVR.
 *
 * Discrete PID controller implementation. Set up by giving P/I/D terms
 * to Init_PID(), and uses a struct PID_DATA to store internal values.
 *
 * - File:               pid.c
 * - Compiler:           IAR EWAAVR 4.11A
 * - Supported devices:  All AVR devices can be used.
 * - AppNote:            AVR221 - Discrete PID controller
 *
 * \author               Atmel Corporation: http://www.atmel.com \n
 *                       Support email: avr@atmel.com
 *
 * $Name$
 * $Revision: 456 $
 * $RCSfile$
 * $Date: 2006-02-16 12:46:13 +0100 (to, 16 feb 2006) $
 *****************************************************************************/

#include "pid.h"
#include "stdint.h"

/* Инициализация параметров ПИД-регулятора.
 *
 *  Обнуляет состояние алгоритма и считает пределы под заданные
 *  коэффициенты.
 *
 *  p_factor/i_factor/d_factor — коэффициенты P/I/D, pid — состояние петли.
 */
void pid_Init(int16_t p_factor, int16_t i_factor, int16_t d_factor, struct PID_DATA *pid)
// Настройка параметров ПИД-регулятора
{
	// Стартовые значения ПИД-регулятора
	pid->sumError = 0;
	pid->lastProcessValue = 0;
	// Коэффициенты настройки петли
	pid->P_Factor = p_factor;
	pid->I_Factor = i_factor;
	pid->D_Factor = d_factor;
	// Пределы от переполнения. 32-битное деление выбрано осознанно:
	// P_Factor теперь runtime-значение (EEPROM), а __divmodsi4 уже слинкован
	// для деления в TEC_C(); 32 бита не тянут отдельный 16-битный знаковый
	// делитель (~40 Б flash).
	pid->maxError = (int16_t)(MAX_INT / ((int32_t)pid->P_Factor + 1));
	pid->maxSumError = MAX_I_TERM / ((int32_t)pid->I_Factor + 1);
}


/* Алгоритм ПИД-регулирования.
 *
 *  Считает выход по уставке, измеренному значению и состоянию петли.
 *
 *  setPoint — желаемое, processValue — измеренное, pid_st — состояние петли.
 */
int16_t pid_Controller(int16_t setPoint, int16_t processValue, struct PID_DATA *pid_st) {
	int16_t error, p_term, d_term;
	int32_t i_term, ret, temp;

	error = setPoint - processValue;

	// P-член с защитой от переполнения ошибки
	if (error > pid_st->maxError) {
		p_term = MAX_INT;
	} else if (error < -pid_st->maxError) {
		p_term = -MAX_INT;
	} else {
		p_term = pid_st->P_Factor * error;
	}

	// I-член с защитой от runaway интегратора
	temp = pid_st->sumError + error;
	if (temp > pid_st->maxSumError) {
		i_term = MAX_I_TERM;
		pid_st->sumError = pid_st->maxSumError;
	} else if (temp < -pid_st->maxSumError) {
		i_term = -MAX_I_TERM;
		pid_st->sumError = -pid_st->maxSumError;
	} else {
		pid_st->sumError = temp;
		i_term = pid_st->I_Factor * pid_st->sumError;
	}

	// D-член (по изменению процесса)
	d_term = pid_st->D_Factor * (pid_st->lastProcessValue - processValue);

	pid_st->lastProcessValue = processValue;

	ret = (p_term + i_term + d_term) / SCALING_FACTOR;
	if (ret > MAX_INT) {
		ret = MAX_INT;
	} else if (ret < -MAX_INT) {
		ret = -MAX_INT;
	}

	return ((int16_t)ret);
}

/* Сброс интегратора.
 *
 *  Обнуляет накопленную сумму ошибок ПИД-регулятора.
 */
void pid_Reset_Integrator(pidData_t *pid_st) {
	pid_st->sumError = 0;
}
