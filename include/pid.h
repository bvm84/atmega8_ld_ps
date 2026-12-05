/**
 * @file  pid.h
 * @brief Дискретный ПИД-регулятор: состояние и интерфейс
 *
 * Реализация AVR221 (Atmel), адаптированная под целочисленные коэффициенты
 * из EEPROM. Один экземпляр структуры — одна петля; в прошивке их три
 * (ЛД, TEC, вентилятор).
 */
#ifndef PID_H
#define PID_H

#include "board.h"

#define SCALING_FACTOR 1 /**< Общий делитель выхода; 1 = коэффициенты сразу в единицах duty. */
/** Состояние и настройка одной петли ПИД. */
typedef struct PID_DATA {
	int16_t lastProcessValue; /**< Прошлое значение процесса (для D-члена). */
	int32_t sumError; /**< Накопленная сумма ошибок (интегратор). */
	int16_t P_Factor; /**< Коэффициент P. */
	int16_t I_Factor; /**< Коэффициент I. */
	int16_t D_Factor; /**< Коэффициент D. */
	int16_t maxError; /**< Предел ошибки, защита от переполнения P-члена. */
	int32_t maxSumError; /**< Предел интегратора, защита от runaway. */
} pidData_t;

/* Предельные значения — защита от знаковых переполнений. */
#define MAX_INT INT16_MAX /**< Максимум int16. */
#define MAX_LONG INT32_MAX /**< Максимум int32. */
#define MAX_I_TERM (MAX_LONG / 2) /**< Предел интегрального члена. */

//Логические значения
#define FALSE 0 /**< Ложь. */
#define TRUE 1 /**< Истина. */

/**
 * @brief Инициализировать петлю ПИД
 *
 * Сбрасывает интегратор и прошлое значение, считает пределы maxError и
 * maxSumError под заданные коэффициенты.
 *
 * @param p_factor коэффициент P
 * @param i_factor коэффициент I
 * @param d_factor коэффициент D
 * @param pid состояние петли
 */
void pid_Init(int16_t p_factor, int16_t i_factor, int16_t d_factor, struct PID_DATA *pid);
/**
 * @brief Шаг ПИД-регулятора
 * @param setPoint уставка
 * @param processValue измеренное значение
 * @param pid_st состояние петли
 * @return выход регулятора (клемпится в ±MAX_INT)
 */
int16_t pid_Controller(int16_t setPoint, int16_t processValue, struct PID_DATA *pid_st);
/**
 * @brief Сбросить интегратор
 * @param pid_st состояние петли
 */
void pid_Reset_Integrator(pidData_t *pid_st);

#endif
