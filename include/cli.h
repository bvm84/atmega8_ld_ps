/**
 * @file  cli.h
 * @brief UART CLI: однобуквенные команды и CSV-отчёт
 */
#ifndef __CLI_H__
#define __CLI_H__

/**
 * @brief Разобрать готовую строку и выполнить команду
 *
 * Вызывать из главного цикла сразу после UartPollLine() == 1:
 *   if (UartPollLine()) CliPoll();
 * Ответы: OK / ER / справка / CSV-отчёт / отчёт Z о калибровке нуля АЦП.
 * Пустая строка — молчание. Полный список команд — в файле cli.c.
 */
void CliPoll(void);

#endif
