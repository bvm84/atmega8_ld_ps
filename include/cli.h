#ifndef __CLI_H__
#define __CLI_H__

/* UART CLI (задача 24): однобуквенные команды ?/R/S/M/N/T; задача 30
 * добавила G/O/K/J и хвост X/H/B в R.
 * Вызывать из главного цикла сразу после UartPollLine() == 1:
 *   if (UartPollLine()) CliPoll();
 * Ответы: OK / ER / справка / CSV-отчёт. Пустая строка — молчание. */
void CliPoll(void);

#endif
