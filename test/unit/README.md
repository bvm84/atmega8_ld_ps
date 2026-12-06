# Юнит-тесты (Tier-1, host-gcc)

Два уровня тестов дополняют друг друга:

- **Tier-1 (этот каталог)** — чистые функции на нативном gcc внутри WSL. Быстро, с покрытием gcov, без симулятора. Прошивка при этом **не меняется**: SHA `main.hex`/`main.bin` байт-в-байт.
- **Tier-2 (`test/sim`)** — настоящий `output/main.elf` на simavr: регистры, прерывания, тайминги, полный автомат.

Переносимая логика (pid/EncPoll/eeprom_cfg/cli) закрывается Tier-1 на 100%; всё, что зависит от железа, — за Tier-2.

## Структура

| Путь | Назначение |
|------|------------|
| `framework.h` / `framework.c` | Мини-каркас: `TestCase`, `TestRun`, `TestSummary` (exit 0 только при непустом наборе без провалов), `CHECK_EQ`/`CHECK_TRUE`/`CHECK_RANGE`, сводка «N tests, M checks». |
| `main.c` | Раннер: прототипы тестов, таблица `g_tests[]`, `main()`. |
| `mock/avr` | Мок avr-libc: `io.h`/`io.c` (регистры — обычные глобалы, только используемые ATmega8), `eeprom.h`/`eeprom.c` (RAM-буфер 1 КБ), `pgmspace.h` (`PROGMEM` — прямой доступ), `interrupt.h` (ISR и `cli/sei` пустые), `sleep.h`/`wdt.h`. |
| `mock/util` | `atomic.h` (ATOMIC-блоки пустые), `delay.h`. |
| `stubs.c` / `stubs.h` | Подмена `main.c`/`adc.c`: `g_deviceCb`, `g_tecTempC`, управляемое `StMillis()` (`StubTimeSet`), счётчики `EditModeToggle()`/`PidApply()`, поля `g_adcZero[]`/`g_adcNoiseP2p[]`. |
| `stub_uart.c` / `stub_uart.h` | Подмена `src/uart.c`: заданная входная строка (`StubUartSetLine`), накопленный вывод (`StubUartOut`), флаг переполнения. |
| `test_*.c` | Тесты по модулям: `test_pid`, `test_encpoll` (+кнопка), `test_eeprom`, `test_cli`, `test_conversions` (board-математика), `test_framework` (мета-тест провала). |
| `tests` | Собранный бинарник (`.gitignore`). |

Мок-заголовки стоят **первыми** в include-пути (`-Itest/unit/mock`), поэтому `<avr/io.h>` в модулях резолвится в мок, а не в avr-gcc.

## Запуск

Из Windows (корень репозитория):

```text
make unit-test
```

Таргет вызывает WSL Ubuntu: `gcc -std=gnu99 --coverage` по `test/unit/*.c`, `test/unit/mock/avr/*.c` и переносимым модулям `src/pid.c`, `src/EncPoll.c`, `src/eeprom_cfg.c`, `src/cli.c`, запускает `test/unit/tests`, затем `gcov` по `test/unit/tests-*.gcda`. Требуется `gcc`, `gcov`, `make` (в Ubuntu: `apt install build-essential`). `src/uart.c` и `src/adc.c` не линкуются (заменены заглушками), `FW_VERSION` передаётся дефайном для CLI-команды `V`.

## Как добавить тест

1. В `test_*.c` напишите `void test_my_case(void)` с проверками `CHECK_EQ(ожидание, факт)`, `CHECK_TRUE(условие)`, `CHECK_RANGE(value, lo, hi)`.
2. Добавьте прототип в `main.c` рядом с остальными.
3. Добавьте строку `{"Модуль: суть", test_my_case}` в таблицу `g_tests[]`.
4. `make unit-test` — в выводе должна появиться ровно одна строка `[PASS] <имя>`; провал печатает `FAIL file:line` и сводка возвращает exit 1.

## Покрытие (gcov, строки)

| Файл | Строк исполнено |
|------|-----------------|
| `src/pid.c` | 36/36 (100 %) |
| `src/EncPoll.c` | 40/40 (100 %) |
| `src/eeprom_cfg.c` | 91/91 (100 %) |
| `src/cli.c` | 205/205 (100 %) |
| `test/unit/framework.c` | 47/47 (100 %) |
| **Итого по всем файлам прогона** | **98.08 % из 1247** |

Остаток «не 100 %» — служебный код прогона: неиспользуемые строки мок-EEPROM (45 %), редкие ветви `stub_uart.c` (76 %) и сеттеров `stubs.c` (94 %); тестовый код `test_*.c` — 100 %.

## Что НЕ покрывается Tier-1 и почему

`adc.c`, `main.c`, `display.c`, `timers.c`, `uart.c` — это регистры, ISR, реальное время, сон и семантика шины. На хосте их не проверить честно: прерывания и тайминги АЦП/ШИМ не воспроизводятся. Эти модули закрыты **30 сценариями** `make sim-test` на настоящем ELF (схождение контуров, интерлоки, WDRF/BORF-загрузка, сон, калибровка нуля, UART/CLI-транспорт).

## Допущения заглушек

- **Время управляемое.** `StMillis()` возвращает значение, заданное `StubTimeSet()`; тесты границ таймаутов/дебаунга сами двигают «часы». Переполнение 32-бит счётчика здесь не моделируется — это Tier-2 (`scenario_millis_wrap`).
- **UART — RAM-буфер.** Входная строка и вывод не проходят через кольцо/UDRE: тест задаёт строку и читает накопленный текст; поведение `src/uart.c` проверяется в simavr.
- **EEPROM — RAM-мок 1 КБ.** Адрес = указатель по модулю размера (в avr-libc адреса — целочисленные константы, отсюда `-Wno-int-to-pointer-cast`); CRC/раскладка/fallback проверяются как в железе, но без времени записи и износа.
- **`PROGMEM` — прямой доступ**, `ATOMIC`-блоки и `cli/sei` пусты: на хосте нет отдельных адресных пространств и прерываний.
