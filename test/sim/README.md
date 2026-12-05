# simavr C-API harness (task 10; build/run is finalized in tasks 9/11)

Окружение: WSL2 Ubuntu 26.04 (Windows-хост). Симулятор — [simavr](https://github.com/buserror/simavr), ядро `atmega8`, headless, запускает настоящий `output/main.elf`.
Установка WSL: elevated `wsl -install -d Ubuntu` + reboot. В Ubuntu: `apt install build-essential git`,
`git clone https://github.com/buserror/simavr && cd simavr/simavr && make && sudo make install` → `libsimavr` в `/usr/local/lib`, headers в `/usr/local/include/simavr`.

Харнесс моделирует нагрузку (ADC0/ADC1 от скважности OCR1A), виртуальный энкодер (PB3/PB4) и кнопку (PB5), дешифрует 7-сегментный индикатор. **30 сценариев** (полный список — в Readme.md): установка тока, направление/реверс энкодера, дребезг энкодера, софт-старт, 150 мА, переток, WDT, правка лимита напряжения, обрыв ЛД, отказ NTC1, перегрев ЛД, перенапряжение, сброс WDRF/безопасная загрузка (E--, кнопка → re-ramp), UART, CLI, CLI TEC, CLI PID, дефолты EEPROM, EEPROM v3, схождение TEC, возмущение TEC, анти-windup TEC, toggle режима LD↔TEC, переполнение `StMillis`, вентилятор (включение/полка/полный ход/гистерезис), CLI вентилятора (`F`/`H`, миграция v3→v4), шаг энкодера (`E`, миграция v4→v5), сон главного цикла, boot-калибровка нуля АЦП (`Z`: +8 counts вычтены, +200 → кламп/`!`); у каждого лимит циклов — зависание = FAIL.

`scenario_sleep` (задача 46) проверяет событийный суперцикл по шести пунктам:
(a) ядро действительно входит в SLEEP между событиями — simavr sleep-hook (`g_sleepEntries` растёт);
(b) `StMillis` продолжает идти ~1 кГц под сном (Timer0 будит ядро, допуск ±5 %);
(c) контур ЛД сходится на новой уставке (`S40` → duty), т.е. ADC/Timer0 пробуждения доставляют пакеты;
(d) энкодер публикует точные детенты вперёд/назад, хотя сэмплируется только на тике (agree N = 2 не сломан);
(e) CLI `R` отвечает после RX-пробуждения (ring/ISR не залипли, дисплей тикает);
(f) нет ресетов и `MCUCR.WDRF = 0` — WDT кормится на каждом пробуждении.

`scenario_adc_zero` (задача 53) проверяет boot-калибровку нуля в трёх пунктах:
(a) с самого старта в модель ADC0 инжектируется **+8 counts**; после 10 батчей (8 уходят в калибровку, 9-й — первая публикация) `Z` даёт `zeroI ≈ 8` и **без** `!` — смещение измерено и принято;
(b) на `S60` равновесие P-петли остаётся прежним (`D ≈ 67`, как без offset), `R` показывает **истинный модельный ток** (без +8), а `B24` (NTC1) не сдвинулся — значит offset реально вычитается из ADC0, а не маскируется, и абсолютный канал температуры не тронут;
(c) инжекция **+200 counts** (вне `ADC_ZERO_LIMIT = 63`): `Z` печатает `zeroI = 0` и `!`, NTC1 по-прежнему `B24` — кламп и флаг работают, калибровка NTC1 не задела.
Фальсификация: если убрать вычитание offset, `C` уезжает на +8 и пункты (a)/(b) падают; если калибровать NTC1 — падает `B24`.

Начиная с задачи 16 прошивка стартует с физическими дефолтами (`maxLdI=300` мА, `maxLdV=2500` мВ) и измерениями в мА/мВ (`LD_MA`/`LD_MV`), поэтому стартового трипа нет и SRAM-фикстур больше не применяется: харнесс только читает `g_deviceCb.deviceState`. Ресеты MCU детектируются по `avr->cycle` (его обнуляет `avr_reset()`) и учитываются как диагностика.

Windows: `wsl -e bash -lc "cd /mnt/c/code/atmega8_ld_ps && make sim-test"` (см. Makefile, таргет `sim-test`).

Ручная сборка: WSL/Ubuntu, из корня репозитория, с собранным simavr в `$SIMAVR` (`make` даёт `libsimavr.a` + `simavr/sim/*.h`):
`gcc -std=gnu11 -O2 -Wall -Wextra -I"$SIMAVR/simavr/sim" -I"$SIMAVR/simavr/sim/avr" test/sim/harness.c "$SIMAVR/libsimavr.a" -lelf -lm -o test/sim/harness`
Run from the repo root (the default ELF path is `output/main.elf`): `test/sim/harness [custom.elf]`; exit 0 = all scenarios PASS, 1 = FAIL, 2 = init/build problem.
The harness does not patch firmware memory: the startup defaults are valid physical limits, so it only reads `g_deviceCb.deviceState` via the ELF symbol and never modifies `src/`, `include/` or `main.elf`. Firmware clears `MCUCSR.WDRF` at startup (task 20), so a watchdog reset no longer leaves the WDT at its shortest interval.
If simavr is installed system-wide, use `-lsimavr` and the installed header path instead of the in-tree ones.
