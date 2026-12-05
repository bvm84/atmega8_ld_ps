# simavr C-API harness (task 10; build/run is finalized in tasks 9/11)

Окружение: WSL2 Ubuntu 26.04 (Windows-хост). Симулятор — [simavr](https://github.com/buserror/simavr), ядро `atmega8`, headless, запускает настоящий `output/main.elf`.
Установка WSL: elevated `wsl -install -d Ubuntu` + reboot. В Ubuntu: `apt install build-essential git`,
`git clone https://github.com/buserror/simavr && cd simavr/simavr && make && sudo make install` → `libsimavr` в `/usr/local/lib`, headers в `/usr/local/include/simavr`.

Харнесс моделирует нагрузку (ADC0/ADC1 от скважности OCR1A), виртуальный энкодер (PB3/PB4) и кнопку (PB5), дешифрует 7-сегментный индикатор. **28 сценариев** (полный список — в Readme.md): установка тока, направление/реверс энкодера, дребезг энкодера, софт-старт, 150 мА, переток, WDT, правка лимита напряжения, обрыв ЛД, отказ NTC1, перегрев ЛД, перенапряжение, сброс WDRF/безопасная загрузка (E--, кнопка → re-ramp), UART, CLI, CLI TEC, CLI PID, дефолты EEPROM, EEPROM v3, схождение TEC, возмущение TEC, анти-windup TEC, toggle режима LD↔TEC, переполнение `st_millis`, вентилятор (включение/полка/полный ход/гистерезис), CLI вентилятора (`F`/`H`, миграция v3→v4), шаг энкодера (`E`, миграция v4→v5); у каждого лимит циклов — зависание = FAIL.

Начиная с задачи 16 прошивка стартует с физическими дефолтами (`maxLdI=300` мА, `maxLdV=2500` мВ) и измерениями в мА/мВ (`LD_MA`/`LD_MV`), поэтому стартового трипа нет и SRAM-фикстур больше не применяется: харнесс только читает `deviceCb.deviceState`. Ресеты MCU детектируются по `avr->cycle` (его обнуляет `avr_reset()`) и учитываются как диагностика.

Windows: `wsl -e bash -lc "cd /mnt/c/code/atmega8_ld_ps && make sim-test"` (см. Makefile, таргет `sim-test`).

Ручная сборка: WSL/Ubuntu, из корня репозитория, с собранным simavr в `$SIMAVR` (`make` даёт `libsimavr.a` + `simavr/sim/*.h`):
`gcc -std=gnu11 -O2 -Wall -Wextra -I"$SIMAVR/simavr/sim" -I"$SIMAVR/simavr/sim/avr" test/sim/harness.c "$SIMAVR/libsimavr.a" -lelf -lm -o test/sim/harness`
Run from the repo root (the default ELF path is `output/main.elf`): `test/sim/harness [custom.elf]`; exit 0 = all scenarios PASS, 1 = FAIL, 2 = init/build problem.
The harness does not patch firmware memory: the startup defaults are valid physical limits, so it only reads `deviceCb.deviceState` via the ELF symbol and never modifies `src/`, `include/` or `main.elf`. Firmware clears `MCUCSR.WDRF` at startup (task 20), so a watchdog reset no longer leaves the WDT at its shortest interval.
If simavr is installed system-wide, use `-lsimavr` and the installed header path instead of the in-tree ones.
