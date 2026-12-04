# simavr C-API harness (task 10; build/run is finalized in tasks 9/11)

Окружение: WSL2 Ubuntu 26.04 (Windows-хост). Симулятор — [simavr](https://github.com/buserror/simavr), ядро `atmega8`, headless, запускает настоящий `output/main.elf`.
Установка WSL: elevated `wsl -install -d Ubuntu` + reboot. В Ubuntu: `apt install build-essential git`,
`git clone https://github.com/buserror/simavr && cd simavr/simavr && make && sudo make install` → `libsimavr` в `/usr/local/lib`, headers в `/usr/local/include/simavr`.

Харнесс моделирует нагрузку (ADC0/ADC1 от скважности OCR1A), виртуальный энкодер (PB3/PB4) и кнопку (PB5), дешифрует 7-сегментный индикатор. Сценарии: установка тока (схождение duty), превышение напряжения (ШИМ→0), выход из ошибки кнопкой, живучесть WDT; у каждого лимит циклов — зависание = FAIL.

Windows: `wsl -e bash -lc "cd /mnt/c/code/atmega8_ld_ps && make sim-test"` (см. Makefile, таргет `sim-test` — появится в ближайшем коммите).

Ручная сборка: WSL/Ubuntu, из корня репозитория, с собранным simavr в `$SIMAVR` (`make` даёт `libsimavr.a` + `simavr/sim/*.h`):
`gcc -std=gnu11 -O2 -Wall -Wextra -I"$SIMAVR/simavr/sim" -I"$SIMAVR/simavr/sim/avr" test/sim/harness.c "$SIMAVR/libsimavr.a" -lelf -lm -o test/sim/harness`
Run from the repo root (the default ELF path is `output/main.elf`): `test/sim/harness [custom.elf]`; exit 0 = all scenarios PASS, 1 = FAIL, 2 = init/build problem.
The harness injects the missing startup `maxLdV` configuration (firmware BACKLOG) after reset so the control path is testable; it does not modify `src/`, `include/` or `main.elf`.
If simavr is installed system-wide, use `-lsimavr` and the installed header path instead of the in-tree ones.
