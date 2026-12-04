# KANBAN
Тулчейн: ZakKemble/avr-gcc-build v16.1.0-1 → `C:\code\avr-gcc-16.1.0-x64-windows` (см. Readme.md «Toolchain»).
Спринт 2026-12-04 закрыт (7/7 PASSED) — см. ARCHIVE_KANBAN.md.

## TODO — спринт 2 «simavr-интеграционные тесты» (2026-12-04)
- [x] 8. [ENV][WSL2] Установить WSL2+Ubuntu: elevated `wsl --install -d Ubuntu` (руками пользователя) + reboot. Проверить `wsl -l -v`. — Оркестратор. ГОТОВО: Ubuntu 26.04.1 LTS (WSL2).
- [x] 9. [ENV][WSL2] В Ubuntu: собрать simavr из исходников (buserror/simavr: make → libsimavr.a + headers), smoke-тест `simavr -m atmega8` или линковка теста. — Оркестратор. ГОТОВО: ~/simavr, make install → /usr/local/lib/libsimavr.{a,so}, /usr/local/include/simavr/, ядро atmega8 в `run_avr --list-cores`.
- [ ] 10. [TEST][test/sim/harness.c] (РЕНЬЮ-1: харнесс корректен, 4/5 FAIL из-за бага прошивки — см. задачу 12; ревьюер внёс свои мин. правки харнесса — окно патча после ADC-триггера; осталось: репатч фикстура maxLdV после WDT-ресета, чтобы scenario_overvoltage/PASS был от инжекции, а не стартового трипа) — дорабатывать после задачи 12.
- [ ] 13. [FIX][src/display.c] КРИТИЧЕСКИЙ (найден ревьюером задачи 12): `utoa_fast_div` — условие `while ((value != 0) || i >= SCR_SIZE)` при значении ≥100: i достигает 3 при value==0 → условие вечно истинно → буфер уходит вниз по SRAM, затирает deviceCb/SREG/SP/MCUSR/WDTCR → MCU-рестарт (воспроизведено симуляцией). Фикс: останов после SCR_SIZE цифр (например `while (value != 0 && i < SCR_SIZE)` или счёт с допиской ведущих позиций в SCR_D). Тест: харнесс, уставка ≥100 (после задачи 14-фикстура). coder→reviewer.
- [ ] 14. [TEST][test/sim/harness.c] Репатч фикстура maxLdV=255 после WDT/CRT-ресета (перезалив .data) — чтобы scenario_overvoltage PASS был от инжекции, а не стартового трипа; и покрыть уставку ≥100 после задачи 13. coder→reviewer.
- [ ] 15. [TEST][Makefile] Таргет `sim-test`: сборка харнесса host-gcc в WSL; ЛИНКОВАТЬ ТОЛЬКО против in-tree ~/simavr/simavr/obj-x86_64-linux-gnu/libsimavr.a -lelf (/usr/local — stub без libelf!), запуск, ненулевой exit при FAIL. coder→reviewer.
- [x] 12. [FIX][src/adc.c] КРИТИЧЕСКИЙ (найден харнессом): `while(!adcMutex);` инвертирован — (а) не ждёт завершения преобразования (читает устаревшие AdcValues); (б) гонка: если ISR успел отработать в окне между `adcMutex=1` и проверкой → спин навсегда (adcMutex=0, никто не взводит) → зависание главного цикла → WDT. Доказано симуляцией (PC 0x128, hang за ~1-2M тактов). Фикс: ждать `while(adcMutex);` (пока АЦП занят) с корректным взводом/сбросом семафором, либо флаг «готово» взводит ISR. coder→reviewer (проверка: повторный прогон харнесса — все сценарии зелёные).

## BACKLOG (не блокирует)
- Пороги кнопки энкодера: LONG-порог ≈8 мс — человеческое нажатие почти всегда LONG; требует калибровки по st_millis().
- maxLdI=1024 недостижим (АЦП ≤1023) — ужесточить до 1023 или пересчитать в реальные амперы.
- maxLdV=0 в стартовой конфигурации deviceCb → стартовый овернапр.-трип (интерлок конфигурации).
- TODO-файл репо: пороговый ток в EEPROM, температурные каналы (пелтье, кристалл), настройка ПИД, диапазоны тока.

## IN PROGRESS
(пусто)

## DONE
(пусто)
