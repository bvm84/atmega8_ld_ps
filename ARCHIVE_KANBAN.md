# ARCHIVE_KANBAN

## Спринт 11 «юнит-тесты» (2026-12-06 — закрыт)
Дизайн: Tier-1 хостовые тесты (нативный gcc WSL) + мок-слой AVR (регистры=глобалы, EEPROM=RAM-буфер, pgm=прямой доступ, ATOMIC=пустой) — прошивка **не менялась**, SHA-контроль. Tier-2 (simavr) остаётся за adc/main/display/timers/uart: регистры, ISR, время.
Пайплайн: coder→reviewer, 3/3 PASSED.
- [x] 55. [TEST-INFRA] `test/unit/`: мини-фреймворк (CHECK_EQ/TRUE/RANGE, PASS/FAIL, exit-код), моки avr/io|eeprom|pgmspace|util/atomic (только используемые регистры м8), таргет `make unit-test` (gcc --coverage + gcov по glob), дым-тест board-математики. SHA байт-идентичен.
- [x] 56. [TEST] Тесты по модулям: pid (P/I/D, анти-windup, насыщение, reset), EncPoll+кнопка (16 переходов Gray, реверс, дребезг, клампы), eeprom_cfg (CRC-8 эталон, fallback v1–v5, клампы, roundtrip, раскладка), cli (все команды OK/ER, границы, AsciiToU16, R/Z), конверсии TEC_C/LD_MV. 47 тестов/340 проверок PASS; 100% строк pid/EncPoll/eeprom_cfg/cli.
- [x] 57. [ФИНАЛ] `test/unit/README.md` (Tier-1 vs Tier-2, структура, запуск, как добавить тест, таблица покрытия, допущения заглушек), Readme таргет unit-test, Makefile-обоснование `-Wno-int-to-pointer-cast`, .gitignore `*.gcov`; валидация.
- Итог спринта: **47/340 PASS**, покрытие gcov **98.08 %** (1247 строк; portable-модули 100 %), `make -B all` 0/0, lint 0, doc 0, sim-test **30/30 ×2**. SHA прошивки без изменений: `79DDFC5C…361B` / `2DEC8F67…1735`. `.text 7260 / .data 18 / .bss 307` → **flash 7278/8192 (88.8 %)**, **RAM 325 Б (31.7 %)**.

## Спринт 10 «калибровка нуля АЦП» (2026-12-06 — закрыт)
Дизайн (пользователь): boot auto-zero только каналов с гарантированным физическим нулём — ADC0 (ток ЛД) и ADC1 (напряжение ЛД, ШИМ выключен на старте). NTC1 не калибруется (абсолютная шкала, термистор всегда в делителе), ADC3 мёртв (PC3 = вентилятор). Хранение — RAM per-boot: offset плывёт с температурой, EEPROM не изнашивается. Допущение — ЛД подключён, при PWM=0 ток строго 0; при обрыве `V_MON` не ноль — задокументировано как ограничение (auto-zero не заменяет Eop).
Пайплайн: coder→reviewer, 2/2 PASSED.
- [x] 53. [FEAT] adc.c: 8 калибровочных батчей (32 прохода × 4 канала ≈0.85 с), накопление средних/min-max только ADC0/ADC1 в AdcPoll (ISR не утяжелён); ШИМ ЛД в 0 до `g_adcZeroValid`, первая публикация — 9-й батч; вычитание offset только в adcLdI/adcLdV (кламп ≥0), NTC1/ADC3 сырые; `ADC_ZERO_LIMIT=63` → zero=0 + `g_adcZeroSuspicious`; CLI `Z` → `Z<zeroI> <zeroV> P<p2pI> <p2pV>[ !]`; scenario_adc_zero (инжекция +8 → zero≈8, равновесие P-петли и `C` честные, NTC `B24` не тронут; +200 → zero=0 и `!`; фальсификация без вычитания падает).
- [x] 54. [ФИНАЛ] HARDWARE раздел «Калибровка нуля АЦП» (механика/допущение/ограничения/кламп/флаг/CLI), Readme Z-команда и 30 сценариев, test/sim/README (30 + описание adc_zero); валидация.
- Итог спринта: **30/30 ×3** (exit 0, 0 ресетов MCU), `make -B all` — **0 ошибок / 0 предупреждений**, lint 0, doc 0. `.text = 7260`, `.data = 18`, `.bss = 307` → **flash 7278/8192 (88.8%)**, **RAM 325 Б (31.7%)**. Веха: flash впервые >88 % (рост +512 Б к спринту 9); свободно 914 Б flash.

## Спринт 9 «единообразие кода» (2026-12-06 — закрыт)
Инвариант спринта: НИ один бит прошивки не изменён — SHA256 hex/bin байт-в-байт через все 5 задач (A8AC9DA4…/CB484F31…). Инцидент: падение coder_agent «Model unavailable» — в opencode.jsonc кодер был привязан к удалённому провайдером `-free`-тиру; фикс — ID на активную `deepseek-v4.1-flash` (+ промпт кодера переписан с чужого Svelte-шаблона на C/AVR); конфиг применится при перезапуске OpenCode.
Пайплайн: coder→reviewer, 5/5 PASSED (ревью 50/51 прошло одним прогоном с общим SHA-контролем).
- [x] 48. [TOOLING] cppcheck 2.19 (чистый базлайн, avr-заголовки подключены, санити-тест ловит реальные баги; suppression: pgmspace.h named-register asm, missingIncludeSystem — обоснованы) + .clang-format под фактический стиль + таргеты make lint/format.
- [x] 49. [STYLE] clang-format по 15 файлам (+341/−332, вклад cli.c 272); SHA байт-идентичен; идемпотентность Werror-чистая; .git-blame-ignore-revs (9421b5b).
- [x] 50. [DOXYGEN] Единые рус. докси-комментарии: @file/@brief у всех 18 файлов, 121 блок + 266 inline; шум удалён (Task-N/harness/BACKLOG-ссылки, мёртвый ADC_init 20-летний блок, EncPoll-призраки 2013 года); Doxyfile (0 warnings, EXTRACT_PRIVATE/STATIC, WARN_NO_PARAMDOC), make doc. SHA байт-идентичен.
- [x] 51. [NAMING] Идентификаторы к TODO-стилю: публичные ModulePascalCase (AdcPoll/EncoderScan/StMillis/TecControl), приватные PascalCase, данные g_camelCase (g_deviceCb/g_encoderValue/g_pidTec), const ALL_CAPS (DIGITS/SEG_A/DIGIT_0/CHAR_E_LOWER), типы ModulePascalCase (AdcCb/DeviceCb); AVR221 pid_* не тронуты; харнесс-символы синхронно; .git-blame-ignore-revs (99f7822). SHA байт-идентичен.
- [x] 52. [ФИНАЛ] Readme «Разработка» (таргеты lint/format/doc/sim-test, стиль из TODO, докси-конвенции); валидация 0/0, lint 0, doc 0, sim-test 29/29 ×3.
- Итог спринта: код единообразен (формат/докси/имена), линтер в конвейере (make lint), SHA-инвариант доказан; flash 6766/8192 (82.6%), RAM 304 Б — без изменений.

## Спринт 8 «сон для чистоты измерения» (2026-12-06 — закрыт)
Мотивация: подавление цифрового шума главного цикла при конверсиях шунта (прецизионный измеритель тока); НЕ потребление (MCU <0.1% системы).
Пайплайн: coder→reviewer, 2/2 PASSED (задача 46 — с моей (оркестратора) диагностикой застревания: кодер правил файлы между моими контрольными прогонами, я ловил промежуточные состояния — фактический фикс был готов раньше, чем выглядело).
- [x] 46. [sleep] SLEEP_MODE_ADC (SM=01): событийный суперцикл (cli → work_pending → sleep_enable/sei/sleep_cpu); пробуждения ADC-ISR (~1.2 кГц, цепочка непрерывна — даже при Etn), Timer0 1 кГц, RX; WDT на каждом пробуждении; энкодер — опрос 1/тик в конце тела (фаза не залочена — анти-алиасинг дребезга, agree N=2 валиден); побочно: NTC-конверсия в ветке adc_poll (семантика идентична, 32-бит деление не жгло тик); scenario_sleep (сон исполнен, st_millis ~1 кГц, энкодер точен, R при RX-пробуждении).
- [x] 47. [финал] HARDWARE «Сон» + README «Главный цикл и сон» (SE-фраза исправлена, ADC-математика точна: /128 → 15.625 кГц → 832 мкс/конверсия); 29 сценариев.
- Итог спринта: flash 6766/8192 (82.6%) (+80 ровно в бюджет), RAM 304 Б; 29/29 ×5 детерминированно; 0 ошибок/0 предупреждений.

## Спринт 7 «вентилятор + хвосты бэклога» (2026-12-06 — закрыт)
Решение (пользователь): NTC2 убран; PC3 → транзистор вентилятора; третий PID + ШИМ.
Пайплайн: coder→reviewer, 5/5 PASSED.
- [x] 41. [fan] PC3 (бывш. NTC2) → программный ШИМ 31 Гц (Timer0-ISR, 32 фазы, RMW-маска), третий PID (P8/I1/D0 @10 Гц) на NTC1, уставка 30°C комплементарно TEC 25; полка 35% (стикция), гистерезис off ≤28; EEPROM v4 (0xA8: fanSetpoint/fanMinDuty), CLI F/H; три контура одновременно доказано; Etn → fan=0.
- [x] 42. [EncPoll] per-pin agree-фильтр N=2 (~1.1 мс): ест одно-сэмпловый дребезг, +1.1 мс латентности фронта, предел ~100 детентов/с; дребезг-сценарий с фальсификацией (фильтр выкл → FAIL).
- [x] 43. [косметика] cliOut 56→64 Б; g_fullDisplayFrames — честный счёт полных кадров (фаза 2→0); ассерты не ослаблены.
- [x] 44. [шаг тока] Клик LD = ±encStepMa (1..10, CLI E, EEPROM v5 0xA9 encStepMa@26); уставка/CLI S расширены до 999 мА (источники синхронизированы); бут/выход из TEC — без ложных шагов.
- [x] 45. [финал] Доки: PC3=Fan (аппаратное изменение!), раздел «Вентилятор», agree-фильтр-свойства, CLI F/H/E, DDRC=0xF8; валидация 28/28 ×5.
- Итог спринта: **flash 6686/8192 (81.6%), RAM 303 Б**; 28 сценариев (список — в ревью задачи 45); 0 ошибок/0 предупреждений.

## Спринт 6 «безопасность, экономия, настройка на стенде» (2026-12-06 — закрыт)
Пайплайн: coder→reviewer, 9/9 PASSED (задача 39: уровень-декодер терял 100% валидных кликов — заменён на 16-состояний Gray-таблицу + quarter-аккумулятор, −48 Б).
- [x] 32. [SAFETY] BOD 2.7 В: `lfuse 0x82` (BODLEVEL=1, BODEN=0) в Makefile flash + декод в HARDWARE.md; 0xC2/0xE2 помечены как BOD-off.
- [x] 33. [SAFETY] Аномальный ресет (WDRF/BORF): `E--`, ЛД выкл, TEC жив; кнопка → CONTROL с re-ramp; PORF — обычный путь; scenario_abnormal_boot.
- [x] 34. [SAFETY] Аудит `st_millis` wrap: все таймауты/дебаунги разностные; scenario_millis_wrap (перемотка к переполнению через ELF-символ).
- [x] 35. [FLASH] Унификация форматтеров + `--relax` + удаление MCUCR SE: −48 Б.
- [x] 36. [FEAT] PID в CLI + EEPROM v3 (magic 0xA7, 21 Б): A/B/C = ЛД P/I/D, U/W/Y = TEC P/I/D (0..99), CfgSave+PidApply; дефолты 2/0/0 и 8/2/0; scenario_cli_pid/eeprom_v3.
- [x] 37. [FEAT] `V` — версия из `FW_VERSION` (1.6), strict empty-arg.
- [x] 38. [TEST] TEC disturbance rejection: ступень 60→150→60 мА, recovery 1040 мс, tail p2p 0.03 °C.
- [x] 39. [TEST+FIX] Энкодер: 16-состояний Gray-декодер, quarter-аккумулятор, ungated edge-детектор; направление/реверс/частичная фаза PASS; предел 125 детентов/с (2 мс/фаза).
- [x] 40. [ФИНАЛ] Readme/HARDWARE/`test/sim/README.md` синхронизированы (CLI A/B/C/U/W/Y/V, EEPROM v3, энкодер, 24 сценария, предупреждение P≥3); финальная сборка и 3× прогон.
- Итог проекта: **24/24 сценария PASS ×3 (exit 0)**, 0 ресетов MCU; `make -B all` — **0 ошибок / 0 предупреждений**; `.text = 6154`, `.data = 12`, `.bss = 255` → **flash 6166/8192 (75.3%), RAM 267 Б (26%)**.

## Спринт 5 «TEC-контур пелтье» (2026-12-05/06 — закрыт)
Пайплайн: coder→reviewer, 5/5 PASSED (задача 28 — после REJECTED: инверсия битов TCCR1A убила аппаратный ШИМ ЛД (PB1 намертво 0, доказано сэмплами пина) — починено + добавлены пин-уровневые PWM-проверки харнесса, теперь регресс ловится автоматически).
- [x] 27. [NTC] TEC_C=(cnt−262)/10 (512→25°C), диапазон валидности 100..900; интерлоки Etn (отказ датчика, гейт первого ADC-батча) и Eot (перегрев ЛД); глифы Etn/Eot; порядок OC→OPEN→OV→EOT→ETN.
- [x] 28. [TEC PID] Второй PID (10 Гц, P8/I2/D0, integral separation ±1°C, анти-windup, сброс по фронту датчика) → OC1B (контур всегда активен, жив при ошибках ЛД; «выкл»=снятие COM1B без спайков); модель пелтье 1-го порядка в харнессе; сходимость 35→25°C.
- [x] 29. [modes+EEPROM v2] magic 0xA6, 14Б: +tecSetpoint@7/tecMaxDuty@9/tecMaxTemp@11 (клампы 5..60/1..255/30..80), v1→дефолты; toggle LONG-кнопкой/CLI O, dp=индикатор TEC, TEC-slew 2°C/с, энкодер-дельта; LD-уставка не прыгает при возврате.
- [x] 30. [CLI ext] G<5..60> (EEPROM сразу), K<1..255>/J<30..80>, O; R-хвост X<set>H<duty>B<temp> (B знаковая, минус end-to-end); асимметрия live-энкодер vs G-сохранение задокументирована.
- [x] 31. [финал] Readme/HARDWARE синхронизированы (TEC «реализовано», полная справка CLI, 19 сценариев); make clean+B: 0/0.
- Итог проекта: **19/19 сценариев PASS** (setpoint_converges/ramp/high, overcurrent, wdt_alive, button_setmax, ld_open, tec_sensor_fault, ld_overtemp, overvoltage, wdrf_clear, uart_transport, cli_commands, cli_tec, eeprom_defaults, eeprom_v2, tec_converges, tec_antireset, mode_toggle); **flash 5924/8192 (72%), RAM 264Б**; 0 ошибок/0 предупреждений.

## Спринт 4 «UART CLI + пин-ремап» (2026-12-05 — закрыт)
Решение по пинам (пользователь): ERROR_IN не нужен → PB2/OC1B под ШИМ пелтье; PC4/PC5 свободны → туда переброшены 2 сегмента (e/d), PD0/PD1 → UART. Дисплей+энкодер+UART одновременно.
Пайплайн: coder→reviewer, 6/6 PASSED (задача 26 — после REJECTED: 3 фактические ошибки доков, исправлены).
- [x] 21. [remap+backlog] seg_isr: bits0-1→PC4/PC5, bits2-7→PORTD (DDRD=0xFC); ghosting-маска катодов c сохранением pull-up PB3-5; гашение ведущих нулей (BLANK); харнесс-декодер двухпортовый.
- [x] 22. [FIX+TEC] Пустой ISR TIMER1_COMPA удалён (~25% CPU); PB2/OC1B закреплён за ШИМ пелтье (duty 0); Makefile честные файл-цели (no relink).
- [x] 23. [UART] Транспорт: 9600 8N1 (UBRR=12), RXC-ISR + кольцо 32Б, сборщик строк с latch переполнения, TX-поллинг; сценарий transport; .text +188.
- [x] 24. [CLI] Команды ?/R/S/M/N/T (PROGMEM, свой форматтер mul/shift, без printf): S→рампа, M/N/T→клампы+CfgSave; encValueApplied (encoder/CLI last-writer-wins); scenario_cli_commands (roundtrip EEPROM, мусор-устойчивость); .text 4694 (57%).
- [x] 25. [TEST] — покрыто задачей 24 (CLI-сценарии + пробы ревьюера: спам 12×, CRLF, S-в-ошибке).
- [x] 26. [DOC] HARDWARE.md: полная карта сигналов (PD0/PD1=UART, PC4/PC5=сегменты e/d, PB2=OC1B TEC, PB0=dp/резерв направления TEC), единицы, фьюзы, TEC-дизайн спринта 5, переделка 2 проводов; Readme: раздел UART CLI (9600, команды, пример сессии, NOTE). Ревью-2: Timer1 clk/1, WDTON-декод, модельно-точный пример сессии, noise-canceller.
- Итог: `make sim-test` = 12/12; UART CLI полностью управляет устройством; флэш 4706/8192 (57%), запас под TEC-спринт.

## Спринт 3 «надёжность и функционал» (2026-12-05 — закрыт)
Пайплайн: coder_agent → reviewer_agent, по одной задаче. 5/5 PASSED (задача 17 — после одного REJECTED: кламп apply_set_max по единицам + декодер харнесса под ISR-мультиплексор).
- [x] 16. [FEAT][units] Физические единицы: 1 отсчёт=1 мА (калибровка в board.h), мВ=cnt·5/2; дефолты maxLdI=300 мА / maxLdV=2500 мВ (реальные интерлоки); фикстур харнесса удалён, трипы честные. Закрыл BACKLOG: maxLdV=0, maxLdI=1024, SET_MAX_CURENT.
- [x] 17. [FEAT][arch] Неблокирующая архитектура: индикатор — мультиплекс из Timer0-ISR (clk/8, ~1 кГц, кадр 3 мс, двойная буферизация SCR_D); АЦП — фоновая цепочка в ISR (32×4, adcReady-семафор); кнопка — неблокирующая, 20 мс/500 мс; SET_MAX_* неблокирующие, timeout 10 с; энкодер 100 Гц; ревью-2: клампы мА≤1023/мВ≤3000, декодер харнесса через avr_register_io_write(0x32).
- [x] 18. [FEAT][EEPROM] Конфиг 8 байт @0 (magic 0xA5 | maxLdI | maxLdV | threshold | CRC-8/MAXIM): CfgLoad с дефолтами при порче, кламп даже валидного мусора; CfgSave на выходе из редакторов; scenario_eeprom_defaults (defaults/valid/oversized).
- [x] 19. [FEAT][ramp] Софт-старт: рампа 250 мА/с (1 мА/4 мс), ПИД и индикация на rampedSetLdI; scenario_setpoint_ramp (82 промежуточных сэмпла, peak +5, 336 мс).
- [x] 20. [FEAT][interlock] LD_OPEN (V≥2400 мВ при I<20 мА → Eop), мнемоники Eoc/Evo/Eop на индикаторе (глифы из leds7.h), re-ramp при выходе из ВСЕХ ошибок (enter_control_from_fault), WDRF-гигиена (boot-loop устранён); сценарии ld_open, wdrf_clear.
- Итог: `make sim-test` = 10/10 (конвергенции 25/80/150, рампа, трипы 300 мА/2500 мВ, обрыв, кнопки/SET_MAX, WDT, EEPROM).

## Спринт 2 «simavr-интеграционные тесты» (2026-12-04/05 — закрыт)
Пайплайн: coder_agent → reviewer_agent; ENV-задачи — Оркестратор. 8/8 PASSED (задача 10 — ренью после нахождения бага 12; харнесс-правки ревьюера + фальсификация фикстура).
- [x] 8. [ENV][WSL2] Ubuntu 26.04.1 LTS установлена (`wsl --install -d Ubuntu`, elevation+reboot пользователем).
- [x] 9. [ENV] simavr собран из исходников buserror/simavr (~/simavr; in-tree libsimavr.a с libelf после пересборки с pkg-config/libelf-dev; /usr/local — stub, для линковки не использовать).
- [x] 10. [TEST][test/sim/harness.c] Харнесс на libsimavr C API: atmega8@2МГц, output/main.elf, ADC-модель ch0=duty·мВ/ch1=duty/4 мВ (vref 2.56В), энкодер/кнопка IRQ, дешифровка 7-seg, OCR1A по data[0x4A], лимиты циклов. Ренью: репатч maxLdV=255 после ресета (детект по avr->cycle, ожидание ADC-триггера).
- [x] 12. [FIX][src/adc.c] КРИТИЧЕСКИЙ (найден харнессом): инвертированный `while(!adcMutex);` → deadlock-гонка → WDT (PC 0x128). Фикс: взвод до старта ADSC + `while(adcMutex);`. Все 5 сценариев стали зелёными.
- [x] 13. [FIX][src/display.c] КРИТИЧЕСКИЙ (найден ревьюером): `utoa_fast_div` — бесконечный цикл при value≥100 → прогулка по SRAM → рестарт MCU. Фикс: `while (i < SCR_SIZE)` — ровно 3 цифры, ведущие нули. Стресс 12M тактов: 0 ресетов.
- [x] 14. [TEST] Репатч фикстура после ресета + scenario_high_setpoint (150 → OCR1A≈167): фальсификация без фикстура → 0/6 (ложный PASS невозможен).
- [x] 15. [TEST][Makefile] `make sim-test`: сборка прошивки → host-gcc харнесс в WSL → 6/6 PASS, exit 0; проброс FAIL-кодов подтверждён (Error 3/1).
- Итог: `make sim-test` = 6/6 (setpoint 25→28, 80→90, 150→166; спайк без ложного трипа; WDT жив 4с; кнопка/OV; инжекция OV → ШИМ=0).

## Спринт 1 (2026-12-04 — закрыт)

PRD: запрос пользователя 2026-12-04 + Readme.md/TODO. Тулчейн: ZakKemble/avr-gcc-build v16.1.0-1 → `C:\code\avr-gcc-16.1.0-x64-windows`
Пайплайн: coder_agent → reviewer_agent, по одной задаче. 7/7 PASSED (задача 3 — после одного REJECTED: clamp PID).

## Закрытые задачи
- [x] 1. [DOC][Readme.md] Раздел «Toolchain»: источник https://github.com/ZakKemble/avr-gcc-build/releases/, релиз v16.1.0-1 (avr-gcc 16.1.0, binutils 2.46.1, avr-libc 2.3.2, avrdude 8.2, make 4.2.1), путь `C:\code\avr-gcc-16.1.0-x64-windows`; avr-gcc 11.1.0 помечен устаревшим.
- [x] 2. [BUILD][Makefile] Тулчейн → 16.1.0 (CC/SIZE/OBJCOPY/OBJDUMP/DUDE → bin/), `-lm` перенесён из CFLAGS в линковку. Попутно (блокеры компиляции): `;` в прототипе encpoll.h, тип `adcMutex`.
- [x] 3. [FIX][src/main.c] (а) `pid_reg_st` → статический `struct PID_DATA pidData`; (б) `currentLdV = adcLdV`; (в) сравнение с `maxLdV`; (г) реализованы `pwm_output(uint8_t)` (OCR1A) и `display()` (через display_out), устранены `PWM_output`/`pwm_value`; (д) `seg_dyn()` без аргумента; (е) удалена мёртвая `curent_voltage_calc()` с extern-ами. Ревью-итерация 2: сатурация выхода PID 0..255 перед кастом в uint8_t (REJECTED был за инверсию ОС при отрицательном выходе).
- [x] 4. [FIX][src/adc.c] ISR ADC_vect: чтение ADCW до переключения ADMUX на следующий канал (сдвиг каналов на 1 устранён), убраны заземление входа и free-running-перезапуск ADSC.
- [x] 5. [FIX][src/EncPoll.c] `encoder_button()`: сброс `val=0` при отпускании (залипание BUTTON_LONG_PRESS устранено), счётный антидребезг сохранён.
- [x] 5.1. [FIX][src/adc.c] ADLAR=1 → 0 (ADMUX=0b11000000): ADCW теперь честный 0–1023 вместо raw<<6 (рассинхрон с уставкой энкодера 1–254 устранён). Найдено ревьюером задачи 4.
- [x] 6. [FIX][include/display.h] Убран дубль `#define CC2_CC3_MASK` с битым комментарием.
- [x] 7. [BUILD] `clean` → PowerShell Remove-Item (Windows-совместимо), order-only `| $(OBJ_DIR)` + авто-создание папки, удалены мёртвые `lcd_switch()`/`encButton`. Итог: `make clean` + `make all` → 0 ошибок, 0 предупреждений; main.hex 5802 B, main.bin 2056 B (~2 КБ из 8 КБ флэша).
