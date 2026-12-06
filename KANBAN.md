# KANBAN
Тулчейн: ZakKemble/avr-gcc-build v16.1.0-1 → `C:\code\avr-gcc-16.1.0-x64-windows` (см. Readme.md «Toolchain»).
Симулятор: simavr (WSL2 Ubuntu), таргет `make sim-test` — 30/30 сценариев.
Юнит-тесты: Tier-1 host-gcc (WSL), таргет `make unit-test` — 47 тестов/340 проверок, 100% покрытие строк portable-модулей (pid/EncPoll/eeprom_cfg/cli), gcov 98.08%.
Спринты 1–11 закрыты (7/7, 8/8, 5/5, 6/6, 5/5, 9/9, 5/5, 2/2, 5/5, 2/2, 3/3) — см. ARCHIVE_KANBAN.md.
Флэш 7278/8192 (88.8%), RAM 325 Б (31.7%). Версия FW 1.6 (Makefile FW_VERSION).
Единообразие: clang-format + cppcheck (make lint/format) + Doxygen (make doc), стиль имён из TODO.

## TODO — спринт 6 «безопасность, экономия, настройка на стенде» (2026-12-06)
- [x] 32. [SAFETY] BOD 2.7В (lfuse 0xC2→0xE2 в Makefile flash + HARDWARE.md декод); сверка фьюза в CI-прогоне невозможна — зафиксировать комментарием и докой. coder→reviewer.
- [x] 33. [SAFETY] Безопасная загрузка после аномального ресета: MCUSR WDRF/BORF → старт в состояние подтверждения (дисплей «E--», ШИМ ЛД выкл), кнопка → CONTROL c re-ramp. Обновить scenario_wdrf_clear + новый scenario_abnormal_boot. coder→reviewer.
- [x] 34. [SAFETY] Аудит wrap st_millis (uint32 @1 кГц → 24.8 сут): все таймауты/дебаунги — разностные (now-before); сценарий: перемотка счётчика к переполнению через ELF-символ + проверка живости таймаутов. coder→reviewer.
- [x] 35. [FLASH] Экономия: унификация числовых форматтеров (один mul/shift вместо divmodu10+U16ToAscii); линкер -Wl,--relax; убрать мёртвую запись MCUCR SE. Цель: −150-250 Б, sim-test 19/19 зелёный. coder→reviewer.
- [x] 36. [FEAT] PID-коэффициенты в CLI + EEPROM v3 (magic 0xA7): поля для обеих петель (LD: 2/0/0; TEC: 8/2/0 дефолты), команды настройки, клампы; настройка ПИД на железе без перепрошивки (TODO-пункт). coder→reviewer.
- [x] 37. [FEAT] Команда `V` — версия прошивки (PROGMEM-строка, MAJOR.MINOR из Makefile-дефайна). coder→reviewer.
- [x] 38. [TEST] TEC disturbance rejection: ступень тепловой нагрузки (изменение нагрева ЛД) при удержании температуры → восстановление без незатухающих колебаний. coder→reviewer.
- [x] 39. [TEST] Реверс энкодера на скорости: клики вперёд/назад подряд → нет накопления ошибки; если уровень-декодер теряет шаги — обосновать/исправить (4-битная таблица с историей). coder→reviewer.
- [x] 40. [ФИНАЛ] Полная валидация (24/24 ×3), Readme/HARDWARE синхрон, цифры flash/RAM в архив, коммит. coder→reviewer.

## TODO — спринт 7 «вентилятор + хвосты бэклога» (2026-12-06)
- [x] 41. [FEAT][fan] PC3 (бывш. NTC2) → программный ШИМ вентилятора (Timer0 1 кГц / 32 шага ≈ 31 Гц); третий PID (P=8/32шаг/°C, I=1, D=0, 10 Гц) на NTC1 с уставкой fanSetpoint=30 (комплементарно TEC 25); полка старта 35% (стикция), гистерезис −1.5°C, выкл при T<28.5; EEPROM v4 (0xA8: +fanSetpoint@21, +fanMinDuty@23), CLI F<20..60>/H<20..80>; харнесс-сценарии. coder→reviewer.
- [x] 42. [FIX][EncPoll] Per-pin фильтр 1–2 мс для шумных контактов (NOTE задачи 39) + сценарий дребезг-стресса. coder→reviewer.
- [x] 43. [COSMETIC] cliOut 56→64 Б (RAM есть); g_displayFrames переименовать/гейтить (семантика «кадров»). coder→reviewer.
- [x] 44. [FEAT] Шаг тока энкодера (TODO «диапазоны»): E<1..10> мА/клик в конфиг (EEPROM v4: +encStep@24), уставка/кламп до 1023 мА, дисплей 3 цифры; сценарий. coder→reviewer.
- [x] 45. [ФИНАЛ] Валидация (26+ сценариев), Readme/HARDWARE: карта PC3=Fan PWM (бывш. NTC2), раздел «Вентилятор», CLI-таблица F/H/E, финальные цифры. coder→reviewer.

## TODO — спринт 8 «сон для чистоты измерения» (2026-12-06)
Контекст: мотивация — НЕ потребление (MCU <0.1% системы), а подавление цифрового шума во время преобразований АЦП (прецизионный шунт-измеритель). Архитектура готова: всё критичное в ISR.
- [x] 46. [FEAT][sleep] Главный цикл → событийный: sleep (ADC Noise Reduction через avr/sleep.h) между событиями; пробуждения: ADC-ISR (каждое преобразование, цепочка непрерывная — сон всегда корректно завершается), Timer0 (тик 1 кГц), RX-ISR. Классическая защита от гонки cli/sei/sleep_cpu (avrlibc-паттерн: cli; if (!events_pending) { sleep_enable; sei; sleep_cpu; sleep_disable } else sei). WDT кормится при каждом пробуждении (ADC-ISR ~4.6 кГц — запас огромный). Энкодер опрашивается на каждом пробуждении (≥4 кГц — лучше текущих 893 Гц). Харнесс: scenario_sleep (луп жив, тики 1 кГц идут, энкодер/CLI при «спящем» цикле работают, WDRF=0, сходимости целы) + все 28 зелёные. coder→reviewer.
- [x] 47. [ФИНАЛ] Валидация 29/29, Readme/HARDWARE раздел «Сон» (метод-паттерн, пробуждения, анти-гонка, шум-мотивация), цифры. coder→reviewer.

## TODO — спринт 9 «единообразие кода» (2026-12-06)
- [x] 48. [TOOLING] cppcheck + clang-format (WSL): .clang-format под фактический стиль; Makefile таргеты lint/format; чистый базлайн (suppression с обоснованием). coder→reviewer.
- [x] 49. [STYLE] clang-format -i по src/include; .text байт-идентичен; .git-blame-ignore-revs. coder→reviewer.
- [x] 50. [DOXYGEN] Единые Doxygen-комментарии (рус., @file/@brief/@param/@return); шум убрать, недостающее добавить; Doxyfile + make doc. coder→reviewer.
- [x] 51. [NAMING] Имена к TODO-стилю; синхрон ELF-символов харнесса. coder→reviewer.
- [x] 52. [ФИНАЛ] Валидация 29/29, доки, коммит. coder→reviewer.

## TODO — спринт 10 «калибровка нуля АЦП» (2026-12-06)
Дизайн (уточнён пользователем): boot auto-zero ТОЛЬКО каналов с гарантированным физическим нулём (ADC0 ток ЛД, ADC1 напр. ЛД — ШИМ выкл на старте); NTC1 — абсолютные показания, НЕ калибруется (термистор всегда в делителе, «ноль» = фоновая температура); ADC3 мёртв (PC3=вентилятор). Хранение: RAM per-boot (offset плывёт с температурой, без износа EEPROM), кламп |zero|≤63 c флагом подозрительности.
- [x] 53. [FEAT] adc.c: фаза калибровки (8 батчей, суммы ADC0/1 → g_adcZero[2] + peak-to-peak), вычитание только в adcLdI/adcLdV (NTC не трогать); AdcZeroSuspicious при превышении клампа; CLI `Z` (zeroI/zeroV/p2p); харнесс scenario_adc_zero (offset-инжекция +8 → zero≈8, равновесие не сместилось, C честный; фальсификация без вычитания; +200 → zero=0+флаг). coder→reviewer.
- [x] 54. [ФИНАЛ] Валидация 30/30 ×3, HARDWARE «Калибровка нуля» (допущение: ЛД подключён, ток 0), Readme Z; flash 7278/8192 (88.8%), RAM 325 Б. coder→reviewer.

## TODO — спринт 11 «юнит-тесты» (2026-12-06)
Дизайн: Tier-1 хостовые тесты (нативный gcc WSL) + мок-слой AVR (регистры=глобалы, EEPROM=RAM-буфер, pgm=прямой доступ, ATOMIC=пустой) — ПРОШИВКА НЕ МЕНЯЕТСЯ (SHA-контроль). Каркас минимальный свой; покрытие gcov. adc/main-автомат/дисплей остаются за simavr-Tier2.
- [x] 55. [TEST-INFRA] test/unit/: мини-фреймворк (assert/отчёт/exit-код), мок avr/io.h|eeprom.h|pgmspace|util/atomic.h (только используемые регистры м8), Makefile `unit-test` (host-gcc WSL, --coverage, gcov-отчёт); дым-тест (TEC_C математика). SHA прошивки байт-идентичен. coder→reviewer.
  Ревью оркестратора (лимит Go у reviewer): PASSED — SHA 79DD…361B/2DEC…1735 = HEAD, unit-test PASS, провал self-check = exit 1. NOTE на 56: gcov по `tests-*.gcda` (glob) вместо явного списка; добавить meta-тест фреймворка; моки векторов ISR/UDRE-флага при линковке uart.
- [x] 56. [TEST] Тесты по модулям: pid (P/I/D/анти-windup/overflow-границы/reset), EncPoll (16 переходов Gray/quarter/agree/клампы), eeprom_cfg (CRC8 эталон/fallback v1-v5/клампы мусора/roundtrip), cli (все команды OK/ER/границы, AsciiToU16), board-конверсии (TEC_C/LD_MV отрицательные/границы); gcov-цифры по каждому модулю. coder→reviewer.
  Ревью: 47 тестов/340 проверок PASS; pid/EncPoll/eeprom_cfg/cli — 100% строк; дефект дубля лога (fork/stdout) исправлен fflush; SHA 79DD…/2DEC…, sim 30/30.
- [x] 57. [ФИНАЛ] Отчёт покрытия (`test/unit/README.md`), Readme (unit-test таргет), lint/doc чисто, sim-test 30/30, SHA-контроль, коммит. coder→reviewer.
  Итог спринта 11: **47 тестов/340 проверок** PASS (exit 0, ровно 1 `[PASS]` на тест); покрытие строк pid 36/36, EncPoll 40/40, eeprom_cfg 91/91, cli 205/205, framework 47/47, общий gcov **98.08 %** (1247 строк). `make -B all` 0/0, lint 0, doc 0, sim-test **30/30 ×2**, 0 ресетов. SHA256 без изменений: hex `79DD…361B`, bin `2DEC…1735`. `.text 7260 / .data 18 / .bss 307` → **flash 7278/8192 (88.8 %)**, **RAM 325 Б (31.7 %)**.

## BACKLOG (не блокирует)

- Настройка TEC-ПИД по железу (P=8/I=2/D=0 — стартовые); калибровки NTC/тока/напряжения по реальному стенду (теперь — через CLI A/B/C/U/W/Y без перепрошивки).
- Реверс пелтье (нагрев) — потребуется доп. пин (кандидат PB0/dp, задокументировано в HARDWARE.md).
- Датчик тока пелтье не заведён (нет свободного канала АЦП) — защита драйвера сейчас = кламп duty (NOTE в HARDWARE.md).
- g_displayFrames счётчик деградировал до «pos-2 сэмплов» после ремапа — переименовать/гейтить (косметика харнесса).
- cliOut[56] впритык к максимуму отчёта — расширять буфер при добавлении полей R.
- TODO-файл репо: вторая петля температуры (нелинейный кристалл, NTC2), диапазоны тока (0-100мА/0-1А/0-10А).
