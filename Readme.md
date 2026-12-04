Прошивка контроллера тока лазерного диода.
1. Устройство считывает с помошью АЦП напряжение, пропорциональное току через нагрузку.
2. Ток через лазерный диод управлется с помошью ШИМ модуляции. Фильтрация испульсов напряжения и тока осуществляетсся емкостью и дросселем на отдельной плате аналогового фронт-енда. 
3. С помошью энкодера выставляется желаемое значение тока. Если установленное значение меньше измеренного, уменьшается скважность, в противном случае - увеличивается.
4. Регулировка осуществляется через ПИД регулятор. Параметры ПИД подбираются экспериментально.
5. Дополнительно можно ввести установку порогового тока (запоминание значения в EEPROM) и регулировку тока не от 0 до макс, а от порога до макс.
6. Дополнительно можно ввести регулировку температуры лазерного диода. Аналогичный ПИД, с обратной связью по температуре (аналоговый или цифровой датчик).
7. Дополнительно можно внести еще один канал стабилизации температуры для нелинейного кристаллы.
8. Можно внести возможность корректировки параметров ПИД. Настройку абсолютных значений тока (0-100мА, 0-1А, 0-10А). 


To build app tasks used. Ctrl+P -> task Build ot task Clean.
To make avr-gcc work need to add path (systempropertiesadvanced.exe)
http://www.nongnu.org/avr-libc/user-manual/FAQ.html#faq_port_pass


https://alexgyver.ru/lessons/compute/
https://crccalc.com/
https://nongnu.org/avr-libc/user-manual/
https://blog.podkalicki.com/100-projects-on-attiny13/
https://stackoverflow.com/questions/24343911/convert-integer-to-char-array-function
https://ravesli.com/uroki-po-qt5/


## Toolchain

- Источник: https://github.com/ZakKemble/avr-gcc-build/releases/
- Релиз: v16.1.0-1
  - avr-gcc 16.1.0
  - binutils 2.46.1
  - avr-libc 2.3.2
  - avrdude 8.2
  - make 4.2.1
- Путь установки на этой машине: `C:\code\avr-gcc-16.1.0-x64-windows` (`avrdude.exe` и `make.exe` — в подкаталоге `bin\`).

> Прежний путь `C:/code/avr-gcc-11.1.0-x64-windows` устарел и заменён на `C:/code/avr-gcc-16.1.0-x64-windows`.

## Интеграционные тесты (simavr)

- Симулятор: [simavr](https://github.com/buserror/simavr), ядро `atmega8`, headless — гоняет настоящий `output/main.elf`.
- Окружение: WSL2 Ubuntu 26.04 на Windows-хосте.
  - Установка WSL: elevated `wsl -install -d Ubuntu` + reboot.
  - В Ubuntu: `apt install build-essential git`,
    `git clone https://github.com/buserror/simavr && cd simavr/simavr && make && sudo make install`
    → `libsimavr` в `/usr/local/lib`, headers в `/usr/local/include/simavr`.
- Харнесс: `test/sim/harness.c` — модель нагрузки (ADC0/ADC1 от скважности OCR1A), виртуальный энкодер (PB3/PB4) и кнопка (PB5), дешифровка 7-сегментного индикатора.
  - Сценарии: установка тока (схождение duty), превышение напряжения (ШИМ→0), выход из ошибки кнопкой, живучесть WDT.
  - Каждый сценарий с лимитом циклов: зависание = FAIL.
- Запуск из Windows:
  `wsl -e bash -lc "cd /mnt/c/code/atmega8_ld_ps && make sim-test"`
  (см. Makefile, таргет `sim-test` — появится в ближайшем коммите).
