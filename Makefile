# Задаем имя проекта, в результате получатся файлы test.hex test.bin
# http://ccrma.stanford.edu/planetccrma/man/man1/avr-gcc.1.html
F_CPU = 2000000
MCU = atmega8
TARG = main
CC = C:/code/avr-gcc-16.1.0-x64-windows/bin/avr-gcc.exe
SIZE = C:/code/avr-gcc-16.1.0-x64-windows/bin/avr-size.exe
OBJCOPY = C:/code/avr-gcc-16.1.0-x64-windows/bin/avr-objcopy.exe
OBJDUMP = C:/code/avr-gcc-16.1.0-x64-windows/bin/avr-objdump.exe
CSTANDARD = -std=gnu99
# Версия прошивки: единственное место правки при релизе. Строка-константа
# видна всем модулям через CFLAGS (cli.c отвечает на команду `V`).
FW_VERSION = 1.6
SRC_DIR := src
OBJ_DIR := output
EXTRAINCDIRS = include
#DUDE = C:/code/avr-gcc-11.1.0-x64-windows/avrdude64/avrdude.exe
DUDE = C:/code/avr-gcc-16.1.0-x64-windows/bin/avrdude.exe
PROG = usbasp
PORT = usb
#PROG = ft232r_brendel
#PORT = ft0
#RATE = 57200
#https://www.engbedded.com/fusecalc/
# Задаем из каких файлов собирать проект, можно указать несколько файлов
SRCS := $(wildcard $(SRC_DIR)/*.c)
OBJS := $(SRCS:$(SRC_DIR)/%.c=$(OBJ_DIR)/%.o)
 
# Флаги компилятора, при помощи F_CPU определяем частоту на которой будет работать контроллер,
# CFLAGS = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -Wall -g -Os -lm -mcall-prologues
CFLAGS = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -DFW_VERSION=\"$(FW_VERSION)\" -g -Os -Wall -Wno-multichar -Wno-switch-outside-range -ffunction-sections -fdata-sections
# Pass options to assembly, generate listing files for debug
# CFLAGS += -Wa,-adhlns=$(<:%.c=$(OBJ_DIR)/%.lst)
# https://gcc.gnu.org/onlinedocs/gcc/AVR-Options.html
# CFLAGS += $(patsubst %,-I%,$(EXTRAINCDIRS))
CFLAGS += $(CSTANDARD)
#Pass options to linker
# --gc-sections: drop unused functions/data (built with -ffunction-sections).
# --relax: CALL/JMP -> RCALL/RJMP where in range (also -mrelax was tried).
# Measured on this build: 0 B (ATmega8 = 8 KB, avr-gcc already emits rcall for
# every intra-flash call; objdump shows 0 `call`). Kept as a no-op guard for
# future code growth / larger MCU. Harness safety: test/sim/harness.c resolves
# everything via ELF symbols (elf_read_firmware + symbol table), never via
# hardcoded code addresses.
CFLAGS += -Wl,--gc-sections,--relax
# CFLAGS += -Wl,-u,vfprintf -lprintf_min
# CFLAGS += -finput-charset=utf-8 -fexec-charset=iso-8859-15
#Preprocessor iptions
CPPFLAGS := $(patsubst %,-I%,$(EXTRAINCDIRS)) -MMD -MP

test:
	@echo $(OBJS)

all: gccversion $(OBJ_DIR)/$(TARG).bin $(OBJ_DIR)/$(TARG).hex $(OBJ_DIR)/$(TARG).eep $(OBJ_DIR)/$(TARG).lst size

# Файл-цель: повторный make без изменений не перелинковывает.
$(OBJ_DIR)/$(TARG).elf: $(OBJS)
	$(CC) $(CFLAGS) $(CPPFLAGS) -o $@ $(OBJS) -lm

$(OBJ_DIR)/$(TARG).bin: $(OBJ_DIR)/$(TARG).elf
	$(OBJCOPY) -O binary -R .eeprom -R .nwram $< $@

$(OBJ_DIR)/$(TARG).hex: $(OBJ_DIR)/$(TARG).elf
	$(OBJCOPY) -O ihex -R .eeprom -R .nwram $< $@

$(OBJ_DIR)/$(TARG).eep: $(OBJ_DIR)/$(TARG).elf
	$(OBJCOPY) -O ihex -j .eeprom --set-section-flags=.eeprom="alloc,load" --change-section-lma .eeprom=0 $< $@

$(OBJ_DIR)/$(TARG).lst: $(OBJ_DIR)/$(TARG).elf
	$(OBJDUMP) -h -S $< > $@

$(OBJ_DIR)/%.o: $(SRC_DIR)/%.c | $(OBJ_DIR)
	$(CC) $(CFLAGS) $(CPPFLAGS) -c $< -o $@

$(OBJ_DIR):
	@if not exist "$(OBJ_DIR)" mkdir "$(OBJ_DIR)"

clean:
	@powershell -NoProfile -Command "New-Item -ItemType Directory -Force -Path '$(OBJ_DIR)' | Out-Null; Remove-Item '$(OBJ_DIR)/*' -Recurse -Force -ErrorAction SilentlyContinue"
	
gccversion: 
	@$(CC) --version

HEXSIZE = $(SIZE) $(OBJ_DIR)/$(TARG).hex
EEPSIZE = $(SIZE) $(OBJ_DIR)/$(TARG).eep
size: $(OBJ_DIR)/$(TARG).hex $(OBJ_DIR)/$(TARG).eep
	@$(HEXSIZE)
	@$(EEPSIZE)

# Интеграционные тесты харнесса simavr (host-gcc в WSL Ubuntu).
# Собирает прошивку при необходимости, затем test/sim/harness.c и запускает
# его на output/main.elf. Линковка только против in-tree libsimavr.a + libelf
# (/usr/local/lib/libsimavr — stub без libelf). Exit-код харнесса (6/6 PASS = 0,
# FAIL = 1) пробрасывается через wsl, так что make падает при провале.
# Запуск: make sim-test (из Windows cmd/PowerShell).
sim-test: $(OBJ_DIR)/$(TARG).elf
	wsl -d Ubuntu -e bash -lc "cd /mnt/c/code/atmega8_ld_ps && gcc -O2 -Wall -Wextra test/sim/harness.c -I/usr/local/include/simavr -o test/sim/harness $$HOME/simavr/simavr/obj-x86_64-linux-gnu/libsimavr.a -lelf -lm -lpthread && ./test/sim/harness output/main.elf"

# Юнит-тесты (задачи 55-56): host-gcc внутри WSL Ubuntu, мок avr-libc через
# -Itest/unit/mock (стоит ПЕРВЫМ в списке include, поэтому <avr/io.h>
# резолвится в мок). Линкуются test/unit/*.c, моки AVR и переносимые модули
# прошивки pid/EncPoll/eeprom_cfg/cli (+ управляемые заглушки main.c/uart.c);
# uart.c и adc.c не линкуются. FW_VERSION нужна CLI-команде V. --coverage +
# gcov по glob test/unit/tests-*.gcda печатают покрытие по каждому модулю.
# -Wno-int-to-pointer-cast: в avr-libc адреса EEPROM — целочисленные константы
# (EEAR/макросы), которые мок test/unit/mock/avr/eeprom.c приводит к указателю;
# это штатный приём мока, а не дефект прошивки (src/ не меняется).
# Запуск: make unit-test (из Windows cmd/PowerShell).
unit-test:
	wsl -d Ubuntu -e bash -lc "cd $$(wslpath '$(CURDIR)') && rm -f test/unit/*.gcda test/unit/*.gcno && gcc -std=gnu99 -Wall -Wextra -Wno-int-to-pointer-cast -Itest/unit/mock -Iinclude -DFW_VERSION='\"$(FW_VERSION)\"' test/unit/*.c test/unit/mock/avr/*.c src/pid.c src/EncPoll.c src/eeprom_cfg.c src/cli.c -o test/unit/tests --coverage && ./test/unit/tests && gcov -o test/unit test/unit/tests-*.gcda && rm -f *.gcov test/unit/*.gcov"

# Единообразие кода (задача 48): инструменты стоят в WSL Ubuntu, поэтому
# таргеты идут через `wsl -d Ubuntu -e bash -lc`. Путь проекта переводится
# wslpath-ом из $(CURDIR) — без второго хардкода /mnt/c/....
# lint — cppcheck, конфигурация под AVR:
#   * реальные заголовки avr-gcc (иначе ADMUX/ISR/PROGMEM — «unknown»);
#   * missingIncludeSystem — системные include-ы анализу не нужны;
#   * syntaxError:pgmspace.h — cppcheck не разбирает named-register asm
#     (`register const char *__r24 __asm("24")`) в avr-libc; это не наш код.
# check-level=exhaustive — полный поток значений (код маленький, спешить некуда).
# Базлайн задачи 48 — 0 находок. Новые находки = регресс, чинить по месту
# (или inline-suppr в коде с обоснованием, Makefile-only suppress — только
# для доказанных ложных срабатываний на AVR).
LINT_AVR_INC = /mnt/c/code/avr-gcc-16.1.0-x64-windows/avr/include
lint:
	wsl -d Ubuntu -e bash -lc "cd $$(wslpath '$(CURDIR)') && cppcheck --enable=warning,style,performance,portability --check-level=exhaustive --std=c99 --language=c --inline-suppr --error-exitcode=1 --suppress=missingIncludeSystem --suppress=syntaxError:pgmspace.h -D__AVR_ATmega8__ -DF_CPU=$(F_CPU) -DFW_VERSION='\"$(FW_VERSION)\"' -I $(LINT_AVR_INC) -I include src/"

# format — clang-format по .clang-format в корне (стиль = фактический стиль
# проекта, задача 48). ВНИМАНИЕ: правит файлы на месте; задача 49.
format:
	wsl -d Ubuntu -e bash -lc "cd $$(wslpath '$(CURDIR)') && clang-format -i src/*.c include/*.h"

# doc — Doxygen (WSL Ubuntu), HTML в doc/ (артефакт, в .gitignore).
# Doxyfile проверяет и static-функции (EXTRACT_PRIVATE/STATIC = YES) и
# требует @param у каждого параметра (WARN_NO_PARAMDOC = YES). Сборка
# чистая, только если doxygen не выдал ни одного предупреждения.
doc:
	wsl -d Ubuntu -e bash -lc "cd $$(wslpath '$(CURDIR)') && doxygen Doxyfile"

flash: $(OBJ_DIR)/$(TARG).hex $(OBJ_DIR)/$(TARG).eep
#	$(DUDE) -c $(PROG) -B0.666 -p $(MCU) -U flash:w:$(OBJ_DIR)/$(TARG).hex -U eeprom:w:$(OBJ_DIR)/$(TARG).eep -U lfuse:w:0xe1:m -U hfuse:w:0xd9:m
# lfuse = 0x82 = 1000 0010 (ATmega8, fuse запрограммирован = 0):
#   bit7 BODLEVEL = 1  -> порог BOD 2.7 В (0 = 4.0 В)
#   bit6 BODEN    = 0  -> BOD ВКЛЮЧЁН (safety: при просадке питания MCU
#                        удерживается в сбросе, ШИМ ЛД не дёргается)
#   bit5..4 SUT   = 00 -> прежнее значение (start-up delay)
#   bit3..0 CKSEL = 0010 -> внутренний RC 2 МГц (без изменений)
# (0xC2 = BOD выкл.; 0xE2 = BODLEVEL 4.0 В, тоже выкл. — не использовать)
	$(DUDE) -c $(PROG) -P $(PORT) -p $(MCU) -U flash:w:$(OBJ_DIR)/$(TARG).hex -U eeprom:w:$(OBJ_DIR)/$(TARG).eep -U lfuse:w:0x82:m -U hfuse:w:0xd9:m
#   $(DUDE) -c $(PROG) -P $(PORT) -B0.666 -p $(MCU) -U flash:w:$(OBJ_DIR)/$(TARG).hex -U eeprom:w:$(OBJ_DIR)/$(TARG).eep -U lfuse:w:0xe2:m -U hfuse:w:0xd9:m
#	$(DUDE) -c $(PROG) -P $(PORT) -B0.666 -p $(MCU) -U flash:w:$(OBJ_DIR)/$(TARG).hex -U eeprom:w:$(OBJ_DIR)/$(TARG).eep -U lfuse:w:0xe2:m -U hfuse:w:0xd9:m
#avrdude -c ft232r -B0.666 -p atmega8 - -U flash:w:$(OBJ_DIR)/$(TARG).hex -U eeprom:w:$(OBJ_DIR)/$(TARG).eep -U lfuse:w:0xe2:m -U hfuse:w:0xd9:m

.PHONY: all test clean flash sim-test unit-test size gccversion lint format doc