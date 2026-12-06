/**
 * @file  avr/pgmspace.h
 * @brief Мок PROGMEM: на хосте данные лежат в обычной памяти
 *
 * `PROGMEM` раскрывается в пусто, а `pgm_read_byte/word` — прямой доступ.
 * Этого достаточно: тесты читают те же таблицы, что и прошивка.
 */
#ifndef TEST_UNIT_MOCK_AVR_PGMSPACE_H
#define TEST_UNIT_MOCK_AVR_PGMSPACE_H

#include <stdint.h>
#include <string.h>

/** @brief Атрибут размещения во flash на хосте не нужен. */
#define PROGMEM
/** @brief Указатель на строку в «PROGMEM» (на хосте — обычный char*). */
#define PGM_P const char *
/** @brief Строковый литерал в «PROGMEM» (на хосте — как есть). */
#define PSTR(s) (s)

/**
 * @brief Прочитать байт из «flash».
 * @param addr адрес
 * @return байт
 */
#define pgm_read_byte(addr) (*(const uint8_t *)(addr))
/**
 * @brief Прочитать слово из «flash».
 * @param addr адрес
 * @return 16-битное слово
 */
#define pgm_read_word(addr) (*(const uint16_t *)(addr))
/**
 * @brief Прочитать двойное слово из «flash».
 * @param addr адрес
 * @return 32-битное слово
 */
#define pgm_read_dword(addr) (*(const uint32_t *)(addr))
/** @brief Ближнее чтение байта (на хосте совпадает с pgm_read_byte). */
#define pgm_read_byte_near(addr) pgm_read_byte(addr)
/** @brief Ближнее чтение слова (на хосте совпадает с pgm_read_word). */
#define pgm_read_word_near(addr) pgm_read_word(addr)
/** @brief Длина PROGMEM-строки (на хосте — обычный strlen). */
#define strlen_P strlen
/** @brief Копирование из PROGMEM (на хосте — обычный memcpy). */
#define memcpy_P memcpy

#endif /* TEST_UNIT_MOCK_AVR_PGMSPACE_H */
