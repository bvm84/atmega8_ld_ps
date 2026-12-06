/**
 * @file  avr/eeprom.h
 * @brief Мок EEPROM ATmega8 (1 КБ RAM-буфер) для хостовых юнит-тестов
 *
 * `eeprom_read_byte`/`eeprom_update_byte` работают с массивом `EeMockBuf`
 * размером 1 КБ; адрес берётся по младшим 10 битам указателя. Хелперы
 * `EeMockFill`/`EeMockCrc` позволяют тестам готовить и проверять содержимое.
 */
#ifndef TEST_UNIT_MOCK_AVR_EEPROM_H
#define TEST_UNIT_MOCK_AVR_EEPROM_H

#include <stdint.h>

#define EE_MOCK_SIZE 1024u /**< Размер мок-EEPROM, байт (ATmega8). */

/** @brief RAM-буфер, изображающий EEPROM. */
extern uint8_t EeMockBuf[EE_MOCK_SIZE];

/**
 * @brief Прочитать байт EEPROM.
 * @param p адрес (младшие 10 бит)
 * @return значение байта
 */
uint8_t eeprom_read_byte(const uint8_t *p);
/**
 * @brief Записать байт EEPROM (как update: без стирания страницы).
 * @param p адрес (младшие 10 бит)
 * @param value новое значение
 */
void eeprom_update_byte(uint8_t *p, uint8_t value);
/**
 * @brief Записать байт EEPROM (алиас update для совместимости с avr-libc).
 * @param p адрес (младшие 10 бит)
 * @param value новое значение
 */
void eeprom_write_byte(uint8_t *p, uint8_t value);

/**
 * @brief Заполнить весь мок-EEPROM одним значением.
 * @param value значение для всех 1024 байт
 */
void EeMockFill(uint8_t value);
/**
 * @brief CRC-8 (полином 0x07) содержимого мок-EEPROM.
 * @return контрольная сумма всех 1024 байт
 */
uint8_t EeMockCrc(void);

#endif /* TEST_UNIT_MOCK_AVR_EEPROM_H */
