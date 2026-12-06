/**
 * @file  avr/eeprom.c
 * @brief RAM-эмуляция EEPROM 1 КБ для хостовых юнит-тестов
 */
#include "avr/eeprom.h"

#include <stdint.h>

uint8_t EeMockBuf[EE_MOCK_SIZE];

/**
 * @brief Адрес в мок-EEPROM по указателю (младшие 10 бит).
 * @param p указатель, которым оперирует прошивка
 * @return индекс 0..EE_MOCK_SIZE-1
 */
static uint16_t EeMockAddr(const uint8_t *p)
{
	return (uint16_t)((uintptr_t)p % EE_MOCK_SIZE);
}

/** @brief Прочитать байт из RAM-буфера. */
uint8_t eeprom_read_byte(const uint8_t *p)
{
	return EeMockBuf[EeMockAddr(p)];
}

/** @brief Записать байт в RAM-буфер. */
void eeprom_update_byte(uint8_t *p, uint8_t value)
{
	EeMockBuf[EeMockAddr(p)] = value;
}

/** @brief Алиас update для кода, использующего eeprom_write_byte. */
void eeprom_write_byte(uint8_t *p, uint8_t value)
{
	eeprom_update_byte(p, value);
}

/** @brief Заполнить весь мок-EEPROM одним значением. */
void EeMockFill(uint8_t value)
{
	uint16_t i;

	for (i = 0; i < EE_MOCK_SIZE; i++) EeMockBuf[i] = value;
}

/** @brief CRC-8 (0x07) по всем 1024 байтам мок-EEPROM. */
uint8_t EeMockCrc(void)
{
	uint16_t i;
	uint8_t crc = 0;

	for (i = 0; i < EE_MOCK_SIZE; i++) {
		uint8_t bit;

		crc ^= EeMockBuf[i];
		for (bit = 0; bit < 8u; bit++) {
			const uint8_t msb = (uint8_t)(crc & 0x80u);

			crc = (uint8_t)(crc << 1);
			if (msb) crc ^= 0x07u;
		}
	}
	return crc;
}
