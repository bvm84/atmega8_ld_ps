/**
 * @file  test_encpoll.c
 * @brief Юнит-тесты энкодера и кнопки (src/EncPoll.c)
 *
 * Энкодер: все 16 переходов таблицы, накопление четверть-шагов, реверс без
 * потери шага, отбрасывание двойных переходов и дребезга (фильтр 2 выборки),
 * клампы положения 1..254 и EncoderSet. Кнопка: короткое/длинное нажатие,
 * окно антидребезга и граничные длительности на управляемом StMillis().
 */
#include "framework.h"

#include <stdint.h>

#include "board.h"
#include "EncPoll.h"
#include "stubs.h"

/** @brief Таблица четверть-шагов src/EncPoll.c (на хосте PROGMEM пуст). */
extern const int8_t ENC_STATE[16];

/** @brief Следующий уровень при вращении вперёд (детент 0->1->3->2->0). */
static const uint8_t k_fwd[4] = {1, 3, 0, 2};
/** @brief Следующий уровень при вращении назад (0->2->3->1->0). */
static const uint8_t k_bwd[4] = {2, 0, 3, 1};

/** @brief Текущий «выставленный» уровень линий A/B (raw, bit0=B, bit1=A). */
static uint8_t g_level;
/** @brief Управляемое время кнопки, мс (монотонно растёт между тестами). */
static uint32_t g_btnTime = 100000u;

/**
 * @brief Выставить сырой уровень линий энкодера на PINB (PB4=A, PB3=B)
 * @param p_raw 0..3 (bit0=B, bit1=A)
 */
static void EncRaw(uint8_t p_raw)
{
	PINB = (uint8_t)((PINB & (uint8_t)~0x18u) | (uint8_t)((p_raw & 3u) << 3));
}

/**
 * @brief Подать уровень фильтру и вернуть положение после подтверждения
 * @param p_raw устойчивый уровень
 * @return положение энкодера после двух выборок
 */
static uint8_t EncStep(uint8_t p_raw)
{
	EncRaw(p_raw);
	(void)EncoderScan();
	return EncoderScan();
}

/**
 * @brief Привести декодер в известное состояние: уровень 0, quarter = 0
 *
 * Сначала стабилизируем линии в 0, затем крутим вперёд до первого
 * подтверждённого детента: в момент изменения положения quarter всегда
 * обнуляется (перенос ±4), после чего фиксируем позицию 128.
 */
static void EncReset(void)
{
	uint8_t i;
	uint8_t value;

	EncRaw(0);
	EncoderScan();
	EncoderScan();
	EncoderScan();
	EncoderSet(128);
	g_level = 0;
	value = EncoderScan();
	for (i = 0; i < 10u && value == 128u; i++) {
		g_level = k_fwd[g_level];
		value = EncStep(g_level);
	}
	EncoderSet(128);
}

/** @brief Проверить все 16 переходов таблицы (и 4 двойных = 0). */
void test_enc_transition_table(void)
{
	/* Индекс = (prev << 2) | cur; bit0 = B (PB3), bit1 = A (PB4). */
	static const int8_t expected[16] = {0, 1, -1, 0, -1, 0, 0, 1,
					    1, 0, 0, -1, 0, -1, 1, 0};
	uint8_t i;

	for (i = 0; i < 16u; i++) CHECK_EQ(expected[i], ENC_STATE[i]);
	/* Двойные переходы 0<->3 и 1<->2 не должны считаться шагом. */
	CHECK_EQ(0, ENC_STATE[(0u << 2) | 3u]);
	CHECK_EQ(0, ENC_STATE[(3u << 2) | 0u]);
	CHECK_EQ(0, ENC_STATE[(1u << 2) | 2u]);
	CHECK_EQ(0, ENC_STATE[(2u << 2) | 1u]);
}

/** @brief Четыре четверть-шага вперёд = +1 детент; два детента = +2. */
void test_enc_forward(void)
{
	uint8_t i;
	uint8_t value;

	EncReset();
	for (i = 0; i < 4u; i++) {
		g_level = k_fwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(129, value);
	for (i = 0; i < 8u; i++) {
		g_level = k_fwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(131, value);
}

/** @brief Четыре четверть-шага назад = -1 детент; два детента = -2. */
void test_enc_backward(void)
{
	uint8_t i;
	uint8_t value;

	EncReset();
	for (i = 0; i < 4u; i++) {
		g_level = k_bwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(127, value);
	for (i = 0; i < 8u; i++) {
		g_level = k_bwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(125, value);
}

/** @brief Реверс в середине детента снимает накопленные четверти. */
void test_enc_quarter_reversal(void)
{
	uint8_t i;
	uint8_t value;

	EncReset();
	for (i = 0; i < 2u; i++) {
		g_level = k_fwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(128, value);
	for (i = 0; i < 2u; i++) {
		g_level = k_bwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(128, value);
	g_level = k_fwd[g_level];
	CHECK_EQ(128, EncStep(g_level)); /* только четверть, без детента */
	for (i = 0; i < 3u; i++) {
		g_level = k_fwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(129, value); /* накопилось ровно 4 четверти */
}

/** @brief Двойной переход (00->11) игнорируется таблицей. */
void test_enc_double_transition(void)
{
	uint8_t i;
	uint8_t value;

	EncReset();
	value = EncStep(3);
	CHECK_EQ(128, value);
	g_level = 3;
	value = EncStep(3);
	CHECK_EQ(128, value);
	for (i = 0; i < 4u; i++) {
		g_level = k_fwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(129, value); /* нормальное вращение после двойного перехода */
}

/** @brief Одиночные глитчи не проходят фильтр устойчивости 2 выборки. */
void test_enc_debounce_filter(void)
{
	uint8_t i;
	uint8_t value;

	EncReset();
	for (i = 0; i < 5u; i++) {
		EncRaw(1);
		(void)EncoderScan();
		EncRaw(0);
		(void)EncoderScan();
	}
	CHECK_EQ(128, EncoderScan());
	for (i = 0; i < 4u; i++) {
		g_level = k_fwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(129, value);
}

/** @brief Клампы вращения: сверху не выше 254, снизу не ниже 1. */
void test_enc_position_clamps(void)
{
	uint8_t i;
	uint8_t value;

	EncReset();
	EncoderSet(254);
	for (i = 0; i < 4u; i++) {
		g_level = k_fwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(254, value);
	for (i = 0; i < 8u; i++) {
		g_level = k_fwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(254, value);
	EncoderSet(1);
	for (i = 0; i < 12u; i++) {
		g_level = k_bwd[g_level];
		value = EncStep(g_level);
	}
	CHECK_EQ(1, value);
}

/** @brief EncoderSet клемпит значение в 1..254. */
void test_enc_set(void)
{
	EncReset();
	EncoderSet(0);
	CHECK_EQ(1, EncoderScan());
	EncoderSet(255);
	CHECK_EQ(254, EncoderScan());
	EncoderSet(128);
	CHECK_EQ(128, EncoderScan());
	EncoderSet(1);
	CHECK_EQ(1, EncoderScan());
}

/**
 * @brief Выставить линию кнопки PB5
 * @param p_pressed 1 — нажато (низкий уровень), 0 — отпущено
 */
static void BtnLevel(uint8_t p_pressed)
{
	if (p_pressed)
		PINB = (uint8_t)(PINB & (uint8_t)~_BV(ENCBUT_PIN));
	else
		PINB = (uint8_t)(PINB | (uint8_t)_BV(ENCBUT_PIN));
}

/** @brief Сбросить статическое состояние EncoderButton (отпустить и выждать). */
static void BtnReset(void)
{
	uint8_t i;

	BtnLevel(0);
	for (i = 0; i < 3u; i++) {
		g_btnTime += 1000u;
		StubTimeSet(g_btnTime);
		(void)EncoderButton();
	}
	g_btnTime += BUTTON_DEBOUNCE_MS + 1u;
	StubTimeSet(g_btnTime);
	(void)EncoderButton();
}

/**
 * @brief Нажать и отпустить кнопку, вернуть событие на отпускании
 * @param p_hold длительность удержания, мс (>= DEBOUNCE)
 * @return BUTTON_* на отпускании
 */
static uint8_t BtnPress(uint32_t p_hold)
{
	const uint32_t t0 = g_btnTime;

	BtnLevel(1);
	StubTimeSet(t0);
	(void)EncoderButton(); /* сырое изменение: окно дребезга */
	g_btnTime = t0 + BUTTON_DEBOUNCE_MS + 1u;
	StubTimeSet(g_btnTime);
	(void)EncoderButton(); /* подтверждено нажатие, pressStart = t0 */
	g_btnTime = t0 + p_hold;
	StubTimeSet(g_btnTime);
	BtnLevel(0);
	(void)EncoderButton(); /* сырое изменение на отпускании */
	g_btnTime = t0 + p_hold + BUTTON_DEBOUNCE_MS + 1u;
	StubTimeSet(g_btnTime);
	return EncoderButton();
}

/** @brief Короткое нажатие: удержание в окне DEBOUNCE..LONG. */
void test_button_short_press(void)
{
	BtnReset();
	CHECK_EQ(BUTTON_SHORT_PRESS, BtnPress(100u));
	CHECK_EQ(BUTTON_NO_PRESS, EncoderButton()); /* событие одноразовое */
}

/** @brief Длинное нажатие: удержание >= BUTTON_LONG_MS. */
void test_button_long_press(void)
{
	BtnReset();
	CHECK_EQ(BUTTON_LONG_PRESS, BtnPress(600u));
	CHECK_EQ(BUTTON_NO_PRESS, EncoderButton());
}

/** @brief Граница LONG: ровно BUTTON_LONG_MS — длинное, на 1 мс меньше — короткое. */
void test_button_long_boundary(void)
{
	BtnReset();
	CHECK_EQ(BUTTON_LONG_PRESS, BtnPress(BUTTON_LONG_MS));
	BtnReset();
	CHECK_EQ(BUTTON_SHORT_PRESS, BtnPress(BUTTON_LONG_MS - 1u));
}

/** @brief Граница DEBOUNCE: ровно DEBOUNCE_MS удержания даёт SHORT. */
void test_button_debounce_boundary(void)
{
	uint32_t t0;

	BtnReset();
	t0 = g_btnTime;
	BtnLevel(1);
	StubTimeSet(t0);
	(void)EncoderButton(); /* rawChange = t0 */
	g_btnTime = t0 + BUTTON_DEBOUNCE_MS;
	StubTimeSet(g_btnTime);
	CHECK_EQ(BUTTON_NO_PRESS, EncoderButton()); /* ровно окно: нажатие принято */
	BtnLevel(0);
	(void)EncoderButton(); /* rawChange = t0 + DEBOUNCE */
	g_btnTime = t0 + 2u * BUTTON_DEBOUNCE_MS;
	StubTimeSet(g_btnTime);
	CHECK_EQ(BUTTON_SHORT_PRESS, EncoderButton()); /* held == DEBOUNCE */
}

/** @brief Дребезг короче окна не порождает события. */
void test_button_debounce_short(void)
{
	uint32_t t0;
	uint8_t i;

	BtnReset();
	t0 = g_btnTime;
	BtnLevel(1);
	StubTimeSet(t0);
	(void)EncoderButton();
	for (i = 0; i < 10u; i++) {
		g_btnTime = t0 + (uint32_t)i * 5u + 5u;
		StubTimeSet(g_btnTime);
		BtnLevel((uint8_t)(i & 1u));
		CHECK_EQ(BUTTON_NO_PRESS, EncoderButton());
	}
	g_btnTime = t0 + 200u;
	StubTimeSet(g_btnTime);
	BtnLevel(0);
	(void)EncoderButton();
	g_btnTime = t0 + 200u + BUTTON_DEBOUNCE_MS + 1u;
	StubTimeSet(g_btnTime);
	CHECK_EQ(BUTTON_NO_PRESS, EncoderButton());
}
