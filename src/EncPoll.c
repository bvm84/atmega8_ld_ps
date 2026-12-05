/**
 * @file  EncPoll.c
 * @brief Квадратурный энкодер и кнопка: опрос без блокировок
 *
 * Энкодер читается по уровню линий A/B с фильтром устойчивости
 * (ENC_FILTER_SAMPLES идентичных выборок на пин), декодируется
 * классической таблицей четверть-шагов в счётчик 1..254. Кнопка
 * обрабатывается через StMillis(): дребезг, короткое и длинное нажатие.
 * Модуль не блокирует главный цикл и не теряет фронты.
 */
#include "board.h"
/* Реализация agree-mask ниже — только случай N=2; ручка в board.h и код
 * должны совпадать (для N>2 нужны отдельные счётчики на пин). */
#if ENC_FILTER_SAMPLES != 2u
#error "EncoderScan implements the 2-sample persistence filter only"
#endif
/** Текущее положение ручки, 1..254; сдвигается на подтверждённый детент. */
static uint8_t g_encoderValue = 1;

/* Таблица переходов квадратурного декодера: индекс =
 * (предыдущий уровень A/B << 2) | текущий уровень, bit0 = B (PB3),
 * bit1 = A (PB4). Значение — четверть-шаг: +1/-1 или 0. */
const int8_t ENC_STATE[] PROGMEM = { /**< Таблица четверть-шагов квадратурного декодера. */
				     0, 1, -1, 0,
				     -1, 0, 0, 1,
				     1, 0, 0, -1,
				     0, -1, 1, 0
};

/**
 * @brief Опросить энкодер и вернуть новое положение
 *
 * Фильтр устойчивости на пин: EncoderScan вызывается из суперцикла ~1 кГц
 * (такт управления доминирует в проходе), поэтому одна выборка ~1.1 мс, а
 * целевые 1-2 мс фильтра — это 2 выборки, не 8-16. Бит уровня принимается
 * только после ENC_FILTER_SAMPLES одинаковых выборок подряд, поэтому глитч
 * контакта 0.1-1 мс не доходит до prevLevel. Цена — ~1.1 мс задержки
 * фронта и подтверждённый потолок ~100 детентов/с (при фазе 2 мс всё ещё
 * есть хотя бы одна подтверждённая выборка).
 *
 * Декодер — классическая таблица четверть-шагов с 4-битной историей
 * (индекс = (предыдущий A/B << 2) | текущий, bit0 = B (PB3), bit1 = A
 * (PB4); см. EncPoll.h). Таблица «только по уровню» считала удержанный
 * уровень и на 100 Гц суммировала +1/-1/0 за реальный 4-фазный детент в
 * ноль: исправный щелчок вперёд не двигал уставку. Теперь каждый валидный
 * фронт добавляет +/-1 четверть, полный цикл (0->1->3->2->0) публикует
 * ровно один счётчик, а разворот в следующей фазе снимает свою четверть.
 * Двойные переходы (например, 00->11) и неизменный уровень дают 0, поэтому
 * дребезг отбрасывается, пока не пересекает один и тот же фронт повторно.
 * Ограничения по времени нет: детектор фронтов не должен их терять, а
 * суперцикл опрашивает гораздо чаще, чем рука поворачивает.
 *
 * @return положение 1..254 (растёт при вращении вправо)
 */
uint8_t EncoderScan(void) {
	static uint8_t prevLevel;
	static int8_t quarter;
	static uint8_t stableLevel;
	static uint8_t rawPrev;
	const uint8_t raw = (uint8_t)((PIN(ENCPOLL_PORT) &
				       ((1 << ENCPOLL_A_PIN) | (1 << ENCPOLL_B_PIN))) >>
				      3);

	/* Устойчивость N=2 на пин: бит принимается, только когда две последние
	 * сырые выборки совпали; только что изменившийся бит держит старое
	 * стабильное значение. Эквивалентно двум счётчикам «подряд равных
	 * выборок», но два байта вместо четырёх. */
	const uint8_t agree = (uint8_t)(~(raw ^ rawPrev) & 3u);
	stableLevel = (uint8_t)((stableLevel & (uint8_t)~agree) | (raw & agree));
	rawPrev = raw;

	const int8_t delta = (int8_t)pgm_read_byte(&(ENC_STATE[(prevLevel << 2) | stableLevel]));

	prevLevel = stableLevel;
	if (delta) {
		quarter = (int8_t)(quarter + delta);
		if (quarter >= 4) {
			quarter = (int8_t)(quarter - 4);
			if (g_encoderValue < 254) g_encoderValue++;
		} else if (quarter <= -4) {
			quarter = (int8_t)(quarter + 4);
			if (g_encoderValue > 1) g_encoderValue--;
		}
	}
	return g_encoderValue;
}
/*
 * Принудительно задать положение энкодера.
 *
 * Вызывается main.c при переключении режима: абсолютная шкала снова
 * привязывается к уставке ЛД, чтобы ручка продолжила от текущего тока
 * (ветка TEC правила температуру, а не счётчик энкодера).
 *
 * p_value — желаемое положение, клемпится в 1..254.
 */
void EncoderSet(uint8_t p_value) {
	if (p_value < 1) p_value = 1;
	if (p_value > 254) p_value = 254;
	g_encoderValue = p_value;
}
/**
 * @brief Неблокирующая кнопка с антидребезгом на StMillis()
 *
 * Нажатый уровень (0) принимается, только когда продержался
 * BUTTON_DEBOUNCE_MS; событие выдаётся один раз, на отпускании, и
 * классифицируется по длительности удержания (SHORT >= DEBOUNCE_MS,
 * LONG >= BUTTON_LONG_MS). Главный цикл не ждёт кнопку, поэтому WDT и тик
 * 1 кГц продолжают работать.
 *
 * @return BUTTON_NO_PRESS / BUTTON_SHORT_PRESS / BUTTON_LONG_PRESS
 */
uint8_t EncoderButton(void) {
	static uint8_t rawPrev = 0;
	static uint8_t stableDown = 0;
	static uint32_t rawChangeMs = 0;
	static uint32_t pressStartMs = 0;

	const uint32_t now = StMillis();
	const uint8_t raw = ((PIN(ENCBUT_PORT) & (_BV(ENCBUT_PIN))) == 0) ? 1u : 0u;

	if (raw != rawPrev) {
		rawPrev = raw;
		rawChangeMs = now;
	}
	if ((now - rawChangeMs) < BUTTON_DEBOUNCE_MS)
		return BUTTON_NO_PRESS; /* окно антидребезга ещё открыто */

	if (raw && !stableDown) {
		stableDown = 1;
		pressStartMs = rawChangeMs; /* отсчёт с первого низкого уровня */
		return BUTTON_NO_PRESS;
	}
	if (!raw && stableDown) {
		const uint32_t held = rawChangeMs - pressStartMs;

		stableDown = 0;
		if (held >= BUTTON_LONG_MS) return BUTTON_LONG_PRESS;
		if (held >= BUTTON_DEBOUNCE_MS) return BUTTON_SHORT_PRESS;
	}
	return BUTTON_NO_PRESS;
}
