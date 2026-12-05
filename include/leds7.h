/**
 * @file  leds7.h
 * @brief Маски сегментов 7-сегментного индикатора (цифры и буквы)
 *
 * Сегменты описаны в «прямой» логике: единица означает свечение. Род
 * индикатора учитывает макрос _pref(): при common_anode == 1 маска
 * инвертируется, иначе остаётся прямой. common_anode задаётся в display.h.
 */
#ifndef __LEDS7_H__
#define __LEDS7_H__

//Пины сегментов
#define _a _BV(4) /**< Сегмент a (PD4). */
#define _b _BV(3) /**< Сегмент b (PD3). */
#define _c _BV(2) /**< Сегмент c (PD2). */
#define _d _BV(1) /**< Сегмент d (PD1). */
#define _e _BV(0) /**< Сегмент e (PD0). */
#define _f _BV(5) /**< Сегмент f (PD5). */
#define _g _BV(6) /**< Сегмент g (PD6). */
#define _h _BV(0) /**< Точка dp (PB0). */

#if (common_anode == 1)
/** Коррекция полярности для индикатора с общим анодом.
 * @param x битовая маска сегментов
 */
#define _pref(x) ((uint8_t)~(x))
#else
/** Коррекция полярности для индикатора с общим катодом (прямая логика).
 * @param x битовая маска сегментов
 */
#define _pref(x) (x)
#endif

/// символ "точка"
#define _comma _pref(_h)
/// символ "пробел"
#define _space _pref(0)
/// символ "минус"
#define _minus _pref((_g))
/// символ "квадратик"
#define _square_lo _pref((_c) | (_d) | (_e) | (_g))
/// символ "градус"
#define _square_hi _pref((_a) | (_b) | (_f) | (_g))

/// символ "1"
#define d_1 _pref((_b) | (_c))
/// символ "2"
#define d_2 _pref((_a) | (_b) | (_g) | (_e) | (_d))
/// символ "3"
#define d_3 _pref((_a) | (_b) | (_c) | (_d) | (_g))
/// символ "4"
#define d_4 _pref((_b) | (_c) | (_f) | (_g))
/// символ "5"
#define d_5 _pref((_a) | (_c) | (_d) | (_f) | (_g))
/// символ "6"
#define d_6 _pref((_a) | (_c) | (_d) | (_e) | (_f) | (_g))
/// символ "7"
#define d_7 _pref((_a) | (_b) | (_c))
/// символ "8"
#define d_8 _pref((_a) | (_b) | (_c) | (_d) | (_e) | (_f) | (_g))
/// символ "9"
#define d_9 _pref((_a) | (_b) | (_c) | (_d) | (_f) | (_g))
/// символ "0"
#define d_0 _pref((_a) | (_b) | (_c) | (_d) | (_e) | (_f))
/// символ "A"
#define d_A _pref((_a) | (_b) | (_c) | (_e) | (_f) | (_g))
/// символ "B"
#define d_B _pref((_c) | (_d) | (_e) | (_f) | (_g))
/// символ "C"
#define d_C _pref((_a) | (_d) | (_e) | (_f))
/// символ "D"
#define d_D _pref((_b) | (_c) | (_d) | (_e) | (_g))
/// символ "E"
#define d_E _pref((_a) | (_d) | (_e) | (_f) | (_g))
/// символ "F"
#define d_F _pref((_a) | (_e) | (_f) | (_g))

#define c_a (d_8 ^ _d) /**< Строчная 'a'. */
#define c_A (d_A) /**< Заглавная 'A'. */
#define c_b (d_6 ^ _a) /**< Строчная 'b'. */
#define c_B (d_8) /**< Заглавная 'B'. */
#define c_C (d_C) /**< Заглавная 'C'. */
#define c_c (_square_lo ^ _c) /**< Строчная 'c'. */
#define c_d (d_D) /**< Строчная 'd'. */
#define c_D (d_D) /**< Заглавная 'D'. */
#define c_e (d_E) /**< Строчная 'e'. */
#define c_E (d_E) /**< Заглавная 'E'. */
#define c_f (d_F) /**< Строчная 'f'. */
#define c_F (d_F) /**< Заглавная 'F'. */
#define c_g (d_0 ^ _b) /**< Строчная 'g'. */
#define c_G (c_g) /**< Заглавная 'G'. */
#define c_h (c_b ^ _d) /**< Строчная 'h'. */
#define c_H (d_8 ^ _d ^ _a) /**< Заглавная 'H'. */
#define c_i _pref(_c) /**< Строчная 'i'. */
#define c_I (d_1) /**< Заглавная 'I'. */
#define c_j (d_0 ^ _a ^ _f) /**< Строчная 'j'. */
#define c_J (c_j) /**< Заглавная 'J'. */
#define c_l _pref((_d) | (_e) | (_f)) /**< Строчная 'l'. */
#define c_L (c_l) /**< Заглавная 'L'. */
#define c_n (_square_lo ^ _d) /**< Строчная 'n'. */
#define c_N (c_n) /**< Заглавная 'N'. */
#define c_o (_square_lo) /**< Строчная 'o'. */
#define c_O (d_0) /**< Заглавная 'O'. */
#define c_p (d_8 ^ _c ^ _d) /**< Строчная 'p'. */
#define c_P (c_p) /**< Заглавная 'P'. */
#define c_r (_square_lo ^ _c ^ _d) /**< Строчная 'r'. */
#define c_R (c_r) /**< Заглавная 'R'. */
#define c_s (d_5) /**< Строчная 's'. */
#define c_S (c_s) /**< Заглавная 'S'. */
#define c_t (d_8 ^ _a ^ _b ^ _c) /**< Строчная 't'. */
#define c_T (c_t) /**< Заглавная 'T'. */
#define c_u (_square_lo ^ _g) /**< Строчная 'u'. */
#define c_U (d_0 ^ _a) /**< Заглавная 'U'. */
/// символ "V" (нижние сегменты c,d,e; заглавная и строчная совпадают)
#define c_V _pref((_c) | (_d) | (_e))
#define c_v (c_V) /**< Строчная 'v'. */
/// символ "-" (только сегмент g; полярность через _pref, как у c_V)
#define c_dash _pref(_g)
#define c_y (d_9 ^ _a) /**< Строчная 'y'. */
#define c_Y (c_y) /**< Заглавная 'Y'. */
#define _equal _pref(_g | _a) /**< Символ '='. */
/// пустой глиф: все сегменты выключены (гашение ведущих нулей)
#define d_blank _space

#endif