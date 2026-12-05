/**
 * @file  leds7.h
 * @brief Маски сегментов 7-сегментного индикатора (цифры и буквы)
 *
 * Сегменты описаны в «прямой» логике: единица означает свечение. Род
 * индикатора учитывает макрос POLARITY(): при COMMON_ANODE == 1 маска
 * инвертируется, иначе остаётся прямой. COMMON_ANODE задаётся в display.h.
 */
#ifndef __LEDS7_H__
#define __LEDS7_H__

//Пины сегментов
#define SEG_A _BV(4) /**< Сегмент a (PD4). */
#define SEG_B _BV(3) /**< Сегмент b (PD3). */
#define SEG_C _BV(2) /**< Сегмент c (PD2). */
#define SEG_D _BV(1) /**< Сегмент d (PD1). */
#define SEG_E _BV(0) /**< Сегмент e (PD0). */
#define SEG_F _BV(5) /**< Сегмент f (PD5). */
#define SEG_G _BV(6) /**< Сегмент g (PD6). */
#define SEG_H _BV(0) /**< Точка dp (PB0). */

#if (COMMON_ANODE == 1)
/** Коррекция полярности для индикатора с общим анодом.
 * @param x битовая маска сегментов
 */
#define POLARITY(x) ((uint8_t)~(x))
#else
/** Коррекция полярности для индикатора с общим катодом (прямая логика).
 * @param x битовая маска сегментов
 */
#define POLARITY(x) (x)
#endif

/// символ "точка"
#define GLYPH_COMMA POLARITY(SEG_H)
/// символ "пробел"
#define GLYPH_SPACE POLARITY(0)
/// символ "минус"
#define GLYPH_MINUS POLARITY((SEG_G))
/// символ "квадратик"
#define GLYPH_SQUARE_LO POLARITY((SEG_C) | (SEG_D) | (SEG_E) | (SEG_G))
/// символ "градус"
#define GLYPH_SQUARE_HI POLARITY((SEG_A) | (SEG_B) | (SEG_F) | (SEG_G))

/// символ "1"
#define DIGIT_1 POLARITY((SEG_B) | (SEG_C))
/// символ "2"
#define DIGIT_2 POLARITY((SEG_A) | (SEG_B) | (SEG_G) | (SEG_E) | (SEG_D))
/// символ "3"
#define DIGIT_3 POLARITY((SEG_A) | (SEG_B) | (SEG_C) | (SEG_D) | (SEG_G))
/// символ "4"
#define DIGIT_4 POLARITY((SEG_B) | (SEG_C) | (SEG_F) | (SEG_G))
/// символ "5"
#define DIGIT_5 POLARITY((SEG_A) | (SEG_C) | (SEG_D) | (SEG_F) | (SEG_G))
/// символ "6"
#define DIGIT_6 POLARITY((SEG_A) | (SEG_C) | (SEG_D) | (SEG_E) | (SEG_F) | (SEG_G))
/// символ "7"
#define DIGIT_7 POLARITY((SEG_A) | (SEG_B) | (SEG_C))
/// символ "8"
#define DIGIT_8 POLARITY((SEG_A) | (SEG_B) | (SEG_C) | (SEG_D) | (SEG_E) | (SEG_F) | (SEG_G))
/// символ "9"
#define DIGIT_9 POLARITY((SEG_A) | (SEG_B) | (SEG_C) | (SEG_D) | (SEG_F) | (SEG_G))
/// символ "0"
#define DIGIT_0 POLARITY((SEG_A) | (SEG_B) | (SEG_C) | (SEG_D) | (SEG_E) | (SEG_F))
/// символ "A"
#define DIGIT_A POLARITY((SEG_A) | (SEG_B) | (SEG_C) | (SEG_E) | (SEG_F) | (SEG_G))
/// символ "B"
#define DIGIT_B POLARITY((SEG_C) | (SEG_D) | (SEG_E) | (SEG_F) | (SEG_G))
/// символ "C"
#define DIGIT_C POLARITY((SEG_A) | (SEG_D) | (SEG_E) | (SEG_F))
/// символ "D"
#define DIGIT_D POLARITY((SEG_B) | (SEG_C) | (SEG_D) | (SEG_E) | (SEG_G))
/// символ "E"
#define DIGIT_E POLARITY((SEG_A) | (SEG_D) | (SEG_E) | (SEG_F) | (SEG_G))
/// символ "F"
#define DIGIT_F POLARITY((SEG_A) | (SEG_E) | (SEG_F) | (SEG_G))

#define CHAR_A_LOWER (DIGIT_8 ^ SEG_D) /**< Строчная 'a'. */
#define CHAR_A (DIGIT_A) /**< Заглавная 'A'. */
#define CHAR_B_LOWER (DIGIT_6 ^ SEG_A) /**< Строчная 'b'. */
#define CHAR_B (DIGIT_8) /**< Заглавная 'B'. */
#define CHAR_C (DIGIT_C) /**< Заглавная 'C'. */
#define CHAR_C_LOWER (GLYPH_SQUARE_LO ^ SEG_C) /**< Строчная 'c'. */
#define CHAR_D_LOWER (DIGIT_D) /**< Строчная 'd'. */
#define CHAR_D (DIGIT_D) /**< Заглавная 'D'. */
#define CHAR_E_LOWER (DIGIT_E) /**< Строчная 'e'. */
#define CHAR_E (DIGIT_E) /**< Заглавная 'E'. */
#define CHAR_F_LOWER (DIGIT_F) /**< Строчная 'f'. */
#define CHAR_F (DIGIT_F) /**< Заглавная 'F'. */
#define CHAR_G_LOWER (DIGIT_0 ^ SEG_B) /**< Строчная 'g'. */
#define CHAR_G (CHAR_G_LOWER) /**< Заглавная 'G'. */
#define CHAR_H_LOWER (CHAR_B_LOWER ^ SEG_D) /**< Строчная 'h'. */
#define CHAR_H (DIGIT_8 ^ SEG_D ^ SEG_A) /**< Заглавная 'H'. */
#define CHAR_I_LOWER POLARITY(SEG_C) /**< Строчная 'i'. */
#define CHAR_I (DIGIT_1) /**< Заглавная 'I'. */
#define CHAR_J_LOWER (DIGIT_0 ^ SEG_A ^ SEG_F) /**< Строчная 'j'. */
#define CHAR_J (CHAR_J_LOWER) /**< Заглавная 'J'. */
#define CHAR_L_LOWER POLARITY((SEG_D) | (SEG_E) | (SEG_F)) /**< Строчная 'l'. */
#define CHAR_L (CHAR_L_LOWER) /**< Заглавная 'L'. */
#define CHAR_N_LOWER (GLYPH_SQUARE_LO ^ SEG_D) /**< Строчная 'n'. */
#define CHAR_N (CHAR_N_LOWER) /**< Заглавная 'N'. */
#define CHAR_O_LOWER (GLYPH_SQUARE_LO) /**< Строчная 'o'. */
#define CHAR_O (DIGIT_0) /**< Заглавная 'O'. */
#define CHAR_P_LOWER (DIGIT_8 ^ SEG_C ^ SEG_D) /**< Строчная 'p'. */
#define CHAR_P (CHAR_P_LOWER) /**< Заглавная 'P'. */
#define CHAR_R_LOWER (GLYPH_SQUARE_LO ^ SEG_C ^ SEG_D) /**< Строчная 'r'. */
#define CHAR_R (CHAR_R_LOWER) /**< Заглавная 'R'. */
#define CHAR_S_LOWER (DIGIT_5) /**< Строчная 's'. */
#define CHAR_S (CHAR_S_LOWER) /**< Заглавная 'S'. */
#define CHAR_T_LOWER (DIGIT_8 ^ SEG_A ^ SEG_B ^ SEG_C) /**< Строчная 't'. */
#define CHAR_T (CHAR_T_LOWER) /**< Заглавная 'T'. */
#define CHAR_U_LOWER (GLYPH_SQUARE_LO ^ SEG_G) /**< Строчная 'u'. */
#define CHAR_U (DIGIT_0 ^ SEG_A) /**< Заглавная 'U'. */
/// символ "V" (нижние сегменты c,d,e; заглавная и строчная совпадают)
#define CHAR_V POLARITY((SEG_C) | (SEG_D) | (SEG_E))
#define CHAR_V_LOWER (CHAR_V) /**< Строчная 'v'. */
/// символ "-" (только сегмент g; полярность через POLARITY, как у CHAR_V)
#define CHAR_DASH POLARITY(SEG_G)
#define CHAR_Y_LOWER (DIGIT_9 ^ SEG_A) /**< Строчная 'y'. */
#define CHAR_Y (CHAR_Y_LOWER) /**< Заглавная 'Y'. */
#define GLYPH_EQUAL POLARITY(SEG_G | SEG_A) /**< Символ '='. */
/// пустой глиф: все сегменты выключены (гашение ведущих нулей)
#define DIGIT_BLANK GLYPH_SPACE

#endif