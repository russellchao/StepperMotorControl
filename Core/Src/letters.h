#pragma once

#include <stdint.h>

#define ARRAY_LEN(arr) (sizeof(arr) / sizeof((arr)[0]))

/* Every letter fits in a LETTER_WIDTH x LETTER_HEIGHT box (in motor steps) */
#define LETTER_WIDTH   800
#define LETTER_HEIGHT  1600
#define LETTER_ADVANCE 900    /* each letter ends here: LETTER_WIDTH + a 100-step gap */

/*
 * A letter is a path of `num_points` points.
 * Segment i runs from point i to point i + 1, so there are (num_points - 1) segments,
 * and pen_down[i] says whether the pen touches the paper during segment i.
 *
 * Convention for every letter:
 *   - starts at (0, 0), the bottom-left corner of its box
 *   - ends at (LETTER_ADVANCE, 0) = (900, 0) with the pen up, 100 steps past its box,
 *     which is exactly where the next letter starts. Letters in a word can be drawn back to back.
 */
typedef struct {
	const int32_t *x;
	const int32_t *y;
	const uint8_t *pen_down;     /* length: num_points - 1 */
	uint32_t       num_points;   /* length of x and y */
} letter_t;

/* Compile-time check that a letter's arrays have matching lengths */
#define LETTER_CHECK(name) \
	_Static_assert(ARRAY_LEN(name##_x) == ARRAY_LEN(name##_y), #name ": x and y must be the same length"); \
	_Static_assert(ARRAY_LEN(name##_pen) == ARRAY_LEN(name##_x) - 1, #name ": pen_down must be one shorter than x and y")

/* Builds a letter_t from name_x, name_y and name_pen */
#define LETTER(name) { name##_x, name##_y, name##_pen, (uint32_t)ARRAY_LEN(name##_x) }

/* ---------------------------------- A ---------------------------------- */
static const int32_t a_x[]   = {0, 0,    200,  600,  800,  800, 800, 0,   900};
static const int32_t a_y[]   = {0, 1000, 1600, 1600, 1000, 0,   800, 800, 0};
static const uint8_t a_pen[] = {1, 1,    1,    1,    1,    0,   1,   0};
LETTER_CHECK(a);
static const letter_t letter_A = LETTER(a);

/* ---------------------------------- B ---------------------------------- */
static const int32_t b_x[]   = {0, 0,    550,  750,  750,  550, 0,   600, 800, 800, 600, 0, 900};
static const int32_t b_y[]   = {0, 1600, 1600, 1400, 1000, 800, 800, 800, 600, 200, 0,   0, 0};
static const uint8_t b_pen[] = {1, 1,    1,    1,    1,    1,   1,   1,   1,   1,   1,   0};
LETTER_CHECK(b);
static const letter_t letter_B = LETTER(b);

/* ---------------------------------- C ---------------------------------- */
static const int32_t c_x[]   = {0, 800,  600,  200,  0,    0,   200, 600, 800, 900};
static const int32_t c_y[]   = {0, 1400, 1600, 1600, 1400, 200, 0,   0,   200, 0};
static const uint8_t c_pen[] = {0, 1,    1,    1,    1,    1,   1,   1,   0};
LETTER_CHECK(c);
static const letter_t letter_C = LETTER(c);

/* ---------------------------------- D ---------------------------------- */
static const int32_t d_x[]   = {0, 0,    500,  800,  800, 500, 0, 900};
static const int32_t d_y[]   = {0, 1600, 1600, 1300, 300, 0,   0, 0};
static const uint8_t d_pen[] = {1, 1,    1,    1,    1,   1,   0};
LETTER_CHECK(d);
static const letter_t letter_D = LETTER(d);

/* ---------------------------------- E ---------------------------------- */
static const int32_t e_x[]   = {0, 800,  800,  0,    0, 800, 800, 550, 0,   900};
static const int32_t e_y[]   = {0, 1400, 1600, 1600, 0, 0,   200, 800, 800, 0};
static const uint8_t e_pen[] = {0, 1,    1,    1,    1, 1,   0,   1,   0};
LETTER_CHECK(e);
static const letter_t letter_E = LETTER(e);

/* ---------------------------------- F ---------------------------------- */
static const int32_t f_x[]   = {0, 800,  800,  0,    0, 550, 0,   900};
static const int32_t f_y[]   = {0, 1400, 1600, 1600, 0, 800, 800, 0};
static const uint8_t f_pen[] = {0, 1,    1,    1,    0, 1,   0};
LETTER_CHECK(f);
static const letter_t letter_F = LETTER(f);

/* ---------------------------------- G ---------------------------------- */
static const int32_t g_x[]   = {0, 800,  600,  200,  0,    0,   200, 600, 800, 800, 450, 900};
static const int32_t g_y[]   = {0, 1400, 1600, 1600, 1400, 200, 0,   0,   200, 700, 700, 0};
static const uint8_t g_pen[] = {0, 1,    1,    1,    1,    1,   1,   1,   1,   1,   0};
LETTER_CHECK(g);
static const letter_t letter_G = LETTER(g);

/* ---------------------------------- H ---------------------------------- */
static const int32_t h_x[]   = {0, 0,    0,   800, 800,  800, 900};
static const int32_t h_y[]   = {0, 1600, 750, 850, 1600, 0,   0};
static const uint8_t h_pen[] = {1, 1,    1,   1,   1,    0};
LETTER_CHECK(h);
static const letter_t letter_H = LETTER(h);

/* ---------------------------------- I ---------------------------------- */
static const int32_t i_x[]   = {0, 100, 700, 400, 400,  100,  700,  900};
static const int32_t i_y[]   = {0, 0,   0,   0,   1600, 1600, 1600, 0};
static const uint8_t i_pen[] = {0, 1,   1,   1,   1,    1,    0};
LETTER_CHECK(i);
static const letter_t letter_I = LETTER(i);

/* ---------------------------------- J ---------------------------------- */
static const int32_t j_x[]   = {0, 300,  800,  650,  650, 450, 200, 0,   0,   900};
static const int32_t j_y[]   = {0, 1600, 1600, 1600, 200, 0,   0,   200, 500, 0};
static const uint8_t j_pen[] = {0, 1,    1,    1,    1,   1,   1,   1,   0};
LETTER_CHECK(j);
static const letter_t letter_J = LETTER(j);

/* ---------------------------------- K ---------------------------------- */
static const int32_t k_x[]   = {0, 0,    800,  0,   300,  800, 900};
static const int32_t k_y[]   = {0, 1600, 1600, 800, 1100, 0,   0};
static const uint8_t k_pen[] = {1, 0,    1,    1,   1,    0};
LETTER_CHECK(k);
static const letter_t letter_K = LETTER(k);

/* ---------------------------------- L ---------------------------------- */
static const int32_t l_x[]   = {0, 0,    0, 800, 800, 900};
static const int32_t l_y[]   = {0, 1600, 0, 0,   250, 0};
static const uint8_t l_pen[] = {0, 1,    1, 1,   0};
LETTER_CHECK(l);
static const letter_t letter_L = LETTER(l);

/* ---------------------------------- M ---------------------------------- */
static const int32_t m_x[]   = {0, 100,  400, 700,  800, 900};
static const int32_t m_y[]   = {0, 1600, 600, 1600, 0,   0};
static const uint8_t m_pen[] = {1, 1,    1,   1,    0};
LETTER_CHECK(m);
static const letter_t letter_M = LETTER(m);

/* ---------------------------------- N ---------------------------------- */
static const int32_t n_x[]   = {0, 0,    800, 800,  900};
static const int32_t n_y[]   = {0, 1600, 0,   1600, 0};
static const uint8_t n_pen[] = {1, 1,    1,   0};
LETTER_CHECK(n);
static const letter_t letter_N = LETTER(n);

/* ---------------------------------- O ---------------------------------- */
static const int32_t o_x[]   = {0, 250, 550, 800, 800,  550,  250,  0,    0,   250, 900};
static const int32_t o_y[]   = {0, 0,   0,   250, 1350, 1600, 1600, 1350, 250, 0,   0};
static const uint8_t o_pen[] = {0, 1,   1,   1,   1,    1,    1,    1,    1,   0};
LETTER_CHECK(o);
static const letter_t letter_O = LETTER(o);

/* ---------------------------------- P ---------------------------------- */
static const int32_t p_x[]   = {0, 0,    600,  800,  800, 600, 0,   900};
static const int32_t p_y[]   = {0, 1600, 1600, 1400, 950, 750, 750, 0};
static const uint8_t p_pen[] = {1, 1,    1,    1,    1,   1,   0};
LETTER_CHECK(p);
static const letter_t letter_P = LETTER(p);

/* ---------------------------------- Q ---------------------------------- */
static const int32_t q_x[]   = {0, 250, 550, 800, 800,  550,  250,  0,    0,   250, 450, 800, 900};
static const int32_t q_y[]   = {0, 0,   0,   250, 1350, 1600, 1600, 1350, 250, 0,   400, 0,   0};
static const uint8_t q_pen[] = {0, 1,   1,   1,   1,    1,    1,    1,    1,   0,   1,   0};
LETTER_CHECK(q);
static const letter_t letter_Q = LETTER(q);

/* ---------------------------------- R ---------------------------------- */
static const int32_t r_x[]   = {0, 0,    600,  800,  800, 600, 0,   350, 800, 900};
static const int32_t r_y[]   = {0, 1600, 1600, 1400, 950, 750, 750, 750, 0,   0};
static const uint8_t r_pen[] = {1, 1,    1,    1,    1,   1,   1,   1,   0};
LETTER_CHECK(r);
static const letter_t letter_R = LETTER(r);

/* ---------------------------------- S ---------------------------------- */
static const int32_t s_x[]   = {0, 800,  600,  200,  0,    0,    200, 600, 800, 800, 600, 200, 0,   900};
static const int32_t s_y[]   = {0, 1400, 1600, 1600, 1400, 1000, 800, 800, 600, 200, 0,   0,   200, 0};
static const uint8_t s_pen[] = {0, 1,    1,    1,    1,    1,    1,   1,   1,   1,   1,   1,   0};
LETTER_CHECK(s);
static const letter_t letter_S = LETTER(s);

/* ---------------------------------- T ---------------------------------- */
static const int32_t t_x[]   = {0, 0,    0,    800,  800,  400,  400, 900};
static const int32_t t_y[]   = {0, 1400, 1600, 1600, 1400, 1600, 0,   0};
static const uint8_t t_pen[] = {0, 1,    1,    1,    0,    1,    0};
LETTER_CHECK(t);
static const letter_t letter_T = LETTER(t);

/* ---------------------------------- U ---------------------------------- */
static const int32_t u_x[]   = {0, 0,    0,   250, 550, 800, 800,  900};
static const int32_t u_y[]   = {0, 1600, 250, 0,   0,   250, 1600, 0};
static const uint8_t u_pen[] = {0, 1,    1,   1,   1,   1,   0};
LETTER_CHECK(u);
static const letter_t letter_U = LETTER(u);

/* ---------------------------------- V ---------------------------------- */
static const int32_t v_x[]   = {0, 0,    400, 800,  900};
static const int32_t v_y[]   = {0, 1600, 0,   1600, 0};
static const uint8_t v_pen[] = {0, 1,    1,   0};
LETTER_CHECK(v);
static const letter_t letter_V = LETTER(v);

/* ---------------------------------- W ---------------------------------- */
static const int32_t w_x[]   = {0, 0,    200, 400,  600, 800,  900};
static const int32_t w_y[]   = {0, 1600, 0,   1000, 0,   1600, 0};
static const uint8_t w_pen[] = {0, 1,    1,   1,    1,   0};
LETTER_CHECK(w);
static const letter_t letter_W = LETTER(w);

/* ---------------------------------- X ---------------------------------- */
static const int32_t x_x[]   = {0, 800,  0,    800, 900};
static const int32_t x_y[]   = {0, 1600, 1600, 0,   0};
static const uint8_t x_pen[] = {1, 0,    1,    0};
LETTER_CHECK(x);
static const letter_t letter_X = LETTER(x);

/* ---------------------------------- Y ---------------------------------- */
static const int32_t y_x[]   = {0, 0,    400, 800,  400, 400, 900};
static const int32_t y_y[]   = {0, 1600, 800, 1600, 800, 0,   0};
static const uint8_t y_pen[] = {0, 1,    1,   1,    1,   0};
LETTER_CHECK(y);
static const letter_t letter_Y = LETTER(y);

/* ---------------------------------- Z ---------------------------------- */
static const int32_t z_x[]   = {0, 0,    0,    800,  0, 800, 800, 900};
static const int32_t z_y[]   = {0, 1400, 1600, 1600, 0, 0,   200, 0};
static const uint8_t z_pen[] = {0, 1,    1,    1,    1, 1,   0};
LETTER_CHECK(z);
static const letter_t letter_Z = LETTER(z);

/* Lookup table, indexed by letter: alphabet[0] = A ... alphabet[25] = Z */
static const letter_t *const alphabet[26] = {
	&letter_A, &letter_B, &letter_C, &letter_D, &letter_E, &letter_F, &letter_G, &letter_H, &letter_I, &letter_J, &letter_K, &letter_L, &letter_M,
	&letter_N, &letter_O, &letter_P, &letter_Q, &letter_R, &letter_S, &letter_T, &letter_U, &letter_V, &letter_W, &letter_X, &letter_Y, &letter_Z
};

/* Returns the letter for 'A'-'Z' or 'a'-'z', or NULL for anything else (e.g. a space) */
static inline const letter_t *letter_for_char(char c)
{
	if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
	if (c >= 'A' && c <= 'Z') return alphabet[c - 'A'];
	return (const letter_t *)0;
}
