#pragma once

#include <stdint.h>

#define ARRAY_LEN(arr) (sizeof(arr) / sizeof((arr)[0]))

/*
 * A letter is a path of `num_points` points.
 * Segment i runs from point i to point i + 1, so there are (num_points - 1) segments,
 * and pen_down[i] says whether the pen touches the paper during segment i.
 * The pen must already be at the first point when drawing starts.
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
static const int32_t a_x[]   = {0, 0,    200,  600,  800,  800, 800, 0  };
static const int32_t a_y[]   = {0, 1000, 1500, 1500, 1000, 0,   800, 800};
static const uint8_t a_pen[] = {1, 1,    1,    1,    1,    0,   1       };
LETTER_CHECK(a);
static const letter_t letter_a = LETTER(a);













