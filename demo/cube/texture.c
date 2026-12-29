/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Draws the face textures: a checkerboard in the face's color with a red to
 * the right and green downward gradient, a white frame, four corner marks
 * (red top left, green top right, blue bottom left, yellow bottom right) and
 * a large digit 1 to 6 with a dark outline.  The corner marks and the digits
 * make a flipped or rotated face visible at once.
 */

#include "texture.h"

/* Widths of the frame and corner marks, in texels. */
#define TEXTURE_BORDER		2U
#define TEXTURE_INNER		3U
#define TEXTURE_CORNER		12U
#define TEXTURE_CORNER_LINE	13U

/* The digit glyphs: their size in cells, the texels per cell and the origin of the glyph. */
#define TEXTURE_COLUMNS		5
#define TEXTURE_ROWS		7
#define TEXTURE_SCALE		5
#define TEXTURE_DIGIT_X		19
#define TEXTURE_DIGIT_Y		14

/* The width of the dark outline around a digit, and the side of a checker square as a shift. */
#define TEXTURE_OUTLINE		2
#define TEXTURE_CHECKER		3U

/* How much the gradients raise red and green across the face. */
#define TEXTURE_GRADIENT	76U

/* The digits 1 to 6 as 5 by 7 cells, top row first. */
static const char *const digits[CUBE_TEXTURE_FACES][TEXTURE_ROWS] = {
	{ "..#..", ".##..", "..#..", "..#..", "..#..", "..#..", "#####" },
	{ ".###.", "#...#", "....#", "..##.", ".#...", "#....", "#####" },
	{ "#####", "...#.", "..#..", ".###.", "....#", "#...#", ".###." },
	{ "...#.", "..##.", ".#.#.", "#..#.", "#####", "...#.", "...#." },
	{ "#####", "#....", "####.", "....#", "....#", "#...#", ".###." },
	{ "..##.", ".#...", "#....", "####.", "#...#", "#...#", ".###." }
};

/* The light and dark checker colors of each face. */
static const uint8_t checker_light[CUBE_TEXTURE_FACES][3] = {
	{ 168U,  56U,  52U },
	{  36U, 144U, 168U },
	{  42U, 148U,  72U },
	{ 144U,  48U, 152U },
	{ 168U, 132U,  36U },
	{  44U,  84U, 172U }
};

static const uint8_t checker_dark[CUBE_TEXTURE_FACES][3] = {
	{ 108U,  32U,  30U },
	{  20U,  92U, 114U },
	{  24U,  96U,  44U },
	{  92U,  28U, 102U },
	{ 112U,  86U,  20U },
	{  26U,  52U, 118U }
};

static void texture_texel(uint32_t face, uint32_t x, uint32_t y, uint8_t *texel);
static int texture_corner(uint32_t x, uint32_t y, uint32_t size);
static void texture_set(uint8_t *texel, uint32_t red, uint32_t green, uint32_t blue);
static int texture_digit(uint32_t face, int x, int y);
static int texture_outline(uint32_t face, int x, int y);

/*
 * Fills one face of CUBE_TEXTURE_SIDE squared RGBA8 texels, top row first.
 */
void
cube_texture_fill(
	uint8_t *rgba,
	uint32_t face)
{
	uint32_t x;
	uint32_t y;

	/* Draws every texel. */
	for (y = 0U; y < CUBE_TEXTURE_SIDE; y++) {
		for (x = 0U; x < CUBE_TEXTURE_SIDE; x++)
			texture_texel(face, x, y, rgba + ((size_t)y * CUBE_TEXTURE_SIDE + x) * 4U);
	}

	/* Succeeded: the face is drawn. */
	return;
}

/* Draws one texel of a face. */
static void
texture_texel(
	uint32_t face,
	uint32_t x,
	uint32_t y,
	uint8_t *texel)
{
	uint32_t red;
	uint32_t green;
	uint32_t blue;
	uint32_t square;
	const uint8_t *base;
	int frame;
	int on_digit;
	int on_outline;

	/* The checkerboard in the face's color, with the two gradients. */
	square = ((x >> TEXTURE_CHECKER) ^ (y >> TEXTURE_CHECKER)) & 1U;
	base = checker_light[face];
	if (square != 0U)
		base = checker_dark[face];
	red = base[0] + (x * TEXTURE_GRADIENT) / (CUBE_TEXTURE_SIDE - 1U);
	green = base[1] + (y * TEXTURE_GRADIENT) / (CUBE_TEXTURE_SIDE - 1U);
	blue = base[2];

	/* The white frame at the edge. */
	if (x < TEXTURE_BORDER || y < TEXTURE_BORDER ||
	    x >= CUBE_TEXTURE_SIDE - TEXTURE_BORDER || y >= CUBE_TEXTURE_SIDE - TEXTURE_BORDER) {
		texture_set(texel, 244U, 244U, 244U);
		return;
	}

	/* The four corner marks. */
	if (x < TEXTURE_CORNER && y < TEXTURE_CORNER) {
		texture_set(texel, 248U, 28U, 28U);
		return;
	}
	if (x >= CUBE_TEXTURE_SIDE - TEXTURE_CORNER && y < TEXTURE_CORNER) {
		texture_set(texel, 28U, 232U, 48U);
		return;
	}
	if (x < TEXTURE_CORNER && y >= CUBE_TEXTURE_SIDE - TEXTURE_CORNER) {
		texture_set(texel, 32U, 72U, 248U);
		return;
	}
	if (x >= CUBE_TEXTURE_SIDE - TEXTURE_CORNER && y >= CUBE_TEXTURE_SIDE - TEXTURE_CORNER) {
		texture_set(texel, 248U, 232U, 28U);
		return;
	}

	/* A dark line separates the frame and the marks from the body. */
	frame = texture_corner(x, y, TEXTURE_CORNER_LINE);
	if (x < TEXTURE_INNER || y < TEXTURE_INNER ||
	    x >= CUBE_TEXTURE_SIDE - TEXTURE_INNER || y >= CUBE_TEXTURE_SIDE - TEXTURE_INNER ||
	    frame != 0) {
		texture_set(texel, 20U, 20U, 28U);
		return;
	}

	/* The digit, with a dark outline around it. */
	on_digit = texture_digit(face, (int)x, (int)y);
	if (on_digit != 0) {
		texture_set(texel, 252U, 252U, 252U);
		return;
	}
	on_outline = texture_outline(face, (int)x, (int)y);
	if (on_outline != 0) {
		texture_set(texel, 18U, 18U, 24U);
		return;
	}
	texture_set(texel, red, green, blue);

	/* Succeeded: the texel is drawn. */
	return;
}

/* Reports nonzero inside any of the four corner squares of the given size. */
static int
texture_corner(
	uint32_t x,
	uint32_t y,
	uint32_t size)
{
	/* The point must be near a vertical edge and near a horizontal edge. */
	if (x >= size && x < CUBE_TEXTURE_SIDE - size)
		return 0;
	if (y >= size && y < CUBE_TEXTURE_SIDE - size)
		return 0;

	/* It is in a corner. */
	return 1;
}

/* Stores an opaque color, clamping each channel to 255. */
static void
texture_set(
	uint8_t *texel,
	uint32_t red,
	uint32_t green,
	uint32_t blue)
{
	/* Red, green, blue, alpha in memory order. */
	texel[0] = (uint8_t)(red > 255U ? 255U : red);
	texel[1] = (uint8_t)(green > 255U ? 255U : green);
	texel[2] = (uint8_t)(blue > 255U ? 255U : blue);
	texel[3] = 255U;

	/* Succeeded: the texel is stored. */
	return;
}

/* Reports nonzero on a texel that belongs to the face's digit. */
static int
texture_digit(
	uint32_t face,
	int x,
	int y)
{
	int column;
	int row;

	/* Outside the scaled glyph there is no digit. */
	if (x < TEXTURE_DIGIT_X || x >= TEXTURE_DIGIT_X + TEXTURE_COLUMNS * TEXTURE_SCALE)
		return 0;
	if (y < TEXTURE_DIGIT_Y || y >= TEXTURE_DIGIT_Y + TEXTURE_ROWS * TEXTURE_SCALE)
		return 0;

	/* The cell of the glyph under the texel. */
	column = (x - TEXTURE_DIGIT_X) / TEXTURE_SCALE;
	row = (y - TEXTURE_DIGIT_Y) / TEXTURE_SCALE;
	if (digits[face][row][column] != '#')
		return 0;

	/* The texel is part of the digit. */
	return 1;
}

/* Reports nonzero on a texel within the outline width of the digit. */
static int
texture_outline(
	uint32_t face,
	int x,
	int y)
{
	int dx;
	int dy;
	int hit;

	/* Looks for a digit texel nearby. */
	for (dy = -TEXTURE_OUTLINE; dy <= TEXTURE_OUTLINE; dy++) {
		for (dx = -TEXTURE_OUTLINE; dx <= TEXTURE_OUTLINE; dx++) {
			hit = texture_digit(face, x + dx, y + dy);
			if (hit != 0)
				return 1;
		}
	}

	/* No digit nearby. */
	return 0;
}
