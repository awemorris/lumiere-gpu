/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The six face textures of the cube, generated at start-up.
 */

#ifndef CUBE_TEXTURE_H
#define CUBE_TEXTURE_H

#include <stddef.h>
#include <stdint.h>

/* The side of one face texture, the number of faces and the size of one face in bytes. */
#define CUBE_TEXTURE_SIDE	64U
#define CUBE_TEXTURE_FACES	6U
#define CUBE_TEXTURE_BYTES	(CUBE_TEXTURE_SIDE * CUBE_TEXTURE_SIDE * 4U)

void cube_texture_fill(uint8_t *rgba, uint32_t face);

#endif
