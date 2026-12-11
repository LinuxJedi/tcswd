/* image.h
 *
 * Copyright (C) 2026 Andrew Hutchings <andrew@linuxjedi.co.uk>
 *
 * This file is part of tcswd.
 *
 * tcswd is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 3 of the License, or
 * (at your option) any later version.
 *
 * tcswd is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef TCSWD_IMAGE_H
#define TCSWD_IMAGE_H

#include <stdint.h>

#define FLASH_BASE  0x08000000u
#define PAGE_SIZE   0x2000u
#define MAX_FLASH   (2u * 1024u * 1024u)

/* A flash image: data and a mask of which bytes are set, indexed by
 * offset from FLASH_BASE. */
struct image {
    uint8_t *data;
    uint8_t *mask;
    uint32_t lo, hi;  /* offsets of the first and last+1 bytes */
    uint32_t bytes;
};

void image_init(struct image *im);
void image_clear(struct image *im);
/* Returns -1 if addr is outside the flash */
int image_put(struct image *im, uint32_t addr, uint8_t b);
/* Load Intel HEX (.hex/.ihx) or raw binary at addr; dies on errors */
void image_load(struct image *im, const char *path, uint32_t addr);
int image_page_used(const struct image *im, uint32_t poff);
int image_page_full(const struct image *im, uint32_t poff);

#endif
