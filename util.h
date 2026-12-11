/* util.h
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

#ifndef TCSWD_UTIL_H
#define TCSWD_UTIL_H

#include <setjmp.h>
#include <stdint.h>

extern int verbose;

/* When die_jmp is set, die() jumps there instead of exiting, with the
 * message in die_msg. The GDB server uses this to turn a failure into an
 * error reply. */
extern jmp_buf *die_jmp;
extern char die_msg[256];

void die(const char *fmt, ...)
    __attribute__((noreturn, format(printf, 1, 2)));
double now(void);

static inline uint32_t le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void put_le32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16);
    p[3] = (uint8_t)(v >> 24);
}

#endif
