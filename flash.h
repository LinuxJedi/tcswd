/* flash.h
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

/* STM32U5 flash programming through the non-secure flash registers, with
 * the core halted. */

#ifndef TCSWD_FLASH_H
#define TCSWD_FLASH_H

#include "image.h"

#include <stdint.h>
#include <stdio.h>

struct flash_info {
    uint32_t idcode;
    uint32_t flash_size;
    uint32_t bank_size;
    uint32_t optr;
};

/* Time allowed to program a quad-word, and a burst of 8 */
extern unsigned flash_qw_delay_us;
extern unsigned flash_burst_delay_us;

void flash_probe(struct flash_info *t);
void flash_print_info(const struct flash_info *t, FILE *out);
/* Dies if the flash cannot be programmed (RDP, TrustZone, layout) */
void flash_check(const struct flash_info *t);
/* Erase and program every page that holds image data, and every page
 * flagged in erase (indexed by page, may be NULL). Bytes outside the image
 * are kept, except in flagged pages, which start out erased. The core
 * must be halted. Progress goes to out if it is not NULL. Dies on
 * failure. */
void flash_image(const struct flash_info *t, const struct image *im,
                 const uint8_t *erase, FILE *out);
/* Returns the number of bytes that differ */
int flash_verify(const struct image *im, FILE *out);

/* Run the target from MSIS at 24 MHz instead of the 4 MHz reset clock,
 * which makes the AP faster. Only done when the target runs from MSIS
 * (as after a reset); returns -1 otherwise. flash_image() does this
 * itself if it was not done. */
int stm32_clock_boost(void);
void stm32_clock_restore(void);

/* Configure DBGMCU so the debug connection survives Stop and Standby and
 * the watchdogs stop while the core is halted */
void stm32_debug_setup(void);

#endif
