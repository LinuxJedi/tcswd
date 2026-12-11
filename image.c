/* image.c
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

#include "image.h"
#include "util.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

void image_init(struct image *im)
{
    im->data = malloc(MAX_FLASH);
    im->mask = malloc(MAX_FLASH);
    if (!im->data || !im->mask)
        die("out of memory");
    image_clear(im);
}

void image_clear(struct image *im)
{
    memset(im->data, 0xFF, MAX_FLASH);
    memset(im->mask, 0, MAX_FLASH);
    im->lo = MAX_FLASH;
    im->hi = 0;
    im->bytes = 0;
}

int image_put(struct image *im, uint32_t addr, uint8_t b)
{
    uint32_t off;

    if (addr < FLASH_BASE || addr >= FLASH_BASE + MAX_FLASH)
        return -1;
    off = addr - FLASH_BASE;
    if (!im->mask[off])
        im->bytes++;
    im->data[off] = b;
    im->mask[off] = 1;
    if (off < im->lo)
        im->lo = off;
    if (off + 1 > im->hi)
        im->hi = off + 1;
    return 0;
}

static int hexval(const char *s, int n, uint32_t *out)
{
    uint32_t v = 0;

    for (int i = 0; i < n; i++) {
        char c = s[i];

        v <<= 4;
        if (c >= '0' && c <= '9')
            v |= (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f')
            v |= (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F')
            v |= (uint32_t)(c - 'A' + 10);
        else
            return -1;
    }
    *out = v;
    return 0;
}

static void load_hex(struct image *im, const char *path)
{
    FILE *f = fopen(path, "r");
    char line[600];
    uint32_t base = 0;
    int lineno = 0;

    if (!f)
        die("%s: %s", path, strerror(errno));
    while (fgets(line, sizeof(line), f)) {
        uint32_t cnt, addr = 0, type = 0, v, sum = 0;
        size_t len = strcspn(line, "\r\n");

        lineno++;
        line[len] = '\0';
        if (len == 0)
            continue;
        if (line[0] != ':' || len < 11 ||
            hexval(line + 1, 2, &cnt) || len != 11 + cnt * 2)
            die("%s:%d: bad record", path, lineno);
        for (size_t i = 1; i < len; i += 2) {
            if (hexval(line + i, 2, &v))
                die("%s:%d: bad hex digit", path, lineno);
            sum += v;
        }
        if (sum & 0xFF)
            die("%s:%d: bad checksum", path, lineno);
        hexval(line + 3, 4, &addr);
        hexval(line + 7, 2, &type);
        if (type == 0) {
            for (uint32_t i = 0; i < cnt; i++) {
                hexval(line + 9 + i * 2, 2, &v);
                if (image_put(im, base + addr + i, (uint8_t)v) != 0)
                    die("%s:%d: data at 0x%08x is outside the flash", path,
                        lineno, base + addr + i);
            }
        }
        else if (type == 1) {
            break;
        }
        else if (type == 2 && cnt == 2) {
            hexval(line + 9, 4, &v);
            base = v << 4;
        }
        else if (type == 4 && cnt == 2) {
            hexval(line + 9, 4, &v);
            base = v << 16;
        }
    }
    fclose(f);
}

static void load_bin(struct image *im, const char *path, uint32_t addr)
{
    FILE *f = fopen(path, "rb");
    int c;

    if (!f)
        die("%s: %s", path, strerror(errno));
    while ((c = fgetc(f)) != EOF) {
        if (image_put(im, addr, (uint8_t)c) != 0)
            die("%s: data at 0x%08x is outside the flash", path, addr);
        addr++;
    }
    fclose(f);
}

void image_load(struct image *im, const char *path, uint32_t addr)
{
    size_t n = strlen(path);

    image_init(im);
    if (n > 4 && (strcasecmp(path + n - 4, ".hex") == 0 ||
                  strcasecmp(path + n - 4, ".ihx") == 0))
        load_hex(im, path);
    else if (n > 4 && strcasecmp(path + n - 4, ".elf") == 0)
        die("ELF is not supported; convert it with "
            "arm-none-eabi-objcopy -O ihex app.elf app.hex, "
            "or load it from GDB");
    else
        load_bin(im, path, addr);
    if (im->bytes == 0)
        die("%s: no data", path);
}

int image_page_used(const struct image *im, uint32_t poff)
{
    for (uint32_t i = 0; i < PAGE_SIZE; i++)
        if (im->mask[poff + i])
            return 1;
    return 0;
}

int image_page_full(const struct image *im, uint32_t poff)
{
    for (uint32_t i = 0; i < PAGE_SIZE; i++)
        if (!im->mask[poff + i])
            return 0;
    return 1;
}
