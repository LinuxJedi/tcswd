/* main.c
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

/* tcswd: flash and debug an STM32U5 over SWD through a Tag-Connect
 * TC2030 FT232H cable, by bit-banging SWD on the cable's JTAG pins. */

#include "cortexm.h"
#include "flash.h"
#include "gdb.h"
#include "image.h"
#include "swd.h"
#include "util.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static uint32_t parse_u32(const char *s)
{
    char *end;
    unsigned long v;

    errno = 0;
    v = strtoul(s, &end, 0);
    if (errno || *end || v > 0xFFFFFFFFul)
        die("bad number: %s", s);
    return (uint32_t)v;
}

static void usage(void)
{
    fprintf(stderr,
        "usage: tcswd [options] <command> [args]\n"
        "\n"
        "commands:\n"
        "  info                       show the target IDs and flash options\n"
        "  flash FILE [ADDR]          erase, program, verify, reset\n"
        "  verify FILE [ADDR]         compare FILE with the flash\n"
        "  read ADDR LEN OUT.bin      read memory to a file\n"
        "  reset                      pulse nRESET and let the target run\n"
        "  halt                       reset the target and halt it\n"
        "  rd ADDR                    read a word\n"
        "  wr ADDR VALUE              write a word\n"
        "  gdb                        run a GDB server on localhost\n"
        "\n"
        "FILE is Intel HEX (.hex) or raw binary, loaded at ADDR\n"
        "(default 0x08000000).\n"
        "\n"
        "options:\n"
        "  -s SERIAL   adapter serial (default: first Tag-Connect FT232H)\n"
        "  -p PORT     GDB server port (default 3333)\n"
        "  -f KHZ      SWCLK frequency (default 10000)\n"
        "  -n          do not reset the target after flashing\n"
        "  -V          do not verify after flashing\n"
        "  -d QW[,BURST]  time allowed to program a quad-word and a burst\n"
        "              of 8, in us (default 150,480)\n"
        "  -v          verbose (twice for the GDB packets)\n");
    exit(2);
}

static void parse_delays(const char *s)
{
    char *end;

    flash_qw_delay_us = (unsigned)strtoul(s, &end, 0);
    if (*end == ',')
        flash_burst_delay_us = (unsigned)strtoul(end + 1, &end, 0);
    if (*end || flash_qw_delay_us == 0 || flash_burst_delay_us == 0)
        die("bad delays: %s", s);
}

static void cmd_flash(const char *path, uint32_t addr, int do_verify,
                      int do_reset)
{
    struct flash_info t;
    struct image im;

    image_load(&im, path, addr);
    reset_halt();
    flash_probe(&t);
    /* Keep the faster clock for the verify too */
    stm32_clock_boost();
    flash_image(&t, &im, NULL, stdout);
    if (do_verify) {
        double t0 = now();
        int bad = flash_verify(&im, stdout);

        if (bad)
            die("verify FAILED: %d bytes differ", bad);
        printf("  verified in %.1f s\n", now() - t0);
    }
    stm32_clock_restore();
    if (do_reset) {
        reset_run();
        printf("  target reset and running\n");
    }
}

static void cmd_verify(const char *path, uint32_t addr)
{
    struct image im;
    double t0;
    int bad;

    image_load(&im, path, addr);
    t0 = now();
    bad = flash_verify(&im, stdout);
    if (bad)
        die("verify FAILED: %d of %u bytes differ", bad, im.bytes);
    printf("verify OK: %u bytes, 0x%08x-0x%08x, %.1f s\n", im.bytes,
           FLASH_BASE + im.lo, FLASH_BASE + im.hi, now() - t0);
}

static void cmd_read(uint32_t addr, uint32_t len, const char *path)
{
    uint8_t *buf = malloc(len ? len : 1);
    FILE *f;

    if (!buf)
        die("out of memory");
    if (mem_read(addr, buf, len) != 0)
        die("read failed");
    f = fopen(path, "wb");
    if (!f)
        die("%s: %s", path, strerror(errno));
    if (fwrite(buf, 1, len, f) != len || fclose(f) != 0)
        die("%s: write failed", path);
    free(buf);
    printf("read %u bytes from 0x%08x to %s\n", len, addr, path);
}

int main(int argc, char **argv)
{
    const char *serial = NULL;
    int do_reset = 1, do_verify = 1, port = 3333, opt;

    while ((opt = getopt(argc, argv, "s:p:f:nVd:vh")) != -1) {
        switch (opt) {
        case 's': serial = optarg; break;
        case 'p': port = (int)parse_u32(optarg); break;
        case 'n': do_reset = 0; break;
        case 'V': do_verify = 0; break;
        case 'f': swd_set_clock(parse_u32(optarg)); break;
        case 'd': parse_delays(optarg); break;
        case 'v': verbose++; break;
        default: usage();
        }
    }
    argc -= optind;
    argv += optind;
    if (argc < 1)
        usage();
    if (port <= 0 || port > 65535)
        die("bad port %d", port);

    adapter_open(serial);

    if (strcmp(argv[0], "reset") == 0 && argc == 1) {
        /* nRESET works without an SWD connection */
        if (swd_connect(1) == 0)
            reset_run();
        else
            nrst_pulse(5);
        printf("target reset\n");
        return 0;
    }

    if (swd_connect(0) != 0) {
        /* The firmware may have taken the SWD pins or gone to sleep */
        fprintf(stderr, "tcswd: retrying under reset\n");
        if (cm_connect_under_reset() != 0)
            die("no SWD connection");
    }

    if (strcmp(argv[0], "info") == 0 && argc == 1) {
        struct flash_info t;

        flash_probe(&t);
        flash_print_info(&t, stdout);
    }
    else if (strcmp(argv[0], "flash") == 0 && (argc == 2 || argc == 3)) {
        cmd_flash(argv[1], argc == 3 ? parse_u32(argv[2]) : FLASH_BASE,
                  do_verify, do_reset);
    }
    else if (strcmp(argv[0], "verify") == 0 && (argc == 2 || argc == 3)) {
        cmd_verify(argv[1], argc == 3 ? parse_u32(argv[2]) : FLASH_BASE);
    }
    else if (strcmp(argv[0], "rd") == 0 && argc == 2) {
        uint32_t addr = parse_u32(argv[1]);

        printf("0x%08x: 0x%08x\n", addr, rd32_or_die(addr));
    }
    else if (strcmp(argv[0], "wr") == 0 && argc == 3) {
        wr32_or_die(parse_u32(argv[1]), parse_u32(argv[2]));
    }
    else if (strcmp(argv[0], "halt") == 0 && argc == 1) {
        reset_halt();
        printf("target reset and halted\n");
    }
    else if (strcmp(argv[0], "read") == 0 && argc == 4) {
        cmd_read(parse_u32(argv[1]), parse_u32(argv[2]), argv[3]);
    }
    else if (strcmp(argv[0], "gdb") == 0 && argc == 1) {
        gdb_serve(port);
    }
    else {
        usage();
    }
    return 0;
}
