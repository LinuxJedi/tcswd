/* gdb.c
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

/* A GDB remote serial protocol server for one Cortex-M core, all-stop,
 * one connection at a time. Breakpoints use the FPB, watchpoints the DWT,
 * and "load" programs the flash through the vFlash packets. */

#include "gdb.h"
#include "cortexm.h"
#include "flash.h"
#include "image.h"
#include "swd.h"
#include "util.h"

#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

/* Largest packet GDB may send us, as advertised in qSupported */
#define PACKET_SIZE 0x1000
#define BUF_SIZE    (PACKET_SIZE + 64)

#define SIGINT_NUM  2
#define SIGTRAP_NUM 5
#define SIGSEGV_NUM 11

/* Raw register values read in one batch: the core registers by DCRSR
 * selector 0-18, the CONTROL/FAULTMASK/BASEPRI/PRIMASK word, then S0-S31
 * and FPSCR when there is an FPU. */
#define RAW_SPECIAL 19
#define RAW_S0      20
#define RAW_FPSCR   52
#define RAW_MAX     53

/* GDB register numbers, in the order of the target description */
#define GREG_PRIMASK 19
#define GREG_D0      23
#define GREG_FPSCR   39

static int cfd = -1;
static int noack;
static int pending_break;
static volatile sig_atomic_t stop_requested;
static uint8_t inbuf[4096];
static size_t inlen, inpos;
static char pkt[BUF_SIZE + 1];
static size_t plen;
static char obuf[2 * BUF_SIZE + 8];

static int has_fpu;
static int nregs;
static uint8_t raw_sel[RAW_MAX];
static int nraw;
static char xml_target[8192];
static char xml_memmap[1024];

static struct flash_info finfo;
static struct image fimg;
static int fimg_ready;
static uint8_t ferase[MAX_FLASH / PAGE_SIZE];
static int flashing;

static uint32_t crc_table[256];

/* ---- packet I/O --------------------------------------------------------- */

static void on_sigint(int sig)
{
    (void)sig;
    if (stop_requested)
        _exit(130);
    stop_requested = 1;
}

/* Next byte from GDB. timeout_ms < 0 waits for ever. Returns -1 on EOF,
 * an error or a stop request, and -2 on timeout. */
static int gdb_getc(int timeout_ms)
{
    while (inpos == inlen) {
        ssize_t n;

        if (stop_requested)
            return -1;
        if (timeout_ms >= 0) {
            fd_set fds;
            struct timeval tv;
            int r;

            tv.tv_sec = timeout_ms / 1000;
            tv.tv_usec = (timeout_ms % 1000) * 1000;
            FD_ZERO(&fds);
            FD_SET(cfd, &fds);
            r = select(cfd + 1, &fds, NULL, NULL, &tv);
            if (r == 0)
                return -2;
            if (r < 0) {
                if (errno == EINTR)
                    return stop_requested ? -1 : -2;
                return -1;
            }
        }
        n = recv(cfd, inbuf, sizeof(inbuf), 0);
        if (n < 0 && errno == EINTR)
            continue;
        if (n <= 0)
            return -1;
        inlen = (size_t)n;
        inpos = 0;
    }
    return inbuf[inpos++];
}

static void send_raw(const char *p, size_t n)
{
    while (n) {
        ssize_t r = send(cfd, p, n, 0);

        if (r < 0) {
            if (errno == EINTR)
                continue;
            return;
        }
        p += r;
        n -= (size_t)r;
    }
}

static int hexval(int c)
{
    if (c >= '0' && c <= '9')
        return c - '0';
    if (c >= 'a' && c <= 'f')
        return c - 'a' + 10;
    if (c >= 'A' && c <= 'F')
        return c - 'A' + 10;
    return -1;
}

/* Read one packet into pkt, unescaped and NUL terminated. Returns its
 * length, -1 on EOF, or -3 for an interrupt (0x03) outside a packet. */
static int get_packet(void)
{
    for (;;) {
        uint8_t sum = 0;
        size_t n = 0;
        int c, hi, lo, over = 0;

        do {
            c = gdb_getc(-1);
            if (c < 0)
                return -1;
            if (c == 0x03)
                return -3;
        } while (c != '$');
        for (;;) {
            c = gdb_getc(-1);
            if (c < 0)
                return -1;
            if (c == '#')
                break;
            if (c == '$') {
                n = 0;
                sum = 0;
                over = 0;
                continue;
            }
            sum = (uint8_t)(sum + c);
            if (c == '}') {
                c = gdb_getc(-1);
                if (c < 0)
                    return -1;
                sum = (uint8_t)(sum + c);
                c ^= 0x20;
            }
            if (n < sizeof(pkt) - 1)
                pkt[n++] = (char)c;
            else
                over = 1;
        }
        hi = gdb_getc(-1);
        lo = gdb_getc(-1);
        if (hi < 0 || lo < 0)
            return -1;
        if (!noack) {
            if (over || hexval(hi) < 0 || hexval(lo) < 0 ||
                ((hexval(hi) << 4) | hexval(lo)) != sum) {
                send_raw("-", 1);
                continue;
            }
            send_raw("+", 1);
        }
        pkt[n] = '\0';
        plen = n;
        if (verbose > 1)
            fprintf(stderr, "gdb> %.*s\n", (int)(n > 80 ? 80 : n), pkt);
        return (int)n;
    }
}

static void put_packet_n(const char *d, size_t n)
{
    size_t o = 0;
    uint8_t sum = 0;

    obuf[o++] = '$';
    for (size_t i = 0; i < n; i++) {
        char c = d[i];

        if (c == '$' || c == '#' || c == '}' || c == '*') {
            obuf[o++] = '}';
            sum = (uint8_t)(sum + '}');
            c ^= 0x20;
        }
        obuf[o++] = c;
        sum = (uint8_t)(sum + (uint8_t)c);
    }
    o += (size_t)snprintf(obuf + o, 4, "#%02x", sum);
    if (verbose > 1)
        fprintf(stderr, "gdb< %.*s\n", (int)(n > 80 ? 80 : n), d);
    for (int tries = 0; tries < 5; tries++) {
        send_raw(obuf, o);
        if (noack)
            return;
        for (;;) {
            int c = gdb_getc(2000);

            if (c == '+' || c < 0)
                return;
            if (c == '-')
                break;
            if (c == 0x03)
                pending_break = 1;
        }
    }
}

static void put_packet(const char *s)
{
    put_packet_n(s, strlen(s));
}

static void put_error(void)
{
    put_packet("E01");
}

static uint32_t parse_hex(const char **pp)
{
    const char *p = *pp;
    uint32_t v = 0;
    int d;

    while ((d = hexval(*p)) >= 0) {
        v = (v << 4) | (uint32_t)d;
        p++;
    }
    *pp = p;
    return v;
}

/* Parse "ADDR,LEN" and return the character after it */
static int parse_addr_len(const char **pp, uint32_t *addr, uint32_t *len)
{
    const char *p = *pp;

    *addr = parse_hex(&p);
    if (*p != ',')
        return -1;
    p++;
    *len = parse_hex(&p);
    *pp = p;
    return 0;
}

static void to_hex(char *out, const uint8_t *in, size_t n)
{
    static const char digits[] = "0123456789abcdef";

    for (size_t i = 0; i < n; i++) {
        out[2 * i] = digits[in[i] >> 4];
        out[2 * i + 1] = digits[in[i] & 0xF];
    }
    out[2 * n] = '\0';
}

static int from_hex(uint8_t *out, const char *in, size_t n)
{
    for (size_t i = 0; i < n; i++) {
        int hi = hexval(in[2 * i]), lo = hexval(in[2 * i + 1]);

        if (hi < 0 || lo < 0)
            return -1;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return 0;
}

/* ---- target description ------------------------------------------------- */

static size_t xml_reg(size_t o, const char *name, int bits, int regnum,
                      const char *type, const char *group)
{
    return o + (size_t)snprintf(xml_target + o, sizeof(xml_target) - o,
        "<reg name=\"%s\" bitsize=\"%d\" regnum=\"%d\" type=\"%s\" "
        "group=\"%s\"/>\n", name, bits, regnum, type, group);
}

static void build_xml(void)
{
    static const char *special[] = { "primask", "basepri", "faultmask",
                                     "control" };
    char name[8];
    size_t o = 0;
    int n = 0;

    o += (size_t)snprintf(xml_target, sizeof(xml_target),
        "<?xml version=\"1.0\"?>\n"
        "<!DOCTYPE target SYSTEM \"gdb-target.dtd\">\n"
        "<target version=\"1.0\">\n"
        "<architecture>arm</architecture>\n"
        "<feature name=\"org.gnu.gdb.arm.m-profile\">\n");
    for (; n < 13; n++) {
        snprintf(name, sizeof(name), "r%d", n);
        o = xml_reg(o, name, 32, n, "uint32", "general");
    }
    o = xml_reg(o, "sp", 32, n++, "data_ptr", "general");
    o = xml_reg(o, "lr", 32, n++, "uint32", "general");
    o = xml_reg(o, "pc", 32, n++, "code_ptr", "general");
    o = xml_reg(o, "xpsr", 32, n++, "uint32", "general");
    o += (size_t)snprintf(xml_target + o, sizeof(xml_target) - o,
        "</feature>\n<feature name=\"org.gnu.gdb.arm.m-system\">\n");
    o = xml_reg(o, "msp", 32, n++, "data_ptr", "system");
    o = xml_reg(o, "psp", 32, n++, "data_ptr", "system");
    for (int i = 0; i < 4; i++)
        o = xml_reg(o, special[i], 32, n++, "uint32", "system");
    o += (size_t)snprintf(xml_target + o, sizeof(xml_target) - o,
                          "</feature>\n");
    if (has_fpu) {
        o += (size_t)snprintf(xml_target + o, sizeof(xml_target) - o,
                              "<feature name=\"org.gnu.gdb.arm.vfp\">\n");
        for (int i = 0; i < 16; i++) {
            snprintf(name, sizeof(name), "d%d", i);
            o = xml_reg(o, name, 64, n++, "ieee_double", "float");
        }
        o = xml_reg(o, "fpscr", 32, n++, "uint32", "float");
        o += (size_t)snprintf(xml_target + o, sizeof(xml_target) - o,
                              "</feature>\n");
    }
    snprintf(xml_target + o, sizeof(xml_target) - o, "</target>\n");
    nregs = n;

    snprintf(xml_memmap, sizeof(xml_memmap),
        "<?xml version=\"1.0\"?>\n"
        "<!DOCTYPE memory-map PUBLIC \"+//IDN gnu.org//DTD GDB Memory Map "
        "V1.0//EN\" \"http://sourceware.org/gdb/gdb-memory-map.dtd\">\n"
        "<memory-map>\n"
        "<memory type=\"ram\" start=\"0x0\" length=\"0x%x\"/>\n"
        "<memory type=\"flash\" start=\"0x%x\" length=\"0x%x\">\n"
        "<property name=\"blocksize\">0x%x</property>\n"
        "</memory>\n"
        "<memory type=\"ram\" start=\"0x%x\" length=\"0x%llx\"/>\n"
        "</memory-map>\n",
        FLASH_BASE, FLASH_BASE, finfo.flash_size, PAGE_SIZE,
        FLASH_BASE + finfo.flash_size,
        0x100000000ULL - FLASH_BASE - finfo.flash_size);

    nraw = 0;
    for (int i = 0; i <= REG_PSP; i++)
        raw_sel[nraw++] = (uint8_t)i;
    raw_sel[nraw++] = REG_SPECIAL;
    if (has_fpu) {
        for (int i = 0; i < 32; i++)
            raw_sel[nraw++] = (uint8_t)(REG_S0 + i);
        raw_sel[nraw++] = REG_FPSCR;
    }
}

static void xfer_reply(const char *doc, const char *p)
{
    static char buf[PACKET_SIZE];
    uint32_t off, len;
    size_t dlen = strlen(doc), n;

    if (parse_addr_len(&p, &off, &len) != 0) {
        put_error();
        return;
    }
    if (len > PACKET_SIZE - 16)
        len = PACKET_SIZE - 16;
    if (off >= dlen) {
        put_packet("l");
        return;
    }
    n = dlen - off;
    buf[0] = 'l';
    if (n > len) {
        n = len;
        buf[0] = 'm';
    }
    memcpy(buf + 1, doc + off, n);
    put_packet_n(buf, n + 1);
}

/* ---- registers ---------------------------------------------------------- */

/* Little-endian bytes of GDB register regno from the raw values */
static int encode_reg(int regno, const uint32_t *raw, uint8_t *out)
{
    if (regno <= REG_PSP) {
        put_le32(out, raw[regno]);
        return 4;
    }
    if (regno < GREG_D0) {
        put_le32(out, (raw[RAW_SPECIAL] >> ((regno - GREG_PRIMASK) * 8)) &
                      0xFFu);
        return 4;
    }
    if (regno < GREG_FPSCR) {
        int s = (regno - GREG_D0) * 2;

        put_le32(out, raw[RAW_S0 + s]);
        put_le32(out + 4, raw[RAW_S0 + s + 1]);
        return 8;
    }
    put_le32(out, raw[RAW_FPSCR]);
    return 4;
}

static int reg_size(int regno)
{
    return (regno >= GREG_D0 && regno < GREG_FPSCR) ? 8 : 4;
}

static void cmd_read_regs(void)
{
    uint32_t raw[RAW_MAX] = { 0 };
    char hex[2 * 8 * 64 + 1];
    size_t o = 0;

    if (cm_read_regs(raw_sel, nraw, raw) != 0) {
        put_error();
        return;
    }
    for (int r = 0; r < nregs; r++) {
        uint8_t b[8];
        int n = encode_reg(r, raw, b);

        to_hex(hex + o, b, (size_t)n);
        o += 2 * (size_t)n;
    }
    put_packet_n(hex, o);
}

static int write_reg(int regno, const uint8_t *b)
{
    uint32_t v = le32(b);

    if (regno <= REG_PSP)
        return cm_write_reg((uint8_t)regno, v);
    if (regno < GREG_D0) {
        uint32_t sp, shift = (uint32_t)(regno - GREG_PRIMASK) * 8u;

        if (cm_read_reg(REG_SPECIAL, &sp) != 0)
            return -1;
        sp = (sp & ~(0xFFu << shift)) | ((v & 0xFFu) << shift);
        return cm_write_reg(REG_SPECIAL, sp);
    }
    if (regno < GREG_FPSCR) {
        uint8_t s = (uint8_t)(REG_S0 + (regno - GREG_D0) * 2);

        if (cm_write_reg(s, v) != 0)
            return -1;
        return cm_write_reg((uint8_t)(s + 1), le32(b + 4));
    }
    return cm_write_reg(REG_FPSCR, v);
}

static void cmd_write_regs(const char *p)
{
    uint8_t b[8];

    for (int r = 0; r < nregs; r++) {
        int n = reg_size(r);

        if (from_hex(b, p, (size_t)n) != 0)
            break;
        if (write_reg(r, b) != 0) {
            put_error();
            return;
        }
        p += 2 * n;
    }
    put_packet("OK");
}

static void cmd_read_reg(const char *p)
{
    uint32_t raw[RAW_MAX] = { 0 };
    int regno = (int)parse_hex(&p), n;
    uint8_t b[8];
    char hex[17];

    if (regno >= nregs) {
        put_error();
        return;
    }
    if (regno <= REG_PSP) {
        if (cm_read_reg((uint8_t)regno, &raw[regno]) != 0)
            goto fail;
    }
    else if (regno < GREG_D0) {
        if (cm_read_reg(REG_SPECIAL, &raw[RAW_SPECIAL]) != 0)
            goto fail;
    }
    else if (regno < GREG_FPSCR) {
        int s = (regno - GREG_D0) * 2;

        if (cm_read_reg((uint8_t)(REG_S0 + s), &raw[RAW_S0 + s]) != 0 ||
            cm_read_reg((uint8_t)(REG_S0 + s + 1), &raw[RAW_S0 + s + 1]))
            goto fail;
    }
    else if (cm_read_reg(REG_FPSCR, &raw[RAW_FPSCR]) != 0) {
        goto fail;
    }
    n = encode_reg(regno, raw, b);
    to_hex(hex, b, (size_t)n);
    put_packet(hex);
    return;
fail:
    put_error();
}

static void cmd_write_reg(const char *p)
{
    int regno = (int)parse_hex(&p);
    uint8_t b[8];

    if (regno >= nregs || *p != '=' ||
        from_hex(b, p + 1, (size_t)reg_size(regno)) != 0 ||
        write_reg(regno, b) != 0) {
        put_error();
        return;
    }
    put_packet("OK");
}

/* ---- memory ------------------------------------------------------------- */

static void cmd_read_mem(const char *p)
{
    static uint8_t buf[PACKET_SIZE / 2];
    static char hex[PACKET_SIZE + 1];
    uint32_t addr, len;

    if (parse_addr_len(&p, &addr, &len) != 0) {
        put_error();
        return;
    }
    if (len > (PACKET_SIZE - 16) / 2)
        len = (PACKET_SIZE - 16) / 2;
    if (mem_read(addr, buf, len) != 0) {
        put_error();
        return;
    }
    to_hex(hex, buf, len);
    put_packet_n(hex, 2 * (size_t)len);
}

static int in_flash(uint32_t addr, uint32_t len)
{
    return addr < FLASH_BASE + finfo.flash_size &&
           addr + len > FLASH_BASE;
}

/* M (hex data) or X (binary data) */
static void cmd_write_mem(const char *p, int binary)
{
    static uint8_t buf[PACKET_SIZE];
    uint32_t addr, len;
    const uint8_t *data;

    if (parse_addr_len(&p, &addr, &len) != 0 || *p != ':') {
        put_error();
        return;
    }
    p++;
    if (binary) {
        if ((size_t)(p - pkt) + len > plen) {
            put_error();
            return;
        }
        data = (const uint8_t *)p;
    }
    else {
        if (len > sizeof(buf) || from_hex(buf, p, len) != 0) {
            put_error();
            return;
        }
        data = buf;
    }
    if (len && in_flash(addr, len)) {
        /* GDB uses vFlashWrite for the flash */
        put_error();
        return;
    }
    if (len && mem_write(addr, data, len) != 0) {
        put_error();
        return;
    }
    put_packet("OK");
}

static void crc_init(void)
{
    for (uint32_t i = 0; i < 256; i++) {
        uint32_t c = i << 24;

        for (int k = 0; k < 8; k++)
            c = (c & 0x80000000u) ? (c << 1) ^ 0x04C11DB7u : c << 1;
        crc_table[i] = c;
    }
}

/* qCRC:ADDR,LEN, used by "compare-sections" */
static void cmd_crc(const char *p)
{
    static uint8_t buf[4096];
    uint32_t addr, len, crc = 0xFFFFFFFFu;
    char reply[16];

    if (parse_addr_len(&p, &addr, &len) != 0) {
        put_error();
        return;
    }
    while (len) {
        uint32_t n = len > sizeof(buf) ? (uint32_t)sizeof(buf) : len;

        if (mem_read(addr, buf, n) != 0) {
            put_error();
            return;
        }
        for (uint32_t i = 0; i < n; i++)
            crc = (crc << 8) ^ crc_table[((crc >> 24) ^ buf[i]) & 0xFFu];
        addr += n;
        len -= n;
    }
    snprintf(reply, sizeof(reply), "C%08x", crc);
    put_packet(reply);
}

/* ---- flash -------------------------------------------------------------- */

static void flash_start(void)
{
    if (flashing)
        return;
    /* Start from a clean, halted core, as after "monitor reset halt" */
    reset_halt();
    stm32_debug_setup();
    flash_probe(&finfo);
    flash_check(&finfo);
    if (!fimg_ready) {
        image_init(&fimg);
        fimg_ready = 1;
    }
    image_clear(&fimg);
    memset(ferase, 0, sizeof(ferase));
    flashing = 1;
}

static void cmd_flash_erase(const char *p)
{
    uint32_t addr, len;

    if (parse_addr_len(&p, &addr, &len) != 0 || addr < FLASH_BASE ||
        len > finfo.flash_size ||
        addr - FLASH_BASE > finfo.flash_size - len) {
        put_error();
        return;
    }
    flash_start();
    for (uint32_t off = (addr - FLASH_BASE) & ~(PAGE_SIZE - 1u);
         off < addr - FLASH_BASE + len; off += PAGE_SIZE)
        ferase[off / PAGE_SIZE] = 1;
    put_packet("OK");
}

static void cmd_flash_write(const char *p)
{
    uint32_t addr = parse_hex(&p);
    size_t n;

    if (*p != ':') {
        put_error();
        return;
    }
    p++;
    flash_start();
    n = plen - (size_t)(p - pkt);
    for (size_t i = 0; i < n; i++) {
        if (image_put(&fimg, addr + (uint32_t)i, (uint8_t)p[i]) != 0) {
            put_error();
            return;
        }
    }
    put_packet("OK");
}

static void cmd_flash_done(void)
{
    if (flashing) {
        flash_image(&finfo, &fimg, ferase, stdout);
        flashing = 0;
    }
    put_packet("OK");
}

/* ---- run control -------------------------------------------------------- */

static void report_stop(int sig)
{
    uint32_t dfsr = cm_dfsr(), addr;
    char reply[48];
    int type;

    if ((dfsr & DFSR_DWTTRAP) && cm_wp_hit(&addr, &type) == 0) {
        snprintf(reply, sizeof(reply), "T%02x%swatch:%08x;", SIGTRAP_NUM,
                 type == WP_READ ? "r" : type == WP_ACCESS ? "a" : "",
                 addr);
    }
    else {
        if (dfsr & DFSR_VCATCH)
            sig = SIGSEGV_NUM;
        snprintf(reply, sizeof(reply), "T%02x", sig);
    }
    put_packet(reply);
}

/* Resume and wait for the core to halt or for GDB to interrupt. If the
 * target stops answering, keep trying until it does or GDB gives up. */
static void do_continue(void)
{
    jmp_buf jb, *saved = die_jmp;
    volatile int want_halt = pending_break, lost = 0;

    pending_break = 0;
    cm_dfsr();
    if (cm_resume() != 0) {
        put_error();
        return;
    }
    if (setjmp(jb)) {
        swd_abort_queue();
        if (!lost)
            fprintf(stderr, "tcswd: %s; still trying\n", die_msg);
        lost = 1;
        usleep(100000);
    }
    die_jmp = &jb;
    for (;;) {
        int c = gdb_getc(20), halted;

        if (c == -1)
            break;
        if (c == 0x03)
            want_halt = 1;
        if (want_halt) {
            if (cm_halt() == 0) {
                if (lost)
                    fprintf(stderr, "tcswd: target is back\n");
                report_stop(SIGINT_NUM);
                break;
            }
            continue;
        }
        if (cm_is_halted(&halted) == 0) {
            if (lost) {
                fprintf(stderr, "tcswd: target is back\n");
                lost = 0;
            }
            if (halted) {
                report_stop(SIGTRAP_NUM);
                break;
            }
        }
    }
    die_jmp = saved;
}

static void do_step(void)
{
    cm_dfsr();
    if (cm_step() != 0) {
        put_error();
        return;
    }
    report_stop(SIGTRAP_NUM);
}

/* c/s [ADDR] and C/S SIG[;ADDR] */
static int resume_at(const char *p, int has_sig)
{
    if (has_sig) {
        parse_hex(&p);
        if (*p == ';')
            p++;
    }
    if (hexval(*p) >= 0 && cm_write_reg(15, parse_hex(&p)) != 0) {
        put_error();
        return -1;
    }
    return 0;
}

static void cmd_break(int insert, const char *p)
{
    int type = *p - '0';
    uint32_t addr, len;
    int r;

    p++;
    if (*p != ',') {
        put_packet("");
        return;
    }
    p++;
    if (parse_addr_len(&p, &addr, &len) != 0) {
        put_error();
        return;
    }
    switch (type) {
    case 0:
    case 1:
        r = insert ? cm_bp_add(addr) : (cm_bp_remove(addr), 0);
        break;
    case WP_WRITE:
    case WP_READ:
    case WP_ACCESS:
        if (cm_wp_count() == 0) {
            put_packet("");
            return;
        }
        r = insert ? cm_wp_add(addr, len, type) :
                     (cm_wp_remove(addr, len, type), 0);
        break;
    default:
        put_packet("");
        return;
    }
    put_packet(r == 0 ? "OK" : "E01");
}

/* Take out the breakpoints and watchpoints and stop catching faults */
static void release_target(void)
{
    cm_bp_clear_all();
    cm_wp_clear_all();
    cm_demcr(DEMCR_VC_HARDERR, 0);
    cm_dfsr();
}

/* ---- monitor commands --------------------------------------------------- */

static void run_monitor(const char *line, FILE *out)
{
    if (strcmp(line, "help") == 0) {
        fprintf(out,
            "monitor reset [halt]  reset the target and halt at the reset "
            "vector\n"
            "monitor info          show the target IDs and flash options\n"
            "monitor delay [QW [BURST]]  show or set the time allowed to "
            "program a\n"
            "                      quad-word and a burst of 8, in us\n"
            "After a reset, run \"maintenance flush register-cache\" (or "
            "flushregs) so GDB\nsees the new register values.\n");
    }
    else if (strcmp(line, "reset") == 0 || strcmp(line, "reset halt") == 0 ||
             strcmp(line, "reset init") == 0) {
        uint32_t pc = 0;

        reset_halt();
        stm32_debug_setup();
        cm_demcr(DEMCR_TRCENA | DEMCR_VC_HARDERR,
                 DEMCR_TRCENA | DEMCR_VC_HARDERR);
        cm_read_reg(15, &pc);
        fprintf(out, "target reset and halted, pc 0x%08x\n", pc);
    }
    else if (strcmp(line, "info") == 0) {
        flash_probe(&finfo);
        flash_print_info(&finfo, out);
        fprintf(out, "Breakpoints    %d\nWatchpoints    %d\n", cm_bp_count(),
                cm_wp_count());
    }
    else if (strncmp(line, "delay", 5) == 0 &&
             (line[5] == '\0' || line[5] == ' ')) {
        if (line[5]) {
            char *end;
            unsigned qw = (unsigned)strtoul(line + 6, &end, 0);

            if (qw)
                flash_qw_delay_us = qw;
            if (*end == ' ' && strtoul(end + 1, NULL, 0))
                flash_burst_delay_us = (unsigned)strtoul(end + 1, NULL, 0);
        }
        fprintf(out, "%u us per quad-word, %u us per burst\n",
                flash_qw_delay_us, flash_burst_delay_us);
    }
    else {
        fprintf(out, "unknown command \"%s\"; try \"monitor help\"\n", line);
    }
}

static void cmd_monitor(const char *p)
{
    char line[256], hex[PACKET_SIZE];
    size_t n = strlen(p) / 2, len = 0;
    jmp_buf jb, *saved = die_jmp;
    char *text = NULL;
    FILE *out;

    if (n >= sizeof(line) || from_hex((uint8_t *)line, p, n) != 0) {
        put_error();
        return;
    }
    line[n] = '\0';
    out = open_memstream(&text, &len);
    if (!out)
        die("out of memory");
    if (setjmp(jb) == 0) {
        die_jmp = &jb;
        run_monitor(line, out);
    }
    else {
        swd_abort_queue();
        fprintf(out, "error: %s\n", die_msg);
    }
    die_jmp = saved;
    fclose(out);
    for (size_t o = 0; o < len;) {
        size_t chunk = len - o;

        if (chunk > (sizeof(hex) - 2) / 2)
            chunk = (sizeof(hex) - 2) / 2;
        hex[0] = 'O';
        to_hex(hex + 1, (const uint8_t *)text + o, chunk);
        put_packet(hex);
        o += chunk;
    }
    free(text);
    put_packet("OK");
}

/* ---- packet dispatch ---------------------------------------------------- */

static void cmd_query(void)
{
    if (strncmp(pkt, "qSupported", 10) == 0) {
        char reply[128];

        snprintf(reply, sizeof(reply),
                 "PacketSize=%x;qXfer:features:read+;"
                 "qXfer:memory-map:read+;QStartNoAckMode+", PACKET_SIZE);
        put_packet(reply);
    }
    else if (strncmp(pkt, "qXfer:features:read:target.xml:", 31) == 0) {
        xfer_reply(xml_target, pkt + 31);
    }
    else if (strncmp(pkt, "qXfer:memory-map:read::", 23) == 0) {
        xfer_reply(xml_memmap, pkt + 23);
    }
    else if (strncmp(pkt, "qRcmd,", 6) == 0) {
        cmd_monitor(pkt + 6);
    }
    else if (strncmp(pkt, "qCRC:", 5) == 0) {
        cmd_crc(pkt + 5);
    }
    else if (strcmp(pkt, "qAttached") == 0) {
        put_packet("1");
    }
    else if (strcmp(pkt, "qC") == 0) {
        put_packet("QC1");
    }
    else if (strcmp(pkt, "qfThreadInfo") == 0) {
        put_packet("m1");
    }
    else if (strcmp(pkt, "qsThreadInfo") == 0) {
        put_packet("l");
    }
    else if (strcmp(pkt, "qSymbol::") == 0) {
        put_packet("OK");
    }
    else {
        put_packet("");
    }
}

/* Returns 1 when the session ends */
static int cmd_v(void)
{
    if (strcmp(pkt, "vCont?") == 0) {
        put_packet("vCont;c;C;s;S");
    }
    else if (strncmp(pkt, "vCont;", 6) == 0) {
        if (pkt[6] == 'c' || pkt[6] == 'C')
            do_continue();
        else if (pkt[6] == 's' || pkt[6] == 'S')
            do_step();
        else
            put_error();
    }
    else if (strncmp(pkt, "vFlashErase:", 12) == 0) {
        cmd_flash_erase(pkt + 12);
    }
    else if (strncmp(pkt, "vFlashWrite:", 12) == 0) {
        cmd_flash_write(pkt + 12);
    }
    else if (strcmp(pkt, "vFlashDone") == 0) {
        cmd_flash_done();
    }
    else if (strncmp(pkt, "vKill", 5) == 0) {
        release_target();
        put_packet("OK");
        return 1;
    }
    else {
        put_packet("");
    }
    return 0;
}

static int handle_packet(void)
{
    const char *p = pkt + 1;

    switch (pkt[0]) {
    case '?':
        put_packet("S05");
        break;
    case 'g':
        cmd_read_regs();
        break;
    case 'G':
        cmd_write_regs(p);
        break;
    case 'p':
        cmd_read_reg(p);
        break;
    case 'P':
        cmd_write_reg(p);
        break;
    case 'm':
        cmd_read_mem(p);
        break;
    case 'M':
        cmd_write_mem(p, 0);
        break;
    case 'X':
        cmd_write_mem(p, 1);
        break;
    case 'c':
    case 'C':
        if (resume_at(p, pkt[0] == 'C') == 0)
            do_continue();
        break;
    case 's':
    case 'S':
        if (resume_at(p, pkt[0] == 'S') == 0)
            do_step();
        break;
    case 'Z':
    case 'z':
        cmd_break(pkt[0] == 'Z', p);
        break;
    case 'H':
    case 'T':
        put_packet("OK");
        break;
    case 'D':
        release_target();
        cm_detach();
        put_packet("OK");
        return 1;
    case 'k':
        /* Leave the core halted */
        release_target();
        return 1;
    case 'q':
        cmd_query();
        break;
    case 'Q':
        if (strcmp(pkt, "QStartNoAckMode") == 0) {
            put_packet("OK");
            noack = 1;
        }
        else {
            put_packet("");
        }
        break;
    case 'v':
        return cmd_v();
    default:
        put_packet("");
        break;
    }
    return 0;
}

/* ---- session ------------------------------------------------------------ */

static void session_start(void)
{
    uint32_t mvfr0 = 0;

    if (cm_halt() != 0)
        die("could not halt the core");
    cm_demcr(DEMCR_TRCENA | DEMCR_VC_HARDERR,
             DEMCR_TRCENA | DEMCR_VC_HARDERR);
    stm32_debug_setup();
    cm_dfsr();
    if (cm_bp_init() != 0 || cm_wp_init() != 0)
        die("could not set up the FPB and DWT");
    flash_probe(&finfo);
    has_fpu = rd32(MVFR0_REG, &mvfr0) == 0 && mvfr0 != 0;
    build_xml();
}

static void session(void)
{
    jmp_buf jb;
    volatile int ended = 0;

    noack = 0;
    pending_break = 0;
    inlen = inpos = 0;
    flashing = 0;
    if (setjmp(jb)) {
        die_jmp = NULL;
        swd_abort_queue();
        fprintf(stderr, "tcswd: %s\n", die_msg);
        return;
    }
    die_jmp = &jb;
    session_start();
    die_jmp = NULL;
    printf("GDB connected (%d breakpoints, %d watchpoints%s)\n",
           cm_bp_count(), cm_wp_count(), has_fpu ? ", FPU" : "");
    fflush(stdout);

    while (!ended) {
        int n = get_packet();

        if (n == -1)
            break;
        if (n == -3)
            continue;
        if (setjmp(jb)) {
            die_jmp = NULL;
            swd_abort_queue();
            fprintf(stderr, "tcswd: %s\n", die_msg);
            flashing = 0;
            put_error();
            continue;
        }
        die_jmp = &jb;
        ended = handle_packet();
        die_jmp = NULL;
    }
    if (!ended) {
        /* GDB went away (or we are stopping): let the target run */
        if (setjmp(jb) == 0) {
            die_jmp = &jb;
            release_target();
            cm_detach();
        }
        die_jmp = NULL;
    }
    printf("GDB disconnected\n");
    fflush(stdout);
}

void gdb_serve(int port)
{
    struct sockaddr_in sa;
    struct sigaction act;
    int lfd, one = 1;

    crc_init();
    memset(&act, 0, sizeof(act));
    act.sa_handler = on_sigint;
    sigemptyset(&act.sa_mask);
    /* no SA_RESTART, so a blocked accept() or recv() returns */
    sigaction(SIGINT, &act, NULL);
    sigaction(SIGTERM, &act, NULL);
    signal(SIGPIPE, SIG_IGN);

    lfd = socket(AF_INET, SOCK_STREAM, 0);
    if (lfd < 0)
        die("socket: %s", strerror(errno));
    setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_port = htons((uint16_t)port);
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) != 0)
        die("port %d: %s", port, strerror(errno));
    if (listen(lfd, 1) != 0)
        die("listen: %s", strerror(errno));
    printf("GDB server on localhost:%d (in GDB: target remote :%d)\n",
           port, port);
    fflush(stdout);

    while (!stop_requested) {
        cfd = accept(lfd, NULL, NULL);
        if (cfd < 0) {
            if (errno == EINTR)
                continue;
            die("accept: %s", strerror(errno));
        }
        setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        session();
        close(cfd);
        cfd = -1;
    }
    close(lfd);
    printf("GDB server stopped\n");
}
