/* swd.c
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

#include "swd.h"
#include "util.h"

#include <ftdi.h>
#include <libusb.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* FT232H ADBUS pins, as wired by the adapter */
#define PIN_SWCLK   0x01
#define PIN_NRST    0x02
#define PIN_SWDIO   0x08

#define DP_DPIDR    0x0
#define DP_ABORT    0x0
#define DP_CTRLSTAT 0x4
#define DP_SELECT   0x8
#define DP_RDBUFF   0xC

#define AP_CSW      0x00
#define AP_TAR      0x04
#define AP_DRW      0x0C

#define CSW_SIZE8   0x00u
#define CSW_SIZE32  0x02u
#define CSW_INC     0x10u
#define CSW_MASK    0x3Fu

#define CS_STICKYERR (1u << 5)

/* Reads and transfers per USB batch */
#define RD_FLUSH    4096
#define MAX_REC     1024

struct rec {
    int idx;
    int rnw;
    uint32_t *dst;
};

uint32_t swd_dpidr;

static struct ftdi_context *ftdi;
static int ftdi_is_open;
static uint8_t *cmd;
static size_t clen, ccap;
static uint8_t rdbuf[RD_FLUSH + 64];
static int nrd;
static struct rec recs[MAX_REC];
static int nrec;
static int q_err;
static uint8_t nrst_dir;
static uint32_t cur_select = 0xFFFFFFFFu;
static uint32_t cur_csw = 0xFFFFFFFFu;
static uint32_t csw_base;
/* Idle cycles (1 us each) after each AP transfer, so its AHB side can
 * finish before the next transfer. A write only starts on the AHB once its
 * data phase is in, so writes need the gap even at the 4 MHz reset clock;
 * reads happen during their own data phase. Raised when a WAIT is seen. */
static unsigned ap_widle = 16;
static unsigned ap_ridle = 0;
/* SWCLK frequency for the clocked MPSSE commands */
static unsigned clk_khz = 10000;

/* ---- MPSSE command queue ---------------------------------------------- */

static void q(uint8_t b)
{
    if (clen == ccap) {
        ccap = ccap ? ccap * 2 : 65536;
        cmd = realloc(cmd, ccap);
        if (!cmd)
            die("out of memory");
    }
    cmd[clen++] = b;
}

static void pins(uint8_t val, uint8_t dir)
{
    q(0x80);
    q(val);
    q((uint8_t)(dir | nrst_dir));
}

/* Wait for a libftdi async transfer, with a deadline */
static int wait_tc(struct ftdi_transfer_control *tc, double timeout_s)
{
    double end = now() + timeout_s;
    struct timeval tv = { 0, 10000 };

    while (!tc->completed) {
        int r = libusb_handle_events_timeout_completed(ftdi->usb_ctx, &tv,
                                                       &tc->completed);

        if (r < 0 && r != LIBUSB_ERROR_INTERRUPTED)
            return -1;
        if (!tc->completed && now() > end)
            return -2;
    }
    return ftdi_transfer_data_done(tc);
}

/* Send the queued commands and collect the queued reads. The read is
 * submitted before the write so the host keeps draining the FT232H while
 * it runs the commands: its buffer towards the host is small, and the
 * MPSSE stops (and the write stalls) once it fills. */
static void run_cmds(void)
{
    struct ftdi_transfer_control *rtc = NULL, *wtc;
    int r;

    q(0x87);
    if (verbose > 2)
        fprintf(stderr, "batch: %zu command bytes, %d reads\n", clen, nrd);
    if (nrd) {
        rtc = ftdi_read_data_submit(ftdi, rdbuf, nrd);
        if (!rtc)
            die("USB read submit failed: %s", ftdi_get_error_string(ftdi));
    }
    wtc = ftdi_write_data_submit(ftdi, cmd, (int)clen);
    if (!wtc)
        die("USB write submit failed: %s", ftdi_get_error_string(ftdi));
    r = wait_tc(wtc, 10.0);
    if (r != (int)clen)
        die("USB write failed (%d of %zu bytes)", r, clen);
    if (rtc) {
        r = wait_tc(rtc, 10.0);
        if (r != nrd)
            die("USB read failed (%d of %d bytes)", r, nrd);
    }
    clen = 0;
    nrd = 0;
}

/* SWCLK idles low. Every SWD bit is one MPSSE clock: the host changes
 * SWDIO on the falling edge, and the target samples it, and changes its
 * own output, on the rising edge. */

/* Shift n bits (LSB first) out on SWDIO with the TMS command, which takes
 * up to 7 bits. Bit 7 of the data byte would go to TDI, which is nRESET:
 * keep it 0, so an asserted nRESET stays low. */
static void tms_bits(uint64_t v, int n)
{
    while (n > 0) {
        int k = n > 7 ? 7 : n;

        q(0x4B);
        q((uint8_t)(k - 1));
        q((uint8_t)(v & 0x7Fu));
        v >>= k;
        n -= k;
    }
}

static void tms_ones(int n)
{
    while (n > 0) {
        int k = n > 56 ? 56 : n;

        tms_bits(~0ULL, k);
        n -= k;
    }
}

/* Clock SWCLK n times without changing SWDIO */
static void clocks(unsigned n)
{
    while (n >= 8) {
        unsigned bytes = n / 8;

        if (bytes > 65536)
            bytes = 65536;
        q(0x8F);
        q((uint8_t)((bytes - 1) & 0xFF));
        q((uint8_t)((bytes - 1) >> 8));
        n -= bytes * 8;
    }
    if (n) {
        q(0x8E);
        q((uint8_t)(n - 1));
    }
}

/* Read SWDIO, in the low half of SWCLK after the target's rising edge */
static void sample(void)
{
    q(0x81);
    nrd++;
}

static void swdio_release(void)
{
    pins(0, PIN_SWCLK);
}

static void swdio_drive(void)
{
    pins(0, PIN_SWCLK | PIN_SWDIO);
}

void q_idle(unsigned us)
{
    clocks((unsigned)(((uint64_t)us * clk_khz + 999u) / 1000u));
}

void swd_set_clock(unsigned khz)
{
    clk_khz = khz;
}

unsigned swd_clock(void)
{
    return clk_khz;
}

void more_idle(int write)
{
    unsigned *p = write ? &ap_widle : &ap_ridle;

    *p = *p ? *p * 2 : 8;
    if (*p > 512)
        *p = 512;
    if (verbose)
        fprintf(stderr, "AP %s idle now %u us\n", write ? "write" : "read",
                *p);
}

void swd_get_idle(unsigned *write_us, unsigned *read_us)
{
    *write_us = ap_widle;
    *read_us = ap_ridle;
}

void swd_set_idle(unsigned write_us, unsigned read_us)
{
    ap_widle = write_us;
    ap_ridle = read_us;
}

void swd_min_idle(unsigned write_us, unsigned read_us)
{
    if (ap_widle < write_us)
        ap_widle = write_us;
    if (ap_ridle < read_us)
        ap_ridle = read_us;
}

/* ---- SWD transfers ------------------------------------------------------ */

static int parity32(uint32_t v)
{
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return (int)(v & 1);
}

static int rbitval(int i)
{
    return (rdbuf[i] & PIN_SWDIO) ? 1 : 0;
}

static void flush_queue(void)
{
    run_cmds();
    for (int r = 0; r < nrec; r++) {
        int i = recs[r].idx;
        int ack = rbitval(i) | (rbitval(i + 1) << 1) |
                  (rbitval(i + 2) << 2);

        if (ack != ACK_OK) {
            if (!q_err)
                q_err = ack;
            continue;
        }
        if (recs[r].rnw) {
            uint32_t v = 0;

            for (int b = 0; b < 32; b++)
                v |= (uint32_t)rbitval(i + 3 + b) << b;
            if (rbitval(i + 35) != parity32(v)) {
                if (!q_err)
                    q_err = ACK_PARITY;
                continue;
            }
            if (recs[r].dst)
                *recs[r].dst = v;
        }
    }
    nrec = 0;
}

/* Queue one transfer. A read stores its value in *dst when flushed. */
static void q_xfer(int ap, int rnw, int a, uint32_t wdata, uint32_t *dst)
{
    uint8_t req = (uint8_t)(0x81 | (ap << 1) | (rnw << 2) |
                            (((a >> 2) & 3) << 3));

    if (nrd + 40 > RD_FLUSH || nrec == MAX_REC)
        flush_queue();
    req |= (uint8_t)((((req >> 1) ^ (req >> 2) ^ (req >> 3) ^
                       (req >> 4)) & 1) << 5);
    tms_bits(req, 8);
    swdio_release();
    /* turnaround, then the ACK bits */
    clocks(1);
    recs[nrec].idx = nrd;
    recs[nrec].rnw = rnw;
    recs[nrec].dst = dst;
    nrec++;
    if (rnw) {
        /* ACK, data, parity, then turnaround */
        for (int i = 0; i < 3 + 32 + 1; i++) {
            sample();
            if (i < 3 + 32)
                clocks(1);
        }
        clocks(2);
        swdio_drive();
        tms_bits(0, 2);
    }
    else {
        /* ACK, turnaround, then the data phase, which is always sent
         * (overrun detection is on, so the target expects it), and two
         * idle cycles */
        for (int i = 0; i < 3; i++) {
            sample();
            if (i < 2)
                clocks(1);
        }
        clocks(2);
        swdio_drive();
        tms_bits((uint64_t)wdata | ((uint64_t)parity32(wdata) << 32), 35);
    }
    if (ap)
        q_idle(rnw ? ap_ridle : ap_widle);
}

int swd_sync(void)
{
    int e;

    if (nrec || clen)
        flush_queue();
    e = q_err;
    q_err = 0;
    return e ? e : ACK_OK;
}

void swd_abort_queue(void)
{
    clen = 0;
    nrd = 0;
    nrec = 0;
    q_err = 0;
    cur_select = 0xFFFFFFFFu;
    cur_csw = 0xFFFFFFFFu;
}

const char *ackstr(int a)
{
    switch (a) {
    case ACK_OK: return "OK";
    case ACK_WAIT: return "WAIT";
    case ACK_FAULT: return "FAULT";
    case ACK_PARITY: return "parity error";
    default: return "no response";
    }
}

static void dp_write(int a, uint32_t v) { q_xfer(0, 0, a, v, NULL); }
static void dp_read(int a, uint32_t *v) { q_xfer(0, 1, a, 0, v); }

static void ap_select(uint8_t reg)
{
    uint32_t s = reg & 0xF0u;

    if (s != cur_select) {
        dp_write(DP_SELECT, s);
        cur_select = s;
    }
}

static void ap_write(uint8_t reg, uint32_t v)
{
    ap_select(reg);
    q_xfer(1, 0, reg & 0xC, v, NULL);
}

static void ap_read(uint8_t reg, uint32_t *v)
{
    ap_select(reg);
    q_xfer(1, 1, reg & 0xC, 0, NULL);
    dp_read(DP_RDBUFF, v);
}

static uint32_t csw_for(uint32_t size, int inc)
{
    return csw_base | size | (inc ? CSW_INC : 0u);
}

static void set_csw(uint32_t csw)
{
    if (csw != cur_csw) {
        ap_write(AP_CSW, csw);
        cur_csw = csw;
    }
}

/* ---- connection --------------------------------------------------------- */

static void seq_jtag_to_swd(void)
{
    tms_ones(56);
    tms_bits(0xE79E, 16);
    tms_ones(56);
    tms_bits(0, 16);
    run_cmds();
}

static void seq_dormant_to_swd(void)
{
    static const uint8_t alert[16] = {
        0x92, 0xf3, 0x09, 0x62, 0x95, 0x2d, 0x85, 0x86,
        0xe9, 0xaf, 0xdd, 0xe3, 0xa2, 0x0e, 0xbc, 0x19,
    };

    tms_ones(8);
    tms_bits(0x33bbbbbaULL, 31);
    tms_ones(8);
    for (int i = 0; i < 16; i++)
        tms_bits(alert[i], 8);
    tms_bits(0, 4);
    tms_bits(0x1A, 8);
    tms_ones(56);
    tms_bits(0, 16);
    run_cmds();
}

int swd_connect(int quiet)
{
    uint32_t v = 0, csw = 0;
    int r;

    for (int attempt = 0; attempt < 4; attempt++) {
        swd_abort_queue();
        if (attempt & 1)
            seq_dormant_to_swd();
        else
            seq_jtag_to_swd();
        dp_read(DP_DPIDR, &swd_dpidr);
        if ((r = swd_sync()) != ACK_OK) {
            if (verbose)
                fprintf(stderr, "DPIDR read: %s\n", ackstr(r));
            continue;
        }
        /* DAPABORT, clear the sticky flags */
        dp_write(DP_ABORT, 0x1F);
        /* CSYSPWRUPREQ | CDBGPWRUPREQ | ORUNDETECT */
        dp_write(DP_CTRLSTAT, 0x50000001u);
        if ((r = swd_sync()) != ACK_OK)
            continue;
        for (int i = 0; i < 100; i++) {
            dp_read(DP_CTRLSTAT, &v);
            if (swd_sync() == ACK_OK && (v & 0xA0000000u) == 0xA0000000u)
                break;
            usleep(1000);
        }
        if ((v & 0xA0000000u) != 0xA0000000u)
            continue;
        /* The first AP access shows how slow the target clock is */
        for (int k = 0; k < 6; k++) {
            ap_read(AP_CSW, &csw);
            if ((r = swd_sync()) != ACK_OK) {
                dp_write(DP_ABORT, 0x1E);
                swd_sync();
                more_idle(0);
                continue;
            }
            break;
        }
        if (r != ACK_OK) {
            if (verbose)
                fprintf(stderr, "AP CSW read: %s\n", ackstr(r));
            continue;
        }
        csw_base = csw & ~CSW_MASK;
        set_csw(csw_for(CSW_SIZE32, 0));
        if ((r = swd_sync()) != ACK_OK)
            continue;
        return 0;
    }
    if (!quiet)
        fprintf(stderr, "tcswd: no SWD response from the target\n");
    return -1;
}

int swd_recover(void)
{
    uint32_t cs = 0;

    swd_abort_queue();
    /* Clear the sticky flags only: DAPABORT would cancel an AP transfer
     * that is just slow, such as a write at the 4 MHz reset clock */
    dp_read(DP_CTRLSTAT, &cs);
    dp_write(DP_ABORT, 0x1E);
    if (swd_sync() == ACK_OK)
        return (cs & CS_STICKYERR) ? 1 : 0;
    if (swd_connect(0) != 0)
        die("lost the SWD connection");
    return 0;
}

/* ---- memory access ------------------------------------------------------ */

void q_rd32(uint32_t addr, uint32_t *dst)
{
    set_csw(csw_for(CSW_SIZE32, 0));
    ap_write(AP_TAR, addr);
    ap_read(AP_DRW, dst);
}

void q_wr32(uint32_t addr, uint32_t v)
{
    set_csw(csw_for(CSW_SIZE32, 0));
    ap_write(AP_TAR, addr);
    ap_write(AP_DRW, v);
}

void q_inc_begin(void)
{
    set_csw(csw_for(CSW_SIZE32, 1));
}

void q_tar(uint32_t addr)
{
    ap_write(AP_TAR, addr);
}

void q_drw(uint32_t v)
{
    ap_write(AP_DRW, v);
}

/* Finish a batch of writes. With every ACK OK, CTRL/STAT (read at the end
 * of the batch) still shows a bus error from a write. Returns 0, -1 for a
 * bus error, or 1 to retry. */
static int end_write_batch(uint32_t *cs, int write)
{
    int r = swd_sync();

    if (r == ACK_OK) {
        if (!(*cs & CS_STICKYERR))
            return 0;
        swd_recover();
        return -1;
    }
    if (verbose > 1)
        fprintf(stderr, "write batch: %s\n", ackstr(r));
    if (swd_recover())
        return -1;
    more_idle(write);
    return 1;
}

int rd32(uint32_t addr, uint32_t *v)
{
    for (int tries = 0; tries < 8; tries++) {
        int r;

        q_rd32(addr, v);
        r = swd_sync();
        if (r == ACK_OK)
            return 0;
        if (verbose > 1)
            fprintf(stderr, "read of 0x%08x: %s\n", addr, ackstr(r));
        if (swd_recover())
            return -1;
        more_idle(0);
    }
    return -1;
}

/* Only TAR and DRW are sent before the check, so a retry is safe: a write
 * that got WAIT or FAULT was not done. */
int wr32(uint32_t addr, uint32_t v)
{
    for (int tries = 0; tries < 8; tries++) {
        uint32_t cs = 0;
        int r;

        q_wr32(addr, v);
        dp_read(DP_CTRLSTAT, &cs);
        r = end_write_batch(&cs, 1);
        if (r <= 0)
            return r;
    }
    return -1;
}

uint32_t rd32_or_die(uint32_t addr)
{
    uint32_t v = 0;

    if (rd32(addr, &v) != 0)
        die("read of 0x%08x failed", addr);
    return v;
}

void wr32_or_die(uint32_t addr, uint32_t v)
{
    if (wr32(addr, v) != 0)
        die("write of 0x%08x to 0x%08x failed", v, addr);
}

/* Read words with address auto-increment. TAR is set again at every 1 KB
 * boundary, the smallest auto-increment range the AP has to support. */
int read_block(uint32_t addr, uint32_t *buf, uint32_t nwords)
{
    for (int tries = 0; tries < 5; tries++) {
        uint32_t a = addr, left = nwords, *p = buf;

        while (left) {
            uint32_t chunk = (0x400u - (a & 0x3FFu)) / 4u;

            if (chunk > left)
                chunk = left;
            set_csw(csw_for(CSW_SIZE32, 1));
            ap_write(AP_TAR, a);
            ap_select(AP_DRW);
            q_xfer(1, 1, AP_DRW & 0xC, 0, NULL);
            for (uint32_t i = 1; i < chunk; i++)
                q_xfer(1, 1, AP_DRW & 0xC, 0, &p[i - 1]);
            dp_read(DP_RDBUFF, &p[chunk - 1]);
            a += chunk * 4u;
            p += chunk;
            left -= chunk;
        }
        if (swd_sync() == ACK_OK)
            return 0;
        if (swd_recover())
            return -1;
        more_idle(0);
    }
    return -1;
}

int write_block(uint32_t addr, const uint32_t *buf, uint32_t nwords)
{
    for (int tries = 0; tries < 5; tries++) {
        uint32_t a = addr, left = nwords, cs = 0;
        const uint32_t *p = buf;
        int r;

        while (left) {
            uint32_t chunk = (0x400u - (a & 0x3FFu)) / 4u;

            if (chunk > left)
                chunk = left;
            set_csw(csw_for(CSW_SIZE32, 1));
            ap_write(AP_TAR, a);
            for (uint32_t i = 0; i < chunk; i++)
                ap_write(AP_DRW, p[i]);
            a += chunk * 4u;
            p += chunk;
            left -= chunk;
        }
        dp_read(DP_CTRLSTAT, &cs);
        r = end_write_batch(&cs, 1);
        if (r <= 0)
            return r;
    }
    return -1;
}

/* Byte accesses use the byte lane given by the low address bits */
static int rd8(uint32_t addr, uint8_t *b)
{
    for (int tries = 0; tries < 5; tries++) {
        uint32_t v = 0;

        set_csw(csw_for(CSW_SIZE8, 0));
        ap_write(AP_TAR, addr);
        ap_read(AP_DRW, &v);
        if (swd_sync() == ACK_OK) {
            *b = (uint8_t)(v >> ((addr & 3u) * 8u));
            return 0;
        }
        if (swd_recover())
            return -1;
        more_idle(0);
    }
    return -1;
}

static int wr8(uint32_t addr, uint8_t b)
{
    for (int tries = 0; tries < 5; tries++) {
        uint32_t cs = 0;
        int r;

        set_csw(csw_for(CSW_SIZE8, 0));
        ap_write(AP_TAR, addr);
        ap_write(AP_DRW, (uint32_t)b << ((addr & 3u) * 8u));
        dp_read(DP_CTRLSTAT, &cs);
        r = end_write_batch(&cs, 1);
        if (r <= 0)
            return r;
    }
    return -1;
}

int mem_read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    while (len && (addr & 3u)) {
        if (rd8(addr++, buf++) != 0)
            return -1;
        len--;
    }
    if (len >= 4) {
        uint32_t nwords = len / 4u;
        uint32_t *w = malloc((size_t)nwords * 4u);

        if (!w)
            die("out of memory");
        if (read_block(addr, w, nwords) != 0) {
            free(w);
            return -1;
        }
        for (uint32_t i = 0; i < nwords; i++)
            put_le32(buf + i * 4u, w[i]);
        free(w);
        addr += nwords * 4u;
        buf += nwords * 4u;
        len -= nwords * 4u;
    }
    while (len) {
        if (rd8(addr++, buf++) != 0)
            return -1;
        len--;
    }
    return 0;
}

int mem_write(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    while (len && (addr & 3u)) {
        if (wr8(addr++, *buf++) != 0)
            return -1;
        len--;
    }
    if (len >= 4) {
        uint32_t nwords = len / 4u;
        uint32_t *w = malloc((size_t)nwords * 4u);

        if (!w)
            die("out of memory");
        for (uint32_t i = 0; i < nwords; i++)
            w[i] = le32(buf + i * 4u);
        if (write_block(addr, w, nwords) != 0) {
            free(w);
            return -1;
        }
        free(w);
        addr += nwords * 4u;
        buf += nwords * 4u;
        len -= nwords * 4u;
    }
    while (len) {
        if (wr8(addr++, *buf++) != 0)
            return -1;
        len--;
    }
    return 0;
}

/* ---- nRESET ------------------------------------------------------------- */

void nrst_set(int asserted)
{
    swd_sync();
    nrst_dir = asserted ? PIN_NRST : 0;
    pins(0, PIN_SWCLK | PIN_SWDIO);
    run_cmds();
}

void nrst_pulse(unsigned ms)
{
    nrst_set(1);
    usleep(ms * 1000u);
    nrst_set(0);
}

/* ---- adapter ------------------------------------------------------------ */

static void adapter_close(void)
{
    uint8_t c[3] = { 0x80, 0x00, 0x00 };

    if (!ftdi_is_open)
        return;
    /* Leave every pin as an input with nRESET released. Stay in MPSSE
     * mode: UART mode would drive SWCLK (TXD) and SWO (RTS#). */
    ftdi_write_data(ftdi, c, 3);
    ftdi_usb_close(ftdi);
    ftdi_free(ftdi);
    ftdi_is_open = 0;
}

/* Drain anything left over from an earlier run, then check that a bad
 * opcode (0xAA) comes back as 0xFA 0xAA. */
static void mpsse_sync(void)
{
    uint8_t buf[512];
    uint8_t c[2] = { 0xAA, 0x87 };

    for (int attempt = 0; attempt < 5; attempt++) {
        double end;
        int have = 0;

        while (ftdi_read_data(ftdi, buf, sizeof(buf)) > 0)
            ;
        if (ftdi_write_data(ftdi, c, 2) != 2)
            die("USB write failed: %s", ftdi_get_error_string(ftdi));
        end = now() + 0.5;
        while (now() < end) {
            int r = ftdi_read_data(ftdi, buf + have,
                                   (int)sizeof(buf) - have);

            if (r < 0)
                die("USB read failed: %s", ftdi_get_error_string(ftdi));
            have += r;
            for (int i = 0; i + 1 < have; i++) {
                if (buf[i] == 0xFA && buf[i + 1] == 0xAA) {
                    /* nothing may be left for the first batch to read */
                    usleep(5000);
                    while (ftdi_read_data(ftdi, buf, sizeof(buf)) > 0)
                        ;
                    return;
                }
            }
            if (have == (int)sizeof(buf))
                break;
            if (r == 0)
                usleep(1000);
        }
    }
    die("MPSSE did not sync");
}

void adapter_open(const char *serial)
{
    struct ftdi_device_list *list = NULL, *d;
    struct libusb_device *dev = NULL;
    unsigned div;
    int n;

    ftdi = ftdi_new();
    if (!ftdi)
        die("ftdi_new failed");
    n = ftdi_usb_find_all(ftdi, &list, 0x0403, 0x6014);
    if (n < 0)
        die("USB scan failed: %s", ftdi_get_error_string(ftdi));
    for (d = list; d; d = d->next) {
        char manuf[64] = "", desc[64] = "", ser[64] = "";

        ftdi_usb_get_strings(ftdi, d->dev, manuf, sizeof(manuf), desc,
                             sizeof(desc), ser, sizeof(ser));
        if (serial ? strcmp(ser, serial) == 0
                   : strcmp(manuf, "Tag-Connect") == 0) {
            dev = d->dev;
            if (verbose)
                fprintf(stderr, "adapter: %s %s, serial %s\n", manuf, desc,
                        ser);
            break;
        }
    }
    if (!dev) {
        ftdi_list_free(&list);
        if (serial)
            die("no FT232H with serial %s", serial);
        die("no Tag-Connect FT232H adapter found (use -s SERIAL)");
    }
    if (ftdi_usb_open_dev(ftdi, dev) < 0)
        die("open failed: %s", ftdi_get_error_string(ftdi));
    ftdi_list_free(&list);
    ftdi_is_open = 1;
    atexit(adapter_close);
    ftdi_usb_reset(ftdi);
    ftdi_set_latency_timer(ftdi, 1);
    ftdi_set_bitmode(ftdi, 0, BITMODE_RESET);
    if (ftdi_set_bitmode(ftdi, 0, BITMODE_MPSSE) < 0)
        die("MPSSE mode failed: %s", ftdi_get_error_string(ftdi));
    ftdi_tcioflush(ftdi);
    usleep(50000);
    mpsse_sync();
    /* 60 MHz base clock, no adaptive or 3-phase clocking, no loopback */
    q(0x8A);
    q(0x97);
    q(0x8D);
    q(0x85);
    if (clk_khz > 30000)
        clk_khz = 30000;
    if (clk_khz < 100)
        clk_khz = 100;
    div = 30000u / clk_khz - 1u;
    clk_khz = 30000u / (div + 1u);
    q(0x86);
    q((uint8_t)(div & 0xFF));
    q((uint8_t)(div >> 8));
    pins(0, PIN_SWCLK | PIN_SWDIO);
    run_cmds();
}
