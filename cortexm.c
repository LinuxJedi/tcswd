/* cortexm.c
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

#include "cortexm.h"
#include "swd.h"
#include "util.h"

#include <stdio.h>
#include <unistd.h>

#define AIRCR_REG   0xE000ED0Cu
#define DCRSR_REG   0xE000EDF4u
#define DCRDR_REG   0xE000EDF8u

#define DBGKEY      0xA05F0000u
#define C_DEBUGEN   (1u << 0)
#define C_HALT      (1u << 1)
#define C_STEP      (1u << 2)
#define C_MASKINTS  (1u << 3)
#define S_REGRDY    (1u << 16)
#define S_RESET_ST  (1u << 25)
#define DCRSR_WRITE (1u << 16)

#define FP_CTRL     0xE0002000u
#define FP_COMP0    0xE0002008u
#define FP_KEY      (1u << 1)
#define FP_ENABLE   (1u << 0)

#define DWT_CTRL    0xE0001000u
#define DWT_COMP0   0xE0001020u
#define DWT_FUNC0   0xE0001028u
#define DWT_DEVARCH 0xE0001FBCu
#define DWT_MATCHED (1u << 24)

#define MAX_BP 16
#define MAX_WP 16

/* ---- run control -------------------------------------------------------- */

int cm_connect_under_reset(void)
{
    nrst_set(1);
    if (swd_connect(0) != 0) {
        nrst_set(0);
        return -1;
    }
    wr32(DHCSR_REG, DBGKEY | C_DEBUGEN | C_HALT);
    wr32(DEMCR_REG, DEMCR_VC_CORERESET);
    nrst_set(0);
    usleep(20000);
    swd_min_idle(16, 16);
    swd_recover();
    /* Do not catch the next reset, which may be the firmware's own */
    wr32(DEMCR_REG, 0);
    cm_dfsr();
    return 0;
}

int cm_demcr(uint32_t mask, uint32_t val)
{
    uint32_t v;

    if (rd32(DEMCR_REG, &v) != 0)
        return -1;
    return wr32(DEMCR_REG, (v & ~mask) | (val & mask));
}

int cm_is_halted(int *halted)
{
    uint32_t v;

    if (rd32(DHCSR_REG, &v) != 0)
        return -1;
    *halted = (v & S_HALT) ? 1 : 0;
    return 0;
}

static int wait_halt(double timeout_s)
{
    double end = now() + timeout_s;
    int halted;

    do {
        if (cm_is_halted(&halted) != 0)
            return -1;
        if (halted)
            return 0;
    } while (now() < end);
    return -1;
}

int cm_halt(void)
{
    if (wr32(DHCSR_REG, DBGKEY | C_DEBUGEN | C_HALT) != 0)
        return -1;
    return wait_halt(1.0);
}

int cm_resume(void)
{
    return wr32(DHCSR_REG, DBGKEY | C_DEBUGEN);
}

int cm_detach(void)
{
    return wr32(DHCSR_REG, DBGKEY);
}

/* Step one instruction with interrupts masked, so the step does not land
 * in an interrupt handler. */
int cm_step(void)
{
    int r;

    if (wr32(DHCSR_REG, DBGKEY | C_DEBUGEN | C_HALT | C_MASKINTS) != 0 ||
        wr32(DHCSR_REG, DBGKEY | C_DEBUGEN | C_MASKINTS | C_STEP) != 0)
        return -1;
    r = wait_halt(1.0);
    /* A WFI with interrupts masked never finishes: halt it */
    if (wr32(DHCSR_REG, DBGKEY | C_DEBUGEN | C_HALT) != 0)
        return -1;
    if (r != 0)
        r = wait_halt(1.0);
    return r;
}

uint32_t cm_dfsr(void)
{
    uint32_t v = 0;

    if (rd32(DFSR_REG, &v) == 0 && v)
        wr32(DFSR_REG, v);
    return v;
}

/* ---- core registers ----------------------------------------------------- */

static int wait_regrdy(void)
{
    for (int i = 0; i < 50; i++) {
        uint32_t v;

        if (rd32(DHCSR_REG, &v) != 0)
            return -1;
        if (v & S_REGRDY)
            return 0;
    }
    return -1;
}

int cm_read_reg(uint8_t sel, uint32_t *v)
{
    if (wr32(DCRSR_REG, sel) != 0 || wait_regrdy() != 0)
        return -1;
    return rd32(DCRDR_REG, v);
}

int cm_write_reg(uint8_t sel, uint32_t v)
{
    if (wr32(DCRDR_REG, v) != 0 ||
        wr32(DCRSR_REG, sel | DCRSR_WRITE) != 0)
        return -1;
    return wait_regrdy();
}

/* Read several registers in one batch. Any register whose transfer was
 * not ready in time is read again on its own. */
int cm_read_regs(const uint8_t *sel, int n, uint32_t *vals)
{
    uint32_t st[64];

    if (n > 64)
        return -1;
    for (int tries = 0; tries < 3; tries++) {
        int r;

        for (int i = 0; i < n; i++) {
            st[i] = 0;
            q_wr32(DCRSR_REG, sel[i]);
            q_rd32(DHCSR_REG, &st[i]);
            q_rd32(DCRDR_REG, &vals[i]);
        }
        r = swd_sync();
        if (r == ACK_OK) {
            for (int i = 0; i < n; i++)
                if (!(st[i] & S_REGRDY) && cm_read_reg(sel[i], &vals[i]))
                    return -1;
            return 0;
        }
        if (swd_recover())
            return -1;
        more_idle(1);
    }
    return -1;
}

/* ---- reset -------------------------------------------------------------- */

void reset_halt(void)
{
    uint32_t v, demcr, dfsr;

    wr32_or_die(DHCSR_REG, DBGKEY | C_DEBUGEN | C_HALT);
    demcr = rd32_or_die(DEMCR_REG);
    wr32_or_die(DEMCR_REG, demcr | DEMCR_VC_CORERESET);
    cm_dfsr();
    nrst_pulse(5);
    usleep(20000);
    /* The core now runs from the reset clock */
    swd_min_idle(16, 16);
    swd_recover();
    /* The reset vector catch is sticky in DFSR. S_RESET_ST is cleared by
     * any read, which may be one that got WAIT and was retried. */
    dfsr = rd32_or_die(DFSR_REG);
    v = rd32_or_die(DHCSR_REG);
    if (!(dfsr & DFSR_VCATCH) && !(v & S_RESET_ST)) {
        fprintf(stderr, "tcswd: nRESET had no effect, using SYSRESETREQ\n");
        wr32(AIRCR_REG, 0x05FA0004u);
        usleep(20000);
        swd_min_idle(16, 16);
        swd_recover();
        v = rd32_or_die(DHCSR_REG);
    }
    if (!(v & S_HALT)) {
        wr32_or_die(DHCSR_REG, DBGKEY | C_DEBUGEN | C_HALT);
        v = rd32_or_die(DHCSR_REG);
    }
    if (!(v & S_HALT))
        die("could not halt the core (DHCSR 0x%08x)", v);
    /* Do not catch the next reset, which may be the firmware's own */
    wr32_or_die(DEMCR_REG, demcr & ~DEMCR_VC_CORERESET);
    cm_dfsr();
    if (verbose)
        fprintf(stderr, "core halted after reset (DHCSR 0x%08x)\n", v);
}

void reset_run(void)
{
    uint32_t v;

    if (rd32(DEMCR_REG, &v) == 0)
        wr32(DEMCR_REG, v & ~DEMCR_VC_CORERESET);
    wr32(DHCSR_REG, DBGKEY);
    nrst_pulse(5);
}

/* ---- FPB breakpoints ---------------------------------------------------- */

static int fpb_num, fpb_rev;
static uint32_t bp_addr[MAX_BP];
static int bp_used[MAX_BP];

int cm_bp_init(void)
{
    uint32_t v;

    if (rd32(FP_CTRL, &v) != 0)
        return -1;
    fpb_num = (int)(((v >> 8) & 0x70u) | ((v >> 4) & 0xFu));
    if (fpb_num > MAX_BP)
        fpb_num = MAX_BP;
    fpb_rev = (int)(v >> 28);
    for (int i = 0; i < fpb_num; i++) {
        bp_used[i] = 0;
        wr32(FP_COMP0 + 4u * (uint32_t)i, 0);
    }
    return wr32(FP_CTRL, FP_KEY | FP_ENABLE);
}

int cm_bp_count(void)
{
    return fpb_num;
}

int cm_bp_add(uint32_t addr)
{
    uint32_t comp;
    int i;

    for (i = 0; i < fpb_num; i++)
        if (bp_used[i] && bp_addr[i] == addr)
            return 0;
    for (i = 0; i < fpb_num && bp_used[i]; i++)
        ;
    if (i == fpb_num)
        return -1;
    if (fpb_rev >= 1) {
        comp = (addr & ~1u) | 1u;
    }
    else {
        /* FPBv1 only covers the code region */
        if (addr >= 0x20000000u)
            return -1;
        comp = (addr & 0x1FFFFFFCu) |
               ((addr & 2u) ? 0x80000000u : 0x40000000u) | 1u;
    }
    if (wr32(FP_COMP0 + 4u * (uint32_t)i, comp) != 0 ||
        wr32(FP_CTRL, FP_KEY | FP_ENABLE) != 0)
        return -1;
    bp_addr[i] = addr;
    bp_used[i] = 1;
    return 0;
}

int cm_bp_remove(uint32_t addr)
{
    for (int i = 0; i < fpb_num; i++) {
        if (bp_used[i] && bp_addr[i] == addr) {
            bp_used[i] = 0;
            return wr32(FP_COMP0 + 4u * (uint32_t)i, 0);
        }
    }
    return -1;
}

void cm_bp_clear_all(void)
{
    for (int i = 0; i < fpb_num; i++) {
        bp_used[i] = 0;
        wr32(FP_COMP0 + 4u * (uint32_t)i, 0);
    }
    wr32(FP_CTRL, FP_KEY);
}

/* ---- DWT watchpoints (ARMv8-M) ------------------------------------------ */

static int dwt_num, dwt_v8;
static struct {
    uint32_t addr, len;
    int type, used;
} wp[MAX_WP];

int cm_wp_init(void)
{
    uint32_t ctrl, devarch;

    if (rd32(DWT_CTRL, &ctrl) != 0 || rd32(DWT_DEVARCH, &devarch) != 0)
        return -1;
    dwt_num = (int)(ctrl >> 28);
    if (dwt_num > MAX_WP)
        dwt_num = MAX_WP;
    dwt_v8 = (devarch & 0xFFFFu) == 0x1A02u;
    for (int i = 0; i < dwt_num; i++) {
        wp[i].used = 0;
        if (dwt_v8)
            wr32(DWT_FUNC0 + 16u * (uint32_t)i, 0);
    }
    return 0;
}

int cm_wp_count(void)
{
    return dwt_v8 ? dwt_num : 0;
}

int cm_wp_add(uint32_t addr, uint32_t len, int type)
{
    uint32_t match, size;
    int i;

    if (!dwt_v8)
        return -1;
    switch (len) {
    case 1: size = 0; break;
    case 2: size = 1; break;
    case 4: size = 2; break;
    default: return -1;
    }
    if (addr & (len - 1u))
        return -1;
    switch (type) {
    case WP_WRITE: match = 5; break;
    case WP_READ: match = 6; break;
    case WP_ACCESS: match = 4; break;
    default: return -1;
    }
    for (i = 0; i < dwt_num && wp[i].used; i++)
        ;
    if (i == dwt_num)
        return -1;
    /* MATCH data address, ACTION debug event, DATAVSIZE access size */
    if (wr32(DWT_COMP0 + 16u * (uint32_t)i, addr) != 0 ||
        wr32(DWT_FUNC0 + 16u * (uint32_t)i,
             match | (1u << 4) | (size << 10)) != 0)
        return -1;
    wp[i].addr = addr;
    wp[i].len = len;
    wp[i].type = type;
    wp[i].used = 1;
    return 0;
}

int cm_wp_remove(uint32_t addr, uint32_t len, int type)
{
    for (int i = 0; i < dwt_num; i++) {
        if (wp[i].used && wp[i].addr == addr && wp[i].len == len &&
            wp[i].type == type) {
            wp[i].used = 0;
            return wr32(DWT_FUNC0 + 16u * (uint32_t)i, 0);
        }
    }
    return -1;
}

int cm_wp_hit(uint32_t *addr, int *type)
{
    for (int i = 0; i < dwt_num; i++) {
        uint32_t f;

        if (!wp[i].used)
            continue;
        /* MATCHED clears when read */
        if (rd32(DWT_FUNC0 + 16u * (uint32_t)i, &f) == 0 &&
            (f & DWT_MATCHED)) {
            *addr = wp[i].addr;
            *type = wp[i].type;
            return 0;
        }
    }
    return -1;
}

void cm_wp_clear_all(void)
{
    for (int i = 0; i < dwt_num; i++) {
        wp[i].used = 0;
        if (dwt_v8)
            wr32(DWT_FUNC0 + 16u * (uint32_t)i, 0);
    }
}
