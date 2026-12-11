/* flash.c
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

#include "flash.h"
#include "cortexm.h"
#include "swd.h"
#include "util.h"

#include <string.h>

#define DBGMCU_IDCODE   0xE0044000u
#define DBGMCU_CR       0xE0044004u
#define DBGMCU_APB1FZR1 0xE0044008u
#define FLASHSIZE_REG   0x0BFA07A0u

#define FLASH_REG     0x40022000u
#define FLASH_NSKEYR  (FLASH_REG + 0x08u)
#define FLASH_NSSR    (FLASH_REG + 0x20u)
#define FLASH_NSCR    (FLASH_REG + 0x28u)
#define FLASH_OPTR    (FLASH_REG + 0x40u)
#define FLASH_KEY1    0x45670123u
#define FLASH_KEY2    0xCDEF89ABu
#define NSSR_EOP      0x1u
#define NSSR_ERRORS   0x20FAu
#define NSSR_BSY      (1u << 16)
#define NSSR_WDW      (1u << 17)
#define NSCR_PG       0x1u
#define NSCR_PER      0x2u
#define NSCR_PNB_POS  3
#define NSCR_BKER     (1u << 11)
#define NSCR_BWR      (1u << 14)
#define NSCR_STRT     (1u << 16)
#define NSCR_LOCK     (1u << 31)
#define OPTR_SWAP     (1u << 20)
#define OPTR_DUALBANK (1u << 21)
#define OPTR_TZEN     (1u << 31)

#define FLASH_ACR     (FLASH_REG + 0x00u)

#define RCC_CR        0x46020C00u
#define RCC_ICSCR1    0x46020C08u
#define RCC_CFGR1     0x46020C1Cu
#define CR_MSISRDY    (1u << 2)
#define ICSCR1_MSIRGSEL (1u << 23)
#define ICSCR1_MSISRANGE (0xFu << 28)
#define CFGR1_SWS     (3u << 2)

#define ICACHE_CR     0x40030400u
#define ICACHE_SR     0x40030404u

/* Programming takes 118 us per quad-word, or 48 us per quad-word in a
 * burst (8 quad-words): these leave about 25% spare. */
unsigned flash_qw_delay_us = 150;
unsigned flash_burst_delay_us = 480;

/* Idle after each word written to the flash write buffer */
static unsigned data_idle_us;

static int boosted;
static uint32_t saved_acr, saved_icscr1;

static int wait_msis(void)
{
    for (int i = 0; i < 100; i++) {
        uint32_t v;

        if (rd32(RCC_CR, &v) == 0 && (v & CR_MSISRDY))
            return 0;
    }
    return -1;
}

int stm32_clock_boost(void)
{
    uint32_t cfgr1;

    if (boosted)
        return 0;
    /* Only from MSIS, as after a reset */
    if (rd32(RCC_CFGR1, &cfgr1) != 0 || (cfgr1 & CFGR1_SWS) != 0)
        return -1;
    saved_acr = rd32_or_die(FLASH_ACR);
    saved_icscr1 = rd32_or_die(RCC_ICSCR1);
    /* 24 MHz needs one wait state in voltage range 4, the reset range */
    if ((saved_acr & 0xFu) == 0) {
        wr32_or_die(FLASH_ACR, saved_acr | 1u);
        if ((rd32_or_die(FLASH_ACR) & 0xFu) != 1u)
            die("could not set the flash wait states");
    }
    wr32_or_die(RCC_ICSCR1, (saved_icscr1 & ~ICSCR1_MSISRANGE) |
                (1u << 28) | ICSCR1_MSIRGSEL);
    if (wait_msis() != 0)
        die("MSIS did not settle at 24 MHz");
    boosted = 1;
    swd_set_idle(2, 0);
    if (verbose)
        fprintf(stderr, "target clock raised to 24 MHz\n");
    return 0;
}

void stm32_clock_restore(void)
{
    if (!boosted)
        return;
    boosted = 0;
    swd_set_idle(16, 8);
    wr32_or_die(RCC_ICSCR1, saved_icscr1);
    if (wait_msis() != 0)
        die("MSIS did not settle after restoring the clock");
    wr32_or_die(FLASH_ACR, saved_acr);
}

void flash_probe(struct flash_info *t)
{
    uint32_t dev;

    t->idcode = rd32_or_die(DBGMCU_IDCODE);
    t->optr = rd32_or_die(FLASH_OPTR);
    t->flash_size = (rd32_or_die(FLASHSIZE_REG) & 0xFFFFu) * 1024u;
    if (t->flash_size == 0 || t->flash_size > MAX_FLASH)
        t->flash_size = MAX_FLASH;
    t->bank_size = t->flash_size / 2u;
    dev = t->idcode & 0xFFFu;
    if (dev != 0x482 && dev != 0x481)
        fprintf(stderr, "tcswd: warning: DEV_ID 0x%03x is not an STM32U5\n",
                dev);
}

void flash_print_info(const struct flash_info *t, FILE *out)
{
    uint32_t rdp = t->optr & 0xFFu;
    uint32_t dhcsr = rd32_or_die(DHCSR_REG);

    fprintf(out, "DPIDR          0x%08x\n", swd_dpidr);
    fprintf(out, "CPUID          0x%08x\n", rd32_or_die(CPUID_REG));
    fprintf(out, "DBGMCU_IDCODE  0x%08x (DEV_ID 0x%03x, REV 0x%04x)\n",
            t->idcode, t->idcode & 0xFFFu, t->idcode >> 16);
    fprintf(out, "Flash          %u KB\n", t->flash_size / 1024u);
    fprintf(out, "FLASH_OPTR     0x%08x (RDP %s, TZEN %u, SWAP_BANK %u, "
            "DUALBANK %u)\n", t->optr,
            rdp == 0xAA ? "level 0" : rdp == 0x55 ? "level 0.5" :
            rdp == 0xCC ? "level 2" : "level 1",
            (t->optr >> 31) & 1u, (t->optr >> 20) & 1u,
            (t->optr >> 21) & 1u);
    fprintf(out, "Initial SP     0x%08x\n", rd32_or_die(FLASH_BASE));
    fprintf(out, "Reset vector   0x%08x\n", rd32_or_die(FLASH_BASE + 4));
    fprintf(out, "Core           %s (DHCSR 0x%08x)\n",
            (dhcsr & S_HALT) ? "halted" : "running", dhcsr);
}

void flash_check(const struct flash_info *t)
{
    uint32_t rdp = t->optr & 0xFFu;

    if (rdp != 0xAA)
        die("flash is read protected (RDP 0x%02x); not supported", rdp);
    if (t->optr & OPTR_TZEN)
        die("TrustZone is enabled (TZEN=1); not supported");
    if (t->flash_size != MAX_FLASH && !(t->optr & OPTR_DUALBANK))
        die("single-bank flash layout is not supported");
}

static void flash_unlock(void)
{
    if (rd32_or_die(FLASH_NSCR) & NSCR_LOCK) {
        wr32_or_die(FLASH_NSKEYR, FLASH_KEY1);
        wr32_or_die(FLASH_NSKEYR, FLASH_KEY2);
        if (rd32_or_die(FLASH_NSCR) & NSCR_LOCK)
            die("flash did not unlock");
    }
    wr32_or_die(FLASH_NSSR, NSSR_ERRORS | NSSR_EOP);
}

static void flash_lock(void)
{
    wr32(FLASH_NSCR, NSCR_LOCK);
}

static uint32_t flash_wait(unsigned timeout_ms)
{
    double end = now() + timeout_ms / 1000.0;
    uint32_t sr;

    for (;;) {
        sr = rd32_or_die(FLASH_NSSR);
        if (!(sr & (NSSR_BSY | NSSR_WDW)))
            return sr;
        if (now() > end)
            die("flash stayed busy (NSSR 0x%08x)", sr);
    }
}

static void flash_erase_page(const struct flash_info *t, uint32_t off)
{
    uint32_t bank = off / t->bank_size;
    uint32_t page = (off % t->bank_size) / PAGE_SIZE;
    uint32_t cr, sr;

    if (t->optr & OPTR_SWAP)
        bank ^= 1u;
    cr = NSCR_PER | (page << NSCR_PNB_POS) | (bank ? NSCR_BKER : 0u);
    flash_wait(100);
    wr32_or_die(FLASH_NSCR, cr);
    wr32_or_die(FLASH_NSCR, cr | NSCR_STRT);
    sr = flash_wait(1000);
    wr32_or_die(FLASH_NSCR, 0);
    if (sr & NSSR_ERRORS) {
        wr32(FLASH_NSSR, NSSR_ERRORS | NSSR_EOP);
        die("erase of page at 0x%08x failed (NSSR 0x%08x)",
            FLASH_BASE + off, sr);
    }
}

static int blank16(const uint8_t *p)
{
    for (int k = 0; k < 16; k++)
        if (p[k] != 0xFF)
            return 0;
    return 1;
}

/* Program one page from buf (PAGE_SIZE bytes). A 128-byte block with no
 * blank quad-word is written as a burst of 8 quad-words, which programs
 * 2.5 times faster; other quad-words are written one at a time, and blank
 * ones are left erased. The delays after each are fixed, since there is no
 * way to wait for BSY inside a queued batch. Returns 0, or -1 if a
 * transfer failed. */
static int flash_program_page(uint32_t off, const uint8_t *buf)
{
    uint32_t sr, mode = 0, base = FLASH_BASE + off;
    unsigned widle, ridle;
    int r;

    flash_wait(100);
    swd_get_idle(&widle, &ridle);
    swd_set_idle(data_idle_us, ridle);
    for (uint32_t b = 0; b < PAGE_SIZE; b += 128) {
        uint32_t want;
        int used = 0;

        for (uint32_t i = 0; i < 128; i += 16)
            used += !blank16(buf + b + i);
        if (!used)
            continue;
        want = used == 8 ? (NSCR_PG | NSCR_BWR) : NSCR_PG;
        if (want != mode) {
            q_wr32(FLASH_NSCR, want);
            q_idle(16);
            mode = want;
        }
        q_inc_begin();
        if (used == 8) {
            q_tar(base + b);
            for (uint32_t k = 0; k < 128; k += 4)
                q_drw(le32(buf + b + k));
            q_idle(flash_burst_delay_us);
            continue;
        }
        for (uint32_t i = 0; i < 128; i += 16) {
            if (blank16(buf + b + i))
                continue;
            q_tar(base + b + i);
            for (uint32_t k = 0; k < 16; k += 4)
                q_drw(le32(buf + b + i + k));
            q_idle(flash_qw_delay_us);
        }
    }
    r = swd_sync();
    swd_set_idle(widle, ridle);
    if (r != ACK_OK) {
        /* Some words were dropped, so the write buffer may be left part
         * full (WDW); the caller resets the target and starts again. */
        if (verbose)
            fprintf(stderr, "page 0x%08x: transfer %s\n", base, ackstr(r));
        swd_recover();
        return -1;
    }
    sr = flash_wait(100);
    wr32_or_die(FLASH_NSCR, 0);
    if (sr & NSSR_ERRORS) {
        wr32(FLASH_NSSR, NSSR_ERRORS | NSSR_EOP);
        if (verbose)
            fprintf(stderr, "page 0x%08x: NSSR 0x%08x\n", base, sr);
        return -1;
    }
    return 0;
}

static int page_flagged(const uint8_t *erase, uint32_t poff)
{
    return erase && erase[poff / PAGE_SIZE];
}

/* The instruction cache does not see flash writes */
static void icache_invalidate(void)
{
    uint32_t cr;

    if (rd32(ICACHE_CR, &cr) != 0 || !(cr & 1u))
        return;
    wr32(ICACHE_CR, cr | 2u);
    for (int i = 0; i < 100; i++) {
        uint32_t sr;

        if (rd32(ICACHE_SR, &sr) != 0 || !(sr & 1u))
            break;
    }
}

void flash_image(const struct flash_info *t, const struct image *im,
                 const uint8_t *erase, FILE *out)
{
    static uint8_t page[PAGE_SIZE];
    static uint32_t words[PAGE_SIZE / 4];
    uint32_t npages = 0, done = 0;
    int was_boosted = boosted;
    double t0, t1;

    flash_check(t);
    if (im->bytes && im->hi > t->flash_size)
        die("image ends at 0x%08x, past the end of the %u KB flash",
            FLASH_BASE + im->hi, t->flash_size / 1024u);
    for (uint32_t poff = 0; poff < t->flash_size; poff += PAGE_SIZE)
        if (page_flagged(erase, poff) || image_page_used(im, poff))
            npages++;
    if (out && im->bytes)
        fprintf(out, "Flashing %u bytes, 0x%08x-0x%08x, %u pages\n",
                im->bytes, FLASH_BASE + im->lo, FLASH_BASE + im->hi,
                npages);
    else if (out)
        fprintf(out, "Erasing %u pages\n", npages);

    if (!was_boosted)
        stm32_clock_boost();
    data_idle_us = boosted ? 1 : 4;
    flash_unlock();
    t0 = now();
    for (uint32_t poff = 0; poff < t->flash_size; poff += PAGE_SIZE) {
        int used = image_page_used(im, poff), ok = 0;

        if (!used && !page_flagged(erase, poff))
            continue;
        /* Keep what is already in the page outside the image */
        if (page_flagged(erase, poff) || image_page_full(im, poff)) {
            memcpy(page, im->data + poff, PAGE_SIZE);
        }
        else {
            if (read_block(FLASH_BASE + poff, words, PAGE_SIZE / 4) != 0)
                die("read of page 0x%08x failed", FLASH_BASE + poff);
            for (uint32_t i = 0; i < PAGE_SIZE; i++)
                page[i] = im->mask[poff + i] ? im->data[poff + i] :
                          (uint8_t)(words[i / 4] >> ((i % 4) * 8));
        }
        for (int attempt = 0; attempt < 4 && !ok; attempt++) {
            flash_erase_page(t, poff);
            if (!used || flash_program_page(poff, page) == 0) {
                ok = 1;
            }
            else {
                int had = boosted;

                flash_qw_delay_us *= 2;
                flash_burst_delay_us *= 2;
                data_idle_us = data_idle_us * 2 + 1;
                fprintf(stderr, "\ntcswd: page 0x%08x failed, retrying "
                        "with delays of %u/%u us\n", FLASH_BASE + poff,
                        flash_qw_delay_us, flash_burst_delay_us);
                /* A reset clears a part-filled write buffer, and puts the
                 * clock back to 4 MHz */
                reset_halt();
                boosted = 0;
                if (had)
                    stm32_clock_boost();
                flash_unlock();
            }
        }
        if (!ok)
            die("could not program page 0x%08x", FLASH_BASE + poff);
        done++;
        if (out) {
            fprintf(out, "\r  %s %u/%u pages", used ? "programmed" : "erased",
                    done, npages);
            fflush(out);
        }
    }
    flash_lock();
    icache_invalidate();
    if (!was_boosted)
        stm32_clock_restore();
    t1 = now();
    if (out) {
        fprintf(out, "\n  took %.1f s", t1 - t0);
        if (im->bytes)
            fprintf(out, " (%.1f KB/s)", im->bytes / 1024.0 / (t1 - t0));
        fprintf(out, "\n");
    }
}

int flash_verify(const struct image *im, FILE *out)
{
    static uint32_t words[PAGE_SIZE / 4];
    uint32_t first = im->lo & ~(PAGE_SIZE - 1u);
    int bad = 0;

    for (uint32_t poff = first; poff < im->hi; poff += PAGE_SIZE) {
        if (!image_page_used(im, poff))
            continue;
        if (read_block(FLASH_BASE + poff, words, PAGE_SIZE / 4) != 0)
            die("read of page 0x%08x failed", FLASH_BASE + poff);
        for (uint32_t i = 0; i < PAGE_SIZE; i++) {
            uint8_t b = (uint8_t)(words[i / 4] >> ((i % 4) * 8));

            if (im->mask[poff + i] && b != im->data[poff + i]) {
                if (bad < 8 && out)
                    fprintf(out, "  mismatch at 0x%08x: flash 0x%02x, "
                            "image 0x%02x\n", FLASH_BASE + poff + i, b,
                            im->data[poff + i]);
                bad++;
            }
        }
    }
    return bad;
}

void stm32_debug_setup(void)
{
    uint32_t v;

    /* DBG_STOP | DBG_STANDBY */
    if (rd32(DBGMCU_CR, &v) == 0)
        wr32(DBGMCU_CR, v | 0x6u);
    /* DBG_WWDG_STOP | DBG_IWDG_STOP */
    if (rd32(DBGMCU_APB1FZR1, &v) == 0)
        wr32(DBGMCU_APB1FZR1, v | (1u << 11) | (1u << 12));
}
