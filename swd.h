/* swd.h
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

/* SWD on an FT232H with SWDIO on ADBUS3 (TMS), SWCLK on ADBUS0 (TCK) and
 * nRESET on ADBUS1 (TDI). Bits to the target are shifted out with the
 * MPSSE TMS command; bits from the target are sampled with GPIO reads,
 * since the MPSSE can only clock data in on TDO.
 *
 * Transfers are queued and sent in batches with overrun detection on, so
 * a transfer that got WAIT or FAULT, and every one after it in the batch,
 * was not done. The q_* functions queue; swd_sync() sends the queue and
 * returns the first bad ACK. The rd32()/wr32()/mem_*() functions are
 * synchronous and retry. */

#ifndef TCSWD_SWD_H
#define TCSWD_SWD_H

#include <stdint.h>

#define ACK_OK      1
#define ACK_WAIT    2
#define ACK_FAULT   4
#define ACK_PARITY  (-1)

extern uint32_t swd_dpidr;

/* SWCLK frequency in kHz; set it before adapter_open() */
void swd_set_clock(unsigned khz);
unsigned swd_clock(void);
void adapter_open(const char *serial);

/* nRESET on TC2030 pin 3 */
void nrst_set(int asserted);
void nrst_pulse(unsigned ms);

int swd_connect(int quiet);
int swd_sync(void);
/* Call after a failed batch. Clears the sticky flags and returns 1 if a
 * bus error was flagged (so a retry will not help), else 0. */
int swd_recover(void);
/* Drop whatever is queued, after die() jumped out of a batch */
void swd_abort_queue(void);
const char *ackstr(int ack);
/* Raise the idle time after AP writes (write=1) or reads (write=0) */
void more_idle(int write);
/* Idle time after AP writes and reads, in us. The AP runs on the target
 * clock, so it needs about 16 us per access at the 4 MHz reset clock. */
void swd_get_idle(unsigned *write_us, unsigned *read_us);
void swd_set_idle(unsigned write_us, unsigned read_us);
/* Raise the idle times to at least these */
void swd_min_idle(unsigned write_us, unsigned read_us);

/* Queued word accesses (no auto-increment). Read results are valid after
 * swd_sync() returns ACK_OK. */
void q_rd32(uint32_t addr, uint32_t *dst);
void q_wr32(uint32_t addr, uint32_t v);
/* Queued auto-increment word writes, for flash programming */
void q_inc_begin(void);
void q_tar(uint32_t addr);
void q_drw(uint32_t v);
/* Idle for a time in us, clocking SWCLK with SWDIO low */
void q_idle(unsigned us);

/* Synchronous accesses. They return 0, or -1 on a bus error or when the
 * retries run out. */
int rd32(uint32_t addr, uint32_t *v);
int wr32(uint32_t addr, uint32_t v);
uint32_t rd32_or_die(uint32_t addr);
void wr32_or_die(uint32_t addr, uint32_t v);
int read_block(uint32_t addr, uint32_t *buf, uint32_t nwords);
int write_block(uint32_t addr, const uint32_t *buf, uint32_t nwords);
/* Any address and length: bytes at the ends, words in between */
int mem_read(uint32_t addr, uint8_t *buf, uint32_t len);
int mem_write(uint32_t addr, const uint8_t *buf, uint32_t len);

#endif
