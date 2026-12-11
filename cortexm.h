/* cortexm.h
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

/* Cortex-M debug: run control, core registers, reset, FPB breakpoints and
 * ARMv8-M DWT watchpoints. */

#ifndef TCSWD_CORTEXM_H
#define TCSWD_CORTEXM_H

#include <stdint.h>

#define CPUID_REG   0xE000ED00u
#define DFSR_REG    0xE000ED30u
#define DHCSR_REG   0xE000EDF0u
#define DEMCR_REG   0xE000EDFCu
#define MVFR0_REG   0xE000EF40u

#define S_HALT      (1u << 17)

#define DFSR_HALTED  (1u << 0)
#define DFSR_BKPT    (1u << 1)
#define DFSR_DWTTRAP (1u << 2)
#define DFSR_VCATCH  (1u << 3)
#define DFSR_EXTERNAL (1u << 4)

#define DEMCR_VC_CORERESET (1u << 0)
#define DEMCR_VC_HARDERR   (1u << 10)
#define DEMCR_TRCENA       (1u << 24)

/* DCRSR register selectors */
#define REG_XPSR     0x10
#define REG_MSP      0x11
#define REG_PSP      0x12
#define REG_SPECIAL  0x14  /* CONTROL:FAULTMASK:BASEPRI:PRIMASK */
#define REG_FPSCR    0x21
#define REG_S0       0x40

/* Watchpoint types, as numbered by the GDB Z packets */
#define WP_WRITE  2
#define WP_READ   3
#define WP_ACCESS 4

/* Connect while holding nRESET, for firmware that disabled the SWD pins
 * or sleeps. Leaves the core halted at the reset vector. */
int cm_connect_under_reset(void);
/* Set DEMCR bits under mask to val */
int cm_demcr(uint32_t mask, uint32_t val);

int cm_halt(void);
int cm_is_halted(int *halted);
int cm_resume(void);
/* Let the core run with debug off */
int cm_detach(void);
int cm_step(void);
/* Read and clear the debug fault status */
uint32_t cm_dfsr(void);

int cm_read_reg(uint8_t sel, uint32_t *v);
int cm_write_reg(uint8_t sel, uint32_t v);
int cm_read_regs(const uint8_t *sel, int n, uint32_t *vals);

/* Reset with nRESET (SYSRESETREQ if nRESET has no effect) and halt at the
 * reset vector; or reset and let the target run with debug off. */
void reset_halt(void);
void reset_run(void);

int cm_bp_init(void);
int cm_bp_add(uint32_t addr);
int cm_bp_remove(uint32_t addr);
void cm_bp_clear_all(void);
int cm_bp_count(void);

int cm_wp_init(void);
int cm_wp_add(uint32_t addr, uint32_t len, int type);
int cm_wp_remove(uint32_t addr, uint32_t len, int type);
/* Find the watchpoint that fired; returns 0 and sets *addr and *type */
int cm_wp_hit(uint32_t *addr, int *type);
void cm_wp_clear_all(void);
int cm_wp_count(void);

#endif
