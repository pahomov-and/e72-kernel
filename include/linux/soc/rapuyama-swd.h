/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Nokia RapuYama: the secure watchdog pet (arch/arm/mach-rapuyama/secure_wdt.c).
 *
 * The pet runs with interrupts off for the whole PA_SWD call: 5 ms at 597 MHz, ~15 ms at
 * 192 MHz. A driver whose hardware cannot wait that long installs a hold hook. It is called with
 * true before the pet (it may sleep: wait until the hardware is quiet, hold new work) and with
 * false after it. One hook at a time; NULL removes it (it is not called after that returns).
 */
#ifndef __LINUX_SOC_RAPUYAMA_SWD_H
#define __LINUX_SOC_RAPUYAMA_SWD_H

#include <linux/types.h>

void rapuyama_swd_set_hold(void (*hold)(bool hold));

/*
 * The guest context the pet runs in, for another call into the firmware's secure transport
 * (deep_sleep.c): a copy of Symbian's kernel L1 (pgd: its Linux address; ttbr: TTBR0 value),
 * Symbian's context ID, PRRR/NMRR and SCTLR, and the parked ISASW task stack. Call it with
 * interrupts off and never while a pet runs (the stack is shared). 0, or -ENODEV without the bridge.
 */
struct rapuyama_guest {
	u32 *pgd;
	u32 ttbr, context, prrr, nmrr, sctlr, sp;
};
int rapuyama_swd_guest(struct rapuyama_guest *g);
/* exclusive use of that context, with the hold hook on (the SIM quiet); may sleep */
void rapuyama_swd_quiet(bool on);
bool rapuyama_swd_busy(void);

#endif
