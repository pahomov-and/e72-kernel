/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Nokia E72 (RapuYama) deep idle (arch/arm/mach-rapuyama/deep_sleep.c): the idle loop may power the
 * core down with the system clock stopped and the clocks Symbian sleeps without gated. Drivers whose
 * hardware must keep running say so: a busy count around a transfer (rapuyama_idle_busy), or a check
 * the idle path calls with interrupts off (rapuyama_idle_set_check; it must not sleep or lock).
 */
#ifndef __LINUX_SOC_RAPUYAMA_IDLE_H
#define __LINUX_SOC_RAPUYAMA_IDLE_H

#include <linux/types.h>

enum rapuyama_idle_user {
	RY_IDLE_MMC,		/* busy count: a request and 100 ms after (omap.c) */
	RY_IDLE_I2C,		/* busy count: a transfer waiting for its irq (i2c-omap.c) */
	RY_IDLE_SPI,		/* unused: spi-rapuyama.c polls with the cpu busy */
	RY_IDLE_CODEC,		/* unused: the codec clock module holds it for good; calls and sound are
				 * the desktop's to rule out (it sets deep_idle) */
	RY_IDLE_SIM,		/* check: the card not quiet (rapuyama_sim.c) */
	RY_IDLE_GDMA,		/* busy count: a channel's clock on (rapuyama-gdma.c) */
	RY_IDLE_I2C_SLAVE,	/* busy count: the GPS slave port polled (i2c-rapuyama-hs.c) */
	RY_IDLE_SCREEN,		/* busy count: a light of rapuyama-e5-bl lit (the E72's screen light) */
	RY_IDLE_DISPLAY,	/* busy count: a DMA frame push to the panel (e5-display.c) */
	RY_IDLE_USERS,
};

#if IS_ENABLED(CONFIG_ARCH_RAPUYAMA) && IS_ENABLED(CONFIG_ARM_CPU_SUSPEND)
void rapuyama_idle_busy(enum rapuyama_idle_user who, bool on);
void rapuyama_idle_set_check(enum rapuyama_idle_user who, bool (*busy)(void));
bool rapuyama_deep_idle(void);
#else
static inline void rapuyama_idle_busy(enum rapuyama_idle_user who, bool on) { }
static inline void rapuyama_idle_set_check(enum rapuyama_idle_user who, bool (*busy)(void)) { }
static inline bool rapuyama_deep_idle(void) { return false; }
#endif

#endif
