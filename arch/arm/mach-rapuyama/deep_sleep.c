// SPDX-License-Identifier: GPL-2.0
/*
 * Nokia E72 (RapuYama): an experiment towards Symbian's deep idle (power.dll modes 0-2, docs/deep-sleep.md
 * of the research tree): one sleep on request with the ARM core powered down by the secure world.
 *
 * What power.dll (fw 091.003, 0x80117a58 and 0x801169e4) does around it:
 *  - the wake-up counter 0x20033600 +0x2c counts down at 8192 Hz: it is written with the time to sleep
 *    (+0x4c reads non-zero while a write is pending);
 *  - INTC: the tick's line 0x23 masked, the counter's line 0xf7 unmasked (+0x10 masks, +0x0c unmasks a
 *    line; +8 reads the pending line, ~0 = none), and back after the sleep;
 *  - CGC: the run state is 0x201 set in 0xa0, 0x200 set in 0x140, bit 1 clear in 0x150; mode 2 clears
 *    bit 0 in 0xa0 and sets bit 1 in 0x150 (set/clear registers at +4/+8);
 *  - the whole CPU context saved, then message 0x27 {phys(pair), phys(magic), 0, 0} into the secure pool
 *    (0xc6b0c030, pa 0x17fec030; its VA into the slot 0xc6b0c02c), pair = {phys resume address,
 *    VA - PA}, magic = {0xdeadbeef, VA - PA}, and the transport 0xcb2bb001 (pa 0x11573000) called with
 *    r0 = the pool's pa, r1 = the slot's VA. Without a power-down the transport returns; after one the
 *    core starts at the resume address with the MMU off.
 *
 * Here cpu_suspend() saves Linux's context and the finisher makes that call in the pet's guest context
 * (secure_wdt.c: Symbian's L1, the parked ISASW stack), the resume address is rapuyama_sleep_resume
 * (marks, then cpu_resume). The SIM is held quiet meanwhile (the pet's hold hook). debugfs rapuyama-sleep:
 * write "<ms>" (1..2000) for one sleep, "dry <ms>" for all but the secure call; trailing words: "inv"
 * (the resume entry invalidates L2), "probe" (the resume entry marks and resets), "own" (cpu_resume's
 * way without its AUX write), "tick" (the tick's counter set half a second away first), "hdr" with the
 * pool's client header of Symbian's dump (96bd0fab 71c22aaf af6462d2 00210000; without it the secure side
 * answers 2 at once); read: the last attempt and the marks of the previous boot.
 *
 * Marks (MARK_*: 0x17fec800, the unused half of the pool page; written uncached, identity mapped
 * strongly ordered in the guest table) tell after a hang how far a sleep got: the trail bits at +0x60
 * are 1 before the secure call, 2 the transport returned, 4 the resume entry ran (MMU off), 8 back in
 * Linux, 0x10 an exception in the guest context (its vector, lr, spsr, DFSR/DFAR/IFSR/IFAR at +0x38..).
 */
#include <linux/cpu_pm.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/seq_file.h>
#include <linux/soc/rapuyama-idle.h>
#include <linux/soc/rapuyama-swd.h>
#include <linux/uaccess.h>
#include <linux/kdebug.h>
#include <linux/panic_notifier.h>
#include <linux/unaligned.h>
#include <asm/cacheflush.h>
#include <asm/memory.h>
#include <asm/outercache.h>
#include <asm/suspend.h>
#include <asm/tlbflush.h>

#define CGC_PHYS	0x20033000
#define WAKE_PHYS	0x20033600	/* +0x2c down counter at 8192 Hz, +0x4c busy */
#define FC_PHYS		0x20033350	/* 32768 Hz up counter, the clocksource */
#define TICK_PHYS	0x20040180	/* +0x24 the tick's down counter at 7.68 MHz, +0x44 busy */
#define INTC_PHYS	0x20400000
#define INTC2_PHYS	0x20400040
#define L2_PHYS		0x20500000
#define POOL_PHYS	0x17fec000	/* Symbian VA 0xc6b0c000 */
#define POOL_VA		0xc6b0c000u
#define POOL_SLOT	0x2c
#define POOL_MSG	0x30
#define XPORT_PHYS	0x11573000	/* Symbian VA 0xcb2bb000 */
#define XPORT_FN	0xcb2bb001u	/* Thumb */
#define LINE_TICK	0x23
#define TICK_HALF_S	3840000		/* 7.68 MHz */
#define LINE_WAKE	0xf7
#define MSG_SLEEP	0x27
#define IDENT_ATTR	0x1c0e
#define IDENT_SO	0x0c02		/* section, AP 11, strongly ordered */
#define MARK_PHYS	0x17fec800
#define MARK_MAGIC	0x5ec0de00
#define MARK(off)	(pool + 0x800 + (off))
#define MARK_WORDS	93		/* 0x00..0x170 */
#define MARK_INV	0x1ab2		/* at +0x70: the resume entry invalidates L2 */
#define WAY_PROBE	0x9b0e		/* at +0x78: marks, then a warm reset */
#define WAY_OWN		0x0e0e		/* at +0x78: cpu_resume's way minus the AUX write */
#define RAMCON_PHYS	0x17000000
#define RAMCON_SIZE	0xf0008

struct sleep_call {	/* offsets used by deep_sleep_call.S */
	u32 ttbr0, ttbcr, dacr, context, prrr, nmrr, sp, cpsr, sctlr;	/* 0..32 */
	u32 g_ttbr, g_context, g_prrr, g_nmrr, g_sp, g_sctlr;		/* 36..56 */
	u32 fn, a0, a1, ret, stage;					/* 60..76 */
	u32 pair[2], magic[2];						/* 80..92 */
	u32 vbar, g_vbar;						/* 96, 100 */
	u32 ttbr1, aux, cpacr, tpidr[3];				/* 104..124 */
};

extern void rapuyama_sleep_call(struct sleep_call *c);
extern void rapuyama_sleep_resume(void);
extern void rapuyama_sleep_vectors(void);
extern struct sleep_save_sp sleep_save_sp;	/* arch/arm/kernel/sleep.S */
extern u32 rapuyama_intc_catch, rapuyama_intc_caught[4];	/* DEBUG: drivers/irqchip/irq-rapuyama.c */
static const u32 pool_header[4] = { 0x96bd0fab, 0x71c22aaf, 0xaf6462d2, 0x00210000 };
static u32 prev_marks[MARK_WORDS];
static bool hdr, inv, tick_far, selftest, gates_off, mode0;
/*
 * "gates": what Symbian has off before its mode 0 and Linux keeps on (e72pwr trace, docs/deep-sleep.md),
 * off for the sleep with interrupts off and back after it: DspSpi1 (CGC+0x80 bit 4) and the memory
 * clock when it is on (bit 3, gate 0x30; Symbian's CGC+0x80 is c203 at its mode 0), the codec and the
 * I2C second gates (+0xb0 bits 3-6), the I2C/MMC/VGALite/BT UART gates (+0xd0, all but bits 1 and 13,
 * which Symbian sleeps with), the MMC's second gate (+0x180 bit 7), the system clock hold (+0x140
 * bit 3), and the ACCPLL (+0x80 bit 15 set = powered down; i2c-rapuyama-hs powers it up at probe)
 */
static const struct { u16 off, mask; } sym_off[] = {
	{ 0x80, 0x0018 }, { 0xb0, 0x0078 }, { 0xd0, 0xdffd }, { 0x180, 0x0080 }, { 0x140, 0x0008 },
};
static void __iomem *accpll;	/* lock status, bit 4 */

/*
 * debugfs rapuyama-sleep-regs: "<pa> <value>" adds a register to set for the sleep, "clear" empties the
 * list. With interrupts off the values go in, in order, just before the call; the values found go back
 * in reverse order right after the resume. For finding the modules that keep the SoC from sleeping
 * (idle modes, enables), without a driver running into a module that is off meanwhile.
 */
#define SREG_MAX	32
static struct { u32 pa, val, found, held; void __iomem *va; } sregs[SREG_MAX];
static unsigned int nsregs;

/*
 * "snap": the CGC (0x20033000..0x3ff) and the wake block (0x20033600..0x6ff) read before the call and
 * right after the resume; the words that changed may tell what ended the sleep
 */
#define SNAP_WORDS	(0x100 + 0x40)
static u32 snap_before[SNAP_WORDS], snap_after[SNAP_WORDS];
static bool snap_on, snap_valid;
static void __iomem *cgc_full;
int rapuyama_safe_readl(const void __iomem *addr, u32 *val);

static u32 snap_off(int i)
{
	return i < 0x100 ? 4 * i : 0x600 + 4 * (i - 0x100);
}

static void snap(u32 *dst)
{
	int i;

	for (i = 0; i < SNAP_WORDS; i++)
		if (rapuyama_safe_readl(cgc_full + snap_off(i), &dst[i]))
			dst[i] = 0xdeadabcd;
}
static u32 way, cur_ttbr0;
static void __iomem *ramcon;

static void __iomem *cgc, *wake, *fc, *tick, *intc, *intc2, *l2, *pool, *secb, *modem_st;
static struct sleep_call *call;
static DEFINE_MUTEX(sleep_lock);

static struct {
	int ret;	/* cpu_suspend: 0 = resumed from a power-down, else the finisher's value */
	u32 ms, dry, ticks, wake_left, xport, stage, l2_before, l2_after;
	u32 cgc_a0, cgc_140, cgc_150, pend, pend2;
	u32 gated[ARRAY_SIZE(sym_off)], g80, relock;
	u32 caught[4];
	unsigned int count;
} last;

/*
 * Deep idle (rapuyama_deep_idle(), from idle.c): off until deep_idle=1 (the desktop sets it with the
 * screen off). Mode 0 with the clocks Symbian sleeps without gated (deep_idle_gates; without them the
 * system clock keeps running and the sleep saves nothing: 33 mA either way, 16 mA with them, screen and
 * Wi-Fi off, 2026-12-15) when the tick's next event is deep_idle_min_ms or more away and no driver
 * objects. The wake counter is set DI_LATENCY_MS early: the oscillator and the PLLs take ~4.4 ms to
 * come back.
 */
static int sleep_setup_state = 1;	/* 1 not tried, 0 ready, < 0 off */
static bool deep_idle;
module_param(deep_idle, bool, 0644);
MODULE_PARM_DESC(deep_idle, "power the core down in idle when the next event is far (mode 0)");
static unsigned int deep_idle_min_ms = 30;
module_param(deep_idle_min_ms, uint, 0644);
static bool deep_idle_gates = true;
module_param(deep_idle_gates, bool, 0644);
#define DI_LATENCY_MS	5

static atomic_t di_busy[RY_IDLE_USERS];
static bool (*di_check[RY_IDLE_USERS])(void);
static const char * const di_user_name[RY_IDLE_USERS] = {
	[RY_IDLE_MMC] = "mmc", [RY_IDLE_I2C] = "i2c", [RY_IDLE_SPI] = "spi", [RY_IDLE_CODEC] = "codec",
	[RY_IDLE_SIM] = "sim", [RY_IDLE_GDMA] = "gdma", [RY_IDLE_I2C_SLAVE] = "i2c slave",
	[RY_IDLE_SCREEN] = "screen", [RY_IDLE_DISPLAY] = "display",
};
static const u16 di_bucket_ms[] = { 2, 5, 10, 20, 30, 50, 100, 200, 500 };
static struct {
	int ret;			/* cpu_suspend's, of the last sleep */
	u32 ticks;			/* its length, 32768 Hz */
	u32 calls, hist[ARRAY_SIZE(di_bucket_ms) + 1];
	u32 vetoed[RY_IDLE_USERS], vetoed_lock;
	u32 sleeps, full, early, refused, pending;
	u64 asleep, wanted;		/* 32768 Hz */
} didle;

/* a sleep is on: the die and panic notifiers below leave their marks in the pool */
static bool trail_on;

/* DEBUG: an oops or a panic while a sleep is on: where (the kernel's log does not survive the reset) */
static int sleep_die(struct notifier_block *nb, unsigned long val, void *data)
{
	struct die_args *a = data;

	if (!READ_ONCE(trail_on) || !pool)
		return NOTIFY_DONE;
	writel(readl(MARK(0x60)) | 0x40000, MARK(0x60));
	writel(val, MARK(0xc4));
	if (a && a->regs) {
		writel(a->regs->ARM_pc, MARK(0xc8));
		writel(a->regs->ARM_lr, MARK(0xcc));
		writel(a->regs->ARM_sp, MARK(0xd0));
		writel(a->regs->ARM_cpsr, MARK(0xd4));
	}
	if (a) {
		writel(a->err, MARK(0xd8));
		writel(a->trapnr, MARK(0xdc));
		if (a->str)
			writel(get_unaligned_le32(a->str), MARK(0xe0));
	}
	return NOTIFY_DONE;
}

static struct notifier_block sleep_die_nb = { .notifier_call = sleep_die };

static int sleep_panic(struct notifier_block *nb, unsigned long val, void *data)
{
	if (READ_ONCE(trail_on) && pool) {
		writel(readl(MARK(0x60)) | 0x80000, MARK(0x60));
		if (data)
			writel(get_unaligned_le32((const char *)data), MARK(0xe4));
		writel((u32)(uintptr_t)__builtin_return_address(0), MARK(0xe8));
	}
	return NOTIFY_DONE;
}

static struct notifier_block sleep_panic_nb = { .notifier_call = sleep_panic };

/* 1: dry, 2: the transport returned (no power-down), 3: an interrupt pending */
static int sleep_finisher(unsigned long dry)
{
	phys_addr_t code_pa = __pa_symbol(rapuyama_sleep_call), data_pa = virt_to_phys(call);

	last.pend = readl(intc + 8);
	last.pend2 = readl(intc2 + 8);
	if (dry)
		return 1;
	if (last.pend != ~0U || last.pend2 != ~0U)
		return 3;
	if (hdr) {
		int i;

		for (i = 0; i < 4; i++)
			writel(pool_header[i], pool + 4 * i);
	}
	writel(MSG_SLEEP, pool + POOL_MSG);
	writel(virt_to_phys(call->pair), pool + POOL_MSG + 4);
	writel(virt_to_phys(call->magic), pool + POOL_MSG + 8);
	writel(0, pool + POOL_MSG + 12);
	writel(0, pool + POOL_MSG + 16);
	writel(POOL_VA + POOL_MSG, pool + POOL_SLOT);
	call->fn = XPORT_FN;
	call->a0 = POOL_PHYS;
	call->a1 = POOL_VA + POOL_SLOT;
	call->ret = ~0U;
	call->stage = 0;
	{	/* the secondary banks and the modem link before the call (+0x148..), to compare with the entry's */
		int b;

		for (b = 0; b < 5; b++) {
			writel(readl(secb + b * 0x40 + 8), MARK(0x148 + 8 * b));
			writel(readl(secb + b * 0x40 + 0xc), MARK(0x14c + 8 * b));
		}
		writel(readl(modem_st), MARK(0x170));
	}
	writel(MARK_MAGIC, MARK(0));
	writel(last.count + 1, MARK(4));
	writel(readl(fc), MARK(8));
	writel(1, MARK(0x60));
	writel(inv ? MARK_INV : 0, MARK(0x70));
	writel(0, MARK(0x6c));
	writel(way, MARK(0x78));
	writel(sleep_save_sp.save_ptr_stash[0], MARK(0x7c));	/* cpu_suspend's context, pa */
	writel(cur_ttbr0, MARK(0x80));		/* the own way back turns the MMU on with this table */
	writel((u32)(uintptr_t)MARK(0), MARK(0x84));
	writel(0, MARK(0x88));
	writel(0, MARK(0x8c));
	writel(0, MARK(0x90));
	writel(0, MARK(0x94));
	{	/* the thread ID registers, back by the resume entry: TPIDRURO holds current */
		u32 uro, urw, prw;

		asm volatile("mrc p15, 0, %0, c13, c0, 3" : "=r"(uro));
		asm volatile("mrc p15, 0, %0, c13, c0, 2" : "=r"(urw));
		asm volatile("mrc p15, 0, %0, c13, c0, 4" : "=r"(prw));
		writel(uro, MARK(0x110));
		writel(urw, MARK(0x114));
		writel(prw, MARK(0x118));
	}
	wmb();
	flush_cache_all();
	outer_flush_all();
	((void (*)(struct sleep_call *))(uintptr_t)code_pa)((struct sleep_call *)(uintptr_t)data_pa);
	flush_cache_all();
	writel(call->ret, MARK(0x54));
	writel(readl(MARK(0x60)) | 2, MARK(0x60));
	return 2;
}

static void wait_clear(void __iomem *reg)
{
	int i;

	for (i = 0; i < 1000 && readl(reg); i++)
		udelay(1);
}

/*
 * The modem firmware's OS timer (os_hw_timer_gpt.c): a down counter at wake +0x28 (8192 Hz, +0x68 busy
 * while a write is pending), its interrupt (line 246) through channel 2 of the status block at wake +0x80
 * (ack +0xa0). Symbian leaves it armed for the firmware's next timer at the handoff; under Linux e72rt
 * runs those timers in software, so nothing re-arms it: the counter runs out a few seconds into the boot
 * and stays below zero (status +0x98 bit 2, +0xbc = 2). While it is out every core power-down ends after
 * ~1.9 ms (62-70 ticks of 32 kHz), whatever the wake counter says; disabling channel 2 (+0x94) is not
 * enough. Kept far away instead, as the firmware's own handler re-arms it (boot bisect, kernel #45).
 */
#define FWT_COUNT	0x28
#define FWT_BUSY	0x68
#define FWT_ACK		0xa0
#define FWT_CH		BIT(2)
#define FWT_FAR		0x7fffffff	/* 72 h */
#define FWT_MIN		(8192 * 3600)	/* re-armed with less than an hour left */
static unsigned int fwt_rearmed;

static void park_fw_timer(void)
{
	if ((s32)readl(wake + FWT_COUNT) >= FWT_MIN)
		return;
	wait_clear(wake + FWT_BUSY);
	writel(FWT_FAR, wake + FWT_COUNT);
	wait_clear(wake + FWT_BUSY);
	writel(FWT_CH, wake + FWT_ACK);
	fwt_rearmed++;
}

/*
 * One sleep: the wake counter at wake8k (8192 Hz). From debugfs (idle false) with the pet and the SIM
 * held quiet; from the idle loop (idle true, interrupts already off, nothing may sleep or print) without
 * the hold, the register list and the interrupt catch, and the tick's next event kept: it stood with the
 * system clock, so it is set to what was left minus the time asleep (the 32 kHz counter ran on).
 */
static int sleep_core(u32 wake8k, bool dry, bool idle)
{
	struct rapuyama_guest g;
	phys_addr_t code_pa = __pa_symbol(rapuyama_sleep_call), data_pa = virt_to_phys(call);
	u32 *pgd, ttbr0, ci = code_pa >> 20, di = data_pa >> 20, mi = MARK_PHYS >> 20;
	u32 old_code, old_data, old_mark, old_lmark, f0, f1;
	s32 tick_left = 0;
	bool pll_up = false;
	unsigned long flags;
	int ret, i;

	if (rapuyama_swd_guest(&g))
		return -ENODEV;
	call->g_ttbr = g.ttbr;
	call->g_context = g.context;
	call->g_prrr = g.prrr;
	call->g_nmrr = g.nmrr;
	call->g_sp = g.sp;
	call->g_sctlr = g.sctlr & ~BIT(13);	/* VBAR, not the high vectors */
	call->g_vbar = __pa_symbol(rapuyama_sleep_vectors);
	call->pair[0] = __pa_symbol(rapuyama_sleep_resume);
	call->pair[1] = (u32)(uintptr_t)call - (u32)data_pa;
	call->magic[0] = 0xdeadbeef;
	call->magic[1] = call->pair[1];

	if (!idle)
		rapuyama_swd_quiet(true);	/* no pet meanwhile (shared stack and table), the SIM quiet */
	g.pgd[ci] = (code_pa & 0xfff00000) | IDENT_ATTR;
	g.pgd[di] = (data_pa & 0xfff00000) | IDENT_ATTR;
	old_mark = g.pgd[mi];
	g.pgd[mi] = (MARK_PHYS & 0xfff00000) | IDENT_SO;
	preempt_disable();
	local_irq_save(flags);
	asm volatile("mrc p15, 0, %0, c2, c0, 0" : "=r"(ttbr0));
	cur_ttbr0 = ttbr0;
	pgd = phys_to_virt(ttbr0 & ~0x3fffU);
	old_code = pgd[ci];
	old_data = pgd[di];
	old_lmark = pgd[mi];
	pgd[ci] = (code_pa & 0xfff00000) | IDENT_ATTR;
	pgd[di] = (data_pa & 0xfff00000) | IDENT_ATTR;
	pgd[mi] = (MARK_PHYS & 0xfff00000) | IDENT_SO;	/* the own way back marks with the MMU on */
	flush_cache_all();
	outer_flush_all();
	local_flush_tlb_all();

	last.cgc_a0 = readl(cgc + 0xa0);
	last.cgc_140 = readl(cgc + 0x140);
	last.cgc_150 = readl(cgc + 0x150);
	last.l2_before = readl(l2 + 0x100);
	park_fw_timer();
	tick_left = readl(tick + 0x24);
	wait_clear(wake + 0x4c);
	writel(wake8k, wake + 0x2c);
	if (selftest) {
		/*
		 * power.dll's own deep sleep test (0x80118590, "CpuIdle error: mode = %d, expected = %d,
		 * actual = %d") before its sleep: line 0x121 masked, line 24 of the secondary bank 3
		 * acked and disabled, the SoC watchdog's +0x6c4 at 0x3fffffff, the clocks as for mode 0,
		 * the wake block 0x200333c0 down to bit 12, every IRQ and FIQ line masked and the pending
		 * ones drained. Not undone: the probe way resets after the marks. Its PMIC write
		 * (0x80118e58(1, 0x13, 0xffff, 0xb330)) is left out.
		 */
		void __iomem *sec3 = secb + 3 * 0x40, *wdt = ioremap(0x200336c4, 4), *wk = ioremap(0x200333c0, 0x10);
		int i;

		writel(0x121, intc + 0x10);
		writel(0x1000000, sec3 + 0x20);
		writel(0x1000000, sec3 + 0x14);
		if (wdt)
			writel(0x3fffffff, wdt);
		writel(0x12, cgc + 0x154);
		writel(0x201, cgc + 0xa8);
		writel(0x208, cgc + 0x148);
		if (wk) {
			writel(0xffff, wk + 8);
			writel(0x1000, wk + 4);
		}
		writel(~0U, intc + 0x10);
		for (i = 0; i < 1000 && readl(intc + 8) != ~0U; i++)
			;
		writel(~0U, intc2 + 0x10);
		for (i = 0; i < 1000 && readl(intc2 + 8) != ~0U; i++)
			;
	}
	if (tick_far) {		/* the tick's counter away from zero for the sleep: half a second */
		wait_clear(tick + 0x44);
		writel(TICK_HALF_S, tick + 0x24);
	}
	/* the listed registers while their modules still have clocks */
	for (i = 0; i < (idle ? 0 : nsregs); i++) {
		sregs[i].found = readl(sregs[i].va);
		writel(sregs[i].val, sregs[i].va);
		sregs[i].held = readl(sregs[i].va);
	}
	memset(last.gated, 0, sizeof(last.gated));
	if (gates_off) {
		for (i = 0; i < ARRAY_SIZE(sym_off); i++) {
			last.gated[i] = readl(cgc + sym_off[i].off) & sym_off[i].mask;
			writel(last.gated[i], cgc + sym_off[i].off + 8);
		}
		pll_up = !(readl(cgc + 0x80) & BIT(15));
		if (pll_up)
			writel(BIT(15), cgc + 0x84);
	}
	last.g80 = readl(cgc + 0x80);
	writel(LINE_TICK, intc + 0x10);
	writel(LINE_WAKE, intc + 0x0c);
	writel(0x200, cgc + 0x144);	/* the run state */
	writel(0x201, cgc + 0xa4);
	writel(2, cgc + 0x158);
	writel(mode0 ? 0x201 : 1, cgc + 0xa8);	/* mode 0 or 2 */
	if (mode0)
		writel(0x200, cgc + 0x148);
	writel(2, cgc + 0x154);
	if (snap_on && cgc_full)
		snap(snap_before);
	f0 = readl(fc);
	WRITE_ONCE(trail_on, !dry);
	cpu_pm_enter();
	ret = cpu_suspend(dry, sleep_finisher);
	if (snap_on && cgc_full)
		snap(snap_after);
	snap_valid = snap_on && cgc_full;
	if (!dry)
		writel(readl(MARK(0x60)) | 0x1000, MARK(0x60));
	cpu_pm_exit();
	if (!dry)
		writel(readl(MARK(0x60)) | 0x2000, MARK(0x60));
	WRITE_ONCE(trail_on, false);
	f1 = readl(fc);
	last.wake_left = readl(wake + 0x2c);
	writel(0x201, cgc + 0xa4);	/* the run state again */
	writel(2, cgc + 0x158);
	writel(LINE_WAKE, intc + 0x10);
	writel(LINE_TICK, intc + 0x0c);
	if (mode0)
		writel(0x200, cgc + 0x144);
	last.relock = 0;
	if (pll_up) {		/* the ACCPLL up and locked before its users get their gates back */
		writel(BIT(15), cgc + 0x88);
		while (accpll && !(readl(accpll) & BIT(4)) && last.relock < 10000) {
			udelay(1);
			last.relock++;
		}
	}
	for (i = 0; i < ARRAY_SIZE(sym_off); i++)
		if (last.gated[i])
			writel(last.gated[i], cgc + sym_off[i].off + 4);
	for (i = idle ? 0 : nsregs; i-- > 0; )
		writel(sregs[i].found, sregs[i].va);

	if (!dry) {
		writel(readl(fc), MARK(0x30));
		writel(ret, MARK(0x34));
		writel(readl(MARK(0x60)) | 8, MARK(0x60));
	}
	last.l2_after = readl(l2 + 0x100);
	if (!(last.l2_after & 1))
		outer_resume();
	pgd[ci] = old_code;
	pgd[di] = old_data;
	pgd[mi] = old_lmark;
	g.pgd[mi] = old_mark;
	flush_cache_all();
	outer_flush_all();
	local_flush_tlb_all();
	/* the tick stood (7.68 MHz from the system clock): an event soon, the clockevent core reprograms */
	wait_clear(tick + 0x44);
	if (idle) {
		/* 7.68 MHz per 32768 Hz tick: 234.375 */
		s64 left = (s64)tick_left - (s64)(f1 - f0) * 1875 / 8;

		writel(left < 768 ? 768 : (u32)left, tick + 0x24);
		local_irq_restore(flags);
		preempt_enable_no_resched();
	} else {
		writel(768, tick + 0x24);
		memset(rapuyama_intc_caught, 0xff, sizeof(rapuyama_intc_caught));
		WRITE_ONCE(rapuyama_intc_catch, 1);	/* the lines waiting now: what woke the core */
		local_irq_restore(flags);
		udelay(50);
		WRITE_ONCE(rapuyama_intc_catch, 0);
		memcpy(last.caught, rapuyama_intc_caught, sizeof(last.caught));
		preempt_enable();
		rapuyama_swd_quiet(false);
	}

	if (idle) {
		didle.ret = ret;
		didle.ticks = f1 - f0;
		return 0;
	}
	last.ret = ret;
	last.ms = wake8k * 1000 / 8192;
	last.dry = dry;
	last.ticks = f1 - f0;
	last.xport = call->ret;
	last.stage = call->stage;
	last.count++;
	return 0;
}

static int sleep_once(u32 ms, bool dry)
{
	return sleep_core(ms * 8192 / 1000, dry, false);
}

void rapuyama_idle_busy(enum rapuyama_idle_user who, bool on)
{
	if (who >= RY_IDLE_USERS)
		return;
	if (on)
		atomic_inc(&di_busy[who]);
	else
		atomic_dec_if_positive(&di_busy[who]);
}
EXPORT_SYMBOL_GPL(rapuyama_idle_busy);

void rapuyama_idle_set_check(enum rapuyama_idle_user who, bool (*busy)(void))
{
	if (who < RY_IDLE_USERS)
		WRITE_ONCE(di_check[who], busy);
}
EXPORT_SYMBOL_GPL(rapuyama_idle_set_check);

/* from the idle loop, interrupts off: true if it slept (or tried), false for the plain WFI */
bool rapuyama_deep_idle(void)
{
	bool (*check)(void);
	s32 left;
	u32 ms, want, i;

	if (!READ_ONCE(deep_idle) || sleep_setup_state)
		return false;
	left = readl(tick + 0x24);	/* the next event, 7.68 MHz */
	ms = left > 0 ? left / 7680 : 0;
	didle.calls++;
	for (i = 0; i < ARRAY_SIZE(di_bucket_ms) && ms >= di_bucket_ms[i]; i++)
		;
	didle.hist[i]++;
	if (ms < max(deep_idle_min_ms, DI_LATENCY_MS + 5U))
		return false;
	for (i = 0; i < RY_IDLE_USERS; i++) {
		check = READ_ONCE(di_check[i]);
		if (atomic_read(&di_busy[i]) > 0 || (check && check())) {
			didle.vetoed[i]++;
			return false;
		}
	}
	/* a debugfs sleep or a secure watchdog pet in the middle (both hold their lock while blocked) */
	if (mutex_is_locked(&sleep_lock) || rapuyama_swd_busy()) {
		didle.vetoed_lock++;
		return false;
	}
	want = (ms - DI_LATENCY_MS) * 8192 / 1000;
	hdr = true;
	way = WAY_OWN;
	gates_off = READ_ONCE(deep_idle_gates);
	mode0 = true;
	inv = tick_far = selftest = snap_on = false;
	if (sleep_core(want, false, true)) {
		didle.refused++;
		return false;
	}
	if (didle.ret == 3) {		/* an interrupt was waiting: nothing done */
		didle.pending++;
		return true;
	}
	didle.sleeps++;
	didle.wanted += want * 4;
	didle.asleep += didle.ticks;
	if (didle.ret)
		didle.refused++;
	else if (didle.ticks >= want * 4 * 9 / 10)
		didle.full++;
	else
		didle.early++;
	return true;
}

static int di_show(struct seq_file *f, void *unused)
{
	unsigned int i;

	seq_printf(f, "deep_idle %d, min %u ms, gates %d\n", deep_idle, deep_idle_min_ms, deep_idle_gates);
	seq_printf(f, "calls %u; next event at the call (ms):", didle.calls);
	for (i = 0; i <= ARRAY_SIZE(di_bucket_ms); i++)
		seq_printf(f, " %s%u: %u", i < ARRAY_SIZE(di_bucket_ms) ? "<" : ">=",
			   di_bucket_ms[i < ARRAY_SIZE(di_bucket_ms) ? i : i - 1], didle.hist[i]);
	seq_printf(f, "\nvetoed:");
	for (i = 0; i < RY_IDLE_USERS; i++)
		seq_printf(f, " %s %u (busy %d%s)", di_user_name[i], didle.vetoed[i], atomic_read(&di_busy[i]),
			   di_check[i] ? ", check" : "");
	seq_printf(f, ", pet or debugfs %u\n", didle.vetoed_lock);
	seq_printf(f, "sleeps %u: full %u, woken early %u, refused %u, interrupt pending %u\n", didle.sleeps,
		   didle.full, didle.early, didle.refused, didle.pending);
	seq_printf(f, "asleep %llu ms of %llu ms wanted; last: cpu_suspend %d, %u ticks\n",
		   div_u64(didle.asleep * 1000, 32768), div_u64(didle.wanted * 1000, 32768), didle.ret, didle.ticks);
	return 0;
}

static int di_open(struct inode *inode, struct file *file)
{
	return single_open(file, di_show, NULL);
}

static const struct file_operations di_fops = {
	.owner = THIS_MODULE,
	.open = di_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static ssize_t sleep_write(struct file *file, const char __user *ubuf, size_t len, loff_t *ppos)
{
	char buf[48], *p = buf;
	bool dry = false;
	u32 ms;
	int ret;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	if (!strncmp(p, "dry ", 4)) {
		dry = true;
		p += 4;
	}
	p = strim(p);
	mutex_lock(&sleep_lock);	/* the options below are shared with the deep idle */
	hdr = inv = tick_far = selftest = gates_off = mode0 = snap_on = false;
	way = 0;
	for (;;) {	/* trailing words, any order */
		size_t n = strlen(p);

		if (n > 4 && !strcmp(p + n - 4, " hdr"))
			hdr = true;
		else if (n > 4 && !strcmp(p + n - 4, " inv"))
			inv = true;
		else if (n > 4 && !strcmp(p + n - 4, " own"))
			way = WAY_OWN;
		else if (n > 9 && !strcmp(p + n - 9, " selftest")) {
			selftest = true;
			way = WAY_PROBE;
			p[n - 9] = 0;
			continue;
		} else if (n > 5 && !strcmp(p + n - 5, " snap")) {
			snap_on = true;
			p[n - 5] = 0;
			continue;
		} else if (n > 6 && !strcmp(p + n - 6, " gates")) {
			gates_off = true;
			p[n - 6] = 0;
			continue;
		} else if (n > 3 && !strcmp(p + n - 3, " m0")) {
			mode0 = true;
			p[n - 3] = 0;
			continue;
		} else if (n > 5 && !strcmp(p + n - 5, " tick")) {
			tick_far = true;
			p[n - 5] = 0;
			continue;
		}
		else if (n > 6 && !strcmp(p + n - 6, " probe")) {
			way = WAY_PROBE;
			p[n - 6] = 0;
			continue;
		} else
			break;
		p[n - 4] = 0;
	}
	if (kstrtou32(strim(p), 0, &ms) || !ms || ms > 2000) {
		mutex_unlock(&sleep_lock);
		return -EINVAL;
	}
	ret = sleep_once(ms, dry);
	mutex_unlock(&sleep_lock);
	return ret ? ret : len;
}

static int sleep_show(struct seq_file *f, void *unused)
{
	int i;

	mutex_lock(&sleep_lock);
	seq_printf(f, "attempts %u\nlast %s %u ms: cpu_suspend %d (0 = resumed from a power-down, 1 dry, 2 the transport returned, 3 an interrupt pending)\n",
		   last.count, last.dry ? "dry" : "sleep", last.ms, last.ret);
	seq_printf(f, "elapsed %u ticks of 32768 Hz (%u us), wake counter left %08x\n",
		   last.ticks, (u32)div_u64((u64)last.ticks * 1000000, 32768), last.wake_left);
	seq_printf(f, "transport r0 %08x stage %u, pending %08x %08x\n", last.xport, last.stage,
		   last.pend, last.pend2);
	seq_printf(f, "modem firmware OS timer re-armed %u times, counter %08x\n", fwt_rearmed,
		   readl(wake + FWT_COUNT));
	seq_printf(f, "first INTC lines taken after it (hw numbers, ffffffff none): %08x %08x %08x %08x\n",
		   last.caught[0], last.caught[1], last.caught[2], last.caught[3]);

	seq_printf(f, "before: cgc a0 %08x 140 %08x 150 %08x, l2 ctrl %08x -> %08x\n", last.cgc_a0,
		   last.cgc_140, last.cgc_150, last.l2_before, last.l2_after);
	seq_printf(f, "gates off for it: 80 %04x b0 %04x d0 %04x 180 %04x 140 %04x; cgc 80 at the call %04x, accpll relock %u us\n",
		   last.gated[0], last.gated[1], last.gated[2], last.gated[3], last.gated[4], last.g80, last.relock);
	for (i = 0; i < nsregs; i++)
		seq_printf(f, "reg %08x: %08x for the sleep (read back %08x), found %08x\n", sregs[i].pa,
			   sregs[i].val, sregs[i].held, sregs[i].found);
	if (snap_valid) {
		int n = 0;

		seq_printf(f, "snap, words changed over the sleep (0x20033000 + off: before -> after):");
		for (i = 0; i < SNAP_WORDS; i++)
			if (snap_before[i] != snap_after[i])
				seq_printf(f, "%s%03x: %08x -> %08x", n++ % 4 ? "  " : "\n ", snap_off(i),
					   snap_before[i], snap_after[i]);
		seq_printf(f, "\n");
	}
	seq_printf(f, "marks now:  ");
	for (i = 0; i < MARK_WORDS; i++)
		seq_printf(f, "%08x%c", readl(MARK(4 * i)), i % 8 == 7 ? '\n' : ' ');
	seq_printf(f, "\nmarks at boot (previous boot's last attempt, if magic %08x):\n", MARK_MAGIC);
	for (i = 0; i < MARK_WORDS; i++)
		seq_printf(f, "%08x%c", prev_marks[i], i % 8 == 7 ? '\n' : ' ');
	seq_printf(f, "\n(+0x60 trail: 1 before the call, 2 transport returned, 4 resume entry, 8 back in Linux, 0x10 exception,\n"
		   " 0x20 L2 invalidated, 0x80 own path: CP15 back; +0x58 AUX at the entry, +0x5c AUX saved by cpu_suspend,\n"
		   " +0x64/68 L2 control/aux at the entry, +0x6c c0de0001 cpu_resume / c0de0002 probe reset / c0de0003 own,\n"
		   " +0x78 the way (9b0e probe, 0e0e own), +0x7c cpu_suspend's context pa; own: 0x40 MMU on,\n"
		   " 0x100 at the kernel's address, 0x200 on swapper_pg_dir, 0x400 stack read (+0x88 word, +0x8c sp),\n"
		   " 0x800 after cpu_init, 0x1000 cpu_suspend returned, 0x2000 after cpu_pm_exit (VFP); +0x80 the table\n"
		   " the MMU came on with, +0x90 NSACR and +0x94 CPACR at the entry;\n"
		   " +0xa0..0xc0 the frame cpu_resume pops: r4-r11, pc; 0x40000 an oops (+0xc4 die event, +0xc8 pc,\n"
		   " +0xcc lr, +0xd0 sp, +0xd4 cpsr, +0xd8 err/FSR, +0xdc trap, +0xe0 first chars), 0x80000 a panic\n"
		   " (+0xe4 message, +0xe8 caller); at the entry: +0xf0..0x100 CGC a0 140 150 130 120, +0x104 the L2 sync's\n"
		   " poll budget left as found (0: it hung), +0x108 left after the CGC run state came back;\n"
		   " +0x110/114/118 TPIDRURO/URW/PRW saved before the call, restored by the resume entry;\n"
		   " secondary interrupt banks 0..4 (pending, enabled) and the modem link status: at the entry\n"
		   " +0x11c..0x144, before the call +0x148..0x170)\n");
	mutex_unlock(&sleep_lock);
	return 0;
}

static int sleep_open(struct inode *inode, struct file *file)
{
	return single_open(file, sleep_show, NULL);
}

/* the RAM console as it is (rapuyama_earlycon: magic, length, then the ring): the previous boot's log
 * survives past where this boot's has got to, e.g. the end of a boot that hung in a sleep */
static ssize_t ramcon_read(struct file *file, char __user *ubuf, size_t len, loff_t *ppos)
{
	char buf[256];
	size_t n;

	if (*ppos >= RAMCON_SIZE)
		return 0;
	n = min3(len, sizeof(buf), (size_t)(RAMCON_SIZE - *ppos));
	memcpy_fromio(buf, ramcon + *ppos, n);
	if (copy_to_user(ubuf, buf, n))
		return -EFAULT;
	*ppos += n;
	return n;
}

static ssize_t sregs_write(struct file *file, const char __user *ubuf, size_t len, loff_t *ppos)
{
	char buf[48];
	void __iomem *va;
	u32 pa, val;
	int ret = 0;

	if (len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	mutex_lock(&sleep_lock);
	if (!strncmp(strim(buf), "clear", 5)) {
		while (nsregs)
			iounmap(sregs[--nsregs].va);
	} else if (sscanf(buf, "%x %x", &pa, &val) == 2 && !(pa & 3) && pa >= 0x20000000 &&
		   pa < 0x40000000 && nsregs < SREG_MAX) {
		va = ioremap(pa, 4);
		if (va) {
			sregs[nsregs].pa = pa;
			sregs[nsregs].val = val;
			sregs[nsregs].found = sregs[nsregs].held = 0;
			sregs[nsregs++].va = va;
		} else {
			ret = -ENOMEM;
		}
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&sleep_lock);
	return ret ? ret : len;
}

static int sregs_show(struct seq_file *f, void *unused)
{
	unsigned int i;

	mutex_lock(&sleep_lock);
	for (i = 0; i < nsregs; i++)
		seq_printf(f, "%08x %08x\n", sregs[i].pa, sregs[i].val);
	mutex_unlock(&sleep_lock);
	return 0;
}

static int sregs_open(struct inode *inode, struct file *file)
{
	return single_open(file, sregs_show, NULL);
}

static const struct file_operations sregs_fops = {
	.owner = THIS_MODULE,
	.open = sregs_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = sregs_write,
};

static const struct file_operations ramcon_fops = {
	.owner = THIS_MODULE,
	.read = ramcon_read,
	.llseek = default_llseek,
};

static const struct file_operations sleep_fops = {
	.owner = THIS_MODULE,
	.open = sleep_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
	.write = sleep_write,
};

/* the mappings and the call page */

static int sleep_setup(void)
{
	struct rapuyama_guest g;
	u32 *x;
	bool ok;
	int i;

	if (sleep_setup_state <= 0)
		return sleep_setup_state;
	sleep_setup_state = -ENODEV;
	if (!of_machine_is_compatible("nokia,e72"))
		return -ENODEV;
	if (rapuyama_swd_guest(&g)) {
		pr_info("rapuyama-sleep: no guest context (e6.swd=1), off\n");
		return -ENODEV;
	}
	x = memremap(XPORT_PHYS, PAGE_SIZE, MEMREMAP_WB);
	ok = x && x[0] == 0xb51046c0 && x[1] == 0xf0006809;	/* mov r8,r8; push {r4,lr}; ldr r1,[r1]; bl */
	if (x)
		memunmap(x);
	if (!ok) {
		pr_warn("rapuyama-sleep: no secure transport at %08x, off\n", XPORT_PHYS);
		return -ENODEV;
	}
	BUILD_BUG_ON(offsetof(struct sleep_call, stage) != 76);
	BUILD_BUG_ON(offsetof(struct sleep_call, g_vbar) != 100);
	BUILD_BUG_ON(offsetof(struct sleep_call, tpidr[2]) != 124);
	call = (struct sleep_call *)get_zeroed_page(GFP_KERNEL);
	cgc = ioremap(CGC_PHYS, 0x200);
	wake = ioremap(WAKE_PHYS, 0x100);
	fc = ioremap(FC_PHYS, 4);
	tick = ioremap(TICK_PHYS, 0x80);
	intc = ioremap(INTC_PHYS, 0x40);
	intc2 = ioremap(INTC2_PHYS, 0x40);
	l2 = ioremap(L2_PHYS, 0x1000);
	pool = ioremap(POOL_PHYS, PAGE_SIZE);
	secb = ioremap(0x20033400, 0x140);
	modem_st = ioremap(0x20040280, 4);
	accpll = ioremap(0x2003264c, 4);
	cgc_full = ioremap(CGC_PHYS, 0x700);
	if (!call || !cgc || !wake || !fc || !tick || !intc || !intc2 || !l2 || !pool || !secb || !modem_st) {
		pr_err("rapuyama-sleep: no memory, off\n");
		sleep_setup_state = -ENOMEM;
		return -ENOMEM;
	}
	if ((__pa_symbol(rapuyama_sleep_vectors) >> 20) != (__pa_symbol(rapuyama_sleep_call) >> 20) ||
	    (__pa_symbol(rapuyama_sleep_vectors) & 31)) {
		pr_err("rapuyama-sleep: vectors not beside the call, off\n");
		sleep_setup_state = -EINVAL;
		return -EINVAL;
	}
	for (i = 0; i < MARK_WORDS; i++)
		prev_marks[i] = readl(MARK(4 * i));
	if (prev_marks[0] == MARK_MAGIC)
		pr_info("rapuyama-sleep: marks of an earlier sleep: attempt %u trail %x\n", prev_marks[1],
			prev_marks[24]);
	register_die_notifier(&sleep_die_nb);
	atomic_notifier_chain_register(&panic_notifier_list, &sleep_panic_nb);
	park_fw_timer();
	sleep_setup_state = 0;
	return 0;
}

static int __init rapuyama_sleep_init(void)
{
	if (sleep_setup())
		return 0;
	debugfs_create_file("rapuyama-sleep", 0600, NULL, NULL, &sleep_fops);
	debugfs_create_file("rapuyama-sleep-regs", 0600, NULL, NULL, &sregs_fops);
	debugfs_create_file("rapuyama-deep-idle", 0400, NULL, NULL, &di_fops);
	ramcon = ioremap(RAMCON_PHYS, RAMCON_SIZE);
	if (ramcon)
		debugfs_create_file("rapuyama-ramcon", 0400, NULL, NULL, &ramcon_fops);
	pr_info("rapuyama-sleep: experiment ready (debugfs rapuyama-sleep), resume at %08x\n",
		(u32)__pa_symbol(cpu_resume));
	return 0;
}
late_initcall_sync(rapuyama_sleep_init);
