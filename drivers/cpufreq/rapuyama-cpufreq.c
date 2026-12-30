// SPDX-License-Identifier: GPL-2.0
/*
 * Nokia RapuYama (E72, E5): CPU frequency scaling, 192 / 450 / 597 MHz
 *
 * The CPU runs from PLL0 (f = 38.4 MHz * M / (N + 1), word 0x20032604 = (M << 5) | N) or from the
 * fixed 192 MHz source (PLL3, 38.4 * 15 / 3). Symbian's power_resources.dll (E72 ROM 081.003,
 * 0x800adfc4, the mode switch function) switches with this sequence,
 * the same as clk-rapuyama-e5-cpu.c does once at boot:
 *
 *   to PLL0 (mode 0): park the CPU on the 192 MHz source; hold (0x0a4); power PLL0 up (0x108),
 *     wait for the lock (0x1f0 bit 3); write the PLL0 word and its control word (0x9480, 0xd400,
 *     0xd480); wait for the lock; move the CPU back to PLL0 (0x098 bit 0x10); release the hold
 *   to 192 MHz (mode 1): with 0x080 bit 0x8000 set, clear it and wait for 0x130 bit 0x4000;
 *     move the CPU to the 192 MHz source (0x094 bit 0x10); restore 0x080 bit 0x8000; power PLL0 down (0x104).
 *
 * PLL0 is powered down at 192 MHz as Symbian does (pll0_off=1, the default): on an E72 with the screen off,
 * 192 MHz, the modem runtime stopped, 5 rounds of PLL0 on / off by hand gave ~6 mA less (2-9 mA a round, always
 * less), nothing stopped. Going back up powers it on and waits for its lock first, with interrupts on (the CPU
 * runs from the 192 MHz source meanwhile); only the move itself is done with them off, as before.
 *
 * There is no core voltage step (power_resources has no voltage resource, only clocks). The
 * cpufreq core rescales loops_per_jiffy (uniprocessor), the system timer is not CPU clocked.
 * The frequency is not changed at probe: the default governor should be userspace, so the CPU
 * stays at whatever Symbian chose until user space asks.
 */

#include <linux/cpufreq.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/soc/rapuyama-swd.h>

#define PLL0_CFG	0x04	/* in the 0x20032600 window */
#define PLL0_CTL	0x0c	/* 16-bit writes */
#define PLL0_597	0x1188	/* 597.3 MHz */
#define PLL0_450	0x0a46	/* 449.8 MHz */

#define BUS		0x080	/* in the 0x20033000 window; set +4, clear +8 */
#define BUS_BIT		0x8000
#define SRC		0x090
#define SRC_SET		0x094
#define SRC_CLR		0x098
#define SRC_192		0x10
#define HOLD_SET	0x0a4
#define HOLD_CLR	0x0a8
#define PD_SET		0x104
#define PD_CLR		0x108
#define PD_PLL0		0x80
#define STAT130		0x130
#define STAT130_BIT	0x4000
#define STAT		0x1f0
#define STAT_PLL0_LOCK	0x08

static void __iomem *pll, *cgc;

static bool pll0_off = true;
module_param(pll0_off, bool, 0644);
MODULE_PARM_DESC(pll0_off, "power PLL0 down while the CPU runs at 192 MHz (as Symbian)");

static struct cpufreq_frequency_table rapuyama_freqs[] = {
	{ .driver_data = 0,		.frequency = 192000 },
	{ .driver_data = PLL0_450,	.frequency = 449800 },
	{ .driver_data = PLL0_597,	.frequency = 597300 },
	{ .frequency = CPUFREQ_TABLE_END },
};

static void settle(void)
{
	int i;

	for (i = 0; i < 1000; i++)	/* Symbian: 128 loops between steps */
		readl(cgc + STAT);
}

static int wait_bit(unsigned int reg, u32 bit)
{
	u32 v;

	return readl_poll_timeout_atomic(cgc + reg, v, v & bit, 1, 20000);
}

static unsigned int rapuyama_cpufreq_get(unsigned int cpu)
{
	u32 word;

	if (readl(cgc + SRC) & SRC_192)
		return 192000;
	word = readl(pll + PLL0_CFG) & 0xffff;
	if (word == PLL0_597)
		return 597300;
	if (word == PLL0_450)
		return 449800;
	return 0;
}

static void to_192(void)
{
	bool bus = readl(cgc + BUS) & BUS_BIT;

	if (bus) {
		writel(BUS_BIT, cgc + BUS + 8);
		if (wait_bit(STAT130, STAT130_BIT))
			pr_warn("rapuyama-cpufreq: 0x130 bit 0x4000 did not come\n");
	}
	writel(SRC_192, cgc + SRC_SET);
	settle();
	if (bus)
		writel(BUS_BIT, cgc + BUS + 4);
}

static int to_pll0(u32 word)
{
	int ret = 0;

	if (!(readl(cgc + SRC) & SRC_192)) {
		if ((readl(pll + PLL0_CFG) & 0xffff) == word)
			return 0;
		to_192();
	}
	writel(1, cgc + HOLD_SET);
	writel(PD_PLL0, cgc + PD_CLR);
	settle();
	if (wait_bit(STAT, STAT_PLL0_LOCK)) {
		ret = -EIO;
		goto out;
	}
	if ((readl(pll + PLL0_CFG) & 0xffff) != word) {
		writel(word, pll + PLL0_CFG);
		settle();
		writew(0x9480, pll + PLL0_CTL);
		settle();
		writew(0xd400, pll + PLL0_CTL);
		settle();
		writew(0xd480, pll + PLL0_CTL);
		settle();
		if (wait_bit(STAT, STAT_PLL0_LOCK)) {
			ret = -EIO;	/* stays on the 192 MHz source */
			goto out;
		}
	}
	writel(SRC_192, cgc + SRC_CLR);	/* the CPU moves to PLL0 */
	settle();
out:
	writel(1, cgc + HOLD_CLR);
	return ret;
}

/* PLL0 on and locked, with interrupts on (the CPU is on the 192 MHz source); the first time the lock time is logged */
static void pll0_power_up(void)
{
	ktime_t t0 = ktime_get();
	u32 v;

	writel(PD_PLL0, cgc + PD_CLR);
	if (readl_poll_timeout(cgc + STAT, v, v & STAT_PLL0_LOCK, 10, 20000))
		pr_warn("rapuyama-cpufreq: PLL0 did not lock after power up\n");
	else
		pr_info_once("rapuyama-cpufreq: PLL0 up and locked in %lld us\n", ktime_us_delta(ktime_get(), t0));
}

static int rapuyama_cpufreq_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	unsigned long flags;
	int ret = 0;

	/*
	 * A move between 450 and 597 MHz relocks PLL0 with interrupts off: 2.7-3.3 ms, longer than the
	 * SIM's RX FIFO lasts (~2.5 ms). Under ondemand (the screen on: ~20000 switches in 25 min) one
	 * of them in the middle of a card reply lost the SIM until a reboot (2026-12-15, kernel #48).
	 * As for the secure watchdog pet: wait for a quiet card and hold its next command meanwhile.
	 */
	rapuyama_swd_quiet(true);
	if (rapuyama_freqs[index].driver_data && (readl(cgc + SRC) & SRC_192))
		pll0_power_up();
	local_irq_save(flags);
	if (rapuyama_freqs[index].driver_data)
		ret = to_pll0(rapuyama_freqs[index].driver_data);
	else if (!(readl(cgc + SRC) & SRC_192))
		to_192();
	local_irq_restore(flags);
	if (ret)
		pr_err("rapuyama-cpufreq: PLL0 did not lock, the CPU stays at 192 MHz\n");
	if (!rapuyama_freqs[index].driver_data && READ_ONCE(pll0_off) && (readl(cgc + SRC) & SRC_192))
		writel(PD_PLL0, cgc + PD_SET);	/* the CPU has left it */
	rapuyama_swd_quiet(false);
	return ret;
}

static int rapuyama_cpufreq_init(struct cpufreq_policy *policy)
{
	policy->freq_table = rapuyama_freqs;
	policy->cpuinfo.transition_latency = 1000 * 1000;	/* ns, generous */
	/*
	 * ondemand's sampling interval: by default 1.5 x that latency, floored at two ticks (2 ms). It then
	 * switched up to ~200 times a second with the screen on, each move between 450 and 597 MHz with
	 * interrupts off for ~3 ms (PLL0 relock), and its sampling woke the CPU as often (2026-12-15).
	 * 50 ms: ~2 switches a second, the desktop still speeds up within a frame or two.
	 */
	policy->transition_delay_us = 50 * USEC_PER_MSEC;
	policy->cur = rapuyama_cpufreq_get(policy->cpu);
	return 0;
}

static struct cpufreq_driver rapuyama_cpufreq_driver = {
	.name		= "rapuyama",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= rapuyama_cpufreq_target_index,
	.get		= rapuyama_cpufreq_get,
	.init		= rapuyama_cpufreq_init,
	.attr		= cpufreq_generic_attr,
};

static int rapuyama_cpufreq_probe(struct platform_device *pdev)
{
	unsigned int cur;
	int ret;

	pll = of_iomap(pdev->dev.of_node, 0);	/* shared with the clock controller: no request */
	cgc = of_iomap(pdev->dev.of_node, 1);
	if (!pll || !cgc)
		return -ENOMEM;
	cur = rapuyama_cpufreq_get(0);
	if (!cur) {
		dev_err(&pdev->dev, "unknown CPU clock state (PLL0 %04x, source %08x)\n",
			readl(pll + PLL0_CFG) & 0xffff, readl(cgc + SRC));
		ret = -ENODEV;
		goto err;
	}
	ret = cpufreq_register_driver(&rapuyama_cpufreq_driver);
	if (ret)
		goto err;
	dev_info(&pdev->dev, "CPU at %u MHz; 192 / 450 / 597 MHz\n", cur / 1000);
	return 0;
err:
	iounmap(pll);
	iounmap(cgc);
	return ret;
}

static void rapuyama_cpufreq_remove(struct platform_device *pdev)
{
	cpufreq_unregister_driver(&rapuyama_cpufreq_driver);
	iounmap(pll);
	iounmap(cgc);
}

static const struct of_device_id rapuyama_cpufreq_of_match[] = {
	{ .compatible = "nokia,rapuyama-cpufreq" },
	{ }
};
MODULE_DEVICE_TABLE(of, rapuyama_cpufreq_of_match);

static struct platform_driver rapuyama_cpufreq_platdrv = {
	.probe = rapuyama_cpufreq_probe,
	.remove = rapuyama_cpufreq_remove,
	.driver = {
		.name = "rapuyama-cpufreq",
		.of_match_table = rapuyama_cpufreq_of_match,
	},
};
module_platform_driver(rapuyama_cpufreq_platdrv);
MODULE_DESCRIPTION("Nokia RapuYama CPU frequency scaling");
MODULE_LICENSE("GPL");
