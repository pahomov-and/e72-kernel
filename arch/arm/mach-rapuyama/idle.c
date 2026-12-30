// SPDX-License-Identifier: GPL-2.0-only
/* the firmware's shallow WFI path (power.dll FUN_80146f74), e6.idle=1 replaces nohlt */
#include <linux/debugfs.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/cpu.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/mm.h>
#include <linux/vmalloc.h>
#include <linux/seq_file.h>
#include <asm/cacheflush.h>
#include <asm/irqflags.h>
#include <asm/outercache.h>
#include <asm/system_misc.h>
#include <linux/soc/rapuyama-idle.h>

#include "idle.h"

#define RY_CLOCK_READY BIT(10)
#define RY_CLOCK_BUSY GENMASK(15, 14)
#define RY_IDLE_CONSTRAINED BIT(3)
/*
 * E72 power.dll (fw 091.004, image 0x80116820): CpuIdle 0x80118324 picks a
 * mode 0..6 (0x801181b0). Modes 3/4 = WFI with the tick stretched over the
 * idle time (0x80117cc8) and bit 1 of 0x200331a0 set around the WFI
 * (0x200331a4 = set, 0x200331a8 = clear); mode 5 = the same with the bit
 * clear, mode 6 = plain WFI (what this file did so far). Modes 3/4 are
 * chosen from 2 ms of idle time on (table 0x80119070) if no driver asks
 * for a wake-up latency below 75/3 (units not determined).
 */
#define RY_IDLE_DEEP_SET	0x1a4
#define RY_IDLE_DEEP_CLR	0x1a8
#define RY_IDLE_DEEP_BIT	BIT(1)
#define RY_TICK_PHYS		0x20040180
#define RY_TICK_COUNT		0x24	/* down counter, irq 35 below zero */
#define RY_TICK_PER_MS		7680
#define RY_DEEP_MIN_MS		2

static bool requested, ready, deep;
static void __iomem *clock, *l2, *tick;
static void *scratch;
static u64 entries, skipped, wait_ns, deep_entries, deep_sleeps;

void rapuyama_idle_wfi(void *scratch, void __iomem *l2_sync, void __iomem *clock);

static int __init rapuyama_idle_param(char *s){return kstrtobool(s, &requested);}
early_param("e6.idle", rapuyama_idle_param);
/* experimental, off by default: Symbian's mode 3/4 bit for idle >= 2 ms */
module_param(deep, bool, 0644);
MODULE_PARM_DESC(deep, "set 0x200331a0 bit 1 around WFI when the next timer event is >= 2 ms away");

static void rapuyama_cpu_idle(void){
	unsigned long flags;
	bool d = false;
	u64 start;

	/* hlt can take effect before scratch memory and the device maps exist */
	if(!READ_ONCE(ready)){cpu_relax();return;}
	if(!(readl_relaxed(clock+0x130)&RY_CLOCK_READY) ||
		(readl_relaxed(clock+0x120)&RY_CLOCK_BUSY)){
		skipped++;
		return;
	}
	/* mode 0 when it is on and the next event far (deep_sleep.c) */
	if(rapuyama_deep_idle()){deep_sleeps++;return;}
	asm volatile("mrs %0, cpsr\n\tcpsid f" : "=r"(flags) : : "memory", "cc");
	/* power.dll's constrained path keeps the system clocks available */
	writel_relaxed(RY_IDLE_CONSTRAINED, clock+0x144);
	/* time to the next event straight from the tick counter, as power.dll
	 * does (only far away with the one-shot tick, e6.oneshot=1) */
	if(READ_ONCE(deep) && tick &&
		(s32)readl_relaxed(tick+RY_TICK_COUNT) >= RY_DEEP_MIN_MS*RY_TICK_PER_MS){
		writel_relaxed(RY_IDLE_DEEP_BIT, clock+RY_IDLE_DEEP_SET);
		d = true;
	}
	start=ktime_get_mono_fast_ns();
	rapuyama_idle_wfi(scratch, l2+0x730, clock);
	wait_ns+=ktime_get_mono_fast_ns()-start;
	if(d){
		writel_relaxed(RY_IDLE_DEEP_BIT, clock+RY_IDLE_DEEP_CLR);
		deep_entries++;
	}
	entries++;
	if(!(flags&PSR_F_BIT)){local_fiq_enable();}
}

void __init rapuyama_idle_init_early(void){
	if(requested){arm_pm_idle=rapuyama_cpu_idle;}
}

static int rapuyama_idle_show(struct seq_file *f, void *unused){
	unsigned long flags;
	u64 n, skip, ns, dn;

	local_irq_save(flags);
	n=entries;skip=skipped;ns=wait_ns;dn=deep_entries;
	local_irq_restore(flags);
	seq_printf(f, "requested %u\nready %u\nentries %llu\nskipped %llu\nwait_ns %llu\ndeep_entries %llu\ndeep_sleeps %llu\n",
		requested, READ_ONCE(ready), n, skip, ns, dn, READ_ONCE(deep_sleeps));
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(rapuyama_idle);

/* E72 bring-up: boot with nohlt + e6.idle=1 (polling, WFI path prepared), then
 * echo 1 > /sys/module/idle/parameters/wfi drops the nohlt poll at run time.
 * a hang then costs one reboot, the next boot polls again */
static int wfi_on;
static int rapuyama_wfi_set(const char *val, const struct kernel_param *kp){
	int v, ret=kstrtoint(val, 0, &v);

	if(ret){return ret;}
	v=!!v;
	if(!READ_ONCE(ready)){return -ENODEV;}
	if(v==wfi_on){return 0;}
	cpu_idle_poll_ctrl(!v);
	wfi_on=v;
	return 0;
}
static const struct kernel_param_ops rapuyama_wfi_ops={.set=rapuyama_wfi_set,.get=param_get_int};
module_param_cb(wfi, &rapuyama_wfi_ops, &wfi_on, 0644);

static int __init rapuyama_idle_init(void){
	struct page *page;
	void *cached;
	phys_addr_t phys;
	int ret;

	/* E5-00: same shallow WFI in its power.dll (WFI 0x8011619c, constrained
	 * write 8 -> 0x20033144 at 0x801177e0), same L220 */
	if(!of_machine_is_compatible("nokia,e6") && !of_machine_is_compatible("nokia,e5") &&
		!of_machine_is_compatible("nokia,e72")){return 0;}
	debugfs_create_file("rapuyama-idle", 0444, NULL, NULL, &rapuyama_idle_fops);
	if(!requested){return 0;}
	clock=ioremap(0x20033000, 0x200);
	l2=ioremap(0x20500000, 0x1000);
	/* optional: without it the deep bit is never used */
	tick=ioremap(RY_TICK_PHYS, 0x80);
	if(!clock || !l2){ret=-ENOMEM;goto unmap;}
	if(readl(l2)!=0x41000486 || !(readl(l2+0x100)&1)){
		ret=-ENODEV;
		goto unmap;
	}
	page=alloc_page(GFP_KERNEL|__GFP_ZERO);
	if(!page){ret=-ENOMEM;goto unmap;}
	cached=page_address(page);
	phys=page_to_phys(page);
	dmac_flush_range(cached, cached+PAGE_SIZE);
	outer_flush_range(phys, phys+PAGE_SIZE);
	/* firmware 0x11 is fully blocking; ARM DMA-coherent memory is buffered */
	scratch=vmap(&page, 1, VM_MAP, pgprot_stronglyordered(PAGE_KERNEL));
	if(!scratch){__free_page(page);ret=-ENOMEM;goto unmap;}
	/* all mappings stay for the lifetime of this built-in idle hook */
	WRITE_ONCE(ready, true);
	pr_info("rapuyama-idle: firmware shallow WFI ready\n");
	return 0;

unmap:
	if(clock){iounmap(clock);}
	if(l2){iounmap(l2);}
	if(tick){iounmap(tick);}
	clock=l2=tick=NULL;
	pr_err("rapuyama-idle: preparation failed (%d), keeping polling idle\n", ret);
	return ret;
}
late_initcall(rapuyama_idle_init);