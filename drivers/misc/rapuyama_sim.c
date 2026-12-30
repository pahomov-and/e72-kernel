// SPDX-License-Identifier: GPL-2.0
/*
 * Nokia E5 (RapuYama): SIM bridge for the userspace ISASW runtime.
 *
 * The runtime (linux/e5-cell/e5rt) runs the modem firmware's original SIM HAL
 * in userspace. It traps the HAL's accesses to the SIM controller and sends
 * them here, together with the Gazoo PMIC accesses and the SIM interrupts.
 * The interface is upstream's linux/isi-runtime/sim_bridge.h (/dev/rapuyama-sim):
 *   ISI_SIM_REG   1/2/4-byte aligned access to the 0x30-byte register block
 *                 at 0x20038300 (firmware va 0xc6038300); 0x20 (data FIFO) bytes only
 *   ISI_SIM_PMIC  Gazoo read; write only to an allowlist (SIM supply/control)
 *   ISI_SIM_IRQ   enable/disable SIM interrupt 0xb1..0xb6 (INTC lines
 *                 177..182, from the E5 firmware's irq_register calls)
 *   ISI_SIM_ADC   Gazoo ADC channel 0..18 (Linux owns the ADC)
 *   read()        4 bytes: pending mask, bit n = interrupt 0xb1 + n. The
 *                 interrupts are one-shot: a line is disabled when it fires
 *                 and the runtime enables it again after its handler.
 * One opener (CAP_SYS_RAWIO). Closing disables the interrupts. It does not
 * power the SIM by itself and does nothing until the runtime asks.
 *
 * RX FIFO guard (rapuyama_sim_rxguard.h, parameter rx_guard, on by default): while
 * the card talks, a 1 ms timer moves bytes out of the 32-byte receive FIFO before
 * it overflows; the runtime sees a bigger FIFO. Counters: the rx_guard attribute
 * of the misc device (/sys/class/misc/rapuyama-sim/rx_guard).
 *
 * Guard stalls: the guard tick is a hard hrtimer that expires from the 1 ms tick, so it only comes
 * late when interrupts were blocked (a section with them off, a long interrupt handler). At 192 MHz
 * one such stall of 14.6 ms in the middle of a reply overflowed the FIFO (e72-linux rec 20261213-008).
 * Every tick that comes stall_us or more after the one before is recorded with the interrupted
 * code (pc, lr, task and the stack through the interrupt entry): debugfs rapuyama-sim-stalls.
 * stall_watch=1 keeps the guard ticking while the device is open, to catch stalls at any time.
 *
 * Secure watchdog pet hold: the stalls found that way were the PA_SWD pet (secure_wdt.c), every
 * ~210 s with interrupts off for 5.0 ms at 597 MHz and ~15 ms at 192 MHz. With the hold hook the pet
 * waits until the card is quiet (no command started for SIM_QUIET_START_MS, no byte through the FIFO
 * for SIM_QUIET_MOVE_MS) and a command the runtime starts meanwhile (control 0x38) waits for the pet
 * to end. In T=0 the card only sends after a command, and after a long computation (AUTHENTICATE) it
 * sends two status bytes; long data follows a new command (GET RESPONSE), which is the one held.
 */
#include <linux/atomic.h>
#include <linux/capability.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/hrtimer.h>
#include <linux/math64.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/soc/rapuyama-idle.h>
#include <linux/soc/rapuyama-pmic.h>
#include <linux/soc/rapuyama-swd.h>
#include <linux/spinlock.h>
#include <linux/stacktrace.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <asm/irq_regs.h>

#include "rapuyama_sim_rxguard.h"

struct isi_sim_reg { __u32 offset, size, value, write; };
struct isi_sim_pmic { __u32 device, reg, value, write; };
struct isi_sim_irq { __u32 number, enable; };
struct isi_sim_adc { __u32 channel, value; };
#define ISI_SIM_REG	_IOWR('S', 0, struct isi_sim_reg)
#define ISI_SIM_PMIC	_IOWR('S', 1, struct isi_sim_pmic)
#define ISI_SIM_IRQ	_IOW('S', 2, struct isi_sim_irq)
#define ISI_SIM_ADC	_IOWR('S', 3, struct isi_sim_adc)

#define SIM_REGS	0x30
#define SIM_NIRQ	6
#define SIM_IRQ_FIRST	0xb1
#define SIM_IRQ_RX	3	/* 0xb4: RX level above the threshold (register 0x14) */

/* the guard tick (one jiffy at HZ=1000 with the periodic tick: hrtimers expire from the tick) and
 * how long it keeps running after the last sign of a transaction. Keep 500 us: set to 1 ms on
 * 2026-12-12, the modem then did not start twice in a row (e72rt exited 30 s after its start; then
 * the MTC server never answered, the radio stayed off), both fine again with 500 us. 1 ms on the
 * periodic tick can expire a tick late (1-2 ms apart, the FIFO fills in ~2.5 ms) */
#define SIM_GUARD_PERIOD_NS	(500 * NSEC_PER_USEC)
#define SIM_GUARD_IDLE_MS	500

/*
 * PMIC writes the SIM path may make: device 1 regs 0x1c..0x1e (SIM supply /
 * interface, upstream's simulated peer starts them at 0x488/2/2) and device 2
 * regs 0x01/0x03 (Gazoo SIM interrupt status/mask). Everything else is refused
 * and logged, so the list can only grow from what the firmware really asks for.
 */
static const struct { u8 dev, reg; } sim_pmic_writes[] = {
	{ 1, 0x1c }, { 1, 0x1d }, { 1, 0x1e }, { 2, 0x01 }, { 2, 0x03 },
	{ 2, 0x04 },	/* E72: written (0x5000) when the modem leaves RF_INACTIVE (offline -> normal) */
	{ 1, 0x02 },	/* E72: voice call answered (0xa3d0), the speech path */
	{ 1, 0x10 },	/* E72: voice call, bit 4 = the microphone supply (0x7a58) */
};

/* development: pass writes outside the list too and log each one, to learn what the
 * firmware needs (e.g. the radio switch-on). Off by default. */
static bool pmic_learn;
module_param(pmic_learn, bool, 0644);
MODULE_PARM_DESC(pmic_learn, "allow and log PMIC writes outside the SIM allowlist (development)");

static bool rx_guard = true;
module_param(rx_guard, bool, 0644);
MODULE_PARM_DESC(rx_guard, "drain the SIM RX FIFO in the kernel while the card talks (takes effect on the next open)");

static unsigned int stall_us = 2500;
module_param(stall_us, uint, 0644);
MODULE_PARM_DESC(stall_us, "record a guard tick this late (us since the one before) with the code it interrupted, 0 = off");

static bool stall_watch;
module_param(stall_watch, bool, 0644);
MODULE_PARM_DESC(stall_watch, "keep the guard ticking while the device is open, not only while the card talks (stall hunting)");

#define SIM_STALLS		16	/* the last ones; the longest is kept apart */
#define SIM_STALL_FRAMES	32	/* the guard tick and the interrupt entry take ~15 of them */
#define SIM_GAP_BUCKETS		6
static const u32 sim_gap_bucket_us[SIM_GAP_BUCKETS - 1] = { 1500, 2500, 3500, 5000, 10000 };

#define SIM_QUIET_START_MS	100	/* the pet waits for no card command started this long */
#define SIM_QUIET_MOVE_MS	20	/* and no byte through the FIFO this long */
#define SIM_QUIET_WAIT_MS	2000	/* then it goes anyway (the watchdog has 30 s to spare) */
#define SIM_HOLD_MAX_MS		1000	/* a held command goes anyway after this */

struct sim_stall {
	u64 at;				/* CLOCK_MONOTONIC ns of the late tick (the recorder's time base) */
	u32 gap_us;			/* since the tick before */
	u32 jiffies;			/* jiffies advanced meanwhile */
	u8 level;			/* hardware FIFO level at the late tick, before the drain */
	bool talking;			/* the FIFO pointers moved since the tick before */
	bool user;			/* the interrupted code was userspace */
	pid_t pid;
	char comm[TASK_COMM_LEN];
	unsigned long pc, lr;		/* of the interrupted code */
	unsigned int nr;
	unsigned long frames[SIM_STALL_FRAMES];
};

struct sim_stalls {
	u64 prev;			/* CLOCK_MONOTONIC ns of the tick before, 0 after a (re)start */
	unsigned long prev_j;
	u32 ticks;
	u32 max_us;
	u32 hist[SIM_GAP_BUCKETS];
	u32 count;			/* stalls since open; rec[] keeps the last SIM_STALLS */
	struct sim_stall rec[SIM_STALLS];
	struct sim_stall longest;
};

struct sim_bridge {
	void __iomem *regs;
	int irq[SIM_NIRQ];
	bool enabled[SIM_NIRQ];
	u32 pending;
	spinlock_t lock;
	wait_queue_head_t wait;
	atomic_t open;
	struct miscdevice misc;
	/* RX FIFO guard, all under lock */
	bool guard_on;			/* rx_guard at open */
	bool guard_running;
	unsigned long guard_until;	/* jiffies */
	struct hrtimer guard_timer;
	struct sim_rxguard rx;
	struct sim_stalls stalls;
	struct dentry *dbg;
	/* secure watchdog pet hold, under lock */
	bool swd_hold;			/* a pet is on: a command start waits (hold_wait) */
	u64 last_start;			/* ktime ns of the last command start (control 0x38) */
	u64 last_move;			/* ktime ns of the last byte through the FIFO (seen or accessed) */
	wait_queue_head_t hold_wait;
	u32 pets;			/* pets held for */
	u32 pets_forced;		/* pets that went without the card quiet (SIM_QUIET_WAIT_MS) */
	u32 pet_wait_max_ms;		/* longest wait for the card to go quiet */
	u32 starts_held;		/* command starts that waited for a pet */
};

static struct sim_bridge *sim_one;	/* for the pet hold hook (one bridge) */
static void (*sim_set_hold)(void (*hold)(bool hold));	/* secure_wdt.c's, if the kernel has it */
/* deep_sleep.c's, if the kernel has it */
static void (*sim_idle_set)(enum rapuyama_idle_user who, bool (*busy)(void));

/* lock held: raise the RX interrupt from the total level when the hardware cannot see it */
static bool sim_rx_emulate(struct sim_bridge *b)
{
	if (!b->enabled[SIM_IRQ_RX] || !sim_rxguard_rx_ready(&b->rx, b->regs))
		return false;
	b->enabled[SIM_IRQ_RX] = false;
	disable_irq_nosync(b->irq[SIM_IRQ_RX]);
	b->pending |= BIT(SIM_IRQ_RX);
	b->rx.emulated++;
	return true;
}

/* lock held: a card transaction is (still) going on */
static void sim_guard_kick(struct sim_bridge *b)
{
	if (!b->guard_on)
		return;
	b->guard_until = jiffies + msecs_to_jiffies(SIM_GUARD_IDLE_MS);
	if (!b->guard_running) {
		b->guard_running = true;
		b->stalls.prev = 0;	/* no gap across a stop */
		hrtimer_start(&b->guard_timer, ns_to_ktime(SIM_GUARD_PERIOD_NS), HRTIMER_MODE_REL);
	}
}

/* lock held, in the guard tick (hard irq): how long since the tick before? A stall is recorded with
 * the code the tick interrupted: when interrupts were off, that is where they came back on */
static void sim_stall_check(struct sim_bridge *b)
{
	struct sim_stalls *s = &b->stalls;
	unsigned int limit = READ_ONCE(stall_us), i;
	u64 now = ktime_get_ns();
	struct pt_regs *regs;
	struct sim_stall *r;
	u32 gap, ptr;

	s->ticks++;
	if (!s->prev)
		goto out;
	gap = min_t(u64, div_u64(now - s->prev, NSEC_PER_USEC), U32_MAX);
	for (i = 0; i < SIM_GAP_BUCKETS - 1 && gap > sim_gap_bucket_us[i]; i++)
		;
	s->hist[i]++;
	if (gap > s->max_us)
		s->max_us = gap;
	if (!limit || gap < limit)
		goto out;
	r = &s->rec[s->count++ % SIM_STALLS];
	ptr = readw(b->regs + SIM_REG_PTR);
	r->at = now;
	r->gap_us = gap;
	r->jiffies = jiffies - s->prev_j;
	r->level = sim_rx_level(ptr);
	r->talking = ptr != b->rx.last_ptr;
	r->pid = current->pid;
	memcpy(r->comm, current->comm, sizeof(r->comm));
	regs = get_irq_regs();
	r->user = regs && user_mode(regs);
	r->pc = regs ? instruction_pointer(regs) : 0;
	r->lr = regs ? regs->ARM_lr : 0;
	r->nr = stack_trace_save(r->frames, SIM_STALL_FRAMES, 0);
	if (gap > s->longest.gap_us)
		s->longest = *r;
out:
	s->prev = now;
	s->prev_j = jiffies;
}

static enum hrtimer_restart sim_guard_tick(struct hrtimer *t)
{
	struct sim_bridge *b = container_of(t, struct sim_bridge, guard_timer);
	enum hrtimer_restart ret = HRTIMER_RESTART;
	bool wake;

	spin_lock(&b->lock);
	sim_stall_check(b);
	if (sim_rxguard_drain(&b->rx, b->regs)) {
		b->guard_until = jiffies + msecs_to_jiffies(SIM_GUARD_IDLE_MS);
		b->last_move = ktime_get_ns();
	}
	wake = sim_rx_emulate(b);
	if (!b->guard_on || (!READ_ONCE(stall_watch) && time_after(jiffies, b->guard_until))) {
		b->guard_running = false;
		ret = HRTIMER_NORESTART;
	} else {
		hrtimer_forward_now(t, ns_to_ktime(SIM_GUARD_PERIOD_NS));
	}
	spin_unlock(&b->lock);
	if (wake)
		wake_up_interruptible(&b->wait);
	return ret;
}

static irqreturn_t sim_irq(int irq, void *data)
{
	struct sim_bridge *b = data;
	unsigned int i;

	for (i = 0; i < SIM_NIRQ; i++)
		if (b->irq[i] == irq)
			break;
	if (i == SIM_NIRQ)
		return IRQ_NONE;
	spin_lock(&b->lock);
	if (b->enabled[i]) {
		disable_irq_nosync(irq);	/* one-shot until the runtime re-enables */
		b->enabled[i] = false;
	}
	b->pending |= BIT(i);
	sim_guard_kick(b);
	spin_unlock(&b->lock);
	wake_up_interruptible(&b->wait);
	return IRQ_HANDLED;
}

static void sim_irq_set(struct sim_bridge *b, unsigned int i, bool on)
{
	unsigned long flags;
	bool wake = false;

	spin_lock_irqsave(&b->lock, flags);
	if (on && !b->enabled[i]) {
		b->enabled[i] = true;
		enable_irq(b->irq[i]);
		if (i == SIM_IRQ_RX) {
			sim_guard_kick(b);
			wake = sim_rx_emulate(b);	/* the level is a condition, like the hardware line */
		}
	} else if (!on && b->enabled[i]) {
		b->enabled[i] = false;
		disable_irq_nosync(b->irq[i]);
	}
	spin_unlock_irqrestore(&b->lock, flags);
	if (wake)
		wake_up_interruptible(&b->wait);
}

static struct sim_bridge *to_bridge(struct file *file)
{
	return container_of(file->private_data, struct sim_bridge, misc);
}

static int sim_open(struct inode *inode, struct file *file)
{
	struct sim_bridge *b = to_bridge(file);

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	if (atomic_cmpxchg(&b->open, 0, 1))
		return -EBUSY;
	spin_lock_irq(&b->lock);
	b->pending = 0;
	memset(&b->rx, 0, sizeof(b->rx));
	memset(&b->stalls, 0, sizeof(b->stalls));
	b->last_start = b->last_move = 0;
	b->pets = b->pets_forced = b->pet_wait_max_ms = b->starts_held = 0;
	b->rx.last_ptr = ~0u;
	b->rx.threshold = SIM_FIFO_DEPTH;	/* unknown until the runtime writes 0x14 */
	b->guard_on = READ_ONCE(rx_guard);
	if (READ_ONCE(stall_watch))
		sim_guard_kick(b);
	spin_unlock_irq(&b->lock);
	return 0;
}

static int sim_release(struct inode *inode, struct file *file)
{
	struct sim_bridge *b = to_bridge(file);
	unsigned int i;

	for (i = 0; i < SIM_NIRQ; i++)
		sim_irq_set(b, i, false);
	spin_lock_irq(&b->lock);
	b->guard_on = false;
	spin_unlock_irq(&b->lock);
	hrtimer_cancel(&b->guard_timer);
	b->guard_running = false;
	if (b->rx.drained || b->rx.near_full)
		dev_info(b->misc.this_device,
			 "RX guard: %u bytes kept, up to %u queued, %u interrupts raised, %u near-full ticks, %u queue-full ticks, %u stalls (longest %u us)\n",
			 b->rx.drained, b->rx.max_n, b->rx.emulated, b->rx.near_full, b->rx.queue_full,
			 b->stalls.count, b->stalls.max_us);
	atomic_set(&b->open, 0);
	return 0;
}

static ssize_t sim_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct sim_bridge *b = to_bridge(file);
	unsigned long flags;
	u32 pending;
	int ret;

	if (count < 4)
		return -EINVAL;
	for (;;) {
		spin_lock_irqsave(&b->lock, flags);
		pending = b->pending;
		b->pending = 0;
		spin_unlock_irqrestore(&b->lock, flags);
		if (pending || (file->f_flags & O_NONBLOCK))
			break;
		ret = wait_event_interruptible(b->wait, READ_ONCE(b->pending));
		if (ret)
			return ret;
	}
	if (!pending && (file->f_flags & O_NONBLOCK))
		return -EAGAIN;
	return copy_to_user(buf, &pending, 4) ? -EFAULT : 4;
}

static __poll_t sim_poll(struct file *file, poll_table *wait)
{
	struct sim_bridge *b = to_bridge(file);

	poll_wait(file, &b->wait, wait);
	return READ_ONCE(b->pending) ? EPOLLIN | EPOLLRDNORM : 0;
}

static bool sim_pmic_write_ok(u32 dev, u32 reg)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sim_pmic_writes); i++)
		if (sim_pmic_writes[i].dev == dev && sim_pmic_writes[i].reg == reg)
			return true;
	return false;
}

/* one register access; the FIFO registers go through the RX guard. -EAGAIN: a command start while a
 * secure watchdog pet is on, not done (unless force) */
static int sim_reg_access(struct sim_bridge *b, struct isi_sim_reg *r, bool force)
{
	bool start = r->write && r->offset == SIM_REG_CTRL && r->size == 4 && r->value == SIM_CTRL_START;
	unsigned long flags;
	bool wake = false;
	u8 byte;

	spin_lock_irqsave(&b->lock, flags);
	if (start && b->swd_hold && !force) {
		spin_unlock_irqrestore(&b->lock, flags);
		return -EAGAIN;
	}
	if (start)
		b->last_start = ktime_get_ns();
	else if (r->offset == SIM_REG_TX || r->offset == SIM_REG_RX)
		b->last_move = ktime_get_ns();
	if (r->write) {
		if (r->size == 4)
			writel(r->value, b->regs + r->offset);
		else if (r->size == 2)
			writew(r->value, b->regs + r->offset);
		else
			writeb(r->value, b->regs + r->offset);
		if (r->offset == SIM_REG_TX) {
			sim_guard_kick(b);
		} else if (r->offset == SIM_REG_THRESHOLD) {
			b->rx.threshold = r->value & 31;
			sim_guard_kick(b);
			wake = sim_rx_emulate(b);
		} else if (r->offset == SIM_REG_CTRL && r->size == 4 &&
			   (r->value == SIM_CTRL_START || r->value == SIM_CTRL_RX)) {
			sim_rxguard_reset(&b->rx);
		}
	} else if (r->offset == SIM_REG_RX) {
		sim_guard_kick(b);	/* the runtime is reading a reply */
		r->value = sim_rxguard_pop(&b->rx, &byte) ? byte : readb(b->regs + SIM_REG_RX);
	} else if (r->offset == SIM_REG_PTR || r->offset == SIM_REG_PTR + 1) {
		/* any width: the view of the whole pointer register, then the bytes asked for */
		u32 view = sim_rxguard_ptr_view(&b->rx, readw(b->regs + SIM_REG_PTR));

		sim_guard_kick(b);	/* polled while the runtime waits for card bytes */
		if (r->size == 4)
			r->value = (readl(b->regs + SIM_REG_PTR) & ~0xffffu) | view;
		else if (r->size == 2)
			r->value = view;
		else
			r->value = (view >> ((r->offset - SIM_REG_PTR) * 8)) & 0xff;
	} else {
		r->value = r->size == 4 ? readl(b->regs + r->offset) :
			   r->size == 2 ? readw(b->regs + r->offset) : readb(b->regs + r->offset);
	}
	spin_unlock_irqrestore(&b->lock, flags);
	if (wake)
		wake_up_interruptible(&b->wait);
	return 0;
}

/* secure_wdt.c's hold hook (may sleep): before the pet wait for the card to go quiet, then hold
 * command starts; after it let them go */
static void sim_swd_hold(bool hold)
{
	struct sim_bridge *b = sim_one;
	unsigned long flags, until = jiffies + msecs_to_jiffies(SIM_QUIET_WAIT_MS);
	u64 t0 = ktime_get_ns(), now;
	bool quiet;
	u32 ms;

	if (!b)
		return;
	if (!hold) {
		spin_lock_irqsave(&b->lock, flags);
		b->swd_hold = false;
		spin_unlock_irqrestore(&b->lock, flags);
		wake_up_all(&b->hold_wait);
		return;
	}
	for (;;) {
		spin_lock_irqsave(&b->lock, flags);
		now = ktime_get_ns();
		quiet = !atomic_read(&b->open) ||
			(now - b->last_start >= SIM_QUIET_START_MS * NSEC_PER_MSEC &&
			 now - b->last_move >= SIM_QUIET_MOVE_MS * NSEC_PER_MSEC);
		if (quiet || time_after(jiffies, until)) {
			/* set with the check under the lock: a start after this waits */
			b->swd_hold = true;
			b->pets++;
			if (!quiet)
				b->pets_forced++;
			ms = div_u64(now - t0, NSEC_PER_MSEC);
			if (ms > b->pet_wait_max_ms)
				b->pet_wait_max_ms = ms;
			spin_unlock_irqrestore(&b->lock, flags);
			return;
		}
		spin_unlock_irqrestore(&b->lock, flags);
		msleep(5);
	}
}

/*
 * The deep idle (deep_sleep.c, from the idle loop with interrupts off) stops the system clock and the
 * card's with it, ~4.4 ms before the core runs again: longer than the RX FIFO lasts (~2.5 ms). Only
 * when the card has long gone quiet: no command started for a second (an AUTHENTICATE computes for
 * a few hundred ms before its status bytes) and no byte through the FIFO for 100 ms. Nothing new
 * starts meanwhile: the runtime is a task and the cpu is idle. Lock-free reads (one cpu, irqs off).
 */
#define SIM_IDLE_START_MS	1000
#define SIM_IDLE_MOVE_MS	100

static bool sim_idle_busy(void)
{
	struct sim_bridge *b = READ_ONCE(sim_one);
	u64 now;

	if (!b || !atomic_read(&b->open))
		return false;
	now = ktime_get_ns();
	return READ_ONCE(b->swd_hold) || READ_ONCE(b->guard_running) ||
	       now - READ_ONCE(b->last_start) < SIM_IDLE_START_MS * NSEC_PER_MSEC ||
	       now - READ_ONCE(b->last_move) < SIM_IDLE_MOVE_MS * NSEC_PER_MSEC;
}

static long sim_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct sim_bridge *b = to_bridge(file);
	void __user *up = (void __user *)arg;
	int ret;

	switch (cmd) {
	case ISI_SIM_REG: {
		struct isi_sim_reg r;

		if (copy_from_user(&r, up, sizeof(r)))
			return -EFAULT;
		/* the firmware's own access sizes (upstream forwards its thumb ldr/str
		 * as they are); 0x20 is the byte-wide data FIFO: a 32-bit read of it
		 * bus-faults (measured with regpeek), so byte access only there */
		if (r.offset >= SIM_REGS || !(r.size == 1 || r.size == 2 || r.size == 4) ||
		    (r.offset & (r.size - 1)) || (r.offset >= 0x20 && r.offset < 0x24 && r.size != 1))
			return -EINVAL;
		if (sim_reg_access(b, &r, false) == -EAGAIN) {
			/* a secure watchdog pet is on (5-15 ms): start the command after it */
			spin_lock_irq(&b->lock);
			b->starts_held++;
			spin_unlock_irq(&b->lock);
			do {
				if (!wait_event_timeout(b->hold_wait, !READ_ONCE(b->swd_hold),
							msecs_to_jiffies(SIM_HOLD_MAX_MS))) {
					sim_reg_access(b, &r, true);
					break;
				}
			} while (sim_reg_access(b, &r, false) == -EAGAIN);
		}
		return copy_to_user(up, &r, sizeof(r)) ? -EFAULT : 0;
	}
	case ISI_SIM_PMIC: {
		struct isi_sim_pmic p;
		u16 old;

		if (copy_from_user(&p, up, sizeof(p)))
			return -EFAULT;
		if (p.device < 1 || p.device > 2 || p.reg >= 0x20 || p.value > 0xffff)
			return -EINVAL;
		if (p.write && !sim_pmic_write_ok(p.device, p.reg)) {
			if (!READ_ONCE(pmic_learn)) {
				dev_warn_ratelimited(b->misc.this_device, "PMIC write %u.%02x = %04x refused\n",
						     p.device, p.reg, p.value);
				return -EPERM;
			}
			dev_info(b->misc.this_device, "PMIC write %u.%02x = %04x (learn)\n",
				 p.device, p.reg, p.value);
		}
		ret = rapuyama_pmic_update(p.device, p.reg, p.write ? 0xffff : 0, p.value, &old);
		if (ret)
			return ret;
		if (!p.write)
			p.value = old;
		return copy_to_user(up, &p, sizeof(p)) ? -EFAULT : 0;
	}
	case ISI_SIM_IRQ: {
		struct isi_sim_irq q;

		if (copy_from_user(&q, up, sizeof(q)))
			return -EFAULT;
		if (q.number < SIM_IRQ_FIRST || q.number >= SIM_IRQ_FIRST + SIM_NIRQ)
			return -EINVAL;
		sim_irq_set(b, q.number - SIM_IRQ_FIRST, q.enable);
		return 0;
	}
	case ISI_SIM_ADC: {
		struct isi_sim_adc a;
		u16 raw;

		if (copy_from_user(&a, up, sizeof(a)))
			return -EFAULT;
		if (a.channel >= 19)
			return -EINVAL;
		ret = rapuyama_pmic_adc(a.channel, &raw);
		if (ret)
			return ret;
		a.value = raw;
		return copy_to_user(up, &a, sizeof(a)) ? -EFAULT : 0;
	}
	}
	return -ENOTTY;
}

static ssize_t rx_guard_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	/* misc_register sets the misc device's drvdata to the struct miscdevice */
	struct sim_bridge *b = container_of((struct miscdevice *)dev_get_drvdata(dev), struct sim_bridge, misc);
	const struct sim_rxguard *g = &b->rx;
	unsigned long flags;
	u32 v[15];

	spin_lock_irqsave(&b->lock, flags);
	v[0] = b->guard_on; v[1] = g->drained; v[2] = g->max_n; v[3] = g->n; v[4] = g->emulated;
	v[5] = g->near_full; v[6] = g->queue_full; v[7] = g->flushed; v[8] = b->guard_running;
	v[9] = b->stalls.count; v[10] = b->stalls.max_us;
	v[11] = b->pets; v[12] = b->pets_forced; v[13] = b->pet_wait_max_ms; v[14] = b->starts_held;
	spin_unlock_irqrestore(&b->lock, flags);
	return sysfs_emit(buf, "on %u running %u kept %u max_queued %u queued_now %u raised %u near_full %u queue_full %u flushed %u stalls %u max_gap_us %u pets %u%s forced %u wait_max_ms %u starts_held %u\n",
			  v[0], v[8], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[9], v[10],
			  v[11], sim_set_hold ? "" : " (no hold hook)", v[12], v[13], v[14]);
}
static DEVICE_ATTR_RO(rx_guard);

static struct attribute *sim_attrs[] = {
	&dev_attr_rx_guard.attr,
	NULL
};
ATTRIBUTE_GROUPS(sim);

static void sim_stall_show(struct seq_file *m, const struct sim_stall *r)
{
	u64 at_us = div_u64(r->at, NSEC_PER_USEC), from_us = at_us - r->gap_us;
	u32 at_frac, from_frac;
	u64 at_s = div_u64_rem(at_us, USEC_PER_SEC, &at_frac), from_s = div_u64_rem(from_us, USEC_PER_SEC, &from_frac);
	unsigned int i;

	seq_printf(m, "%u.%03u ms at %llu.%06u (tick before %llu.%06u), FIFO %u%s, jiffies +%u, %s[%d] ",
		   r->gap_us / 1000, r->gap_us % 1000, at_s, at_frac, from_s, from_frac, r->level,
		   r->talking ? " talking" : "", r->jiffies, r->comm, r->pid);
	if (r->user)
		seq_printf(m, "user pc %08lx lr %08lx\n", r->pc, r->lr);
	else
		seq_printf(m, "kernel pc %pS lr %pS\n", (void *)r->pc, (void *)r->lr);
	for (i = 0; i < r->nr; i++)
		seq_printf(m, "    %pB\n", (void *)r->frames[i]);
}

static int sim_stalls_show(struct seq_file *m, void *unused)
{
	struct sim_bridge *b = m->private;
	struct sim_stalls *s;
	unsigned long flags;
	unsigned int i, n;
	u32 p[4];

	s = kmalloc(sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;
	spin_lock_irqsave(&b->lock, flags);
	*s = b->stalls;
	p[0] = b->pets; p[1] = b->pets_forced; p[2] = b->pet_wait_max_ms; p[3] = b->starts_held;
	spin_unlock_irqrestore(&b->lock, flags);
	if (sim_set_hold)
		seq_printf(m, "secure watchdog pets held %u (forced %u), longest wait for a quiet card %u ms, command starts held %u\n",
			   p[0], p[1], p[2], p[3]);
	else
		seq_puts(m, "secure watchdog pet hold: not in this kernel\n");
	seq_printf(m, "guard ticks %u, longest gap %u us; gaps <=1.5 ms %u, <=2.5 %u, <=3.5 %u, <=5 %u, <=10 %u, >10 %u\n",
		   s->ticks, s->max_us, s->hist[0], s->hist[1], s->hist[2], s->hist[3], s->hist[4], s->hist[5]);
	seq_printf(m, "stalls (>= %u us, the guard %s) %u\n", READ_ONCE(stall_us),
		   READ_ONCE(stall_watch) ? "always on" : "on while the card talks", s->count);
	if (s->count) {
		seq_puts(m, "longest: ");
		sim_stall_show(m, &s->longest);
	}
	n = min_t(u32, s->count, SIM_STALLS);
	for (i = 0; i < n; i++) {
		seq_printf(m, "#%u: ", s->count - n + i + 1);
		sim_stall_show(m, &s->rec[(s->count - n + i) % SIM_STALLS]);
	}
	kfree(s);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sim_stalls);

static const struct file_operations sim_fops = {
	.owner = THIS_MODULE,
	.open = sim_open,
	.release = sim_release,
	.read = sim_read,
	.poll = sim_poll,
	.unlocked_ioctl = sim_ioctl,
};

static int sim_probe(struct platform_device *pdev)
{
	struct sim_bridge *b;
	struct resource *res;
	unsigned int i;
	int ret;

	b = devm_kzalloc(&pdev->dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res || res->start != 0x20038300 || resource_size(res) != SIM_REGS)
		return -EINVAL;
	b->regs = devm_ioremap_resource(&pdev->dev, res);
	if (IS_ERR(b->regs))
		return PTR_ERR(b->regs);
	spin_lock_init(&b->lock);
	init_waitqueue_head(&b->wait);
	init_waitqueue_head(&b->hold_wait);
	hrtimer_init(&b->guard_timer, CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	b->guard_timer.function = sim_guard_tick;
	for (i = 0; i < SIM_NIRQ; i++) {
		b->irq[i] = platform_get_irq(pdev, i);
		if (b->irq[i] < 0)
			return b->irq[i];
		ret = devm_request_irq(&pdev->dev, b->irq[i], sim_irq, IRQF_NO_AUTOEN,
				       "rapuyama-sim", b);
		if (ret)
			return ret;
	}
	b->misc.minor = MISC_DYNAMIC_MINOR;
	b->misc.name = "rapuyama-sim";
	b->misc.fops = &sim_fops;
	b->misc.parent = &pdev->dev;
	b->misc.groups = sim_groups;
	ret = misc_register(&b->misc);
	if (ret)
		return ret;
	platform_set_drvdata(pdev, b);
	b->dbg = debugfs_create_file("rapuyama-sim-stalls", 0400, NULL, b, &sim_stalls_fops);
	/* the pet hold: a weak link, so the module still loads on a kernel without it */
	sim_one = b;
	sim_set_hold = symbol_get(rapuyama_swd_set_hold);
	if (sim_set_hold)
		sim_set_hold(sim_swd_hold);
	else
		dev_warn(&pdev->dev, "no secure watchdog pet hold in this kernel: a pet can overflow the SIM RX FIFO\n");
#if IS_ENABLED(CONFIG_ARM_CPU_SUSPEND)
	sim_idle_set = symbol_get(rapuyama_idle_set_check);
	if (sim_idle_set)
		sim_idle_set(RY_IDLE_SIM, sim_idle_busy);
#endif
	dev_info(&pdev->dev, "SIM bridge: regs %pa, irqs %d..%d, /dev/rapuyama-sim\n",
		 &res->start, b->irq[0], b->irq[SIM_NIRQ - 1]);
	return 0;
}

static void sim_remove(struct platform_device *pdev)
{
	struct sim_bridge *b = platform_get_drvdata(pdev);

	if (sim_set_hold) {
		sim_set_hold(NULL);	/* returns once no pet is using the hook */
		symbol_put(rapuyama_swd_set_hold);
		sim_set_hold = NULL;
	}
#if IS_ENABLED(CONFIG_ARM_CPU_SUSPEND)
	if (sim_idle_set) {
		sim_idle_set(RY_IDLE_SIM, NULL);	/* one cpu: no idle check runs meanwhile */
		symbol_put(rapuyama_idle_set_check);
		sim_idle_set = NULL;
	}
#endif
	sim_one = NULL;
	debugfs_remove(b->dbg);
	misc_deregister(&b->misc);
	hrtimer_cancel(&b->guard_timer);
}

static const struct of_device_id sim_of_match[] = {
	{ .compatible = "nokia,e5-sim-bridge" },
	{ }
};
MODULE_DEVICE_TABLE(of, sim_of_match);

static struct platform_driver sim_driver = {
	.probe = sim_probe,
	.remove = sim_remove,
	.driver = { .name = "rapuyama-sim", .of_match_table = sim_of_match },
};
module_platform_driver(sim_driver);
MODULE_DESCRIPTION("Nokia E5 SIM bridge for the userspace ISASW runtime");
MODULE_LICENSE("GPL");
