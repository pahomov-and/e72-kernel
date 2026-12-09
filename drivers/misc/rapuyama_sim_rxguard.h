/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Nokia E5/E72 (RapuYama) SIM bridge: RX FIFO guard.
 *
 * The SIM controller's receive FIFO holds 32 bytes, and the card (at the speed Symbian
 * negotiated) sends 10-14 bytes per ms. The firmware reads it from userspace (e72rt) through
 * this bridge, and when the runtime is late by 2-3 ms in the middle of a long reply (a long
 * firmware iteration, a late poll wake-up) the FIFO overflows: the producer passes the
 * consumer, bytes are lost and the firmware's SIM link hangs until reboot (e72-linux
 * docs/mobile.md, recordings 007 and 014).
 *
 * The guard runs in the kernel while the card talks: when the hardware FIFO holds
 * SIM_RX_DRAIN_AT bytes or more it moves the oldest ones into a kernel queue, down to
 * SIM_RX_KEEP. The userspace view then behaves like a bigger FIFO:
 *   - a read of the data register 0x24 takes the queued bytes first (they are older),
 *     then the hardware;
 *   - a read of the pointer register 0x28 (consumer << 8 | producer, 5 bits each) shows
 *     the consumer moved back by the queued count (capped at 31 bytes in total);
 *   - the RX threshold interrupt (line 0xb4, fires while the level is above register
 *     0x14) is raised by the bridge from the total level, since the hardware sees fewer.
 * With the queue empty every access goes to the hardware as before.
 *
 * This file is the part without kernel services, shared with a host test.
 */
#ifndef RAPUYAMA_SIM_RXGUARD_H
#define RAPUYAMA_SIM_RXGUARD_H

#define SIM_REG_CTRL		0x10	/* written 0x38 (self-clearing) at the start of every card transaction and
					 * 0x04 after the command bytes, never anything else (recordings); the
					 * queue is dropped on exactly these (empty then in every recording;
					 * "flushed" counts) */
#define SIM_REG_THRESHOLD	0x14	/* RX interrupt while the FIFO level is above this */
#define SIM_REG_TX		0x20
#define SIM_REG_RX		0x24
#define SIM_REG_PTR		0x28	/* consumer << 8 | producer */
#define SIM_CTRL_START		0x38
#define SIM_CTRL_RX		0x04
#define SIM_FIFO_DEPTH		32
/* The tick is one jiffy (1 ms at HZ=1000) and may come late; at 14 bytes/ms the FIFO must hold
 * DRAIN_AT - 1 + 14 * (tick + lateness) bytes: with 5 that is 1.8 ms per tick (host test).
 * Short replies (status words, up to 5 bytes) never touch the queue. */
#define SIM_RX_DRAIN_AT		6
#define SIM_RX_KEEP		2	/* left in the hardware: its status still shows data */
#define SIM_RXQ_SIZE		1024	/* more than any reply (256 data bytes + procedure and status bytes) */

struct sim_rxguard {
	u8 q[SIM_RXQ_SIZE];
	unsigned int head, n;		/* the oldest queued byte is q[head] */
	unsigned int threshold;		/* last value written to 0x14; SIM_FIFO_DEPTH until the first write */
	u32 last_ptr;			/* last 0x28 value the guard saw (activity detection) */
	/* statistics */
	u32 drained;			/* bytes moved into the queue */
	u32 max_n;			/* most bytes queued at once */
	u32 near_full;			/* guard ticks that found the hardware FIFO with 30 or more bytes */
	u32 queue_full;			/* ticks that left bytes in the hardware because the queue was full */
	u32 emulated;			/* RX interrupts raised from the total level */
	u32 flushed;			/* queued bytes dropped by a new transaction */
};

static inline unsigned int sim_rx_level(u32 ptr)
{
	return ((ptr & 31) - ((ptr >> 8) & 31)) & 31;
}

static inline void sim_rxguard_reset(struct sim_rxguard *g)
{
	g->flushed += g->n;
	g->head = 0;
	g->n = 0;
}

/* The guard tick: drain the hardware FIFO into the queue when it is filling up.
 * Returns true when the pointers moved since the last look (the card is sending). */
static inline bool sim_rxguard_drain(struct sim_rxguard *g, void __iomem *regs)
{
	u32 ptr = readw(regs + SIM_REG_PTR);
	unsigned int level = sim_rx_level(ptr);
	bool moved = ptr != g->last_ptr;

	if (level >= SIM_FIFO_DEPTH - 2)
		g->near_full++;
	if (level >= SIM_RX_DRAIN_AT) {
		for (; level > SIM_RX_KEEP; level--) {
			if (g->n == SIM_RXQ_SIZE) {
				g->queue_full++;
				break;
			}
			g->q[(g->head + g->n) % SIM_RXQ_SIZE] = readb(regs + SIM_REG_RX);
			g->n++;
			g->drained++;
		}
		if (g->n > g->max_n)
			g->max_n = g->n;
		ptr = readw(regs + SIM_REG_PTR);
	}
	g->last_ptr = ptr;
	return moved;
}

/* a userspace read of 0x24: true and *byte when it comes from the queue */
static inline bool sim_rxguard_pop(struct sim_rxguard *g, u8 *byte)
{
	if (!g->n)
		return false;
	*byte = g->q[g->head];
	g->head = (g->head + 1) % SIM_RXQ_SIZE;
	g->n--;
	return true;
}

/* a userspace read of 0x28: the hardware value with the queued bytes added to the level.
 * The total is capped at 31 like the hardware's own (5-bit pointers); then a read from the queue
 * does not move the consumer shown. More than 31 unread bytes would have been an overflow. */
static inline u32 sim_rxguard_ptr_view(const struct sim_rxguard *g, u32 hw)
{
	unsigned int producer = hw & 31, total;

	if (!g->n)
		return hw;
	total = sim_rx_level(hw) + g->n;
	if (total > SIM_FIFO_DEPTH - 1)
		total = SIM_FIFO_DEPTH - 1;
	return (hw & ~0x1f1fu) | producer | (((producer - total) & 31) << 8);
}

/* should the RX threshold interrupt be raised by the bridge (queue not empty, total above 0x14)? */
static inline bool sim_rxguard_rx_ready(const struct sim_rxguard *g, void __iomem *regs)
{
	return g->n && g->threshold < SIM_FIFO_DEPTH &&
	       sim_rx_level(readw(regs + SIM_REG_PTR)) + g->n > g->threshold;
}

#endif
