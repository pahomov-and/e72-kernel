// SPDX-License-Identifier: GPL-2.0
/*
 * rapuyama hs i2c, from isasw hal_i2c_hsi2c.c and hal_i2c_rapu.c
 *
 * The master side is line IO (SYSTEST test mode) driven by i2c-algo-bit: the
 * native FIFO master stalls on this revision (0x3a).
 *
 * A port with "nokia,slave" also receives as a slave, as isasw does for the
 * GPS5350 on port 2: the chip is a second master and writes its AI2 packets
 * to the host's own address 0 (OA0 0x1f8, 10-bit, CON 0x8080). The controller
 * sits in functional mode between our transfers; the bytes it takes are
 * polled while /dev/i2c<bus>-slave is open and read from there as a stream.
 * On rev 0x3a a written 0 does not leave the test mode the line IO needs, only
 * the soft reset does, so such a port is reset after each master transfer.
 */
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/i2c.h>
#include <linux/i2c-algo-bit.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kfifo.h>
#include <linux/kthread.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/poll.h>
#include <linux/soc/rapuyama-idle.h>
#include <linux/wait.h>

#define HS_STAT 0x08
#define HS_SYSS 0x10
#define HS_BUF 0x14
#define HS_DATA 0x1c
#define HS_CON 0x24
#define HS_SYSTEST 0x3c
#define HS_BUFSTAT 0x40
#define HS_EN (BIT(15) | BIT(7)) /* isasw uses 0x8080, not omap's 0x8000 */
#define HS_EVENTS 0x603f
#define HS_IO_MODE (BIT(15) | GENMASK(13, 12))
#define HS_SCL_IN BIT(3)
#define HS_SCL_OUT BIT(2)
#define HS_SDA_IN BIT(1)
#define HS_SDA_OUT BIT(0)
/* STAT bits the slave side looks at; writing 1 clears them */
#define HS_ST_RRDY BIT(3)
#define HS_ST_ROVR BIT(11)
#define HS_ST_RDR BIT(13)
#define HS_ST_SLAVE (GENMASK(9, 0) | BIT(11) | BIT(13))
#define HS_RX_FIFO 4096

struct ry_hs {
	void __iomem *base;
	struct device *dev;
	struct i2c_adapter adap;
	struct i2c_algo_bit_data bit;
	u32 lines;
	/* slave receive (nokia,slave) */
	bool slave;
	struct miscdevice misc;
	char misc_name[20];
	DECLARE_KFIFO(rx, u8, HS_RX_FIFO);
	wait_queue_head_t rxq;
	struct mutex open_lock;	/* users, poller */
	int users;
	struct task_struct *poller;
	unsigned long rx_dropped, rx_overruns;
};

static int ry_hs_reset(struct ry_hs *hs);

/* adapter locking serializes the output shadow and all line accesses */
static void ry_hs_setsda(void *data, int value)
{
	struct ry_hs *hs = data;

	hs->lines = (hs->lines & ~HS_SDA_OUT) | (value ? HS_SDA_OUT : 0);
	writel(hs->lines, hs->base + HS_SYSTEST);
}

static void ry_hs_setscl(void *data, int value)
{
	struct ry_hs *hs = data;

	hs->lines = (hs->lines & ~HS_SCL_OUT) | (value ? HS_SCL_OUT : 0);
	writel(hs->lines, hs->base + HS_SYSTEST);
}

static int ry_hs_getsda(void *data)
{
	struct ry_hs *hs = data;

	return !!(readl(hs->base + HS_SYSTEST) & HS_SDA_IN);
}

static int ry_hs_getscl(void *data)
{
	struct ry_hs *hs = data;

	return !!(readl(hs->base + HS_SYSTEST) & HS_SCL_IN);
}

static int ry_hs_pre_xfer(struct i2c_adapter *adap)
{
	struct ry_hs *hs = i2c_get_adapdata(adap);

	/* mode 3 uses open-drain outputs; ones release the lines */
	hs->lines = HS_IO_MODE | HS_SCL_OUT | HS_SDA_OUT;
	writel(hs->lines, hs->base + HS_SYSTEST);
	udelay(5);
	if (!ry_hs_getscl(hs) || !ry_hs_getsda(hs)) {
		writel(0, hs->base + HS_SYSTEST);
		/*
		 * no post_xfer follows: a receiving port leaves the test mode
		 * here (busy is also the other master writing to us)
		 */
		if (hs->slave)
			ry_hs_reset(hs);
		return -EBUSY;
	}
	return 0;
}

static void ry_hs_post_xfer(struct i2c_adapter *adap)
{
	struct ry_hs *hs = i2c_get_adapdata(adap);

	/* the bit algorithm has sent stop and released both outputs */
	writel(0, hs->base + HS_SYSTEST);
	/* a receiving port must leave the test mode for real: soft reset */
	if (hs->slave && ry_hs_reset(hs))
		dev_warn_ratelimited(hs->dev, "slave mode: controller reset timed out\n");
}

/* initialize the controller without starting its native master */
static int ry_hs_reset(struct ry_hs *hs)
{
	u32 st;
	int ret;

	writel(0, hs->base + HS_CON);
	writel(0, hs->base + 0x30);
	writel(0xe9, hs->base + 0x34);
	writel(0xeb, hs->base + 0x38);
	writel(2, hs->base + 0x20);
	udelay(1000);
	writel(HS_EN, hs->base + HS_CON);
	ret = readl_poll_timeout(hs->base + HS_SYSS, st, st & 1, 10, 10000);
	if (ret)
		return ret;
	writel(0, hs->base + HS_CON);
	writel(0x1f8, hs->base + 0x28);
	/* line IO needs no controller interrupts */
	writel(0, hs->base + 0x04);
	/* reset already emptied both FIFOs; request one byte per event */
	writel(0, hs->base + HS_BUF);
	writel(HS_EVENTS, hs->base + HS_STAT);
	/* retain both clocks while the controller is active */
	writel(0x308, hs->base + 0x20);
	writel(HS_EN, hs->base + HS_CON);
	udelay(1);
	return 0;
}

/*
 * Per port setup, isasw hal_i2c_hsi2c.c FUN_c63efc18(port) (E72 091.003;
 * E6 FUN_c62ee62c): a CGC mux field, two gate bits (set registers, the same
 * gates as the port's clock resource), a pad bit (clear register) and, for
 * port 2, the pin mux of its SDA/SCL pads (clear, then set). Port 3 is the
 * charger bus (0x20032500), port 2 the GPS5350 (0x20032300, I2C1 on the
 * schematic).
 */
struct ry_hs_port {
	u32 port;
	u32 cgc34_mask, cgc34_val;	/* cgc + 0x34, read-modify-write */
	u32 cgc_d4, cgc_b4;		/* cgc + 0xd4 / 0xb4: set bits */
	u32 pads38;			/* pads + 0x38: clear bit */
	u32 mux_clr, mux_set;		/* pin mux + 0x8 / + 0x4 */
};

static const struct ry_hs_port ry_hs_ports[] = {
	{ .port = 2, .cgc34_mask = 0xe000, .cgc34_val = 0x6000, .cgc_d4 = 0x80,
	  .cgc_b4 = 0x20, .pads38 = 0x400, .mux_clr = 0x07700000,
	  .mux_set = 0x01100000 },
	{ .port = 3, .cgc34_mask = 0x1c00, .cgc34_val = 0x0c00, .cgc_d4 = 0x01,
	  .cgc_b4 = 0x40, .pads38 = 0x800 },
};

#ifdef CONFIG_ARCH_RAPUYAMA
int rapuyama_safe_readl(const void __iomem *addr, u32 *val);
#else
static int rapuyama_safe_readl(const void __iomem *addr, u32 *val)
{
	*val = readl(addr);
	return 0;
}
#endif

/*
 * Slave receive: no controller interrupt is wired to the application side,
 * so poll while somebody listens. The FIFO holds 64 bytes, about 6 ms of a
 * 100 kHz master; the adapter lock keeps the poll out of our own transfers.
 */
static void ry_hs_slave_poll(struct ry_hs *hs)
{
	bool got = false;
	u32 st, n;

	i2c_lock_bus(&hs->adap, I2C_LOCK_ROOT_ADAPTER);
	st = readl(hs->base + HS_STAT);
	if (st & (HS_ST_RRDY | HS_ST_RDR)) {
		n = (readl(hs->base + HS_BUFSTAT) >> 8) & 0x3f;
		if (!n)
			n = 1;
		while (n--) {
			u8 c = readl(hs->base + HS_DATA);

			if (!kfifo_put(&hs->rx, c))
				hs->rx_dropped++;
		}
		got = true;
	}
	if (st & HS_ST_ROVR)
		hs->rx_overruns++;
	if (st & HS_ST_SLAVE)
		writel(st & HS_ST_SLAVE, hs->base + HS_STAT);
	i2c_unlock_bus(&hs->adap, I2C_LOCK_ROOT_ADAPTER);
	if (got)
		wake_up_interruptible(&hs->rxq);
}

static int ry_hs_slave_thread(void *data)
{
	struct ry_hs *hs = data;

	while (!kthread_should_stop()) {
		ry_hs_slave_poll(hs);
		usleep_range(500, 1000);
	}
	return 0;
}

static int ry_hs_slave_open(struct inode *inode, struct file *f)
{
	struct ry_hs *hs = container_of(f->private_data, struct ry_hs, misc);
	int ret = 0;

	mutex_lock(&hs->open_lock);
	if (!hs->users) {
		struct task_struct *t;

		kfifo_reset(&hs->rx);
		t = kthread_run(ry_hs_slave_thread, hs, "%s", hs->misc_name);
		if (IS_ERR(t)) {
			ret = PTR_ERR(t);
		} else {
			hs->poller = t;
			/* the deep idle would gate the port's clock under the other master */
			rapuyama_idle_busy(RY_IDLE_I2C_SLAVE, true);
		}
	}
	if (!ret)
		hs->users++;
	mutex_unlock(&hs->open_lock);
	return ret;
}

static int ry_hs_slave_release(struct inode *inode, struct file *f)
{
	struct ry_hs *hs = container_of(f->private_data, struct ry_hs, misc);

	mutex_lock(&hs->open_lock);
	if (!--hs->users) {
		kthread_stop(hs->poller);
		hs->poller = NULL;
		rapuyama_idle_busy(RY_IDLE_I2C_SLAVE, false);
		if (hs->rx_dropped || hs->rx_overruns)
			dev_info(hs->dev, "slave: %lu bytes dropped, %lu FIFO overruns\n",
				 hs->rx_dropped, hs->rx_overruns);
		hs->rx_dropped = hs->rx_overruns = 0;
	}
	mutex_unlock(&hs->open_lock);
	return 0;
}

/* the received bytes as a stream (AI2 frames itself); one reader at a time */
static ssize_t ry_hs_slave_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	struct ry_hs *hs = container_of(f->private_data, struct ry_hs, misc);
	unsigned int copied;
	int ret;

	if (kfifo_is_empty(&hs->rx)) {
		if (f->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(hs->rxq, !kfifo_is_empty(&hs->rx));
		if (ret)
			return ret;
	}
	ret = kfifo_to_user(&hs->rx, buf, count, &copied);
	return ret ? ret : copied;
}

static __poll_t ry_hs_slave_poll_fop(struct file *f, poll_table *wait)
{
	struct ry_hs *hs = container_of(f->private_data, struct ry_hs, misc);

	poll_wait(f, &hs->rxq, wait);
	return kfifo_is_empty(&hs->rx) ? 0 : EPOLLIN | EPOLLRDNORM;
}

static const struct file_operations ry_hs_slave_fops = {
	.owner = THIS_MODULE,
	.open = ry_hs_slave_open,
	.release = ry_hs_slave_release,
	.read = ry_hs_slave_read,
	.poll = ry_hs_slave_poll_fop,
	.llseek = noop_llseek,
};

static void ry_hs_slave_unregister(void *data)
{
	misc_deregister(data);
}

static int ry_hs_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct ry_hs_port *p = NULL;
	struct resource *res;
	struct clk *clk;
	struct ry_hs *hs;
	void __iomem *cgc, *pads, *pll, *mux = NULL;
	unsigned long flags;
	u32 st, port = 3;
	int ret;

	/* nokia,hs-port: the isasw port number, 3 when absent (older dtbs) */
	of_property_read_u32(dev->of_node, "nokia,hs-port", &port);
	for (unsigned int i = 0; i < ARRAY_SIZE(ry_hs_ports); i++)
		if (ry_hs_ports[i].port == port)
			p = &ry_hs_ports[i];
	if (!p)
		return dev_err_probe(dev, -EINVAL, "unknown hs i2c port %u\n", port);

	hs = devm_kzalloc(dev, sizeof(*hs), GFP_KERNEL);
	if (!hs)
		return -ENOMEM;
	hs->dev = dev;
	hs->slave = of_property_read_bool(dev->of_node, "nokia,slave");
	INIT_KFIFO(hs->rx);
	init_waitqueue_head(&hs->rxq);
	mutex_init(&hs->open_lock);
	hs->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(hs->base))
		return PTR_ERR(hs->base);
	/* the mux and gate registers are shared with other cgc clients */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	if (!res)
		return -EINVAL;
	cgc = devm_ioremap(dev, res->start, resource_size(res));
	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	if (!res)
		return -EINVAL;
	pads = devm_ioremap(dev, res->start, resource_size(res));
	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	if (!res)
		return -EINVAL;
	pll = devm_ioremap(dev, res->start, resource_size(res));
	if (!cgc || !pads || !pll)
		return -ENOMEM;
	if (p->mux_clr || p->mux_set) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, 4);
		if (!res)
			return dev_err_probe(dev, -EINVAL, "port %u needs its pin mux\n", port);
		mux = devm_ioremap(dev, res->start, resource_size(res));
		if (!mux)
			return -ENOMEM;
	}
	/* FUN_c62ee62c(port) followed by the full FUN_c62ee6c2(port) power path */
	local_irq_save(flags);
	st = readl(cgc + 0x34) & ~p->cgc34_mask;
	writel(st, cgc + 0x34);
	writel(st | p->cgc34_val, cgc + 0x34);
	writel(p->cgc_d4, cgc + 0xd4);
	writel(p->cgc_b4, cgc + 0xb4);
	if (mux) {
		writel(p->mux_clr, mux + 0x8);
		writel(p->mux_set, mux + 0x4);
	}
	writel(p->pads38, pads + 0x38);
	local_irq_restore(flags);
	/* retain the shared ACCPLL configuration; only clear power-down */
	writel(0x8000, cgc + 0x88);
	ret = readl_poll_timeout(pll, st, st & BIT(4), 10, 10000);
	if (ret)
		return dev_err_probe(dev, ret, "ACCPLL did not lock\n");
	clk = devm_clk_get_enabled(dev, "ick");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "no interface clock\n");
	udelay(10);
	dev_info(dev, "hs i2c port %u: clocks and pads ready\n", port);
	ret = rapuyama_safe_readl(hs->base + HS_STAT, &st);
	if (ret)
		return dev_err_probe(dev, ret, "controller is not accessible\n");
	ret = ry_hs_reset(hs);
	if (ret)
		return dev_err_probe(dev, ret, "controller reset timed out\n");
	/* the native FIFO stalls on rev 3a; line IO was verified on the phone */
	hs->bit.data = hs;
	hs->bit.setsda = ry_hs_setsda;
	hs->bit.setscl = ry_hs_setscl;
	hs->bit.getsda = ry_hs_getsda;
	hs->bit.getscl = ry_hs_getscl;
	hs->bit.pre_xfer = ry_hs_pre_xfer;
	hs->bit.post_xfer = ry_hs_post_xfer;
	hs->bit.udelay = 5;
	hs->bit.timeout = msecs_to_jiffies(50);
	hs->bit.can_do_atomic = true;
	hs->adap.owner = THIS_MODULE;
	hs->adap.algo = &i2c_bit_algo;
	hs->adap.algo_data = &hs->bit;
	hs->adap.dev.parent = dev;
	hs->adap.dev.of_node = dev->of_node;
	hs->adap.retries = 2;
	snprintf(hs->adap.name, sizeof(hs->adap.name), "RapuYama HS I2C port %u", port);
	i2c_set_adapdata(&hs->adap, hs);
	ret = devm_i2c_add_adapter(dev, &hs->adap);
	if (ret)
		return ret;
	dev_info(dev, "bus %d, SYSTEST line IO, 5 us half-cycle\n", hs->adap.nr);
	if (!hs->slave)
		return 0;
	/* ry_hs_reset left it a functional slave on OA0 */
	snprintf(hs->misc_name, sizeof(hs->misc_name), "i2c%d-slave", hs->adap.nr);
	hs->misc.minor = MISC_DYNAMIC_MINOR;
	hs->misc.name = hs->misc_name;
	hs->misc.fops = &ry_hs_slave_fops;
	hs->misc.parent = dev;
	ret = misc_register(&hs->misc);
	if (ret)
		return dev_err_probe(dev, ret, "no slave device\n");
	ret = devm_add_action_or_reset(dev, ry_hs_slave_unregister, &hs->misc);
	if (ret)
		return ret;
	dev_info(dev, "slave on own address 0x%03x (10-bit): /dev/%s\n",
		 readl(hs->base + 0x28) & 0x3ff, hs->misc_name);
	return 0;
}

static const struct of_device_id ry_hs_match[] = {
	{ .compatible = "nokia,rapuyama-hs-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, ry_hs_match);

static struct platform_driver ry_hs_driver = {
	.probe = ry_hs_probe,
	.driver = {
		.name = "rapuyama-hs-i2c",
		.of_match_table = ry_hs_match,
	},
};
module_platform_driver(ry_hs_driver);
MODULE_DESCRIPTION("Nokia RapuYama HS I2C");
MODULE_LICENSE("GPL");