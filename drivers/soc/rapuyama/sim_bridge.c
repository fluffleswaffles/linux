// SPDX-License-Identifier: GPL-2.0-only
/*
 * The E6 SIM controller and its six irqs, handed to the isasw runtime
 * (linux/isi-runtime/sim_runtime.c) as /dev/rapuyama-sim. Written from the
 * runtime's side of the interface; replaces the 22.11 binary module.
 */
#include <linux/bitops.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/irq.h>
#include <linux/irqdomain.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/poll.h>
#include <linux/rapuyama_sim.h>
#include <linux/soc/rapuyama-pmic.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define SIM_BASE	0x20038300
#define SIM_SIZE	0x30
#define SIM_IRQ_FIRST	0xb1
#define SIM_IRQS	6

/* gazoo irq pending (1) and mask (3): only the SIM lines belong to the modem */
#define GAZOO_DEV	2
#define GAZOO_SIM_BITS	0x3800

struct sim_bridge {
	struct mutex lock;		/* open state, irq toggles */
	spinlock_t pending_lock;
	wait_queue_head_t wait;
	void __iomem *regs;
	int irq[SIM_IRQS];
	unsigned long enabled;		/* lines enabled in the irq core */
	u32 pending;
	bool opened;
	u16 saved_mask;
};

static struct sim_bridge bridge = {
	.lock = __MUTEX_INITIALIZER(bridge.lock),
	.pending_lock = __SPIN_LOCK_UNLOCKED(bridge.pending_lock),
	.wait = __WAIT_QUEUE_HEAD_INITIALIZER(bridge.wait),
};

/* level lines: masked until the runtime has run the firmware's handler */
static irqreturn_t sim_interrupt(int irq, void *data)
{
	struct sim_bridge *b = data;
	unsigned long flags;
	int i;

	for (i = 0; i < SIM_IRQS; i++)
		if (b->irq[i] == irq)
			break;
	if (i == SIM_IRQS)
		return IRQ_NONE;
	disable_irq_nosync(irq);
	clear_bit(i, &b->enabled);
	spin_lock_irqsave(&b->pending_lock, flags);
	b->pending |= BIT(i);
	spin_unlock_irqrestore(&b->pending_lock, flags);
	wake_up_interruptible(&b->wait);
	return IRQ_HANDLED;
}

static void sim_irqs_free(struct sim_bridge *b)
{
	int i;

	for (i = 0; i < SIM_IRQS; i++) {
		if (b->irq[i] <= 0)
			continue;
		free_irq(b->irq[i], b);
		irq_dispose_mapping(b->irq[i]);
		b->irq[i] = 0;
	}
	b->enabled = 0;
}

static int sim_irqs_request(struct sim_bridge *b)
{
	struct irq_fwspec spec = { .param_count = 1 };
	struct device_node *np;
	int i, ret;

	np = of_find_compatible_node(NULL, NULL, "nokia,rapuyama-intc");
	if (!np)
		return -ENODEV;
	spec.fwnode = of_fwnode_handle(np);
	for (i = 0; i < SIM_IRQS; i++) {
		spec.param[0] = SIM_IRQ_FIRST + i;
		ret = irq_create_fwspec_mapping(&spec);
		if (!ret) {
			ret = -ENXIO;
			goto fail;
		}
		b->irq[i] = ret;
		ret = request_irq(b->irq[i], sim_interrupt, IRQF_NO_AUTOEN,
				  "rapuyama-sim", b);
		if (ret) {
			irq_dispose_mapping(b->irq[i]);
			b->irq[i] = 0;
			goto fail;
		}
	}
	of_node_put(np);
	return 0;
fail:
	of_node_put(np);
	sim_irqs_free(b);
	return ret;
}

static int sim_open(struct inode *inode, struct file *file)
{
	struct sim_bridge *b = &bridge;
	int ret;

	mutex_lock(&b->lock);
	if (b->opened) {
		ret = -EBUSY;
		goto out;
	}
	ret = rapuyama_pmic_reg(GAZOO_DEV, 3, &b->saved_mask, false);
	if (ret)
		goto out;
	if (!request_mem_region(SIM_BASE, SIM_SIZE, "rapuyama-sim")) {
		ret = -EBUSY;
		goto out;
	}
	b->regs = ioremap(SIM_BASE, SIM_SIZE);
	if (!b->regs) {
		ret = -ENOMEM;
		goto release;
	}
	b->pending = 0;
	ret = sim_irqs_request(b);
	if (ret)
		goto unmap;
	b->opened = true;
	mutex_unlock(&b->lock);
	return 0;
unmap:
	iounmap(b->regs);
	b->regs = NULL;
release:
	release_mem_region(SIM_BASE, SIM_SIZE);
out:
	mutex_unlock(&b->lock);
	return ret;
}

static int sim_release(struct inode *inode, struct file *file)
{
	struct sim_bridge *b = &bridge;
	u16 mask;

	mutex_lock(&b->lock);
	sim_irqs_free(b);
	if (!rapuyama_pmic_reg(GAZOO_DEV, 3, &mask, false)) {
		mask = (mask & ~GAZOO_SIM_BITS) | (b->saved_mask & GAZOO_SIM_BITS);
		if (rapuyama_pmic_reg(GAZOO_DEV, 3, &mask, true))
			pr_err("sim-bridge: PMIC restore failed\n");
	}
	iounmap(b->regs);
	b->regs = NULL;
	release_mem_region(SIM_BASE, SIM_SIZE);
	b->opened = false;
	mutex_unlock(&b->lock);
	return 0;
}

static ssize_t sim_read(struct file *file, char __user *buf, size_t count,
			loff_t *ppos)
{
	struct sim_bridge *b = &bridge;
	unsigned long flags;
	u32 pending;
	int ret;

	if (count < sizeof(pending))
		return -EINVAL;
	for (;;) {
		spin_lock_irqsave(&b->pending_lock, flags);
		pending = b->pending;
		b->pending = 0;
		spin_unlock_irqrestore(&b->pending_lock, flags);
		if (pending)
			break;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(b->wait, READ_ONCE(b->pending));
		if (ret)
			return ret;
	}
	if (copy_to_user(buf, &pending, sizeof(pending)))
		return -EFAULT;
	return sizeof(pending);
}

static __poll_t sim_poll(struct file *file, poll_table *wait)
{
	struct sim_bridge *b = &bridge;

	poll_wait(file, &b->wait, wait);
	return READ_ONCE(b->pending) ? EPOLLIN | EPOLLRDNORM : 0;
}

static int sim_reg(struct sim_bridge *b, struct isi_sim_reg *r)
{
	void __iomem *a;

	if (r->offset >= SIM_SIZE || r->offset % r->size)
		return -EINVAL;
	a = b->regs + r->offset;
	switch (r->size) {
	case 1:
		if (r->write)
			writeb(r->value, a);
		else
			r->value = readb(a);
		return 0;
	case 2:
		if (r->write)
			writew(r->value, a);
		else
			r->value = readw(a);
		return 0;
	case 4:
		if (r->write)
			writel(r->value, a);
		else
			r->value = readl(a);
		return 0;
	}
	return -EINVAL;
}

/* the runtime keeps refused registers to itself, and narrows gazoo writes to the SIM bits */
static int sim_pmic(struct isi_sim_pmic *p)
{
	u16 v = p->value;
	int ret;

	if (p->device == 1) {
		if (p->reg != 0x1c && p->reg != 0x1d && p->reg != 0x1e)
			return -EPERM;
	} else if (p->device == GAZOO_DEV) {
		if (p->reg != 1 && p->reg != 3)
			return -EPERM;
		if (p->write && p->reg == 1 && (v & ~GAZOO_SIM_BITS))
			return -EPERM;
		if (p->write && p->reg == 3) {
			u16 cur;

			ret = rapuyama_pmic_reg(GAZOO_DEV, 3, &cur, false);
			if (ret)
				return ret;
			if ((v ^ cur) & ~GAZOO_SIM_BITS)
				return -EPERM;
		}
	} else {
		return -EINVAL;
	}
	if (p->value > 0xffff)
		return -EINVAL;
	ret = rapuyama_pmic_reg(p->device, p->reg, &v, p->write);
	if (!ret && !p->write)
		p->value = v;
	return ret;
}

static int sim_irq(struct sim_bridge *b, struct isi_sim_irq *q)
{
	unsigned int i = q->number - SIM_IRQ_FIRST;

	if (q->number < SIM_IRQ_FIRST || i >= SIM_IRQS)
		return -EINVAL;
	mutex_lock(&b->lock);
	if (q->enable && !test_and_set_bit(i, &b->enabled))
		enable_irq(b->irq[i]);
	else if (!q->enable && test_and_clear_bit(i, &b->enabled))
		disable_irq(b->irq[i]);
	mutex_unlock(&b->lock);
	return 0;
}

static long sim_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct sim_bridge *b = &bridge;
	void __user *up = (void __user *)arg;
	union {
		struct isi_sim_reg reg;
		struct isi_sim_pmic pmic;
		struct isi_sim_irq irq;
		struct isi_sim_adc adc;
	} u;
	u16 raw;
	int ret;

	if (_IOC_SIZE(cmd) > sizeof(u))
		return -ENOTTY;
	if (copy_from_user(&u, up, _IOC_SIZE(cmd)))
		return -EFAULT;
	switch (cmd) {
	case ISI_SIM_REG:
		ret = sim_reg(b, &u.reg);
		break;
	case ISI_SIM_PMIC:
		ret = sim_pmic(&u.pmic);
		break;
	case ISI_SIM_IRQ:
		return sim_irq(b, &u.irq);
	case ISI_SIM_ADC:
		ret = rapuyama_pmic_adc(u.adc.channel, &raw);
		u.adc.value = raw;
		break;
	default:
		return -ENOTTY;
	}
	if (ret)
		return ret;
	if (_IOC_DIR(cmd) & _IOC_READ && copy_to_user(up, &u, _IOC_SIZE(cmd)))
		return -EFAULT;
	return 0;
}

static const struct file_operations sim_fops = {
	.owner = THIS_MODULE,
	.open = sim_open,
	.release = sim_release,
	.read = sim_read,
	.poll = sim_poll,
	.unlocked_ioctl = sim_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice sim_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "rapuyama-sim",
	.fops = &sim_fops,
	.mode = 0600,
};

static int __init sim_bridge_init(void)
{
	if (!of_machine_is_compatible("nokia,e6"))
		return -ENODEV;
	return misc_register(&sim_misc);
}
module_init(sim_bridge_init);

static void __exit sim_bridge_exit(void)
{
	misc_deregister(&sim_misc);
}
module_exit(sim_bridge_exit);

MODULE_DESCRIPTION("Exclusive E6 SIM register and IRQ bridge for the isolated firmware");
MODULE_LICENSE("GPL");
