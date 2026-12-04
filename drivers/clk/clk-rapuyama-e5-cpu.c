// SPDX-License-Identifier: GPL-2.0
/*
 * Nokia E5-00 (RapuYama): CPU clock to full speed at boot
 *
 * Linux keeps the CPU clock Symbian's DVFS (power_resources) had chosen when
 * the loader ran: 597 MHz, 450 MHz or 192 MHz (issue #5: some boots ran three
 * times slower). This runs from of_clk_init(), before calibrate_delay(), and
 * moves the CPU to 597 MHz with Symbian's own switch sequence (E5 RM-632
 * 101.003 ROM, power_resources 0x800acfc4 mode 0 + 0x800acec0), tried on the
 * phone from user space first:
 *
 * - PLL0 word 0x20032604 = (M << 5) | N, f = 38.4 MHz * M / (N + 1):
 *   0x1188 = 597.3 MHz, 0x0a46 = 449.8 MHz; control word at +8
 * - 0x20033090 bit 0x10 (set +4 / clear +8): CPU on the 192 MHz source
 *   (PLL3, 38.4 * 15 / 3) instead of PLL0
 * - 0x20033100 bit 0x80 (set +4 / clear +8): PLL0 powered down
 * - 0x200331f0 bit 3: PLL0 locked
 * - 0x200330a0 bit 0 (set +4 / clear +8): held while switching
 *
 * 597 MHz: nothing is written. 450 MHz: the CPU is first parked on the
 * 192 MHz source (what Symbian's mode 1 does). If PLL0 does not lock, PLL0 is
 * powered down again and the CPU stays on the 192 MHz source. No voltage
 * step: power_resources has no core voltage resource, only clocks.
 */

#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/clk-provider.h>

#define PLL0_CFG	0x04	/* in the 0x20032600 window */
#define PLL0_CTL	0x0c	/* 16-bit writes */
#define PLL0_597	0x1188
#define PLL0_450	0x0a46

#define SRC		0x090
#define SRC_SET		0x094
#define SRC_CLR		0x098
#define SRC_192		0x10
#define HOLD_SET	0x0a4
#define HOLD_CLR	0x0a8
#define PD_SET		0x104
#define PD_CLR		0x108
#define PD_PLL0		0x80
#define STAT		0x1f0
#define STAT_PLL0_LOCK	0x08

#define SETTLE_READS	1000		/* Symbian waits 128 loops between steps */
#define LOCK_READS	10000000	/* Symbian polls up to 0xffff loops */

static void __init settle(void __iomem *cgc)
{
	int i;

	for (i = 0; i < SETTLE_READS; i++)
		readl(cgc + STAT);
}

static bool __init pll0_locked(void __iomem *cgc)
{
	int i;

	for (i = 0; i < LOCK_READS; i++)
		if (readl(cgc + STAT) & STAT_PLL0_LOCK)
			return true;
	return false;
}

static void __init rapuyama_e5_cpu_init(struct device_node *np)
{
	void __iomem *pll, *cgc;
	u32 word, src;
	const char *from;

	pll = of_iomap(np, 0);
	cgc = of_iomap(np, 1);
	if (!pll || !cgc) {
		pr_err("rapuyama-e5-cpu: can't map\n");
		goto out;
	}

	word = readl(pll + PLL0_CFG) & 0xffff;
	src = readl(cgc + SRC);
	if (src & SRC_192) {
		from = "192";
	} else if (word == PLL0_597) {
		pr_info("rapuyama-e5-cpu: 597 MHz (PLL0 %04x), unchanged\n", word);
		goto out;
	} else if (word == PLL0_450) {
		from = "450";
		writel(SRC_192, cgc + SRC_SET);	/* park on the 192 MHz source */
		settle(cgc);
	} else {
		pr_warn("rapuyama-e5-cpu: unknown state (PLL0 %04x, src %08x), unchanged\n", word, src);
		goto out;
	}

	writel(1, cgc + HOLD_SET);
	writel(PD_PLL0, cgc + PD_CLR);
	settle(cgc);
	if (!pll0_locked(cgc))
		goto no_lock;
	writel(PLL0_597, pll + PLL0_CFG);
	settle(cgc);
	writew(0x9480, pll + PLL0_CTL);
	settle(cgc);
	writew(0xd400, pll + PLL0_CTL);
	settle(cgc);
	writew(0xd480, pll + PLL0_CTL);
	settle(cgc);
	if (!pll0_locked(cgc))
		goto no_lock;
	writel(SRC_192, cgc + SRC_CLR);	/* the CPU moves to PLL0 */
	settle(cgc);
	writel(1, cgc + HOLD_CLR);
	pr_info("rapuyama-e5-cpu: %s -> 597 MHz (PLL0 %04x -> %04x)\n", from, word, PLL0_597);
	goto out;

no_lock:
	writel(PD_PLL0, cgc + PD_SET);
	writel(1, cgc + HOLD_CLR);
	pr_warn("rapuyama-e5-cpu: PLL0 did not lock, staying on the 192 MHz source (was %s MHz)\n", from);
out:
	if (pll)
		iounmap(pll);
	if (cgc)
		iounmap(cgc);
}
CLK_OF_DECLARE(rapuyama_e5_cpu, "nokia,rapuyama-e5-cpu-clock", rapuyama_e5_cpu_init);
