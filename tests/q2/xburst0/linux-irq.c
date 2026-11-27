// SPDX-License-Identifier: GPL-2.0-only
/* Disposable guest probe for the normal PDMA mailbox interrupt. */
#include <linux/bitops.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/of.h>

#define PDMA_DMINT_PHYS 0x1342103c
#define PDMA_NORMAL_PENDING BIT(16)
#define PDMAM_HWIRQ 5

static void __iomem *dmint;
static unsigned int irq;
static bool owns_mapping;

static irqreturn_t xburst0_pdmam(int irq, void *data)
{
	u32 status = readl(dmint);

	if (!(status & PDMA_NORMAL_PENDING))
		return IRQ_NONE;

	writel(status & ~PDMA_NORMAL_PENDING, dmint);
	readl(dmint);
	return IRQ_HANDLED;
}

static int __init xburst0_irq_init(void)
{
	struct device_node *node;
	struct irq_domain *domain;
	int ret;

	node = of_find_compatible_node(NULL, NULL, "ingenic,x2000-intc");
	if (!node)
		return -ENODEV;

	domain = irq_find_matching_host(node, DOMAIN_BUS_ANY);
	of_node_put(node);
	if (!domain)
		return -ENODEV;

	dmint = ioremap(PDMA_DMINT_PHYS, sizeof(u32));
	if (!dmint)
		return -ENOMEM;

	irq = irq_find_mapping(domain, PDMAM_HWIRQ);
	if (!irq) {
		irq = irq_create_mapping(domain, PDMAM_HWIRQ);
		owns_mapping = true;
	}
	if (!irq) {
		ret = -ENXIO;
		goto unmap;
	}

	ret = request_irq(irq, xburst0_pdmam, 0, "q2-xburst0-pdmam", NULL);
	if (!ret)
		return 0;
	if (owns_mapping)
		irq_dispose_mapping(irq);

unmap:
	iounmap(dmint);
	return ret;
}

static void __exit xburst0_irq_exit(void)
{
	free_irq(irq, NULL);
	if (owns_mapping)
		irq_dispose_mapping(irq);
	iounmap(dmint);
}

module_init(xburst0_irq_init);
module_exit(xburst0_irq_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Q2 QEMU XBurst0 mailbox interrupt test fixture");
