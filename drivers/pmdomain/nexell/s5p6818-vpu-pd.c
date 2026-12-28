// SPDX-License-Identifier: GPL-2.0-only
/* Nexell S5P6818 video codec power domain */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/reset.h>

/* power control, one bit per domain */
#define PMU_NISOLATE		0x0
#define PMU_NPRECHARGE		0x4
#define PMU_NPOWERUP		0x8
#define PMU_VPU			BIT(1)

/* the two asynchronous bus bridges */
#define BRIDGE_REQ		0x14
#define BRIDGE_REQ_ON		(BIT(3) | BIT(4))
#define BRIDGE_STATUS		0x10c
#define BRIDGE_ACK		(BIT(14) | BIT(16))
#define BRIDGE_ACTIVE		(BIT(15) | BIT(17))

#define BRIDGE_TIMEOUT_US	10000

struct vpu_pd {
	struct generic_pm_domain genpd;
	void __iomem *pmu;
	void __iomem *bridge;
	struct clk *clk;
	struct reset_control *resets;
};

static void vpu_pd_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

static void vpu_pd_cut_power(struct vpu_pd *pd)
{
	reset_control_assert(pd->resets);
	clk_disable_unprepare(pd->clk);
	vpu_pd_update(pd->pmu + PMU_NISOLATE, PMU_VPU, 0);
	vpu_pd_update(pd->pmu + PMU_NPRECHARGE, PMU_VPU, PMU_VPU);
	vpu_pd_update(pd->pmu + PMU_NPOWERUP, PMU_VPU, PMU_VPU);
}

static int vpu_pd_power_on(struct generic_pm_domain *genpd)
{
	struct vpu_pd *pd = container_of(genpd, struct vpu_pd, genpd);
	u32 val;
	int ret;

	ret = clk_prepare_enable(pd->clk);
	if (ret)
		return ret;

	reset_control_assert(pd->resets);
	vpu_pd_update(pd->pmu + PMU_NPRECHARGE, PMU_VPU, 0);
	vpu_pd_update(pd->pmu + PMU_NPOWERUP, PMU_VPU, 0);
	vpu_pd_update(pd->pmu + PMU_NISOLATE, PMU_VPU, PMU_VPU);
	usleep_range(1000, 2000);

	vpu_pd_update(pd->bridge + BRIDGE_REQ, BRIDGE_REQ_ON, BRIDGE_REQ_ON);
	ret = readl_poll_timeout(pd->bridge + BRIDGE_STATUS, val,
				 (val & BRIDGE_ACK) == BRIDGE_ACK,
				 10, BRIDGE_TIMEOUT_US);
	if (!ret)
		ret = reset_control_deassert(pd->resets);
	if (ret)
		vpu_pd_cut_power(pd);

	return ret;
}

static int vpu_pd_power_off(struct generic_pm_domain *genpd)
{
	struct vpu_pd *pd = container_of(genpd, struct vpu_pd, genpd);
	u32 val;
	int ret;

	ret = readl_poll_timeout(pd->bridge + BRIDGE_STATUS, val,
				 (val & BRIDGE_ACTIVE) == BRIDGE_ACTIVE,
				 10, BRIDGE_TIMEOUT_US);
	if (ret)
		return ret;

	vpu_pd_update(pd->bridge + BRIDGE_REQ, BRIDGE_REQ_ON, 0);
	ret = readl_poll_timeout(pd->bridge + BRIDGE_STATUS, val,
				 !(val & BRIDGE_ACK), 10, BRIDGE_TIMEOUT_US);
	if (ret) {
		vpu_pd_update(pd->bridge + BRIDGE_REQ, BRIDGE_REQ_ON,
			      BRIDGE_REQ_ON);
		return ret;
	}

	vpu_pd_cut_power(pd);

	return 0;
}

static int vpu_pd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vpu_pd *pd;
	int ret;

	pd = devm_kzalloc(dev, sizeof(*pd), GFP_KERNEL);
	if (!pd)
		return -ENOMEM;

	pd->pmu = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pd->pmu))
		return PTR_ERR(pd->pmu);

	pd->bridge = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(pd->bridge))
		return PTR_ERR(pd->bridge);

	pd->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(pd->clk))
		return dev_err_probe(dev, PTR_ERR(pd->clk), "no clock\n");

	pd->resets = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(pd->resets))
		return dev_err_probe(dev, PTR_ERR(pd->resets), "no resets\n");

	pd->genpd.name = "vpu";
	pd->genpd.power_on = vpu_pd_power_on;
	pd->genpd.power_off = vpu_pd_power_off;

	ret = pm_genpd_init(&pd->genpd, NULL, true);
	if (ret)
		return ret;

	ret = of_genpd_add_provider_simple(dev->of_node, &pd->genpd);
	if (ret)
		pm_genpd_remove(&pd->genpd);

	return ret;
}

static const struct of_device_id vpu_pd_of_match[] = {
	{ .compatible = "nexell,s5p6818-vpu-pd" },
	{ }
};

static struct platform_driver vpu_pd_driver = {
	.probe = vpu_pd_probe,
	.driver = {
		.name = "s5p6818-vpu-pd",
		.of_match_table = vpu_pd_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(vpu_pd_driver);
