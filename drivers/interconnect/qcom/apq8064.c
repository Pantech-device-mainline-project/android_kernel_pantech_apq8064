// SPDX-License-Identifier: GPL-2.0-only
/*
 * Interconnect driver of the Qualcomm APQ8064.
 *
 * The masters of the multimedia fabric reach the memory through the
 * applications fabric.  The RPM runs the clocks of the fabrics and of the
 * memory at the highest rate that a processor asks for.
 *
 * It also programs the arbiters of the fabrics, from a table with the
 * bandwidth that each master needs of each slave. A master without any gets
 * what the others leave.
 *
 * The bus widths, the ports and the format of the table are from
 * msm_bus_board_8064.c and msm_bus_rpm.c of the vendor kernel.
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/interconnect-provider.h>
#include <linux/math64.h>
#include <linux/mfd/qcom_rpm.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/sizes.h>
#include <linux/units.h>

#include <dt-bindings/interconnect/qcom,apq8064.h>
#include <dt-bindings/mfd/qcom-rpm.h>

/*
 * The system fabric is left at the rate the RPM clock driver asks for, and
 * not all of its masters vote (audio and WCNSS do not): what the applications
 * fabric and the memory always keep for them.
 */
#define APQ8064_FLOOR_HZ	(200 * HZ_PER_MHZ)

/* The arbiters take two tiers of masters, all of them are in the second one */
#define RPM_CTL_MULTI_TIER	BIT(1)

/* The way out of each fabric has two ports, the traffic alternates */
#define NUM_PORTS		2

/* The biggest table, of the system fabric, in halves of a word */
#define MAX_ARB_WORDS		30
#define MAX_ARB_HALVES		(2 * MAX_ARB_WORDS)

enum {
	APQ8064_AFAB_MAS_AMPSS_M0 = 1,
	APQ8064_AFAB_MAS_MMFAB,
	APQ8064_AFAB_SLV_EBI_CH0,
	APQ8064_MMFAB_MAS_MDP_PORT0,
	APQ8064_MMFAB_MAS_GRAPHICS_3D,
	APQ8064_MMFAB_SLV_AFAB,
	APQ8064_MMFAB_MAS_VIDEO_ENC,
	APQ8064_MMFAB_MAS_VIDEO_DEC,
	APQ8064_MMFAB_MAS_VFE,
	APQ8064_AFAB_MAS_SFAB,
	APQ8064_SFAB_MAS_SPS,
	APQ8064_SFAB_SLV_AFAB,
};

struct apq8064_icc_node {
	const char *name;
	u16 id;
	u16 link;		/* 0 for none */
	u8 port;		/* the first one */
	bool two_ports;
	bool slave;
};

struct apq8064_icc_desc {
	const struct apq8064_icc_node *nodes;
	size_t num_nodes;
	unsigned int buswidth;	/* in bytes */
	unsigned long floor;	/* in Hz */
	const char * const *clks;
	size_t num_clks;

	int arb;		/* the resource of the RPM */
	unsigned int arb_words;
	unsigned int num_masters;
	unsigned int num_slaves;
	unsigned int tiered_slave;	/* the first port of the way out */
};

struct apq8064_icc_provider {
	struct icc_provider provider;
	const struct apq8064_icc_desc *desc;
	struct clk_bulk_data *clks;
	unsigned long rate;
	struct qcom_rpm *rpm;
	u32 arb[MAX_ARB_WORDS];
};

static const struct apq8064_icc_node apq8064_afab_nodes[] = {
	[AFAB_MAS_AMPSS_M0] = {
		.name = "mas_ampss_m0",
		.id = APQ8064_AFAB_MAS_AMPSS_M0,
		.link = APQ8064_AFAB_SLV_EBI_CH0,
		.port = 0,
	},
	[AFAB_MAS_MMFAB] = {
		.name = "mas_mmfab",
		.id = APQ8064_AFAB_MAS_MMFAB,
		.link = APQ8064_AFAB_SLV_EBI_CH0,
		.port = 2,
		.two_ports = true,
	},
	[AFAB_MAS_SFAB] = {
		.name = "mas_sfab",
		.id = APQ8064_AFAB_MAS_SFAB,
		.link = APQ8064_AFAB_SLV_EBI_CH0,
		.port = 4,
		.two_ports = true,
	},
	[AFAB_SLV_EBI_CH0] = {
		.name = "slv_ebi_ch0",
		.id = APQ8064_AFAB_SLV_EBI_CH0,
		.port = 0,
		.two_ports = true,
		.slave = true,
	},
};

/* All that goes through this fabric is for the memory, which is as wide */
static const char * const apq8064_afab_clks[] = { "bus", "mem" };

static const struct apq8064_icc_desc apq8064_afab = {
	.nodes = apq8064_afab_nodes,
	.num_nodes = ARRAY_SIZE(apq8064_afab_nodes),
	.buswidth = 8,
	.floor = APQ8064_FLOOR_HZ,
	.clks = apq8064_afab_clks,
	.num_clks = ARRAY_SIZE(apq8064_afab_clks),
	.arb = QCOM_RPM_APPS_FABRIC_ARB,
	.arb_words = 12,
	.num_masters = 6,
	.num_slaves = 5,
	.tiered_slave = 0,
};

static const struct apq8064_icc_node apq8064_mmfab_nodes[] = {
	[MMFAB_MAS_MDP_PORT0] = {
		.name = "mas_mdp_port0",
		.id = APQ8064_MMFAB_MAS_MDP_PORT0,
		.link = APQ8064_MMFAB_SLV_AFAB,
		.port = 0,
	},
	[MMFAB_MAS_GRAPHICS_3D] = {
		.name = "mas_graphics_3d",
		.id = APQ8064_MMFAB_MAS_GRAPHICS_3D,
		.link = APQ8064_MMFAB_SLV_AFAB,
		.port = 2,
	},
	[MMFAB_SLV_AFAB] = {
		.name = "slv_afab",
		.id = APQ8064_MMFAB_SLV_AFAB,
		.link = APQ8064_AFAB_MAS_MMFAB,
		.port = 1,
		.two_ports = true,
		.slave = true,
	},
	[MMFAB_MAS_VIDEO_ENC] = {
		.name = "mas_video_enc",
		.id = APQ8064_MMFAB_MAS_VIDEO_ENC,
		.link = APQ8064_MMFAB_SLV_AFAB,
		.port = 12,
	},
	[MMFAB_MAS_VIDEO_DEC] = {
		.name = "mas_video_dec",
		.id = APQ8064_MMFAB_MAS_VIDEO_DEC,
		.link = APQ8064_MMFAB_SLV_AFAB,
		.port = 10,
	},
	[MMFAB_MAS_VFE] = {
		.name = "mas_vfe",
		.id = APQ8064_MMFAB_MAS_VFE,
		.link = APQ8064_MMFAB_SLV_AFAB,
		.port = 7,
	},
};

static const char * const apq8064_mmfab_clks[] = { "bus" };

static const struct apq8064_icc_desc apq8064_mmfab = {
	.nodes = apq8064_mmfab_nodes,
	.num_nodes = ARRAY_SIZE(apq8064_mmfab_nodes),
	.buswidth = 16,
	.floor = APQ8064_FLOOR_HZ / 2,
	.clks = apq8064_mmfab_clks,
	.num_clks = ARRAY_SIZE(apq8064_mmfab_clks),
	.arb = QCOM_RPM_MM_FABRIC_ARB,
	.arb_words = 21,
	.num_masters = 13,
	.num_slaves = 3,
	.tiered_slave = 1,
};

static const struct apq8064_icc_node apq8064_sfab_nodes[] = {
	/* The DMA engines of the peripherals, USB as well */
	[SFAB_MAS_SPS] = {
		.name = "mas_sps",
		.id = APQ8064_SFAB_MAS_SPS,
		.link = APQ8064_SFAB_SLV_AFAB,
		.port = 1,
	},
	[SFAB_SLV_AFAB] = {
		.name = "slv_afab_sys",
		.id = APQ8064_SFAB_SLV_AFAB,
		.link = APQ8064_AFAB_MAS_SFAB,
		.port = 0,
		.two_ports = true,
		.slave = true,
	},
};

static const struct apq8064_icc_desc apq8064_sfab = {
	.nodes = apq8064_sfab_nodes,
	.num_nodes = ARRAY_SIZE(apq8064_sfab_nodes),
	.buswidth = 8,
	.arb = QCOM_RPM_SYS_FABRIC_ARB,
	.arb_words = 30,
	.num_masters = 15,
	.num_slaves = 15,
	.tiered_slave = 0,
};

/*
 * A bandwidth in MiB/s for the arbiter, rounded up: 4 bits with a shift, or
 * from 512 on steps of 48.
 */
static u8 apq8064_arb_bw(u32 bw)
{
	unsigned int shift;

	if (bw >= 480)
		return BIT(7) | min(DIV_ROUND_UP(max(bw, 512) - 512, 48), 0x7f);

	shift = max(fls(bw) - 4, 0);
	bw += BIT(shift) - 1;
	/* That may have taken one more bit */
	shift = max(fls(bw) - 4, 0);

	return shift << 4 | bw >> shift;
}

/*
 * The table has the sum of each slave, and then for each of the slaves with an
 * arbiter the two tiers of each master.
 */
static int apq8064_icc_set_arb(struct apq8064_icc_provider *qp)
{
	const struct apq8064_icc_desc *desc = qp->desc;
	u16 halves[MAX_ARB_HALVES] = { };
	u32 arb[MAX_ARB_WORDS];
	struct icc_node *n;
	unsigned int i, port, index;
	int ret;

	list_for_each_entry(n, &qp->provider.nodes, node_list) {
		const struct apq8064_icc_node *node = n->data;
		u32 bw;

		/* The framework asks for all there is until the consumers are there */
		if (n->avg_bw == INT_MAX)
			return 0;

		/* Half of it for each of the ports on the way out */
		bw = DIV_ROUND_UP_ULL(icc_units_to_bps((u64)n->avg_bw) / NUM_PORTS,
				      SZ_1M);

		for (i = 0; i < NUM_PORTS; i++) {
			if (node->slave) {
				halves[node->port + i] = bw;
				continue;
			}

			/* A fabric with two ports has one for each of ours */
			port = node->port + (node->two_ports ? i : 0);
			index = (desc->tiered_slave + i) * desc->num_masters + port;
			halves[desc->num_slaves + index] = apq8064_arb_bw(bw) << 8;
		}
	}

	for (i = 0; i < desc->arb_words; i++)
		arb[i] = halves[2 * i + 1] << 16 | halves[2 * i];

	if (!memcmp(arb, qp->arb, desc->arb_words * sizeof(*arb)))
		return 0;

	/* Only for the active state, asleep there is nobody to be put first */
	ret = qcom_rpm_write(qp->rpm, QCOM_RPM_ACTIVE_STATE, desc->arb, arb,
			     desc->arb_words);
	if (ret) {
		dev_err(qp->provider.dev, "failed to set the arbitration: %d\n", ret);
		return ret;
	}

	memcpy(qp->arb, arb, sizeof(arb));

	return 0;
}

static int apq8064_icc_set(struct icc_node *src, struct icc_node *dst)
{
	struct apq8064_icc_provider *qp =
		container_of(src->provider, struct apq8064_icc_provider, provider);
	struct icc_node *n;
	unsigned long rate;
	u64 bw = 0;
	int i, ret;

	ret = apq8064_icc_set_arb(qp);
	if (ret)
		return ret;

	if (!qp->desc->num_clks)
		return 0;

	list_for_each_entry(n, &src->provider->nodes, node_list)
		bw = max3(bw, (u64)n->avg_bw, (u64)n->peak_bw);

	bw = div_u64(icc_units_to_bps(bw), qp->desc->buswidth);
	/* The framework asks for all there is until the consumers are there */
	rate = clamp_t(u64, bw, qp->desc->floor, INT_MAX);

	if (rate == qp->rate)
		return 0;

	for (i = 0; i < qp->desc->num_clks; i++) {
		ret = clk_set_rate(qp->clks[i].clk, rate);
		if (ret) {
			dev_err(src->provider->dev, "failed to set %s to %lu Hz: %d\n",
				qp->clks[i].id, rate, ret);
			/* Whatever was set, ask for it again the next time */
			qp->rate = 0;
			return ret;
		}
	}

	qp->rate = rate;

	return 0;
}

static int apq8064_icc_probe(struct platform_device *pdev)
{
	const struct apq8064_icc_desc *desc;
	struct device *dev = &pdev->dev;
	struct icc_onecell_data *data;
	struct apq8064_icc_provider *qp;
	struct icc_provider *provider;
	struct icc_node *node;
	u32 ctl = RPM_CTL_MULTI_TIER;
	int i, ret;

	desc = device_get_match_data(dev);
	if (!desc)
		return -EINVAL;

	qp = devm_kzalloc(dev, sizeof(*qp), GFP_KERNEL);
	if (!qp)
		return -ENOMEM;

	qp->rpm = dev_get_drvdata(dev->parent);
	if (!qp->rpm)
		return dev_err_probe(dev, -ENODEV, "not a child of the RPM\n");

	ret = qcom_rpm_write(qp->rpm, QCOM_RPM_ACTIVE_STATE, QCOM_RPM_RPM_CTL,
			     &ctl, 1);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the arbitration\n");

	data = devm_kzalloc(dev, struct_size(data, nodes, desc->num_nodes),
			    GFP_KERNEL);
	if (!data)
		return -ENOMEM;
	data->num_nodes = desc->num_nodes;

	qp->clks = devm_kcalloc(dev, desc->num_clks, sizeof(*qp->clks),
				GFP_KERNEL);
	if (!qp->clks)
		return -ENOMEM;
	for (i = 0; i < desc->num_clks; i++)
		qp->clks[i].id = desc->clks[i];

	ret = devm_clk_bulk_get(dev, desc->num_clks, qp->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the clocks\n");

	/* The rate of these clocks is the highest there is until it is set */
	ret = clk_bulk_prepare_enable(desc->num_clks, qp->clks);
	if (ret)
		return ret;

	qp->desc = desc;
	provider = &qp->provider;
	provider->dev = dev;
	provider->set = apq8064_icc_set;
	provider->aggregate = icc_std_aggregate;
	provider->xlate = of_icc_xlate_onecell;
	provider->data = data;

	icc_provider_init(provider);

	for (i = 0; i < desc->num_nodes; i++) {
		node = icc_node_create(desc->nodes[i].id);
		if (IS_ERR(node)) {
			ret = PTR_ERR(node);
			goto err_remove_nodes;
		}

		node->name = desc->nodes[i].name;
		node->data = (void *)&desc->nodes[i];
		icc_node_add(node, provider);
		if (desc->nodes[i].link)
			icc_link_create(node, desc->nodes[i].link);
		data->nodes[i] = node;
	}

	ret = icc_provider_register(provider);
	if (ret)
		goto err_remove_nodes;

	platform_set_drvdata(pdev, qp);

	return 0;

err_remove_nodes:
	icc_nodes_remove(provider);
	clk_bulk_disable_unprepare(desc->num_clks, qp->clks);

	return ret;
}

static const struct of_device_id apq8064_icc_of_match[] = {
	{ .compatible = "qcom,apq8064-afab", .data = &apq8064_afab },
	{ .compatible = "qcom,apq8064-mmfab", .data = &apq8064_mmfab },
	{ .compatible = "qcom,apq8064-sfab", .data = &apq8064_sfab },
	{ }
};
MODULE_DEVICE_TABLE(of, apq8064_icc_of_match);

static struct platform_driver apq8064_icc_driver = {
	.probe = apq8064_icc_probe,
	.driver = {
		.name = "qnoc-apq8064",
		.of_match_table = apq8064_icc_of_match,
		.sync_state = icc_sync_state,
		/* The phone does not run without its memory bus */
		.suppress_bind_attrs = true,
	},
};

static int __init apq8064_icc_init(void)
{
	return platform_driver_register(&apq8064_icc_driver);
}
subsys_initcall(apq8064_icc_init);

MODULE_DESCRIPTION("Qualcomm APQ8064 interconnect driver");
MODULE_LICENSE("GPL");
