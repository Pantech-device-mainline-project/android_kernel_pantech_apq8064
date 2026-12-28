// SPDX-License-Identifier: GPL-2.0-only
/*
 * Interconnect driver of the Qualcomm APQ8064.
 *
 * The masters of the multimedia fabric reach the memory through the
 * applications fabric.  The RPM runs the clocks of the fabrics and of the
 * memory at the highest rate that a processor asks for.
 *
 * The bus widths are from msm_bus_board_8064.c of the vendor kernel.
 */

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/interconnect-provider.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/units.h>

#include <dt-bindings/interconnect/qcom,apq8064.h>

/*
 * The system fabric is left at the rate the RPM clock driver asks for, and
 * its masters (USB, SDCC, audio, WCNSS) do not vote: what the applications
 * fabric and the memory always keep for them.
 */
#define APQ8064_FLOOR_HZ	(200 * HZ_PER_MHZ)

enum {
	APQ8064_AFAB_MAS_AMPSS_M0 = 1,
	APQ8064_AFAB_MAS_MMFAB,
	APQ8064_AFAB_SLV_EBI_CH0,
	APQ8064_MMFAB_MAS_MDP_PORT0,
	APQ8064_MMFAB_MAS_GRAPHICS_3D,
	APQ8064_MMFAB_SLV_AFAB,
	APQ8064_MMFAB_MAS_VIDEO_ENC,
	APQ8064_MMFAB_MAS_VIDEO_DEC,
};

struct apq8064_icc_node {
	const char *name;
	u16 id;
	u16 link;		/* 0 for none */
};

struct apq8064_icc_desc {
	const struct apq8064_icc_node *nodes;
	size_t num_nodes;
	unsigned int buswidth;	/* in bytes */
	unsigned long floor;	/* in Hz */
	const char * const *clks;
	size_t num_clks;
};

struct apq8064_icc_provider {
	struct icc_provider provider;
	const struct apq8064_icc_desc *desc;
	struct clk_bulk_data *clks;
	unsigned long rate;
};

static const struct apq8064_icc_node apq8064_afab_nodes[] = {
	[AFAB_MAS_AMPSS_M0] = {
		"mas_ampss_m0", APQ8064_AFAB_MAS_AMPSS_M0,
		APQ8064_AFAB_SLV_EBI_CH0
	},
	[AFAB_MAS_MMFAB] = {
		"mas_mmfab", APQ8064_AFAB_MAS_MMFAB, APQ8064_AFAB_SLV_EBI_CH0
	},
	[AFAB_SLV_EBI_CH0] = { "slv_ebi_ch0", APQ8064_AFAB_SLV_EBI_CH0 },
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
};

static const struct apq8064_icc_node apq8064_mmfab_nodes[] = {
	[MMFAB_MAS_MDP_PORT0] = {
		"mas_mdp_port0", APQ8064_MMFAB_MAS_MDP_PORT0,
		APQ8064_MMFAB_SLV_AFAB
	},
	[MMFAB_MAS_GRAPHICS_3D] = {
		"mas_graphics_3d", APQ8064_MMFAB_MAS_GRAPHICS_3D,
		APQ8064_MMFAB_SLV_AFAB
	},
	[MMFAB_SLV_AFAB] = {
		"slv_afab", APQ8064_MMFAB_SLV_AFAB, APQ8064_AFAB_MAS_MMFAB
	},
	[MMFAB_MAS_VIDEO_ENC] = {
		"mas_video_enc", APQ8064_MMFAB_MAS_VIDEO_ENC,
		APQ8064_MMFAB_SLV_AFAB
	},
	[MMFAB_MAS_VIDEO_DEC] = {
		"mas_video_dec", APQ8064_MMFAB_MAS_VIDEO_DEC,
		APQ8064_MMFAB_SLV_AFAB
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
};

static int apq8064_icc_set(struct icc_node *src, struct icc_node *dst)
{
	struct apq8064_icc_provider *qp =
		container_of(src->provider, struct apq8064_icc_provider, provider);
	struct icc_node *n;
	unsigned long rate;
	u64 bw = 0;
	int i, ret;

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
	int i, ret;

	desc = device_get_match_data(dev);
	if (!desc)
		return -EINVAL;

	qp = devm_kzalloc(dev, sizeof(*qp), GFP_KERNEL);
	if (!qp)
		return -ENOMEM;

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
