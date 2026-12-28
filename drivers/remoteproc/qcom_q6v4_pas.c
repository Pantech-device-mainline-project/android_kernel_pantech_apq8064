// SPDX-License-Identifier: GPL-2.0-only
/*
 * Peripheral Image Loader for the Hexagon v4 of the low power audio subsystem
 * and for the sensor processor (DSPS) of the MSM8960 family
 *
 * Copyright (c) 2010-2013, The Linux Foundation. All rights reserved.
 */

#include <linux/delay.h>
#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_pas.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/remoteproc.h>
#include <linux/slab.h>
#include <linux/soc/qcom/mdt_loader.h>
#include <linux/soc/qcom/smem.h>

#include "qcom_common.h"
#include "remoteproc_internal.h"

#define Q6V4_MAX_TCMS			3

/* The core needs two steps to ramp up */
#define Q6V4_VDD_RETENTION		743750
#define Q6V4_VDD_NOMINAL		1050000

struct q6v4_data {
	const char *firmware_name;
	int pas_id;
	unsigned int crash_reason_smem;
	unsigned int num_tcms;
	bool has_vdd;
};

struct q6v4_tcm {
	void __iomem *base;
	phys_addr_t phys;
	size_t size;
};

struct qcom_q6v4 {
	struct device *dev;
	struct rproc *rproc;
	const struct q6v4_data *data;

	struct regulator *vdd;

	phys_addr_t mem_phys;
	size_t mem_size;
	void __iomem *mem;

	struct q6v4_tcm tcms[Q6V4_MAX_TCMS];

	struct qcom_rproc_subdev smd_subdev;
};

static void __iomem *q6v4_segment_to_va(struct qcom_q6v4 *q6, const struct elf32_phdr *phdr)
{
	const struct q6v4_tcm *tcm;
	unsigned int i;

	if (phdr->p_filesz > phdr->p_memsz)
		return NULL;

	if (phdr->p_paddr >= q6->mem_phys && phdr->p_memsz <= q6->mem_size &&
	    phdr->p_paddr - q6->mem_phys <= q6->mem_size - phdr->p_memsz)
		return q6->mem + (phdr->p_paddr - q6->mem_phys);

	for (i = 0; i < q6->data->num_tcms; i++) {
		tcm = &q6->tcms[i];

		if (phdr->p_paddr >= tcm->phys && phdr->p_memsz <= tcm->size &&
		    phdr->p_paddr - tcm->phys <= tcm->size - phdr->p_memsz)
			return tcm->base + (phdr->p_paddr - tcm->phys);
	}

	return NULL;
}

/*
 * Some of the segments are in the TCM of the processor, that is out of the
 * memory region. The common loader only knows about a single region.
 */
static int q6v4_load(struct rproc *rproc, const struct firmware *fw)
{
	struct qcom_q6v4 *q6 = rproc->priv;
	const struct elf32_phdr *phdrs, *phdr;
	const struct firmware *seg_fw;
	const struct elf32_hdr *ehdr;
	char *seg_name __free(kfree) = NULL;
	void __iomem *va;
	void *metadata;
	size_t len;
	int i, ret;

	metadata = qcom_mdt_read_metadata(fw, &len, rproc->firmware, q6->dev);
	if (IS_ERR(metadata))
		return PTR_ERR(metadata);

	ret = qcom_pas_init_image(q6->data->pas_id, metadata, len, NULL);
	kfree(metadata);
	if (ret)
		return dev_err_probe(q6->dev, ret, "invalid firmware metadata\n");

	seg_name = kstrdup(rproc->firmware, GFP_KERNEL);
	if (!seg_name)
		return -ENOMEM;
	if (strlen(seg_name) < 4)
		return -EINVAL;

	/* Checked by qcom_mdt_read_metadata() */
	ehdr = (const struct elf32_hdr *)fw->data;
	phdrs = (const struct elf32_phdr *)(fw->data + ehdr->e_phoff);

	for (i = 0; i < ehdr->e_phnum; i++) {
		phdr = &phdrs[i];

		if (phdr->p_type != PT_LOAD || !phdr->p_memsz ||
		    (phdr->p_flags & QCOM_MDT_TYPE_MASK) == QCOM_MDT_TYPE_HASH)
			continue;

		va = q6v4_segment_to_va(q6, phdr);
		if (!va) {
			dev_err(q6->dev, "segment %d is out of range\n", i);
			return -EINVAL;
		}

		if (phdr->p_filesz) {
			sprintf(seg_name + strlen(seg_name) - 3, "b%02d", i);
			ret = request_firmware(&seg_fw, seg_name, q6->dev);
			if (ret)
				return ret;

			if (seg_fw->size != phdr->p_filesz) {
				dev_err(q6->dev, "%s has a wrong size\n", seg_name);
				release_firmware(seg_fw);
				return -EINVAL;
			}

			memcpy_toio(va, seg_fw->data, seg_fw->size);
			release_firmware(seg_fw);
		}

		memset_io(va + phdr->p_filesz, 0, phdr->p_memsz - phdr->p_filesz);
	}

	return 0;
}

static int q6v4_enable_vdd(struct qcom_q6v4 *q6)
{
	int ret;

	if (!q6->vdd)
		return 0;

	ret = regulator_set_voltage(q6->vdd, Q6V4_VDD_RETENTION, Q6V4_VDD_NOMINAL);
	if (ret)
		return ret;

	ret = regulator_enable(q6->vdd);
	if (ret)
		return ret;

	udelay(100);

	ret = regulator_set_voltage(q6->vdd, Q6V4_VDD_NOMINAL, Q6V4_VDD_NOMINAL);
	if (ret)
		regulator_disable(q6->vdd);

	return ret;
}

static void q6v4_disable_vdd(struct qcom_q6v4 *q6)
{
	if (q6->vdd)
		regulator_disable(q6->vdd);
}

static int q6v4_start(struct rproc *rproc)
{
	struct qcom_q6v4 *q6 = rproc->priv;
	int ret;

	ret = q6v4_enable_vdd(q6);
	if (ret)
		return ret;

	ret = qcom_pas_auth_and_reset(q6->data->pas_id);
	if (ret) {
		dev_err(q6->dev, "failed to authenticate image and release reset\n");
		q6v4_disable_vdd(q6);
	}

	return ret;
}

static int q6v4_stop(struct rproc *rproc)
{
	struct qcom_q6v4 *q6 = rproc->priv;
	int ret;

	ret = qcom_pas_shutdown(q6->data->pas_id);
	if (ret) {
		dev_err(q6->dev, "failed to shutdown: %d\n", ret);
		return ret;
	}

	q6v4_disable_vdd(q6);

	return 0;
}

static const struct rproc_ops q6v4_ops = {
	.start = q6v4_start,
	.stop = q6v4_stop,
	.load = q6v4_load,
};

static irqreturn_t q6v4_wdog_interrupt(int irq, void *data)
{
	struct qcom_q6v4 *q6 = data;

	rproc_report_crash(q6->rproc, RPROC_WATCHDOG);

	return IRQ_HANDLED;
}

static irqreturn_t q6v4_fatal_interrupt(int irq, void *data)
{
	struct qcom_q6v4 *q6 = data;
	size_t len;
	char *msg;

	msg = qcom_smem_get(QCOM_SMEM_HOST_ANY, q6->data->crash_reason_smem, &len);
	if (!IS_ERR(msg) && len > 0 && msg[0])
		dev_err(q6->dev, "fatal error received: %.*s\n", (int)len, msg);

	rproc_report_crash(q6->rproc, RPROC_FATAL_ERROR);

	return IRQ_HANDLED;
}

static int q6v4_request_irq(struct qcom_q6v4 *q6, struct platform_device *pdev,
			    const char *name, irq_handler_t handler)
{
	int irq = platform_get_irq_byname(pdev, name);

	if (irq < 0)
		return irq;

	return devm_request_threaded_irq(q6->dev, irq, NULL, handler,
					 IRQF_TRIGGER_RISING | IRQF_ONESHOT,
					 "q6v4", q6);
}

static int q6v4_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct q6v4_data *data;
	struct resource *res, mem;
	const char *fw_name;
	struct qcom_q6v4 *q6;
	struct rproc *rproc;
	unsigned int i;
	int ret;

	data = of_device_get_match_data(dev);
	if (!data)
		return -EINVAL;

	if (!qcom_pas_is_available())
		return -EPROBE_DEFER;

	if (!qcom_pas_supported(data->pas_id))
		return dev_err_probe(dev, -ENXIO, "PAS is not available\n");

	fw_name = data->firmware_name;
	ret = of_property_read_string(dev->of_node, "firmware-name", &fw_name);
	if (ret < 0 && ret != -EINVAL)
		return ret;

	rproc = devm_rproc_alloc(dev, pdev->name, &q6v4_ops, fw_name, sizeof(*q6));
	if (!rproc)
		return -ENOMEM;

	q6 = rproc->priv;
	q6->dev = dev;
	q6->rproc = rproc;
	q6->data = data;
	platform_set_drvdata(pdev, q6);

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &mem);
	if (ret)
		return dev_err_probe(dev, ret, "no memory region\n");

	q6->mem_phys = mem.start;
	q6->mem_size = resource_size(&mem);
	q6->mem = devm_ioremap_wc(dev, q6->mem_phys, q6->mem_size);
	if (!q6->mem)
		return -ENOMEM;

	for (i = 0; i < data->num_tcms; i++) {
		q6->tcms[i].base = devm_platform_get_and_ioremap_resource(pdev, i, &res);
		if (IS_ERR(q6->tcms[i].base))
			return PTR_ERR(q6->tcms[i].base);
		q6->tcms[i].phys = res->start;
		q6->tcms[i].size = resource_size(res);
	}

	if (data->has_vdd) {
		q6->vdd = devm_regulator_get(dev, "vdd");
		if (IS_ERR(q6->vdd))
			return dev_err_probe(dev, PTR_ERR(q6->vdd), "no supply\n");
	}

	ret = q6v4_request_irq(q6, pdev, "wdog", q6v4_wdog_interrupt);
	if (ret)
		return ret;

	ret = q6v4_request_irq(q6, pdev, "fatal", q6v4_fatal_interrupt);
	if (ret)
		return ret;

	qcom_add_smd_subdev(rproc, &q6->smd_subdev);

	ret = rproc_add(rproc);
	if (ret)
		qcom_remove_smd_subdev(rproc, &q6->smd_subdev);

	return ret;
}

static void q6v4_remove(struct platform_device *pdev)
{
	struct qcom_q6v4 *q6 = platform_get_drvdata(pdev);

	rproc_del(q6->rproc);
	qcom_remove_smd_subdev(q6->rproc, &q6->smd_subdev);
}

static const struct q6v4_data apq8064_lpass_data = {
	.firmware_name = "q6.mdt",
	.pas_id = 1,
	.crash_reason_smem = 423,
	.num_tcms = 1,
	.has_vdd = true,
};

static const struct q6v4_data apq8064_dsps_data = {
	.firmware_name = "dsps.mdt",
	.pas_id = 2,
	.crash_reason_smem = 424,
	.num_tcms = 3,
};

static const struct of_device_id q6v4_of_match[] = {
	{ .compatible = "qcom,apq8064-dsps-pil", .data = &apq8064_dsps_data },
	{ .compatible = "qcom,apq8064-lpass-pil", .data = &apq8064_lpass_data },
	{ }
};
MODULE_DEVICE_TABLE(of, q6v4_of_match);

static struct platform_driver q6v4_driver = {
	.probe = q6v4_probe,
	.remove = q6v4_remove,
	.driver = {
		.name = "qcom-q6v4-pas",
		.of_match_table = q6v4_of_match,
	},
};
module_platform_driver(q6v4_driver);

MODULE_DESCRIPTION("Qualcomm Hexagon v4 audio subsystem Peripheral Image Loader");
MODULE_LICENSE("GPL");
