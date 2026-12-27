// SPDX-License-Identifier: GPL-2.0-only
/*
 * Peripheral Image Loader for the Hexagon v4 of the low power audio subsystem
 * of the MSM8960 family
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
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/remoteproc.h>
#include <linux/slab.h>
#include <linux/soc/qcom/mdt_loader.h>
#include <linux/soc/qcom/smem.h>

#include "qcom_common.h"
#include "remoteproc_internal.h"

#define Q6V4_PAS_ID			1
#define Q6V4_CRASH_REASON_SMEM		423
#define Q6V4_FIRMWARE_NAME		"q6.mdt"

/* The core needs two steps to ramp up */
#define Q6V4_VDD_RETENTION		743750
#define Q6V4_VDD_NOMINAL		1050000

struct qcom_q6v4 {
	struct device *dev;
	struct rproc *rproc;

	struct regulator *vdd;

	phys_addr_t mem_phys;
	size_t mem_size;
	void __iomem *mem;

	void __iomem *tcm;
	phys_addr_t tcm_phys;
	size_t tcm_size;

	struct qcom_rproc_subdev smd_subdev;
};

static void __iomem *q6v4_segment_to_va(struct qcom_q6v4 *q6, const struct elf32_phdr *phdr)
{
	if (phdr->p_filesz > phdr->p_memsz)
		return NULL;

	if (phdr->p_paddr >= q6->mem_phys && phdr->p_memsz <= q6->mem_size &&
	    phdr->p_paddr - q6->mem_phys <= q6->mem_size - phdr->p_memsz)
		return q6->mem + (phdr->p_paddr - q6->mem_phys);

	if (phdr->p_paddr >= q6->tcm_phys && phdr->p_memsz <= q6->tcm_size &&
	    phdr->p_paddr - q6->tcm_phys <= q6->tcm_size - phdr->p_memsz)
		return q6->tcm + (phdr->p_paddr - q6->tcm_phys);

	return NULL;
}

/*
 * One of the segments is in the TCM of the Hexagon, that is out of the memory
 * region. The common loader only knows about a single region.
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

	ret = qcom_pas_init_image(Q6V4_PAS_ID, metadata, len, NULL);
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

static int q6v4_start(struct rproc *rproc)
{
	struct qcom_q6v4 *q6 = rproc->priv;
	int ret;

	ret = regulator_set_voltage(q6->vdd, Q6V4_VDD_RETENTION, Q6V4_VDD_NOMINAL);
	if (ret)
		return ret;

	ret = regulator_enable(q6->vdd);
	if (ret)
		return ret;

	udelay(100);

	ret = regulator_set_voltage(q6->vdd, Q6V4_VDD_NOMINAL, Q6V4_VDD_NOMINAL);
	if (ret)
		goto disable_vdd;

	ret = qcom_pas_auth_and_reset(Q6V4_PAS_ID);
	if (ret) {
		dev_err(q6->dev, "failed to authenticate image and release reset\n");
		goto disable_vdd;
	}

	return 0;

disable_vdd:
	regulator_disable(q6->vdd);

	return ret;
}

static int q6v4_stop(struct rproc *rproc)
{
	struct qcom_q6v4 *q6 = rproc->priv;
	int ret;

	ret = qcom_pas_shutdown(Q6V4_PAS_ID);
	if (ret) {
		dev_err(q6->dev, "failed to shutdown: %d\n", ret);
		return ret;
	}

	return regulator_disable(q6->vdd);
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

	msg = qcom_smem_get(QCOM_SMEM_HOST_ANY, Q6V4_CRASH_REASON_SMEM, &len);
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
	const char *fw_name = Q6V4_FIRMWARE_NAME;
	struct device *dev = &pdev->dev;
	struct resource *tcm, mem;
	struct qcom_q6v4 *q6;
	struct rproc *rproc;
	int ret;

	if (!qcom_pas_is_available())
		return -EPROBE_DEFER;

	if (!qcom_pas_supported(Q6V4_PAS_ID))
		return dev_err_probe(dev, -ENXIO, "PAS is not available\n");

	ret = of_property_read_string(dev->of_node, "firmware-name", &fw_name);
	if (ret < 0 && ret != -EINVAL)
		return ret;

	rproc = devm_rproc_alloc(dev, pdev->name, &q6v4_ops, fw_name, sizeof(*q6));
	if (!rproc)
		return -ENOMEM;

	q6 = rproc->priv;
	q6->dev = dev;
	q6->rproc = rproc;
	platform_set_drvdata(pdev, q6);

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &mem);
	if (ret)
		return dev_err_probe(dev, ret, "no memory region\n");

	q6->mem_phys = mem.start;
	q6->mem_size = resource_size(&mem);
	q6->mem = devm_ioremap_wc(dev, q6->mem_phys, q6->mem_size);
	if (!q6->mem)
		return -ENOMEM;

	q6->tcm = devm_platform_get_and_ioremap_resource(pdev, 0, &tcm);
	if (IS_ERR(q6->tcm))
		return PTR_ERR(q6->tcm);
	q6->tcm_phys = tcm->start;
	q6->tcm_size = resource_size(tcm);

	q6->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(q6->vdd))
		return dev_err_probe(dev, PTR_ERR(q6->vdd), "no supply\n");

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

static const struct of_device_id q6v4_of_match[] = {
	{ .compatible = "qcom,apq8064-lpass-pil" },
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
