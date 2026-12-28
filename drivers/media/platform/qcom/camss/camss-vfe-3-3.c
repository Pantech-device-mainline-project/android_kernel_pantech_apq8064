// SPDX-License-Identifier: GPL-2.0
/*
 * camss-vfe-3-3.c
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module v3.3
 *
 * Only the raw dump interfaces. These have no frame drop registers in this
 * version, so when there is no buffer to write to the frames go to a scratch
 * buffer instead.
 */

#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/workqueue.h>

#include "camss.h"
#include "camss-vfe.h"

#define VFE_GLOBAL_RESET_CMD		0x004
#define VFE_GLOBAL_RESET_CMD_ALL		0x3ff
#define VFE_CGC_OVERRIDE		0x00c
#define VFE_CGC_OVERRIDE_ALL			0x07ffffff
#define VFE_IRQ_CMD			0x018
#define VFE_IRQ_CMD_GLOBAL_CLEAR		BIT(0)
#define VFE_IRQ_MASK_0			0x01c
#define VFE_IRQ_MASK_1			0x020
#define VFE_IRQ_CLEAR_0			0x024
#define VFE_IRQ_CLEAR_1			0x028
#define VFE_IRQ_STATUS_0		0x02c
#define VFE_IRQ_0_WM_DONE(wm)			BIT(6 + (wm))
#define VFE_IRQ_STATUS_1		0x030
#define VFE_IRQ_1_VIOLATION			BIT(7)
#define VFE_IRQ_1_WM_OVERFLOW(wm)		BIT(8 + (wm))
#define VFE_IRQ_1_RESET_ACK			BIT(23)
#define VFE_IRQ_1_RDIn_REG_UPDATE(n)		BIT(26 + (n))

#define VFE_BUS_CMD			0x038
#define VFE_BUS_CMD_RELOAD_WM(wm)		BIT(wm)
#define VFE_BUS_CFG			0x03c
#define VFE_BUS_CFG_EN				BIT(0)
#define VFE_BUS_XBAR_CFG(wm)		(0x040 + 0x4 * ((wm) / 4))
#define VFE_BUS_XBAR_CFG_SHIFT(wm)		(8 * ((wm) % 4))
#define VFE_BUS_XBAR_CFG_MASK			0xff
#define VFE_BUS_XBAR_CFG_RDI(n)			(0xa0 + 0x20 * (n))

#define VFE_WM_CFG(wm)			(0x04c + 0x18 * (wm))
#define VFE_WM_CFG_EN				BIT(0)
#define VFE_WM_CFG_FRAME_BASED			BIT(1)
#define VFE_WM_PING_PONG_ADDR(wm, slot)	(0x050 + 0x18 * (wm) + 0x4 * (slot))
#define VFE_WM_UB_CFG(wm)		(0x058 + 0x18 * (wm))
#define VFE_WM_UB_CFG_OFFSET_SHIFT		16
#define VFE_WM_BUFFER_CFG(wm)		(0x060 + 0x18 * (wm))
#define VFE_WM_BUFFER_CFG_WORDS_SHIFT		16
#define VFE_WM_BUFFER_CFG_LINES_SHIFT		4
#define VFE_WM_BUFFER_CFG_BURST			0x2

#define VFE_BUS_PING_PONG_STATUS	0x180
#define VFE_AXI_CMD			0x1d8
#define VFE_AXI_CMD_HALT			BIT(0)
#define VFE_AXI_STATUS			0x1dc
#define VFE_AXI_STATUS_HALTED			BIT(0)
#define VFE_REG_UPDATE_CMD		0x260
#define VFE_REG_UPDATE_RDI(n)			BIT(1 + (n))

#define VFE_RDI0_CFG			0x6fc
#define VFE_RDI0_CFG_FRAME_BASED(n)		BIT(16 + (n))
#define VFE_RDIn_CFG(n)			((n) ? 0x730 + 0x4 * (n) : VFE_RDI0_CFG)
#define VFE_RDIn_CFG_KEEP			0x70003
#define VFE_RDIn_CFG_EN				BIT(2)
#define VFE_RDIn_CFG_STREAM_SHIFT		28
#define VFE_VIOLATION_STATUS		0x7b4

/*
 * The buffer memory of the write masters, in 64 bit words. It is all for the
 * only one that runs.
 */
#define VFE_UB_SIZE			1024

/* Two frames, a sensor that sends single pictures takes 0.5 s for each */
#define VFE_STOP_TIMEOUT_MS		1500
#define VFE_AXI_HALT_TIMEOUT_US		50000

static void vfe_reg_update_bits(struct vfe_device *vfe, u32 reg, u32 mask, u32 val)
{
	u32 bits = readl_relaxed(vfe->base + reg);

	writel_relaxed((bits & ~mask) | val, vfe->base + reg);
}

static void vfe_global_reset(struct vfe_device *vfe)
{
	writel_relaxed(VFE_CGC_OVERRIDE_ALL, vfe->base + VFE_CGC_OVERRIDE);

	writel_relaxed(VFE_IRQ_1_RESET_ACK, vfe->base + VFE_IRQ_MASK_1);
	writel(VFE_GLOBAL_RESET_CMD_ALL, vfe->base + VFE_GLOBAL_RESET_CMD);
}

static void vfe_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	/* After everything that it has to latch */
	writel(VFE_REG_UPDATE_RDI(line_id), vfe->base + VFE_REG_UPDATE_CMD);
}

static void vfe_wm_set_slot(struct vfe_device *vfe, struct vfe_output *output,
			    unsigned int slot)
{
	struct camss_buffer *buf = vfe_buf_get_pending(output);

	output->buf[slot] = buf;
	writel(buf ? buf->addr[0] : output->v3.scratch_addr,
	       vfe->base + VFE_WM_PING_PONG_ADDR(output->wm_idx[0], slot));
}

static void vfe_line_start(struct vfe_line *line)
{
	const struct v4l2_pix_format_mplane *pix = &line->video_out.active_fmt.fmt.pix_mp;
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_output *output = &line->output;
	u8 wm = output->wm_idx[0];
	u8 rdi = line->id;

	writel_relaxed(VFE_CGC_OVERRIDE_ALL, vfe->base + VFE_CGC_OVERRIDE);
	writel_relaxed(VFE_BUS_CFG_EN, vfe->base + VFE_BUS_CFG);

	writel_relaxed(0 << VFE_WM_UB_CFG_OFFSET_SHIFT | (VFE_UB_SIZE - 1),
		       vfe->base + VFE_WM_UB_CFG(wm));

	/* The frame based bits of all the interfaces are in the first one */
	vfe_reg_update_bits(vfe, VFE_RDI0_CFG, VFE_RDI0_CFG_FRAME_BASED(rdi),
			    VFE_RDI0_CFG_FRAME_BASED(rdi));
	vfe_reg_update_bits(vfe, VFE_RDIn_CFG(rdi), ~VFE_RDIn_CFG_KEEP,
			    (rdi * 3) << VFE_RDIn_CFG_STREAM_SHIFT | VFE_RDIn_CFG_EN);

	vfe_reg_update_bits(vfe, VFE_BUS_XBAR_CFG(wm),
			    VFE_BUS_XBAR_CFG_MASK << VFE_BUS_XBAR_CFG_SHIFT(wm),
			    VFE_BUS_XBAR_CFG_RDI(rdi) << VFE_BUS_XBAR_CFG_SHIFT(wm));

	writel_relaxed(VFE_WM_CFG_FRAME_BASED, vfe->base + VFE_WM_CFG(wm));
	writel_relaxed(pix->plane_fmt[0].bytesperline / 8 << VFE_WM_BUFFER_CFG_WORDS_SHIFT |
		       (pix->height - 1) << VFE_WM_BUFFER_CFG_LINES_SHIFT |
		       VFE_WM_BUFFER_CFG_BURST, vfe->base + VFE_WM_BUFFER_CFG(wm));

	vfe_wm_set_slot(vfe, output, 0);
	vfe_wm_set_slot(vfe, output, 1);

	vfe_reg_update_bits(vfe, VFE_IRQ_MASK_0, 0, VFE_IRQ_0_WM_DONE(wm));
	vfe_reg_update_bits(vfe, VFE_IRQ_MASK_1, 0, VFE_IRQ_1_VIOLATION |
			    VFE_IRQ_1_WM_OVERFLOW(wm) | VFE_IRQ_1_RDIn_REG_UPDATE(rdi));

	writel(VFE_BUS_CMD_RELOAD_WM(wm), vfe->base + VFE_BUS_CMD);
	writel(VFE_WM_CFG_FRAME_BASED | VFE_WM_CFG_EN, vfe->base + VFE_WM_CFG(wm));
	vfe_reg_update(vfe, line->id);
}

static int vfe_3_3_enable(struct vfe_line *line)
{
	const struct v4l2_pix_format_mplane *pix = &line->video_out.active_fmt.fmt.pix_mp;
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_output *output = &line->output;
	struct device *dev = vfe->camss->dev;
	unsigned long flags;
	int wm;

	output->v3.scratch_size = PAGE_ALIGN(pix->plane_fmt[0].sizeimage);
	output->v3.scratch = dma_alloc_attrs(dev, output->v3.scratch_size,
					     &output->v3.scratch_addr, GFP_KERNEL,
					     DMA_ATTR_NO_KERNEL_MAPPING);
	if (!output->v3.scratch)
		return -ENOMEM;

	spin_lock_irqsave(&vfe->output_lock, flags);

	wm = vfe_reserve_wm(vfe, line->id);
	if (wm < 0) {
		spin_unlock_irqrestore(&vfe->output_lock, flags);
		dma_free_attrs(dev, output->v3.scratch_size, output->v3.scratch,
			       output->v3.scratch_addr, DMA_ATTR_NO_KERNEL_MAPPING);
		output->v3.scratch = NULL;
		return wm;
	}

	output->wm_num = 1;
	output->wm_idx[0] = wm;
	output->sequence = 0;
	output->wait_reg_update = 0;
	output->state = VFE_OUTPUT_CONTINUOUS;
	reinit_completion(&output->reg_update);

	vfe_line_start(line);
	vfe->was_streaming = 1;

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	return 0;
}

/* Stop at the end of a frame, the next start of a frame latches it */
static void vfe_line_stop(struct vfe_device *vfe, struct vfe_line *line)
{
	struct vfe_output *output = &line->output;

	writel(VFE_WM_CFG_FRAME_BASED, vfe->base + VFE_WM_CFG(output->wm_idx[0]));
	output->state = VFE_OUTPUT_IDLE;
	output->wait_reg_update = 1;
	vfe_reg_update(vfe, line->id);
}

static int vfe_3_3_disable(struct vfe_line *line)
{
	struct vfe_device *vfe = to_vfe(line);
	struct vfe_output *output = &line->output;
	u8 wm = output->wm_idx[0];
	unsigned long flags;
	bool recovering;

	spin_lock_irqsave(&vfe->output_lock, flags);
	recovering = output->state == VFE_OUTPUT_IDLE;
	output->state = recovering ? VFE_OUTPUT_OFF : VFE_OUTPUT_STOPPING;
	spin_unlock_irqrestore(&vfe->output_lock, flags);

	cancel_work_sync(&vfe->recover_work);

	/* There is no frame to wait for after an overflow */
	if (!recovering &&
	    !wait_for_completion_timeout(&output->reg_update,
					 msecs_to_jiffies(VFE_STOP_TIMEOUT_MS)))
		dev_warn(vfe->camss->dev, "VFE%d: no frame to stop RDI%d at\n",
			 vfe->id, line->id);

	spin_lock_irqsave(&vfe->output_lock, flags);

	/* In case that no frame came, otherwise it is off already */
	writel(VFE_WM_CFG_FRAME_BASED, vfe->base + VFE_WM_CFG(wm));
	vfe_reg_update_bits(vfe, VFE_IRQ_MASK_0, VFE_IRQ_0_WM_DONE(wm), 0);
	vfe_reg_update_bits(vfe, VFE_IRQ_MASK_1, VFE_IRQ_1_WM_OVERFLOW(wm) |
			    VFE_IRQ_1_RDIn_REG_UPDATE(line->id), 0);
	vfe_reg_update_bits(vfe, VFE_RDIn_CFG(line->id), VFE_RDIn_CFG_EN, 0);

	vfe_release_wm(vfe, wm);
	output->state = VFE_OUTPUT_OFF;

	spin_unlock_irqrestore(&vfe->output_lock, flags);

	dma_free_attrs(vfe->camss->dev, output->v3.scratch_size, output->v3.scratch,
		       output->v3.scratch_addr, DMA_ATTR_NO_KERNEL_MAPPING);
	output->v3.scratch = NULL;

	return 0;
}

static int vfe_halt(struct vfe_device *vfe)
{
	u32 val;
	int ret;

	writel(VFE_AXI_CMD_HALT, vfe->base + VFE_AXI_CMD);
	ret = readl_poll_timeout(vfe->base + VFE_AXI_STATUS, val,
				 val & VFE_AXI_STATUS_HALTED, 10,
				 VFE_AXI_HALT_TIMEOUT_US);
	if (ret)
		dev_err(vfe->camss->dev, "VFE halt timeout\n");

	/*
	 * An overflow leaves the bus interface busy. The system hangs when the
	 * power goes with that, so reset it before the halt is released.
	 */
	ret = vfe_reset(vfe);
	writel(0, vfe->base + VFE_AXI_CMD);

	return ret;
}

static void vfe_isr_wm_done(struct vfe_device *vfe, u8 wm)
{
	struct camss_buffer *buf;
	struct vfe_output *output;
	struct vfe_line *line;
	u64 ts = ktime_get_ns();
	unsigned int slot;

	guard(spinlock_irqsave)(&vfe->output_lock);

	if (vfe->wm_output_map[wm] == VFE_LINE_NONE)
		return;

	line = &vfe->line[vfe->wm_output_map[wm]];
	output = &line->output;
	if (output->state != VFE_OUTPUT_CONTINUOUS &&
	    output->state != VFE_OUTPUT_STOPPING)
		return;

	/* The bit tells the one that is being written, the other one is done */
	slot = !(readl_relaxed(vfe->base + VFE_BUS_PING_PONG_STATUS) & BIT(wm));

	buf = output->buf[slot];
	if (output->state == VFE_OUTPUT_STOPPING) {
		output->buf[slot] = NULL;
		vfe_line_stop(vfe, line);
	} else {
		vfe_wm_set_slot(vfe, output, slot);
	}

	if (buf) {
		buf->vb.vb2_buf.timestamp = ts;
		buf->vb.sequence = output->sequence;
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
	}
	output->sequence++;
}

static void vfe_isr_reg_update(struct vfe_device *vfe, enum vfe_line_id line_id)
{
	struct vfe_output *output = &vfe->line[line_id].output;

	guard(spinlock_irqsave)(&vfe->output_lock);

	if (output->wait_reg_update) {
		output->wait_reg_update = 0;
		complete(&output->reg_update);
	}
}

/*
 * Nothing comes out of a write master any more after an overflow, until it is
 * reset. Start it again with the buffers that it had.
 */
static void vfe_recover_work(struct work_struct *work)
{
	struct vfe_device *vfe = container_of(work, struct vfe_device, recover_work);
	struct vfe_line *line = &vfe->line[VFE_LINE_RDI0];
	struct vfe_output *output = &line->output;
	int i;

	if (vfe_halt(vfe))
		return;

	guard(spinlock_irqsave)(&vfe->output_lock);

	/* It is being stopped */
	if (output->state != VFE_OUTPUT_IDLE)
		return;

	for (i = ARRAY_SIZE(output->buf) - 1; i >= 0; i--) {
		if (output->buf[i])
			list_add(&output->buf[i]->queue, &output->pending_bufs);
		output->buf[i] = NULL;
	}

	/* The frame that is lost */
	output->sequence++;
	output->state = VFE_OUTPUT_CONTINUOUS;
	vfe_line_start(line);
}

static void vfe_isr_wm_overflow(struct vfe_device *vfe, u8 wm)
{
	struct vfe_output *output;

	dev_err_ratelimited(vfe->camss->dev, "VFE write master %d overflow\n", wm);

	guard(spinlock_irqsave)(&vfe->output_lock);

	/* It comes back all the time until the next start, once is enough */
	vfe_reg_update_bits(vfe, VFE_IRQ_MASK_1, VFE_IRQ_1_WM_OVERFLOW(wm), 0);

	if (vfe->wm_output_map[wm] == VFE_LINE_NONE)
		return;

	output = &vfe->line[vfe->wm_output_map[wm]].output;
	if (output->state != VFE_OUTPUT_CONTINUOUS)
		return;

	/* Leave the buffers alone until then */
	output->state = VFE_OUTPUT_IDLE;
	schedule_work(&vfe->recover_work);
}

static irqreturn_t vfe_isr(int irq, void *dev)
{
	struct vfe_device *vfe = dev;
	u32 status0, status1;
	int i;

	status0 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_0);
	status1 = readl_relaxed(vfe->base + VFE_IRQ_STATUS_1);
	writel_relaxed(status0, vfe->base + VFE_IRQ_CLEAR_0);
	writel_relaxed(status1, vfe->base + VFE_IRQ_CLEAR_1);
	writel(VFE_IRQ_CMD_GLOBAL_CLEAR, vfe->base + VFE_IRQ_CMD);

	if (status1 & VFE_IRQ_1_RESET_ACK)
		vfe_isr_reset_ack(vfe);

	if (status1 & VFE_IRQ_1_VIOLATION)
		dev_err_ratelimited(vfe->camss->dev, "VFE violation 0x%08x\n",
				    readl_relaxed(vfe->base + VFE_VIOLATION_STATUS));

	for (i = 0; i < vfe->res->line_num; i++)
		if (status1 & VFE_IRQ_1_RDIn_REG_UPDATE(i))
			vfe_isr_reg_update(vfe, i);

	for (i = 0; i < ARRAY_SIZE(vfe->wm_output_map); i++) {
		if (status1 & VFE_IRQ_1_WM_OVERFLOW(i))
			vfe_isr_wm_overflow(vfe, i);
		if (status0 & VFE_IRQ_0_WM_DONE(i))
			vfe_isr_wm_done(vfe, i);
	}

	return IRQ_HANDLED;
}

static int vfe_queue_buffer(struct camss_video *vid, struct camss_buffer *buf)
{
	struct vfe_line *line = container_of(vid, struct vfe_line, video_out);
	struct vfe_device *vfe = to_vfe(line);

	guard(spinlock_irqsave)(&vfe->output_lock);
	vfe_buf_add_pending(&line->output, buf);

	return 0;
}

static int vfe_flush(struct camss_video *vid, enum vb2_buffer_state state)
{
	struct vfe_line *line = container_of(vid, struct vfe_line, video_out);
	int ret = vfe_flush_buffers(vid, state);

	line->output.buf[0] = NULL;
	line->output.buf[1] = NULL;

	return ret;
}

static const struct camss_video_ops vfe_video_ops_3_3 = {
	.queue_buffer = vfe_queue_buffer,
	.flush_buffers = vfe_flush,
};

/* The driver core attached the only power domain, runtime PM drives it */
static int vfe_3_3_pm_domain_on(struct vfe_device *vfe)
{
	return 0;
}

static void vfe_3_3_pm_domain_off(struct vfe_device *vfe)
{
}

static void vfe_subdev_init(struct device *dev, struct vfe_device *vfe)
{
	vfe->video_ops = vfe_video_ops_3_3;
	INIT_WORK(&vfe->recover_work, vfe_recover_work);
}

const struct vfe_hw_ops vfe_ops_3_3 = {
	.global_reset = vfe_global_reset,
	.hw_version = vfe_hw_version,
	.isr = vfe_isr,
	.pm_domain_off = vfe_3_3_pm_domain_off,
	.pm_domain_on = vfe_3_3_pm_domain_on,
	.subdev_init = vfe_subdev_init,
	.vfe_disable = vfe_3_3_disable,
	.vfe_enable = vfe_3_3_enable,
	.vfe_halt = vfe_halt,
};
