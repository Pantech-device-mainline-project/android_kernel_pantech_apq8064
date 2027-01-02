// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2013 Red Hat
 * Author: Rob Clark <robdclark@gmail.com>
 */

#include <linux/interconnect.h>
#include <linux/math64.h>
#include <linux/sizes.h>

#include <drm/drm_crtc.h>
#include <drm/drm_flip_work.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_managed.h>
#include <drm/drm_mode.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>

#include "mdp4_kms.h"
#include "msm_gem.h"

/*
 * What the vendor kernel asks for with a large panel, whatever the planes: the
 * DMA underflows when the memory is too slow.
 */
#define MDP4_PEAK_BW	MBps_to_icc(2000)

/* It keeps this apart from the others, plus 15 %, in steps of this size */
#define MDP4_AVG_BW_STEP	SZ_64M

/* How long after a frame a command mode panel is left to its own memory */
#define MDP4_IDLE_MS		100

struct mdp4_crtc {
	struct drm_crtc base;
	char name[8];
	int ovlp;
	enum mdp4_dma dma;
	bool enabled;

	/* which mixer/encoder we route output to: */
	int mixer;

	struct {
		spinlock_t lock;
		bool stale;
		uint32_t width, height;
		uint32_t x, y;

		/* next cursor to scan-out: */
		uint32_t next_iova;
		struct drm_gem_object *next_bo;

		/* current cursor being scanned out: */
		struct drm_gem_object *scanout_bo;
	} cursor;


	/* if there is a pending flip, these will be non-null: */
	struct drm_pending_vblank_event *event;

	/* Bits have been flushed at the last commit,
	 * used to decide if a vsync has happened since last commit.
	 */
	u32 flushed_mask;

#define PENDING_CURSOR 0x1
#define PENDING_FLIP   0x2
	atomic_t pending;

	/* for unref'ing cursor bo's after scanout completes: */
	struct drm_flip_work unref_cursor_work;

	struct mdp_irq vblank;
	struct mdp_irq err;

	/* The way to the memory, optional */
	struct icc_path *icc_path;
	u32 avg_bw;
	unsigned long avg_bw_used;

	/*
	 * Command mode: each frame is started by software, and is complete
	 * when the DMA has sent it to the panel.
	 */
	bool cmd_mode;
	atomic_t kicked;
	struct mdp_irq dma_done;
	wait_queue_head_t dma_done_wq;

	/* Between the frames the clocks and the bandwidth are let go */
	struct delayed_work idle_work;
	bool idle;
};
#define to_mdp4_crtc(x) container_of(x, struct mdp4_crtc, base)

static struct mdp4_kms *get_kms(struct drm_crtc *crtc)
{
	struct msm_drm_private *priv = crtc->dev->dev_private;
	return to_mdp4_kms(to_mdp_kms(priv->kms));
}

static void request_pending(struct drm_crtc *crtc, uint32_t pending)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);

	atomic_or(pending, &mdp4_crtc->pending);
	mdp_irq_register(&get_kms(crtc)->base, &mdp4_crtc->vblank);
}

static void mdp4_crtc_idle_work(struct work_struct *work)
{
	struct mdp4_crtc *mdp4_crtc = container_of(to_delayed_work(work),
						   struct mdp4_crtc, idle_work);
	struct mdp4_kms *mdp4_kms = get_kms(&mdp4_crtc->base);

	/* The transfer or the TE that completes the flip is still to come */
	if (atomic_read(&mdp4_crtc->kicked) || atomic_read(&mdp4_crtc->pending)) {
		schedule_delayed_work(&mdp4_crtc->idle_work,
				      msecs_to_jiffies(MDP4_IDLE_MS));
		return;
	}

	/* The last interrupt may not have left the registers yet */
	synchronize_irq(mdp4_kms->base.base.irq);

	mdp4_disable(mdp4_kms);
	icc_set_bw(mdp4_crtc->icc_path, 0, 0);
	mdp4_crtc->idle = true;
}

/* Before anything of a frame, the commits of a CRTC do not overlap */
static void mdp4_crtc_leave_idle(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);

	cancel_delayed_work_sync(&mdp4_crtc->idle_work);
	if (!mdp4_crtc->idle)
		return;

	icc_set_bw(mdp4_crtc->icc_path, mdp4_crtc->avg_bw, MDP4_PEAK_BW);
	mdp4_enable(get_kms(crtc));
	mdp4_crtc->idle = false;
}

static void crtc_flush(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);
	struct drm_plane *plane;
	uint32_t flush = 0;

	drm_atomic_crtc_for_each_plane(plane, crtc) {
		enum mdp4_pipe pipe_id = mdp4_plane_pipe(plane);
		flush |= pipe2flush(pipe_id);
	}

	flush |= ovlp2flush(mdp4_crtc->ovlp);

	DBG("%s: flush=%08x", mdp4_crtc->name, flush);

	mdp4_crtc->flushed_mask = flush;

	mdp4_write(mdp4_kms, REG_MDP4_OVERLAY_FLUSH, flush);
}

/* if file!=NULL, this is preclose potential cancel-flip path */
static void complete_flip(struct drm_crtc *crtc, struct drm_file *file)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct drm_device *dev = crtc->dev;
	struct drm_pending_vblank_event *event;
	unsigned long flags;

	spin_lock_irqsave(&dev->event_lock, flags);
	event = mdp4_crtc->event;
	if (event) {
		mdp4_crtc->event = NULL;
		DBG("%s: send event: %p", mdp4_crtc->name, event);
		drm_crtc_send_vblank_event(crtc, event);
	}
	spin_unlock_irqrestore(&dev->event_lock, flags);
}

static void unref_cursor_worker(struct drm_flip_work *work, void *val)
{
	struct mdp4_crtc *mdp4_crtc =
		container_of(work, struct mdp4_crtc, unref_cursor_work);
	struct mdp4_kms *mdp4_kms = get_kms(&mdp4_crtc->base);
	struct msm_kms *kms = &mdp4_kms->base.base;

	msm_gem_unpin_iova(val, kms->vm);
	drm_gem_object_put(val);
}

/* statically (for now) map planes to mixer stage (z-order): */
static const int idxs[] = {
		[VG1]  = 1,
		[VG2]  = 2,
		[RGB1] = 0,
		[RGB2] = 0,
		[RGB3] = 0,
		[VG3]  = 3,
		[VG4]  = 4,

};

/*
 * The mixer waits forever for the pixels that the base stage does not have.
 * If no plane covers the screen there, put the border fill below them all: it
 * is black, and takes the place of a pipe that has no plane.
 */
static bool needs_border(struct drm_crtc *crtc)
{
	const struct drm_display_mode *mode = &crtc->state->adjusted_mode;
	struct drm_plane *plane;

	if (get_kms(crtc)->rev < 2)
		return false;

	drm_atomic_crtc_for_each_plane(plane, crtc) {
		const struct drm_plane_state *state = plane->state;

		if (idxs[mdp4_plane_pipe(plane)] == 0 && state->visible &&
		    drm_rect_width(&state->dst) == mode->hdisplay &&
		    drm_rect_height(&state->dst) == mode->vdisplay)
			return false;
	}

	return true;
}

/* setup mixer config, for which we need to consider all crtc's and
 * the planes attached to them
 *
 * TODO may possibly need some extra locking here
 */
static void setup_mixer(struct mdp4_kms *mdp4_kms)
{
	struct drm_mode_config *config = &mdp4_kms->dev->mode_config;
	struct drm_crtc *crtc;
	uint32_t mixer_cfg = 0;
	static const enum mdp_mixer_stage_id stages[] = {
			STAGE_BASE, STAGE0, STAGE1, STAGE2, STAGE3,
	};
	int border;

	list_for_each_entry(crtc, &config->crtc_list, head) {
		struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
		struct drm_plane *plane;

		if (!crtc->state->active)
			continue;

		border = needs_border(crtc);
		if (border)
			mixer_cfg = mixercfg(mixer_cfg, mdp4_crtc->mixer,
					mdp4_crtc->mixer ? VG3 : RGB3, STAGE_BASE);

		drm_atomic_crtc_for_each_plane(plane, crtc) {
			enum mdp4_pipe pipe_id = mdp4_plane_pipe(plane);
			int idx = idxs[pipe_id] + border;

			if (!plane->state->visible)
				continue;

			mixer_cfg = mixercfg(mixer_cfg, mdp4_crtc->mixer,
					pipe_id, stages[idx]);
		}
	}

	mdp4_write(mdp4_kms, REG_MDP4_LAYERMIXER_IN_CFG, mixer_cfg);
}

static void blend_setup(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);
	struct drm_plane *plane;
	int i, ovlp = mdp4_crtc->ovlp;
	int border = needs_border(crtc);
	bool alpha[4]= { false, false, false, false };

	mdp4_write(mdp4_kms, REG_MDP4_OVLP_TRANSP_LOW0(ovlp), 0);
	mdp4_write(mdp4_kms, REG_MDP4_OVLP_TRANSP_LOW1(ovlp), 0);
	mdp4_write(mdp4_kms, REG_MDP4_OVLP_TRANSP_HIGH0(ovlp), 0);
	mdp4_write(mdp4_kms, REG_MDP4_OVLP_TRANSP_HIGH1(ovlp), 0);

	drm_atomic_crtc_for_each_plane(plane, crtc) {
		enum mdp4_pipe pipe_id = mdp4_plane_pipe(plane);
		int idx = idxs[pipe_id] + border;
		if (idx > 0 && plane->state->visible) {
			const struct msm_format *format =
					msm_framebuffer_format(plane->state->fb);
			alpha[idx-1] = format->alpha_enable;
		}
	}

	for (i = 0; i < 4; i++) {
		uint32_t op;

		if (alpha[i]) {
			op = MDP4_OVLP_STAGE_OP_FG_ALPHA(FG_PIXEL) |
					MDP4_OVLP_STAGE_OP_BG_ALPHA(FG_PIXEL) |
					MDP4_OVLP_STAGE_OP_BG_INV_ALPHA;
		} else {
			op = MDP4_OVLP_STAGE_OP_FG_ALPHA(FG_CONST) |
					MDP4_OVLP_STAGE_OP_BG_ALPHA(BG_CONST);
		}

		mdp4_write(mdp4_kms, REG_MDP4_OVLP_STAGE_FG_ALPHA(ovlp, i), 0xff);
		mdp4_write(mdp4_kms, REG_MDP4_OVLP_STAGE_BG_ALPHA(ovlp, i), 0x00);
		mdp4_write(mdp4_kms, REG_MDP4_OVLP_STAGE_OP(ovlp, i), op);
		mdp4_write(mdp4_kms, REG_MDP4_OVLP_STAGE_CO3(ovlp, i), 1);
		mdp4_write(mdp4_kms, REG_MDP4_OVLP_STAGE_TRANSP_LOW0(ovlp, i), 0);
		mdp4_write(mdp4_kms, REG_MDP4_OVLP_STAGE_TRANSP_LOW1(ovlp, i), 0);
		mdp4_write(mdp4_kms, REG_MDP4_OVLP_STAGE_TRANSP_HIGH0(ovlp, i), 0);
		mdp4_write(mdp4_kms, REG_MDP4_OVLP_STAGE_TRANSP_HIGH1(ovlp, i), 0);
	}

	setup_mixer(mdp4_kms);
}

static void mdp4_crtc_mode_set_nofb(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);
	enum mdp4_dma dma = mdp4_crtc->dma;
	int ovlp = mdp4_crtc->ovlp;
	struct drm_display_mode *mode;
	struct drm_encoder *encoder;

	if (WARN_ON(!crtc->state))
		return;

	mode = &crtc->state->adjusted_mode;

	DBG("%s: set mode: " DRM_MODE_FMT,
			mdp4_crtc->name, DRM_MODE_ARG(mode));

	mdp4_crtc->cmd_mode = false;
	drm_for_each_encoder_mask(encoder, crtc->dev, crtc->state->encoder_mask)
		if (encoder->encoder_type == DRM_MODE_ENCODER_DSI)
			mdp4_crtc->cmd_mode = mdp4_kms->dsi_cmd_mode;

	/*
	 * In video mode DMA_DONE comes with each refresh. In command mode it
	 * only comes for the frames that are sent, so use the read pointer,
	 * which follows the TE signal of the panel.
	 */
	mdp4_crtc->vblank.irqmask = mdp4_crtc->cmd_mode ?
			MDP4_IRQ_PRIMARY_RDPTR : dma2irq(dma);

	mdp4_write(mdp4_kms, REG_MDP4_DMA_SRC_SIZE(dma),
			MDP4_DMA_SRC_SIZE_WIDTH(mode->hdisplay) |
			MDP4_DMA_SRC_SIZE_HEIGHT(mode->vdisplay));

	/* take data from pipe: */
	mdp4_write(mdp4_kms, REG_MDP4_DMA_SRC_BASE(dma), 0);
	mdp4_write(mdp4_kms, REG_MDP4_DMA_SRC_STRIDE(dma), 0);
	mdp4_write(mdp4_kms, REG_MDP4_DMA_DST_SIZE(dma),
			MDP4_DMA_DST_SIZE_WIDTH(0) |
			MDP4_DMA_DST_SIZE_HEIGHT(0));

	mdp4_write(mdp4_kms, REG_MDP4_OVLP_BASE(ovlp), 0);
	mdp4_write(mdp4_kms, REG_MDP4_OVLP_SIZE(ovlp),
			MDP4_OVLP_SIZE_WIDTH(mode->hdisplay) |
			MDP4_OVLP_SIZE_HEIGHT(mode->vdisplay));
	mdp4_write(mdp4_kms, REG_MDP4_OVLP_STRIDE(ovlp), 0);

	mdp4_write(mdp4_kms, REG_MDP4_OVLP_CFG(ovlp), 1);

	if (dma == DMA_E) {
		mdp4_write(mdp4_kms, REG_MDP4_DMA_E_QUANT(0), 0x00ff0000);
		mdp4_write(mdp4_kms, REG_MDP4_DMA_E_QUANT(1), 0x00ff0000);
		mdp4_write(mdp4_kms, REG_MDP4_DMA_E_QUANT(2), 0x00ff0000);
	}
}

static void mdp4_crtc_atomic_disable(struct drm_crtc *crtc,
				     struct drm_atomic_commit *state)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);
	unsigned long flags;

	DBG("%s", mdp4_crtc->name);

	if (WARN_ON(!mdp4_crtc->enabled))
		return;

	mdp4_crtc_leave_idle(crtc);

	/* Disable/save vblank irq handling before power is disabled */
	drm_crtc_vblank_off(crtc);

	mdp_irq_unregister(&mdp4_kms->base, &mdp4_crtc->err);
	mdp4_disable(mdp4_kms);
	icc_set_bw(mdp4_crtc->icc_path, 0, 0);
	mdp4_crtc->avg_bw = 0;

	if (crtc->state->event && !crtc->state->active) {
		WARN_ON(mdp4_crtc->event);
		spin_lock_irqsave(&mdp4_kms->dev->event_lock, flags);
		drm_crtc_send_vblank_event(crtc, crtc->state->event);
		crtc->state->event = NULL;
		spin_unlock_irqrestore(&mdp4_kms->dev->event_lock, flags);
	}

	mdp4_crtc->enabled = false;
}

static void mdp4_crtc_atomic_enable(struct drm_crtc *crtc,
				    struct drm_atomic_commit *state)
{
	/* The TE would keep the clocks on for that long after a frame */
	const struct drm_vblank_crtc_config cmd_mode_config = {
		.offdelay_ms = MDP4_IDLE_MS,
	};
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);

	DBG("%s", mdp4_crtc->name);

	if (WARN_ON(mdp4_crtc->enabled))
		return;

	icc_set_bw(mdp4_crtc->icc_path, mdp4_crtc->avg_bw, MDP4_PEAK_BW);
	mdp4_enable(mdp4_kms);

	/* Restore vblank irq handling after power is enabled */
	if (mdp4_crtc->cmd_mode)
		drm_crtc_vblank_on_config(crtc, &cmd_mode_config);
	else
		drm_crtc_vblank_on(crtc);

	mdp_irq_register(&mdp4_kms->base, &mdp4_crtc->err);

	crtc_flush(crtc);

	mdp4_crtc->enabled = true;
}

static int mdp4_crtc_atomic_check(struct drm_crtc *crtc,
		struct drm_atomic_commit *state)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	DBG("%s: check", mdp4_crtc->name);
	// TODO anything else to check?
	return 0;
}

static void mdp4_crtc_atomic_begin(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	DBG("%s: begin", mdp4_crtc->name);
}

/* What the planes read, the arbiter of the memory puts that first */
static void mdp4_crtc_set_bw(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	unsigned int fps = drm_mode_vrefresh(&crtc->state->adjusted_mode);
	struct drm_plane *plane;
	u64 bw = 0;
	u32 avg_bw;

	if (!mdp4_crtc->icc_path || !crtc->state->active)
		return;

	drm_atomic_crtc_for_each_plane(plane, crtc) {
		const struct drm_plane_state *state = plane->state;
		unsigned int src_h = drm_rect_height(&state->src) >> 16;
		unsigned int dst_h = drm_rect_height(&state->dst);
		u64 plane_bw;

		if (!state->visible)
			continue;

		plane_bw = (u64)(drm_rect_width(&state->src) >> 16) * src_h * fps;
		plane_bw *= state->fb->format->is_yuv ? 2 : state->fb->format->cpp[0];
		if (src_h > dst_h)
			plane_bw = div_u64(plane_bw * src_h, dst_h);
		bw += plane_bw;
	}

	bw = DIV_ROUND_UP_ULL(div_u64(bw * 115, 100), MDP4_AVG_BW_STEP);
	avg_bw = min_t(u64, div_u64(bw * MDP4_AVG_BW_STEP, 1000), MDP4_PEAK_BW);
	if (avg_bw >= mdp4_crtc->avg_bw)
		mdp4_crtc->avg_bw_used = jiffies;

	/* A change takes some ms, do not follow layers that come and go */
	if (avg_bw == mdp4_crtc->avg_bw ||
	    (avg_bw < mdp4_crtc->avg_bw &&
	     time_before(jiffies, mdp4_crtc->avg_bw_used + HZ)))
		return;

	mdp4_crtc->avg_bw = avg_bw;
	icc_set_bw(mdp4_crtc->icc_path, avg_bw, MDP4_PEAK_BW);
}

static void mdp4_crtc_atomic_flush(struct drm_crtc *crtc,
				   struct drm_atomic_commit *state)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct drm_device *dev = crtc->dev;
	unsigned long flags;

	DBG("%s: event: %p", mdp4_crtc->name, crtc->state->event);

	WARN_ON(mdp4_crtc->event);

	spin_lock_irqsave(&dev->event_lock, flags);
	mdp4_crtc->event = crtc->state->event;
	crtc->state->event = NULL;
	spin_unlock_irqrestore(&dev->event_lock, flags);

	mdp4_crtc_set_bw(crtc);
	blend_setup(crtc);
	crtc_flush(crtc);

	/* In command mode the start of the transfer completes the flip */
	if (!mdp4_crtc->cmd_mode)
		request_pending(crtc, PENDING_FLIP);
}

#define CURSOR_WIDTH 64
#define CURSOR_HEIGHT 64

/* called from IRQ to update cursor related registers (if needed).  The
 * cursor registers, other than x/y position, appear not to be double
 * buffered, and changing them other than from vblank seems to trigger
 * underflow.
 */
static void update_cursor(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);
	struct msm_kms *kms = &mdp4_kms->base.base;
	enum mdp4_dma dma = mdp4_crtc->dma;
	unsigned long flags;

	spin_lock_irqsave(&mdp4_crtc->cursor.lock, flags);
	if (mdp4_crtc->cursor.stale) {
		struct drm_gem_object *next_bo = mdp4_crtc->cursor.next_bo;
		struct drm_gem_object *prev_bo = mdp4_crtc->cursor.scanout_bo;
		uint64_t iova = mdp4_crtc->cursor.next_iova;

		if (next_bo) {
			/* take a obj ref + iova ref when we start scanning out: */
			drm_gem_object_get(next_bo);
			msm_gem_get_and_pin_iova(next_bo, kms->vm, &iova);

			/* enable cursor: */
			mdp4_write(mdp4_kms, REG_MDP4_DMA_CURSOR_SIZE(dma),
					MDP4_DMA_CURSOR_SIZE_WIDTH(mdp4_crtc->cursor.width) |
					MDP4_DMA_CURSOR_SIZE_HEIGHT(mdp4_crtc->cursor.height));
			mdp4_write(mdp4_kms, REG_MDP4_DMA_CURSOR_BASE(dma), iova);
			mdp4_write(mdp4_kms, REG_MDP4_DMA_CURSOR_BLEND_CONFIG(dma),
					MDP4_DMA_CURSOR_BLEND_CONFIG_FORMAT(CURSOR_ARGB) |
					MDP4_DMA_CURSOR_BLEND_CONFIG_CURSOR_EN);
		} else {
			/* disable cursor: */
			mdp4_write(mdp4_kms, REG_MDP4_DMA_CURSOR_BASE(dma),
					mdp4_kms->blank_cursor_iova);
		}

		/* and drop the iova ref + obj rev when done scanning out: */
		if (prev_bo)
			drm_flip_work_queue(&mdp4_crtc->unref_cursor_work, prev_bo);

		mdp4_crtc->cursor.scanout_bo = next_bo;
		mdp4_crtc->cursor.stale = false;
	}

	mdp4_write(mdp4_kms, REG_MDP4_DMA_CURSOR_POS(dma),
			MDP4_DMA_CURSOR_POS_X(mdp4_crtc->cursor.x) |
			MDP4_DMA_CURSOR_POS_Y(mdp4_crtc->cursor.y));

	spin_unlock_irqrestore(&mdp4_crtc->cursor.lock, flags);
}

static int mdp4_crtc_cursor_set(struct drm_crtc *crtc,
		struct drm_file *file_priv, uint32_t handle,
		uint32_t width, uint32_t height)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);
	struct msm_kms *kms = &mdp4_kms->base.base;
	struct drm_device *dev = crtc->dev;
	struct drm_gem_object *cursor_bo, *old_bo;
	unsigned long flags;
	uint64_t iova;
	int ret;

	/* It would not move without a new frame, let userspace draw it */
	if (mdp4_crtc->cmd_mode)
		return -ENXIO;

	if ((width > CURSOR_WIDTH) || (height > CURSOR_HEIGHT)) {
		DRM_DEV_ERROR(dev->dev, "bad cursor size: %dx%d\n", width, height);
		return -EINVAL;
	}

	if (handle) {
		cursor_bo = drm_gem_object_lookup(file_priv, handle);
		if (!cursor_bo)
			return -ENOENT;
	} else {
		cursor_bo = NULL;
	}

	if (cursor_bo) {
		ret = msm_gem_get_and_pin_iova(cursor_bo, kms->vm, &iova);
		if (ret)
			goto fail;
	} else {
		iova = 0;
	}

	spin_lock_irqsave(&mdp4_crtc->cursor.lock, flags);
	old_bo = mdp4_crtc->cursor.next_bo;
	mdp4_crtc->cursor.next_bo   = cursor_bo;
	mdp4_crtc->cursor.next_iova = iova;
	mdp4_crtc->cursor.width     = width;
	mdp4_crtc->cursor.height    = height;
	mdp4_crtc->cursor.stale     = true;
	spin_unlock_irqrestore(&mdp4_crtc->cursor.lock, flags);

	if (old_bo) {
		/* drop our previous reference: */
		drm_flip_work_queue(&mdp4_crtc->unref_cursor_work, old_bo);
	}

	request_pending(crtc, PENDING_CURSOR);

	return 0;

fail:
	drm_gem_object_put(cursor_bo);
	return ret;
}

static int mdp4_crtc_cursor_move(struct drm_crtc *crtc, int x, int y)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	unsigned long flags;

	spin_lock_irqsave(&mdp4_crtc->cursor.lock, flags);
	mdp4_crtc->cursor.x = x;
	mdp4_crtc->cursor.y = y;
	spin_unlock_irqrestore(&mdp4_crtc->cursor.lock, flags);

	crtc_flush(crtc);
	request_pending(crtc, PENDING_CURSOR);

	return 0;
}

static const struct drm_crtc_funcs mdp4_crtc_funcs = {
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.cursor_set = mdp4_crtc_cursor_set,
	.cursor_move = mdp4_crtc_cursor_move,
	.atomic_create_state = drm_atomic_helper_crtc_create_state,
	.atomic_duplicate_state = drm_atomic_helper_crtc_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_crtc_destroy_state,
	.enable_vblank  = msm_crtc_enable_vblank,
	.disable_vblank = msm_crtc_disable_vblank,
};

static const struct drm_crtc_helper_funcs mdp4_crtc_helper_funcs = {
	.mode_set_nofb = mdp4_crtc_mode_set_nofb,
	.atomic_check = mdp4_crtc_atomic_check,
	.atomic_begin = mdp4_crtc_atomic_begin,
	.atomic_flush = mdp4_crtc_atomic_flush,
	.atomic_enable = mdp4_crtc_atomic_enable,
	.atomic_disable = mdp4_crtc_atomic_disable,
};

static void mdp4_crtc_vblank_irq(struct mdp_irq *irq, uint32_t irqstatus)
{
	struct mdp4_crtc *mdp4_crtc = container_of(irq, struct mdp4_crtc, vblank);
	struct drm_crtc *crtc = &mdp4_crtc->base;
	struct msm_drm_private *priv = crtc->dev->dev_private;
	unsigned pending;

	mdp_irq_unregister(&get_kms(crtc)->base, &mdp4_crtc->vblank);

	pending = atomic_xchg(&mdp4_crtc->pending, 0);

	if (pending & PENDING_FLIP) {
		complete_flip(crtc, NULL);
	}

	if (pending & PENDING_CURSOR) {
		update_cursor(crtc);
		drm_flip_work_commit(&mdp4_crtc->unref_cursor_work, priv->kms->wq);
	}
}

static void mdp4_crtc_err_irq(struct mdp_irq *irq, uint32_t irqstatus)
{
	struct mdp4_crtc *mdp4_crtc = container_of(irq, struct mdp4_crtc, err);
	struct drm_crtc *crtc = &mdp4_crtc->base;
	DBG("%s: error: %08x", mdp4_crtc->name, irqstatus);
	crtc_flush(crtc);
}

static void mdp4_crtc_dma_done_irq(struct mdp_irq *irq, uint32_t irqstatus)
{
	struct mdp4_crtc *mdp4_crtc = container_of(irq, struct mdp4_crtc, dma_done);
	struct drm_crtc *crtc = &mdp4_crtc->base;

	mdp_irq_unregister(&get_kms(crtc)->base, &mdp4_crtc->dma_done);

	/* If the TE did not come first */
	complete_flip(crtc, NULL);

	atomic_set(&mdp4_crtc->kicked, 0);
	wake_up_all(&mdp4_crtc->dma_done_wq);
}

static void mdp4_crtc_wait_for_dma_done(struct drm_crtc *crtc);

/*
 * Whether a frame started now is sent in this refresh of the panel: the
 * transfer starts at a given line after the TE (see the tear check). Without
 * a recent TE it is not.
 */
static bool mdp4_crtc_before_start_pos(struct drm_crtc *crtc)
{
	const struct drm_display_mode *mode = &crtc->state->adjusted_mode;
	u32 lines_per_sec = mode->vtotal * drm_mode_vrefresh(mode);
	u32 start_pos = mdp4_read(get_kms(crtc), REG_MDP4_START_POS_PRIM);
	ktime_t te;

	if (!lines_per_sec)
		return false;

	drm_crtc_vblank_count_and_time(crtc, &te);

	return ktime_us_delta(ktime_get(), te) <
			div_u64((u64)start_pos * USEC_PER_SEC, lines_per_sec);
}

/* Start the transfer of a frame to a command mode panel */
void mdp4_crtc_kickoff(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);

	if (!mdp4_crtc->cmd_mode || !mdp4_crtc->enabled)
		return;

	mdp4_crtc_leave_idle(crtc);
	mdp4_crtc_wait_for_dma_done(crtc);

	atomic_set(&mdp4_crtc->kicked, 1);
	mdp_irq_register(&mdp4_kms->base, &mdp4_crtc->dma_done);

	/* The mixer feeds the DMA, which waits for the tear check */
	mdp4_write(mdp4_kms, mdp4_crtc->ovlp ? REG_MDP4_OVLP1_KICK :
			REG_MDP4_OVLP0_KICK, 0);

	/*
	 * The panel shows the last frame from its own memory, and the transfer
	 * of that is over: its buffers are free already. So complete the flip
	 * at the TE of the refresh that the new frame is sent in, and not at
	 * the end of the transfer, which is most of a refresh later.
	 */
	if (mdp4_crtc_before_start_pos(crtc))
		complete_flip(crtc, NULL);
	else
		request_pending(crtc, PENDING_FLIP);

	schedule_delayed_work(&mdp4_crtc->idle_work,
			      msecs_to_jiffies(MDP4_IDLE_MS));
}

static void mdp4_crtc_wait_for_dma_done(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);

	if (wait_event_timeout(mdp4_crtc->dma_done_wq,
			       !atomic_read(&mdp4_crtc->kicked),
			       msecs_to_jiffies(100)))
		return;

	dev_warn_ratelimited(crtc->dev->dev,
			"%s: frame time out, status=%08x intr=%08x\n",
			mdp4_crtc->name,
			mdp4_read(mdp4_kms, REG_MDP4_DISP_STATUS),
			mdp4_read(mdp4_kms, REG_MDP4_INTR_STATUS));

	mdp_irq_unregister(&mdp4_kms->base, &mdp4_crtc->dma_done);
	atomic_set(&mdp4_crtc->kicked, 0);
	complete_flip(crtc, NULL);
}

static void mdp4_crtc_wait_for_flush_done(struct drm_crtc *crtc)
{
	struct drm_device *dev = crtc->dev;
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);
	wait_queue_head_t *queue = drm_crtc_vblank_waitqueue(crtc);
	int ret;

	ret = drm_crtc_vblank_get(crtc);
	if (ret)
		return;

	ret = wait_event_timeout(*queue,
		!(mdp4_read(mdp4_kms, REG_MDP4_OVERLAY_FLUSH) &
			mdp4_crtc->flushed_mask),
		msecs_to_jiffies(50));
	if (ret <= 0)
		dev_warn(dev->dev, "vblank time out, crtc=%s\n", mdp4_crtc->base.name);

	mdp4_crtc->flushed_mask = 0;

	drm_crtc_vblank_put(crtc);
}

uint32_t mdp4_crtc_vblank(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	return mdp4_crtc->vblank.irqmask;
}

/* set dma config, ie. the format the encoder wants. */
void mdp4_crtc_set_config(struct drm_crtc *crtc, uint32_t config)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);

	mdp4_write(mdp4_kms, REG_MDP4_DMA_CONFIG(mdp4_crtc->dma), config);
}

/* set interface for routing crtc->encoder: */
void mdp4_crtc_set_intf(struct drm_crtc *crtc, enum mdp4_intf intf, int mixer)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);
	struct mdp4_kms *mdp4_kms = get_kms(crtc);
	uint32_t intf_sel;

	intf_sel = mdp4_read(mdp4_kms, REG_MDP4_DISP_INTF_SEL);

	switch (mdp4_crtc->dma) {
	case DMA_P:
		intf_sel &= ~MDP4_DISP_INTF_SEL_PRIM__MASK;
		intf_sel |= MDP4_DISP_INTF_SEL_PRIM(intf);
		break;
	case DMA_S:
		intf_sel &= ~MDP4_DISP_INTF_SEL_SEC__MASK;
		intf_sel |= MDP4_DISP_INTF_SEL_SEC(intf);
		break;
	case DMA_E:
		intf_sel &= ~MDP4_DISP_INTF_SEL_EXT__MASK;
		intf_sel |= MDP4_DISP_INTF_SEL_EXT(intf);
		break;
	}

	if (intf == INTF_DSI_VIDEO) {
		intf_sel &= ~MDP4_DISP_INTF_SEL_DSI_CMD;
		intf_sel |= MDP4_DISP_INTF_SEL_DSI_VIDEO;
	} else if (intf == INTF_DSI_CMD) {
		intf_sel &= ~MDP4_DISP_INTF_SEL_DSI_VIDEO;
		intf_sel |= MDP4_DISP_INTF_SEL_DSI_CMD;
	}

	mdp4_crtc->mixer = mixer;

	blend_setup(crtc);

	DBG("%s: intf_sel=%08x", mdp4_crtc->name, intf_sel);

	mdp4_write(mdp4_kms, REG_MDP4_DISP_INTF_SEL, intf_sel);
}

/* Before anything of the next frame is written */
void mdp4_crtc_prepare_commit(struct drm_crtc *crtc)
{
	struct mdp4_crtc *mdp4_crtc = to_mdp4_crtc(crtc);

	if (!mdp4_crtc->cmd_mode)
		return;

	if (mdp4_crtc->enabled)
		mdp4_crtc_leave_idle(crtc);
	mdp4_crtc_wait_for_dma_done(crtc);
}

void mdp4_crtc_wait_for_commit_done(struct drm_crtc *crtc)
{
	/* In command mode it is the next commit that waits for the transfer */
	if (!to_mdp4_crtc(crtc)->cmd_mode)
		mdp4_crtc_wait_for_flush_done(crtc);
}

/*
 * A commit is over once its flip is: userspace gets -EBUSY for a flip that
 * comes before that, which is what it does right after it set a mode.
 */
void mdp4_crtc_complete_commit(struct drm_crtc *crtc)
{
	struct drm_crtc_commit *commit = crtc->state->commit;

	if (!to_mdp4_crtc(crtc)->cmd_mode || !crtc->state->active || !commit)
		return;

	if (!wait_for_completion_timeout(&commit->flip_done,
					 msecs_to_jiffies(100)))
		dev_warn_ratelimited(crtc->dev->dev, "%s: flip time out\n",
				     to_mdp4_crtc(crtc)->name);
}

static const char *dma_names[] = {
		"DMA_P", "DMA_S", "DMA_E",
};

static void mdp4_crtc_flip_cleanup(struct drm_device *dev, void *ptr)
{
	struct mdp4_crtc *mdp4_crtc = ptr;

	drm_flip_work_cleanup(&mdp4_crtc->unref_cursor_work);
}

/* initialize crtc */
struct drm_crtc *mdp4_crtc_init(struct drm_device *dev,
		struct drm_plane *plane, int ovlp_id,
		enum mdp4_dma dma_id)
{
	struct drm_crtc *crtc = NULL;
	struct mdp4_crtc *mdp4_crtc;
	int ret;

	mdp4_crtc = drmm_crtc_alloc_with_planes(dev, struct mdp4_crtc, base,
						plane, NULL,
						&mdp4_crtc_funcs, NULL);
	if (IS_ERR(mdp4_crtc))
		return ERR_CAST(mdp4_crtc);

	crtc = &mdp4_crtc->base;

	mdp4_crtc->icc_path = devm_of_icc_get(dev->dev, "mdp0-mem");
	if (PTR_ERR_OR_ZERO(mdp4_crtc->icc_path) == -ENODATA)
		mdp4_crtc->icc_path = NULL;
	if (IS_ERR(mdp4_crtc->icc_path))
		return ERR_CAST(mdp4_crtc->icc_path);

	mdp4_crtc->ovlp = ovlp_id;
	mdp4_crtc->dma = dma_id;

	mdp4_crtc->vblank.irqmask = dma2irq(mdp4_crtc->dma);
	mdp4_crtc->vblank.irq = mdp4_crtc_vblank_irq;

	mdp4_crtc->dma_done.irqmask = dma2irq(mdp4_crtc->dma);
	mdp4_crtc->dma_done.irq = mdp4_crtc_dma_done_irq;
	init_waitqueue_head(&mdp4_crtc->dma_done_wq);
	INIT_DELAYED_WORK(&mdp4_crtc->idle_work, mdp4_crtc_idle_work);

	mdp4_crtc->err.irqmask = dma2err(mdp4_crtc->dma);
	mdp4_crtc->err.irq = mdp4_crtc_err_irq;

	snprintf(mdp4_crtc->name, sizeof(mdp4_crtc->name), "%s:%d",
			dma_names[dma_id], ovlp_id);

	spin_lock_init(&mdp4_crtc->cursor.lock);

	drm_flip_work_init(&mdp4_crtc->unref_cursor_work,
			"unref cursor", unref_cursor_worker);
	ret = drmm_add_action_or_reset(dev, mdp4_crtc_flip_cleanup, mdp4_crtc);
	if (ret)
		return ERR_PTR(ret);

	drm_crtc_helper_add(crtc, &mdp4_crtc_helper_funcs);

	return crtc;
}
