// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2011-2017, The Linux Foundation
 */

#include <linux/bitfield.h>
#include <linux/irq.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/slab.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/platform_device.h>
#include <linux/delay.h>
#include <linux/clk.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include "slimbus.h"

/* Manager registers */
#define	MGR_CFG		0x200
#define	MGR_STATUS	0x204
#define	MGR_INT_EN	0x210
#define	MGR_INT_STAT	0x214
#define	MGR_INT_CLR	0x218
#define	MGR_TX_MSG	0x230
#define	MGR_RX_MSG	0x270
#define	MGR_IE_STAT	0x2F0
#define	MGR_VE_STAT	0x300
#define	MGR_CFG_ENABLE	1

/* Framer registers */
#define	FRM_CFG		0x400
#define	FRM_STAT	0x404
#define	FRM_INT_EN	0x410
#define	FRM_INT_STAT	0x414
#define	FRM_INT_CLR	0x418
#define	FRM_WAKEUP	0x41C
#define	FRM_CLKCTL_DONE	0x420
#define	FRM_IE_STAT	0x430
#define	FRM_VE_STAT	0x440

/* Interface registers */
#define	INTF_CFG	0x600
#define	INTF_STAT	0x604
#define	INTF_INT_EN	0x610
#define	INTF_INT_STAT	0x614
#define	INTF_INT_CLR	0x618
#define	INTF_IE_STAT	0x630
#define	INTF_VE_STAT	0x640

/* Interrupt status bits */
#define	MGR_INT_RECFG_DONE	BIT(24)
#define	MGR_INT_TX_NACKED_2	BIT(25)
#define	MGR_INT_MSG_BUF_CONTE	BIT(26)
#define	MGR_INT_RX_MSG_RCVD	BIT(30)
#define	MGR_INT_TX_MSG_SENT	BIT(31)

/* Framer config register settings */
#define	FRM_ACTIVE	1
#define	CLK_GEAR	7
#define	ROOT_FREQ	11
#define	REF_CLK_GEAR	15
#define	INTR_WAKE	19

#define SLIM_MSG_ASM_FIRST_WORD(l, mt, mc, dt, ad) \
		((l) | ((mt) << 5) | ((mc) << 8) | ((dt) << 15) | ((ad) << 16))

#define SLIM_ROOT_FREQ 24576000
#define QCOM_SLIM_AUTOSUSPEND 1000

/* MAX message size over control channel */
#define SLIM_MSGQ_BUF_LEN	40
#define QCOM_RX_MSGS	32
#define QCOM_LADDR_RETRIES	10

/*
 * The messages of a satellite, that is another processor (the Hexagon of the
 * audio, or that of an external modem) that has ports on the bus and that asks
 * the manager for the channels
 */
#define SLIM_USR_MC_MASTER_CAPABILITY	0x0
#define SLIM_USR_MC_ADDR_QUERY		0xD
#define SLIM_USR_MC_ADDR_REPLY		0xE
#define SLIM_USR_MC_DEFINE_CHAN		0x20
#define SLIM_USR_MC_DEF_ACT_CHAN	0x21
#define SLIM_USR_MC_CHAN_CTRL		0x23
#define SLIM_USR_MC_RECONFIG_NOW	0x24
#define SLIM_USR_MC_GENERIC_ACK		0x25
#define SLIM_USR_MC_REQ_BW		0x28
#define SLIM_USR_MC_CONNECT_SRC		0x2C
#define SLIM_USR_MC_CONNECT_SINK	0x2D
#define SLIM_USR_MC_DISCONNECT_PORT	0x2E

#define SAT_MAGIC_LSB		0xD9
#define SAT_MAGIC_MSB		0xC5
#define SAT_MSG_VER		0x1
#define SAT_MSG_PROT		0x1
#define SAT_ACK_SUCCESS		0x20

#define QC_MANF_ID		0x217
#define QC_PROD_SLAVE		0x10
#define QC_DEVID_SAT1		3
#define QC_DEVID_SAT2		4
#define QCOM_SLIM_NSATS		4

/*
 * The bus always runs in the highest gear while it is awake, with 4 of every
 * 32 slots for the messages. All the segment intervals are multiples of 32
 * slots, so a channel that is placed within a window of 128 slots, that is the
 * interval at 48 kHz, never meets the control space, nor a channel that has
 * other slots of the window. The slower channels waste some slots so, but there
 * is room for 28 channels of 16 bits at 48 kHz.
 */
#define QCOM_SLIM_NCHANS	32
#define QCOM_SLIM_WINDOW	128
#define QCOM_SLIM_SUBFRAME	32
#define QCOM_SLIM_CTRL_WIDTH	4
#define QCOM_SLIM_SUBFRAME_MODE	0x13
#define QCOM_SLIM_SUPERFREQ	4000

/* Who uses a channel, the satellites come after the clients in the kernel */
#define OWNER_LOCAL		0
#define OWNER_SAT(i)		(1 + (i))
#define QCOM_SLIM_NOWNERS	(1 + QCOM_SLIM_NSATS)

#define CFG_PORT(r, v) ((v) ? CFG_PORT_V2(r) : CFG_PORT_V1(r))

/* V2 Component registers */
#define CFG_PORT_V2(r) ((r ## _V2))
#define	COMP_CFG_V2		4
#define	COMP_TRUST_CFG_V2	0x3000

/* V1 Component registers */
#define CFG_PORT_V1(r) ((r ## _V1))
#define	COMP_CFG_V1		0
#define	COMP_TRUST_CFG_V1	0x14

/* Ported generic device registers, they moved with the version, too */
#define	PGD_CFG_V1		0x1000
#define	PGD_CFG_V2		0x800
#define	PGD_OWN_EE_V1(ee)	(0x1020 + (ee) * 16)
#define	PGD_OWN_EE_V2(ee)	(0x300C + (ee) * 0x1000)

/* The execution environment of the applications processor, and its pipes */
#define	EE_APPS			1
#define	EE_APPS_PIPES		GENMASK(22, 17)

/* The BAM behind the ports, which all execution environments share */
#define	BAM_P_TRUST_REG(n)	(0x30 + (n) * 0x80)
#define	BAM_CTRL		0xF80
#define	BAM_SW_RST		BIT(0)
#define	BAM_EN			BIT(1)
#define	BAM_DESC_CNT_TRSHLD	0xF88
#define	BAM_SUMMING_THRESHOLD	0x8000
#define	BAM_IRQ_EN		0xF9C
#define	BAM_NUM_PIPES		0xFBC
#define	BAM_NUM_PIPES_MASK	GENMASK(7, 0)
#define	BAM_TRUST_REG		0xFF0
#define	BAM_TRUST_EE		GENMASK(1, 0)
#define	BAM_TRUST_RST_BLOCK	BIT(7)
#define	BAM_TRUST_VMID		GENMASK(12, 8)
#define	BAM_CNFG_BITS		0xFFC
/* All the workarounds but for BAM_FULL_PIPE */
#define	BAM_CNFG_BITS_DEFAULT	(~BIT(11))

/* Resource group info for manager, and non-ported generic device-components */
#define EE_MGR_RSC_GRP	(1 << 10)
#define EE_NGD_2	(2 << 6)
#define EE_NGD_1	0

struct slim_ctrl_buf {
	void		*base;
	spinlock_t	lock;
	int		head;
	int		tail;
	int		sl_sz;
	int		n;
};

/**
 * struct qcom_slim_chan - Data channel
 * @id: Channel number on the bus
 * @allocated: This entry is in use
 * @owners: Mask of the owners it is active for
 * @define: Mask of the owners that want to activate it
 * @remove: Mask of the owners that want to remove it
 * @scheduled: It has slots
 * @ratem: Segments per superframe
 * @seglen: Slots per segment
 * @offset: First slot
 * @datafmt: Data type and auxiliary format, for the content definition
 */
struct qcom_slim_chan {
	u8			id;
	bool			allocated;
	unsigned long		owners;
	unsigned long		define;
	unsigned long		remove;
	bool			scheduled;
	unsigned int		ratem;
	unsigned int		seglen;
	unsigned int		offset;
	u8			datafmt;
};

struct qcom_slim_sat {
	bool			present;
	u8			laddr;
};

struct qcom_slim_ctrl {
	struct slim_controller  ctrl;
	struct slim_framer	framer;
	struct device		*dev;
	void __iomem		*base;
	void __iomem		*bam;
	void __iomem		*slew_reg;

	struct slim_ctrl_buf	rx;

	/* Protects the only message buffer to the bus */
	struct mutex		tx_lock;
	struct completion	tx_done;
	struct completion	reconf_done;
	int			tx_err;

	/* Protects the channels and the sequence of a reconfiguration */
	struct mutex		chan_lock;
	struct qcom_slim_chan	chans[QCOM_SLIM_NCHANS];
	DECLARE_BITMAP(slots, QCOM_SLIM_WINDOW);
	bool			subframe_set;
	bool			chan_active;

	struct qcom_slim_sat	sats[QCOM_SLIM_NSATS];
	bool			enumerated;

	int			irq;
	struct workqueue_struct *rxwq;
	bool		ready;
	struct work_struct	wd;
	struct clk		*rclk;
	struct clk		*hclk;
};

static void qcom_slim_queue_tx(struct qcom_slim_ctrl *ctrl, void *buf,
			       u8 len, u32 tx_reg)
{
	int count = (len + 3) >> 2;

	__iowrite32_copy(ctrl->base + tx_reg, buf, count);

	/* Ensure Oder of subsequent writes */
	mb();
}

static void *slim_alloc_rxbuf(struct qcom_slim_ctrl *ctrl)
{
	unsigned long flags;
	int idx;

	spin_lock_irqsave(&ctrl->rx.lock, flags);
	if ((ctrl->rx.tail + 1) % ctrl->rx.n == ctrl->rx.head) {
		spin_unlock_irqrestore(&ctrl->rx.lock, flags);
		dev_err(ctrl->dev, "RX QUEUE full!");
		return NULL;
	}
	idx = ctrl->rx.tail;
	ctrl->rx.tail = (ctrl->rx.tail + 1) % ctrl->rx.n;
	spin_unlock_irqrestore(&ctrl->rx.lock, flags);

	return ctrl->rx.base + (idx * ctrl->rx.sl_sz);
}

static irqreturn_t qcom_slim_handle_tx_irq(struct qcom_slim_ctrl *ctrl,
					   u32 stat)
{
	int err = 0;

	if (stat & MGR_INT_TX_MSG_SENT)
		writel_relaxed(MGR_INT_TX_MSG_SENT,
			       ctrl->base + MGR_INT_CLR);

	if (stat & MGR_INT_TX_NACKED_2) {
		u32 mgr_stat = readl_relaxed(ctrl->base + MGR_STATUS);
		u32 mgr_ie_stat = readl_relaxed(ctrl->base + MGR_IE_STAT);
		u32 frm_stat = readl_relaxed(ctrl->base + FRM_STAT);
		u32 frm_cfg = readl_relaxed(ctrl->base + FRM_CFG);
		u32 frm_intr_stat = readl_relaxed(ctrl->base + FRM_INT_STAT);
		u32 frm_ie_stat = readl_relaxed(ctrl->base + FRM_IE_STAT);
		u32 intf_stat = readl_relaxed(ctrl->base + INTF_STAT);
		u32 intf_intr_stat = readl_relaxed(ctrl->base + INTF_INT_STAT);
		u32 intf_ie_stat = readl_relaxed(ctrl->base + INTF_IE_STAT);

		writel_relaxed(MGR_INT_TX_NACKED_2, ctrl->base + MGR_INT_CLR);

		dev_err(ctrl->dev, "TX Nack MGR:int:0x%x, stat:0x%x\n",
			stat, mgr_stat);
		dev_err(ctrl->dev, "TX Nack MGR:ie:0x%x\n", mgr_ie_stat);
		dev_err(ctrl->dev, "TX Nack FRM:int:0x%x, stat:0x%x\n",
			frm_intr_stat, frm_stat);
		dev_err(ctrl->dev, "TX Nack FRM:cfg:0x%x, ie:0x%x\n",
			frm_cfg, frm_ie_stat);
		dev_err(ctrl->dev, "TX Nack INTF:intr:0x%x, stat:0x%x\n",
			intf_intr_stat, intf_stat);
		dev_err(ctrl->dev, "TX Nack INTF:ie:0x%x\n",
			intf_ie_stat);
		err = -ENOTCONN;
	}

	ctrl->tx_err = err;
	complete(&ctrl->tx_done);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_slim_handle_rx_irq(struct qcom_slim_ctrl *ctrl,
					   u32 stat)
{
	u32 *rx_buf, pkt[10];
	bool q_rx = false;
	u8 mc, mt, len;

	pkt[0] = readl_relaxed(ctrl->base + MGR_RX_MSG);
	mt = SLIM_HEADER_GET_MT(pkt[0]);
	len = SLIM_HEADER_GET_RL(pkt[0]);
	mc = SLIM_HEADER_GET_MC(pkt[0]>>8);

	/*
	 * this message cannot be handled by ISR, so
	 * let work-queue handle it
	 */
	if (mt == SLIM_MSG_MT_SRC_REFERRED_USER ||
	    mt == SLIM_MSG_MT_DEST_REFERRED_USER ||
	    (mt == SLIM_MSG_MT_CORE && mc == SLIM_MSG_MC_REPORT_PRESENT)) {
		q_rx = true;
		rx_buf = (u32 *)slim_alloc_rxbuf(ctrl);
		if (!rx_buf) {
			dev_err(ctrl->dev, "dropping RX:0x%x due to RX full\n",
					pkt[0]);
			goto rx_ret_irq;
		}
		rx_buf[0] = pkt[0];

	} else {
		rx_buf = pkt;
	}

	__ioread32_copy(rx_buf + 1, ctrl->base + MGR_RX_MSG + 4,
			DIV_ROUND_UP(len, 4));

	if (q_rx)
		goto rx_ret_irq;

	switch (mc) {
	case SLIM_MSG_MC_REPLY_INFORMATION:
	case SLIM_MSG_MC_REPLY_VALUE:
		slim_msg_response(&ctrl->ctrl, (u8 *)(rx_buf + 1),
				  (u8)(*rx_buf >> 24), (len - 4));
		break;
	default:
		dev_err(ctrl->dev, "unsupported MC,%x MT:%x\n",
			mc, mt);
		break;
	}
rx_ret_irq:
	writel(MGR_INT_RX_MSG_RCVD, ctrl->base +
		       MGR_INT_CLR);
	if (q_rx)
		queue_work(ctrl->rxwq, &ctrl->wd);

	return IRQ_HANDLED;
}

static irqreturn_t qcom_slim_interrupt(int irq, void *d)
{
	struct qcom_slim_ctrl *ctrl = d;
	u32 stat = readl_relaxed(ctrl->base + MGR_INT_STAT);
	int ret = IRQ_NONE;

	if (stat & MGR_INT_TX_MSG_SENT || stat & MGR_INT_TX_NACKED_2)
		ret = qcom_slim_handle_tx_irq(ctrl, stat);

	if (stat & MGR_INT_RX_MSG_RCVD)
		ret = qcom_slim_handle_rx_irq(ctrl, stat);

	if (stat & MGR_INT_RECFG_DONE) {
		writel(MGR_INT_RECFG_DONE, ctrl->base + MGR_INT_CLR);
		complete(&ctrl->reconf_done);
		ret = IRQ_HANDLED;
	}

	return ret;
}

static int qcom_clk_pause_wakeup(struct slim_controller *sctrl)
{
	struct qcom_slim_ctrl *ctrl = dev_get_drvdata(sctrl->dev);

	clk_prepare_enable(ctrl->hclk);
	clk_prepare_enable(ctrl->rclk);
	enable_irq(ctrl->irq);

	writel_relaxed(1, ctrl->base + FRM_WAKEUP);
	/* Make sure framer wakeup write goes through before ISR fires */
	mb();
	/*
	 * HW Workaround: Currently, slave is reporting lost-sync messages
	 * after SLIMbus comes out of clock pause.
	 * Transaction with slave fail before slave reports that message
	 * Give some time for that report to come
	 * SLIMbus wakes up in clock gear 10 at 24.576MHz. With each superframe
	 * being 250 usecs, we wait for 20 superframes here to ensure
	 * we get the message
	 */
	usleep_range(5000, 5500);
	return 0;
}

static int qcom_xfer_msg(struct slim_controller *sctrl,
			 struct slim_msg_txn *txn)
{
	struct qcom_slim_ctrl *ctrl = dev_get_drvdata(sctrl->dev);
	u32 head[SLIM_MSGQ_BUF_LEN / sizeof(u32)] = {};
	u8 *puc = (u8 *)head;
	u8 la = txn->la;
	bool reconf;
	int ret = 0;

	/* HW expects length field to be excluded */
	txn->rl--;
	if (txn->rl > SLIM_MSGQ_BUF_LEN)
		return -EMSGSIZE;

	if (txn->dt == SLIM_MSG_DEST_LOGICALADDR) {
		*head = SLIM_MSG_ASM_FIRST_WORD(txn->rl, txn->mt,
						txn->mc, 0, la);
		puc += 3;
	} else {
		*head = SLIM_MSG_ASM_FIRST_WORD(txn->rl, txn->mt,
						txn->mc, 1, la);
		puc += 2;
	}

	if (slim_tid_txn(txn->mt, txn->mc))
		*(puc++) = txn->tid;

	if (slim_ec_txn(txn->mt, txn->mc)) {
		*(puc++) = (txn->ec & 0xFF);
		*(puc++) = (txn->ec >> 8) & 0xFF;
	}

	if (txn->msg && txn->msg->wbuf)
		memcpy(puc, txn->msg->wbuf, txn->msg->num_bytes);

	/* The new settings take effect some superframes after the message */
	reconf = txn->mt == SLIM_MSG_MT_CORE &&
		 txn->mc == SLIM_MSG_MC_RECONFIGURE_NOW;

	mutex_lock(&ctrl->tx_lock);
	reinit_completion(&ctrl->tx_done);
	reinit_completion(&ctrl->reconf_done);
	ctrl->tx_err = 0;

	qcom_slim_queue_tx(ctrl, head, txn->rl, MGR_TX_MSG);

	if (!wait_for_completion_timeout(&ctrl->tx_done, HZ) ||
	    (reconf && !ctrl->tx_err &&
	     !wait_for_completion_timeout(&ctrl->reconf_done, HZ))) {
		dev_err(ctrl->dev, "TX timed out:MC:0x%x,mt:0x%x\n", txn->mc,
			txn->mt);
		ret = -ETIMEDOUT;
	} else {
		ret = ctrl->tx_err;
	}
	mutex_unlock(&ctrl->tx_lock);

	return ret;
}

static int qcom_set_laddr(struct slim_controller *sctrl,
				struct slim_eaddr *ead, u8 laddr)
{
	struct qcom_slim_ctrl *ctrl = dev_get_drvdata(sctrl->dev);
	struct {
		__be16 manf_id;
		__be16 prod_code;
		u8 dev_index;
		u8 instance;
		u8 laddr;
	} __packed p;
	struct slim_val_inf msg = {0};
	int ret, retries = QCOM_LADDR_RETRIES;

	p.manf_id = cpu_to_be16(ead->manf_id);
	p.prod_code = cpu_to_be16(ead->prod_code);
	p.dev_index = ead->dev_index;
	p.instance = ead->instance;
	p.laddr = laddr;

	msg.wbuf = (void *)&p;
	msg.num_bytes = 7;

	do {
		DEFINE_SLIM_EDEST_TXN(txn, SLIM_MSG_MC_ASSIGN_LOGICAL_ADDRESS,
				      10, laddr, &msg);

		ret = slim_do_transfer(&ctrl->ctrl, &txn);
		if (ret)
			msleep(20);
	} while (ret && retries--);

	if (ret)
		dev_err(ctrl->dev, "set LA:0x%x failed:ret:%d\n",
				  laddr, ret);
	return ret;
}

static int slim_get_current_rxbuf(struct qcom_slim_ctrl *ctrl, void *buf)
{
	unsigned long flags;

	spin_lock_irqsave(&ctrl->rx.lock, flags);
	if (ctrl->rx.tail == ctrl->rx.head) {
		spin_unlock_irqrestore(&ctrl->rx.lock, flags);
		return -ENODATA;
	}
	memcpy(buf, ctrl->rx.base + (ctrl->rx.head * ctrl->rx.sl_sz),
				ctrl->rx.sl_sz);

	ctrl->rx.head = (ctrl->rx.head + 1) % ctrl->rx.n;
	spin_unlock_irqrestore(&ctrl->rx.lock, flags);

	return 0;
}

/* Slots of the window that a channel takes */
static bool qcom_slim_slots(struct qcom_slim_ctrl *ctrl,
			    const struct qcom_slim_chan *chan,
			    unsigned int offset, bool set, bool val)
{
	unsigned int interval = SLIM_SLOTS_PER_SUPERFRAME / chan->ratem;
	unsigned int i, slot;

	for (i = 0; i < chan->ratem; i++) {
		slot = (offset + i * interval) % QCOM_SLIM_WINDOW;

		if (set && val)
			bitmap_set(ctrl->slots, slot, chan->seglen);
		else if (set)
			bitmap_clear(ctrl->slots, slot, chan->seglen);
		else if (find_next_bit(ctrl->slots, slot + chan->seglen, slot) <
			 slot + chan->seglen)
			return false;
	}

	return true;
}

static void qcom_slim_init_slots(struct qcom_slim_ctrl *ctrl)
{
	int i;

	bitmap_zero(ctrl->slots, QCOM_SLIM_WINDOW);
	for (i = 0; i < QCOM_SLIM_WINDOW; i += QCOM_SLIM_SUBFRAME)
		bitmap_set(ctrl->slots, i, QCOM_SLIM_CTRL_WIDTH);
}

static int qcom_slim_schedule(struct qcom_slim_ctrl *ctrl,
			      struct qcom_slim_chan *chan)
{
	unsigned int offset, interval, end;

	if (chan->scheduled)
		return 0;

	interval = SLIM_SLOTS_PER_SUPERFRAME / chan->ratem;
	end = min_t(unsigned int, interval, QCOM_SLIM_WINDOW);

	for (offset = 0; offset + chan->seglen <= end; offset++) {
		if (!qcom_slim_slots(ctrl, chan, offset, false, false))
			continue;

		qcom_slim_slots(ctrl, chan, offset, true, true);
		chan->offset = offset;
		chan->scheduled = true;
		return 0;
	}

	return -ENOSPC;
}

static void qcom_slim_unschedule(struct qcom_slim_ctrl *ctrl,
				 struct qcom_slim_chan *chan)
{
	if (chan->scheduled)
		qcom_slim_slots(ctrl, chan, chan->offset, true, false);
	chan->scheduled = false;
}

static struct qcom_slim_chan *qcom_slim_find_chan(struct qcom_slim_ctrl *ctrl,
						  u8 id)
{
	int i;

	for (i = 0; i < QCOM_SLIM_NCHANS; i++)
		if (ctrl->chans[i].allocated && ctrl->chans[i].id == id)
			return &ctrl->chans[i];

	return NULL;
}

/* Both ends of a channel define it, the settings have to be the same */
static struct qcom_slim_chan *qcom_slim_define_chan(struct qcom_slim_ctrl *ctrl,
						    u8 id, unsigned int ratem,
						    unsigned int seglen,
						    u8 datafmt)
{
	struct qcom_slim_chan *chan = qcom_slim_find_chan(ctrl, id);
	unsigned int coeff;
	int i;

	if (!ratem || !seglen || seglen > QCOM_SLIM_SUBFRAME - QCOM_SLIM_CTRL_WIDTH)
		return ERR_PTR(-EINVAL);

	/* The interval has to be a multiple of the subframe */
	coeff = ratem >> __ffs(ratem);
	if ((coeff != 1 && coeff != 3) ||
	    (SLIM_SLOTS_PER_SUPERFRAME / ratem) % QCOM_SLIM_SUBFRAME)
		return ERR_PTR(-EINVAL);

	if (chan && chan->scheduled) {
		if (chan->ratem != ratem || chan->seglen != seglen)
			return ERR_PTR(-EBUSY);
		return chan;
	}

	for (i = 0; !chan && i < QCOM_SLIM_NCHANS; i++)
		if (!ctrl->chans[i].allocated)
			chan = &ctrl->chans[i];
	if (!chan)
		return ERR_PTR(-EXFULL);

	chan->allocated = true;
	chan->id = id;
	chan->ratem = ratem;
	chan->seglen = seglen;
	chan->datafmt = datafmt;

	return chan;
}

static int qcom_slim_bcast(struct qcom_slim_ctrl *ctrl, u8 mc, const u8 *buf, u8 len)
{
	struct slim_val_inf msg = { .num_bytes = len, .wbuf = buf };
	DEFINE_SLIM_BCAST_TXN(txn, mc, 3 + len, 0, &msg);

	return slim_do_transfer(&ctrl->ctrl, &txn);
}

static int qcom_slim_send_content(struct qcom_slim_ctrl *ctrl,
				  const struct qcom_slim_chan *chan)
{
	unsigned int exp = __ffs(chan->ratem);
	u8 buf[4];

	/* Presence rate, frequency locked: (1 or 3) * 2^exp * 4 kHz */
	buf[0] = chan->id;
	if (chan->ratem >> exp == 1)
		buf[1] = 0x10 | exp;
	else
		buf[1] = exp + 1;
	buf[1] |= SLIM_CHANNEL_CONTENT_FL;
	buf[2] = chan->datafmt;
	buf[3] = chan->seglen;

	return qcom_slim_bcast(ctrl, SLIM_MSG_MC_NEXT_DEFINE_CONTENT, buf, 4);
}

static int qcom_slim_send_define(struct qcom_slim_ctrl *ctrl,
				 const struct qcom_slim_chan *chan)
{
	unsigned int exp = __ffs(chan->ratem);
	unsigned int marker = 0x200 >> exp;
	unsigned int dist;
	u8 buf[4];

	if (chan->ratem >> exp == 1)
		dist = (chan->offset / marker) << 10 | marker |
		       chan->offset % marker;
	else
		dist = 0xC00 | marker | chan->offset;

	buf[0] = chan->id;
	buf[1] = dist & 0xFF;
	buf[2] = dist >> 8 | SLIM_PROTO_ISO << 4;
	buf[3] = chan->seglen;

	return qcom_slim_bcast(ctrl, SLIM_MSG_MC_NEXT_DEFINE_CHANNEL, buf, 4);
}

/*
 * Do what an owner has asked for. A channel that is already active is defined
 * again for the second owner, as only that brings its port up.
 */
static int qcom_slim_reconfigure(struct qcom_slim_ctrl *ctrl, int owner)
{
	const u8 mode = QCOM_SLIM_SUBFRAME_MODE;
	bool active = false, pending = false;
	struct qcom_slim_chan *chan;
	int i, ret = 0;

	lockdep_assert_held(&ctrl->chan_lock);

	for (i = 0; i < QCOM_SLIM_NCHANS; i++) {
		chan = &ctrl->chans[i];

		if (test_bit(owner, &chan->define)) {
			ret = qcom_slim_schedule(ctrl, chan);
			if (ret) {
				dev_err(ctrl->dev, "no slots for channel %d\n",
					chan->id);
				goto out;
			}
			pending = true;
		} else if (test_bit(owner, &chan->remove) &&
			   chan->owners == BIT(owner)) {
			pending = true;
		}
	}

	if (!pending)
		goto out;

	ret = qcom_slim_bcast(ctrl, SLIM_MSG_MC_BEGIN_RECONFIGURATION, NULL, 0);
	if (ret)
		goto out;

	if (!ctrl->subframe_set) {
		ret = qcom_slim_bcast(ctrl, SLIM_MSG_MC_NEXT_SUBFRAME_MODE, &mode, 1);
		if (ret)
			goto out;
	}

	for (i = 0; i < QCOM_SLIM_NCHANS && !ret; i++) {
		chan = &ctrl->chans[i];

		if (test_bit(owner, &chan->define)) {
			ret = qcom_slim_send_content(ctrl, chan);
			if (!ret)
				ret = qcom_slim_bcast(ctrl,
						      SLIM_MSG_MC_NEXT_ACTIVATE_CHANNEL,
						      &chan->id, 1);
			if (!ret)
				ret = qcom_slim_send_define(ctrl, chan);
		} else if (test_bit(owner, &chan->remove) &&
			   chan->owners == BIT(owner)) {
			ret = qcom_slim_bcast(ctrl, SLIM_MSG_MC_NEXT_REMOVE_CHANNEL,
					      &chan->id, 1);
		}
	}

	if (!ret)
		ret = qcom_slim_bcast(ctrl, SLIM_MSG_MC_RECONFIGURE_NOW, NULL, 0);
	if (!ret)
		ctrl->subframe_set = true;

out:
	for (i = 0; i < QCOM_SLIM_NCHANS; i++) {
		chan = &ctrl->chans[i];
		if (!chan->allocated)
			continue;

		if (test_bit(owner, &chan->define) && !ret)
			__set_bit(owner, &chan->owners);
		else if (test_bit(owner, &chan->remove))
			__clear_bit(owner, &chan->owners);
		__clear_bit(owner, &chan->define);
		__clear_bit(owner, &chan->remove);

		if (chan->owners) {
			active = true;
		} else {
			qcom_slim_unschedule(ctrl, chan);
			if (!chan->define)
				chan->allocated = false;
		}
	}

	/* The clock must not pause under the data */
	if (active && !ctrl->chan_active) {
		pm_runtime_get_noresume(ctrl->dev);
	} else if (!active && ctrl->chan_active) {
		pm_runtime_mark_last_busy(ctrl->dev);
		pm_runtime_put_autosuspend(ctrl->dev);
	}
	ctrl->chan_active = active;

	return ret;
}

static int qcom_slim_enable_stream(struct slim_stream_runtime *rt)
{
	struct qcom_slim_ctrl *ctrl = dev_get_drvdata(rt->dev->ctrl->dev);
	struct qcom_slim_chan *chan;
	int i, ret;

	if (rt->rate % QCOM_SLIM_SUPERFREQ)
		return -EINVAL;

	ret = pm_runtime_resume_and_get(ctrl->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&ctrl->chan_lock);
	for (i = 0; i < rt->num_ports; i++) {
		chan = qcom_slim_define_chan(ctrl, rt->ports[i].ch.id,
					     rt->rate / QCOM_SLIM_SUPERFREQ,
					     rt->bps / SLIM_SLOT_LEN_BITS,
					     SLIM_CH_DATA_FMT_NOT_DEFINED);
		if (IS_ERR(chan)) {
			ret = PTR_ERR(chan);
			dev_err(ctrl->dev, "cannot define channel %d: %d\n",
				rt->ports[i].ch.id, ret);
			while (i--) {
				chan = qcom_slim_find_chan(ctrl, rt->ports[i].ch.id);
				__clear_bit(OWNER_LOCAL, &chan->define);
			}
			goto unlock;
		}
		__set_bit(OWNER_LOCAL, &chan->define);
	}

	ret = qcom_slim_reconfigure(ctrl, OWNER_LOCAL);
unlock:
	mutex_unlock(&ctrl->chan_lock);
	pm_runtime_mark_last_busy(ctrl->dev);
	pm_runtime_put_autosuspend(ctrl->dev);

	return ret;
}

static int qcom_slim_disable_stream(struct slim_stream_runtime *rt)
{
	struct qcom_slim_ctrl *ctrl = dev_get_drvdata(rt->dev->ctrl->dev);
	struct qcom_slim_chan *chan;
	int i, ret;

	ret = pm_runtime_resume_and_get(ctrl->dev);
	if (ret < 0)
		return ret;

	mutex_lock(&ctrl->chan_lock);
	for (i = 0; i < rt->num_ports; i++) {
		chan = qcom_slim_find_chan(ctrl, rt->ports[i].ch.id);
		if (chan && test_bit(OWNER_LOCAL, &chan->owners))
			__set_bit(OWNER_LOCAL, &chan->remove);
	}

	ret = qcom_slim_reconfigure(ctrl, OWNER_LOCAL);
	mutex_unlock(&ctrl->chan_lock);
	pm_runtime_mark_last_busy(ctrl->dev);
	pm_runtime_put_autosuspend(ctrl->dev);

	return ret;
}

static int qcom_slim_sat_send(struct qcom_slim_ctrl *ctrl, u8 laddr, u8 mt,
			      u8 mc, const u8 *buf, u8 len)
{
	struct slim_val_inf msg = { .num_bytes = len, .wbuf = buf };
	DEFINE_SLIM_LDEST_TXN(txn, mc, 4 + len, laddr, &msg);

	txn.mt = mt;

	return slim_do_transfer(&ctrl->ctrl, &txn);
}

/* The satellites of two processors may only differ in the product code */
static int qcom_slim_find_sat(struct qcom_slim_ctrl *ctrl, u8 laddr)
{
	int i;

	for (i = 0; i < QCOM_SLIM_NSATS; i++)
		if (ctrl->sats[i].present && ctrl->sats[i].laddr == laddr)
			return i;

	return -ENODEV;
}

static void qcom_slim_sat_present(struct qcom_slim_ctrl *ctrl, u8 laddr)
{
	static const u8 capability[] = {
		SAT_MAGIC_LSB, SAT_MAGIC_MSB, SAT_MSG_VER, SAT_MSG_PROT,
	};
	int idx = qcom_slim_find_sat(ctrl, laddr);
	int i, ret, retries = QCOM_LADDR_RETRIES;

	/* The processor has restarted if it was there before */
	if (idx >= 0) {
		mutex_lock(&ctrl->chan_lock);
		for (i = 0; i < QCOM_SLIM_NCHANS; i++) {
			struct qcom_slim_chan *chan = &ctrl->chans[i];

			__clear_bit(OWNER_SAT(idx), &chan->define);
			if (test_bit(OWNER_SAT(idx), &chan->owners))
				__set_bit(OWNER_SAT(idx), &chan->remove);
		}
		qcom_slim_reconfigure(ctrl, OWNER_SAT(idx));
		mutex_unlock(&ctrl->chan_lock);
	} else {
		for (idx = 0; idx < QCOM_SLIM_NSATS; idx++)
			if (!ctrl->sats[idx].present)
				break;
		if (idx == QCOM_SLIM_NSATS) {
			dev_err(ctrl->dev, "too many satellites\n");
			return;
		}
	}

	ctrl->sats[idx].laddr = laddr;
	ctrl->sats[idx].present = true;

	do {
		ret = qcom_slim_sat_send(ctrl, laddr, SLIM_MSG_MT_SRC_REFERRED_USER,
					 SLIM_USR_MC_MASTER_CAPABILITY,
					 capability, sizeof(capability));
		if (ret)
			msleep(20);
	} while (ret && retries--);

	if (ret)
		dev_err(ctrl->dev, "no answer to satellite %d: %d\n", idx, ret);
}

static int qcom_slim_sat_define(struct qcom_slim_ctrl *ctrl, int owner,
				const u8 *buf, u8 len, bool activate)
{
	unsigned int ratem = (buf[4] & BIT(5) ? 3 : 1) << (buf[5] >> 4);
	u8 datafmt = buf[3] >> 5 | (buf[4] >> 6) << 4;
	struct qcom_slim_chan *chan;
	int i;

	/* Only the 4 kHz family, and no flow control */
	if (len <= 8 || buf[6] & BIT(3) || (buf[5] & 0xF) > 1)
		return -EINVAL;

	for (i = 8; i < len; i++) {
		chan = qcom_slim_define_chan(ctrl, buf[i], ratem, buf[4] & 0x1F,
					     datafmt);
		if (IS_ERR(chan))
			return PTR_ERR(chan);

		if (activate)
			__set_bit(owner, &chan->define);
	}

	return 0;
}

static int qcom_slim_sat_control(struct qcom_slim_ctrl *ctrl, int owner,
				 const u8 *buf, u8 len)
{
	struct qcom_slim_chan *chan;
	int i;

	for (i = 5; i < len; i++) {
		chan = qcom_slim_find_chan(ctrl, buf[i]);
		if (!chan)
			return -ENOTCONN;

		switch (buf[3] >> 6) {
		case SLIM_CH_ACTIVATE:
			__set_bit(owner, &chan->define);
			break;
		case SLIM_CH_REMOVE:
			__set_bit(owner, &chan->remove);
			break;
		default:
			return -EOPNOTSUPP;
		}
	}

	return 0;
}

static void qcom_slim_sat_query(struct qcom_slim_ctrl *ctrl, u8 laddr, const u8 *buf)
{
	struct slim_eaddr ea = {
		.instance = buf[4],
		.dev_index = buf[5],
		.prod_code = buf[7] << 8 | buf[6],
		.manf_id = buf[9] << 8 | buf[8],
	};
	struct slim_device *sbdev;
	u8 reply[8] = { buf[3] };

	sbdev = slim_get_device(&ctrl->ctrl, &ea);
	if (!IS_ERR_OR_NULL(sbdev)) {
		if (sbdev->is_laddr_valid) {
			memcpy(&reply[1], &buf[4], 6);
			reply[7] = sbdev->laddr;
		}
		put_device(&sbdev->dev);
	}

	qcom_slim_sat_send(ctrl, laddr, SLIM_MSG_MT_SRC_REFERRED_USER,
			   SLIM_USR_MC_ADDR_REPLY, reply, sizeof(reply));
}

static void qcom_slim_sat_message(struct qcom_slim_ctrl *ctrl, const u8 *buf)
{
	u8 len = SLIM_HEADER_GET_RL(buf[0]);
	u8 mc = SLIM_HEADER_GET_MC(buf[1]);
	u8 laddr = buf[2];
	int i, owner, ret;
	u8 ack[2], msg[2];

	i = qcom_slim_find_sat(ctrl, laddr);
	if (i < 0) {
		dev_err(ctrl->dev, "message %x from unknown satellite %d\n", mc, laddr);
		return;
	}
	owner = OWNER_SAT(i);

	dev_dbg(ctrl->dev, "satellite %d: %*ph\n", i, len, buf);

	switch (mc) {
	case SLIM_USR_MC_ADDR_QUERY:
		qcom_slim_sat_query(ctrl, laddr, buf);
		return;
	case SLIM_USR_MC_DEFINE_CHAN:
	case SLIM_USR_MC_DEF_ACT_CHAN:
		ack[0] = buf[7];
		mutex_lock(&ctrl->chan_lock);
		ret = qcom_slim_sat_define(ctrl, owner, buf, len,
					   mc == SLIM_USR_MC_DEF_ACT_CHAN);
		mutex_unlock(&ctrl->chan_lock);
		break;
	case SLIM_USR_MC_CHAN_CTRL:
		ack[0] = buf[4];
		mutex_lock(&ctrl->chan_lock);
		ret = qcom_slim_sat_control(ctrl, owner, buf, len);
		mutex_unlock(&ctrl->chan_lock);
		break;
	case SLIM_USR_MC_RECONFIG_NOW:
		ack[0] = buf[3];
		mutex_lock(&ctrl->chan_lock);
		ret = qcom_slim_reconfigure(ctrl, owner);
		mutex_unlock(&ctrl->chan_lock);
		break;
	case SLIM_USR_MC_REQ_BW:
		/* There is always the same space for the messages */
		ack[0] = buf[5];
		ret = 0;
		break;
	case SLIM_USR_MC_CONNECT_SRC:
	case SLIM_USR_MC_CONNECT_SINK:
		ack[0] = buf[6];
		msg[0] = buf[4] & 0x1F;
		msg[1] = buf[5];
		ret = qcom_slim_sat_send(ctrl, buf[3], SLIM_MSG_MT_CORE,
					 mc == SLIM_USR_MC_CONNECT_SRC ?
					 SLIM_MSG_MC_CONNECT_SOURCE :
					 SLIM_MSG_MC_CONNECT_SINK, msg, 2);
		break;
	case SLIM_USR_MC_DISCONNECT_PORT:
		ack[0] = buf[5];
		msg[0] = buf[4] & 0x1F;
		ret = qcom_slim_sat_send(ctrl, buf[3], SLIM_MSG_MT_CORE,
					 SLIM_MSG_MC_DISCONNECT_PORT, msg, 1);
		break;
	default:
		return;
	}

	if (ret)
		dev_err(ctrl->dev, "satellite %d: %*ph failed: %d\n", i, len, buf, ret);

	ack[1] = ret ? 0 : SAT_ACK_SUCCESS;
	qcom_slim_sat_send(ctrl, laddr, SLIM_MSG_MT_SRC_REFERRED_USER,
			   SLIM_USR_MC_GENERIC_ACK, ack, sizeof(ack));
}

static int qcom_slim_child_absent(struct device *dev, void *data)
{
	return dev->of_node && !to_slim_device(dev)->is_laddr_valid;
}

static void qcom_slim_present(struct qcom_slim_ctrl *ctrl, const u8 *buf)
{
	struct slim_device *sbdev;
	struct slim_eaddr ea;
	bool known = false;
	u8 laddr;
	int ret;

	ea.manf_id = be16_to_cpup((__be16 *)&buf[2]);
	ea.prod_code = be16_to_cpup((__be16 *)&buf[4]);
	ea.dev_index = buf[6];
	ea.instance = buf[7];

	/* A device that has been reset needs its address again */
	sbdev = slim_get_device(&ctrl->ctrl, &ea);
	if (!IS_ERR_OR_NULL(sbdev)) {
		known = sbdev->is_laddr_valid;
		put_device(&sbdev->dev);
	}

	ret = slim_device_report_present(&ctrl->ctrl, &ea, &laddr);
	if (!ret && known)
		ret = qcom_set_laddr(&ctrl->ctrl, &ea, laddr);
	if (ret < 0) {
		dev_err(ctrl->dev, "assign laddr failed:%d\n", ret);
		return;
	}

	if (!known) {
		sbdev = slim_get_device(&ctrl->ctrl, &ea);
		if (IS_ERR_OR_NULL(sbdev))
			return;
		laddr = sbdev->laddr;
		put_device(&sbdev->dev);
	}

	dev_dbg(ctrl->dev, "device %x:%x:%x:%x has the address %d\n", ea.manf_id,
		ea.prod_code, ea.dev_index, ea.instance, laddr);

	if (ea.manf_id == QC_MANF_ID && (ea.prod_code & 0xFF) != QC_PROD_SLAVE &&
	    (ea.dev_index == QC_DEVID_SAT1 || ea.dev_index == QC_DEVID_SAT2))
		qcom_slim_sat_present(ctrl, laddr);

	/* Let the clock pause once everything that is known has shown up */
	if (!ctrl->enumerated &&
	    ctrl->sats[0].present &&
	    !device_for_each_child(ctrl->dev, NULL, qcom_slim_child_absent)) {
		ctrl->enumerated = true;
		pm_runtime_mark_last_busy(ctrl->dev);
		pm_runtime_put_autosuspend(ctrl->dev);
	}
}

static void qcom_slim_rxwq(struct work_struct *work)
{
	struct qcom_slim_ctrl *ctrl = container_of(work, struct qcom_slim_ctrl,
						   wd);
	u8 buf[SLIM_MSGQ_BUF_LEN] __aligned(4);

	/* The probe has them handled once it is done */
	if (!READ_ONCE(ctrl->ready))
		return;

	while (slim_get_current_rxbuf(ctrl, buf) != -ENODATA) {
		if (SLIM_HEADER_GET_MT(buf[0]) == SLIM_MSG_MT_CORE)
			qcom_slim_present(ctrl, buf);
		else
			qcom_slim_sat_message(ctrl, buf);
	}
}

static void qcom_slim_prg_slew(struct platform_device *pdev,
				struct qcom_slim_ctrl *ctrl)
{
	if (!ctrl->slew_reg) {
		struct resource *res;

		/*
		 * SLEW RATE register for this SLIMbus. It is in the middle of
		 * the region of the pin controller, so do not request it.
		 */
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "slew");
		if (!res)
			return;

		ctrl->slew_reg = devm_ioremap(&pdev->dev, res->start,
					      resource_size(res));
		if (!ctrl->slew_reg)
			return;
	}

	writel_relaxed(1, ctrl->slew_reg);
	/* Make sure SLIMbus-slew rate enabling goes through */
	wmb();
}

static void qcom_slim_bam_trust(void __iomem *reg, u32 ee)
{
	u32 val = readl(reg);

	val &= ~(BAM_TRUST_EE | BAM_TRUST_VMID);
	val |= FIELD_PREP(BAM_TRUST_EE, ee) | FIELD_PREP(BAM_TRUST_VMID, ee);
	writel(val, reg);
}

/*
 * No data goes through the pipes of the applications processor, but nobody
 * else sets up the BAM: the other processors expect to find it enabled, with
 * their pipes assigned to them.
 */
static void qcom_slim_init_bam(struct qcom_slim_ctrl *ctrl)
{
	/* The first ones are for messages, the others belong to the ports */
	static const u32 pipes[] = {
		0x00FFFF98,	/* LPASS */
		0x3F000007,	/* Applications processor */
		0x00000060,	/* Modem */
	};
	unsigned int i, ee, npipes;
	u32 val;

	val = readl(ctrl->bam + BAM_CTRL);
	writel(val | BAM_SW_RST, ctrl->bam + BAM_CTRL);
	val &= ~BAM_SW_RST;
	writel(val, ctrl->bam + BAM_CTRL);
	writel(val | BAM_EN, ctrl->bam + BAM_CTRL);

	writel(BAM_SUMMING_THRESHOLD, ctrl->bam + BAM_DESC_CNT_TRSHLD);
	writel(BAM_CNFG_BITS_DEFAULT, ctrl->bam + BAM_CNFG_BITS);
	writel(0, ctrl->bam + BAM_IRQ_EN);

	npipes = readl(ctrl->bam + BAM_NUM_PIPES) & BAM_NUM_PIPES_MASK;
	for (i = 0; i < min(npipes, 32); i++)
		for (ee = 0; ee < ARRAY_SIZE(pipes); ee++)
			if (pipes[ee] & BIT(i))
				qcom_slim_bam_trust(ctrl->bam + BAM_P_TRUST_REG(i), ee);

	qcom_slim_bam_trust(ctrl->bam + BAM_TRUST_REG, EE_APPS);
	val = readl(ctrl->bam + BAM_TRUST_REG);
	writel(val & ~BAM_TRUST_RST_BLOCK, ctrl->bam + BAM_TRUST_REG);
}

static int qcom_slim_probe(struct platform_device *pdev)
{
	struct qcom_slim_ctrl *ctrl;
	struct slim_controller *sctrl;
	int ret, ver;

	ctrl = devm_kzalloc(&pdev->dev, sizeof(*ctrl), GFP_KERNEL);
	if (!ctrl)
		return -ENOMEM;

	ctrl->hclk = devm_clk_get(&pdev->dev, "iface");
	if (IS_ERR(ctrl->hclk))
		return PTR_ERR(ctrl->hclk);

	ctrl->rclk = devm_clk_get(&pdev->dev, "core");
	if (IS_ERR(ctrl->rclk))
		return PTR_ERR(ctrl->rclk);

	ret = clk_set_rate(ctrl->rclk, SLIM_ROOT_FREQ);
	if (ret) {
		dev_err(&pdev->dev, "ref-clock set-rate failed:%d\n", ret);
		return ret;
	}

	ctrl->irq = platform_get_irq(pdev, 0);
	if (ctrl->irq < 0)
		return ctrl->irq;

	sctrl = &ctrl->ctrl;
	sctrl->dev = &pdev->dev;
	ctrl->dev = &pdev->dev;
	platform_set_drvdata(pdev, ctrl);
	dev_set_drvdata(ctrl->dev, ctrl);

	ctrl->base = devm_platform_ioremap_resource_byname(pdev, "ctrl");
	if (IS_ERR(ctrl->base))
		return PTR_ERR(ctrl->base);

	/* Without it only messages work */
	if (platform_get_resource_byname(pdev, IORESOURCE_MEM, "bam")) {
		ctrl->bam = devm_platform_ioremap_resource_byname(pdev, "bam");
		if (IS_ERR(ctrl->bam))
			return PTR_ERR(ctrl->bam);
	}

	sctrl->set_laddr = qcom_set_laddr;
	sctrl->xfer_msg = qcom_xfer_msg;
	sctrl->wakeup =  qcom_clk_pause_wakeup;
	sctrl->enable_stream = qcom_slim_enable_stream;
	sctrl->disable_stream = qcom_slim_disable_stream;
	ctrl->rx.n = QCOM_RX_MSGS;
	ctrl->rx.sl_sz = SLIM_MSGQ_BUF_LEN;

	spin_lock_init(&ctrl->rx.lock);
	mutex_init(&ctrl->tx_lock);
	mutex_init(&ctrl->chan_lock);
	init_completion(&ctrl->tx_done);
	init_completion(&ctrl->reconf_done);
	qcom_slim_init_slots(ctrl);
	INIT_WORK(&ctrl->wd, qcom_slim_rxwq);
	ctrl->rxwq = create_singlethread_workqueue("qcom_slim_rx");
	if (!ctrl->rxwq) {
		dev_err(ctrl->dev, "Failed to start Rx WQ\n");
		return -ENOMEM;
	}

	ctrl->framer.rootfreq = SLIM_ROOT_FREQ / 8;
	ctrl->framer.superfreq =
		ctrl->framer.rootfreq / SLIM_CL_PER_SUPERFRAME_DIV8;
	sctrl->a_framer = &ctrl->framer;
	sctrl->clkgear = SLIM_MAX_CLK_GEAR;

	qcom_slim_prg_slew(pdev, ctrl);

	ret = devm_request_irq(&pdev->dev, ctrl->irq, qcom_slim_interrupt,
				IRQF_TRIGGER_HIGH, "qcom_slim_irq", ctrl);
	if (ret) {
		dev_err(&pdev->dev, "request IRQ failed\n");
		goto err_request_irq_failed;
	}

	ret = clk_prepare_enable(ctrl->hclk);
	if (ret)
		goto err_hclk_enable_failed;

	ret = clk_prepare_enable(ctrl->rclk);
	if (ret)
		goto err_rclk_enable_failed;

	if (ctrl->bam)
		qcom_slim_init_bam(ctrl);

	ctrl->rx.base = devm_kcalloc(&pdev->dev, ctrl->rx.n, ctrl->rx.sl_sz,
				     GFP_KERNEL);
	if (!ctrl->rx.base) {
		ret = -ENOMEM;
		goto err;
	}

	/* Register with framework before enabling frame, clock */
	ret = slim_register_controller(&ctrl->ctrl);
	if (ret) {
		dev_err(ctrl->dev, "error adding controller\n");
		goto err;
	}

	ver = readl_relaxed(ctrl->base);
	/* Version info in 16 MSbits */
	ver >>= 16;
	/* Component register initialization */
	writel(1, ctrl->base + CFG_PORT(COMP_CFG, ver));
	writel((EE_MGR_RSC_GRP | EE_NGD_2 | EE_NGD_1),
				ctrl->base + CFG_PORT(COMP_TRUST_CFG, ver));

	writel((MGR_INT_RECFG_DONE | MGR_INT_TX_NACKED_2 |
			MGR_INT_MSG_BUF_CONTE | MGR_INT_RX_MSG_RCVD |
			MGR_INT_TX_MSG_SENT), ctrl->base + MGR_INT_EN);
	writel(1, ctrl->base + MGR_CFG);
	/* Framer register initialization */
	writel((1 << INTR_WAKE) | (0xA << REF_CLK_GEAR) |
		(0xA << CLK_GEAR) | (1 << ROOT_FREQ) | (1 << FRM_ACTIVE) | 1,
		ctrl->base + FRM_CFG);
	writel(MGR_CFG_ENABLE, ctrl->base + MGR_CFG);
	writel(1, ctrl->base + INTF_CFG);
	/* The ports, all but some of the pipes are for the satellites */
	writel(1, ctrl->base + CFG_PORT(PGD_CFG, ver));
	writel(EE_APPS_PIPES, ctrl->base + (ver ? PGD_OWN_EE_V2(EE_APPS) :
						  PGD_OWN_EE_V1(EE_APPS)));
	writel(1, ctrl->base + CFG_PORT(COMP_CFG, ver));

	pm_runtime_use_autosuspend(&pdev->dev);
	pm_runtime_set_autosuspend_delay(&pdev->dev, QCOM_SLIM_AUTOSUSPEND);
	pm_runtime_set_active(&pdev->dev);
	/* No device can report present while the clock is paused */
	pm_runtime_get_noresume(&pdev->dev);
	pm_runtime_mark_last_busy(&pdev->dev);
	pm_runtime_enable(&pdev->dev);

	/*
	 * The bus runs on from an earlier probe, and a device may have reported
	 * present while it was still being added.
	 */
	WRITE_ONCE(ctrl->ready, true);
	queue_work(ctrl->rxwq, &ctrl->wd);

	dev_dbg(ctrl->dev, "QCOM SB controller is up:ver:0x%x!\n", ver);
	return 0;

err:
	clk_disable_unprepare(ctrl->rclk);
err_rclk_enable_failed:
	clk_disable_unprepare(ctrl->hclk);
err_hclk_enable_failed:
err_request_irq_failed:
	destroy_workqueue(ctrl->rxwq);
	return ret;
}

static void qcom_slim_remove(struct platform_device *pdev)
{
	struct qcom_slim_ctrl *ctrl = platform_get_drvdata(pdev);

	pm_runtime_disable(&pdev->dev);
	slim_unregister_controller(&ctrl->ctrl);
	clk_disable_unprepare(ctrl->rclk);
	clk_disable_unprepare(ctrl->hclk);
	destroy_workqueue(ctrl->rxwq);
}

/*
 * If PM_RUNTIME is not defined, these 2 functions become helper
 * functions to be called from system suspend/resume.
 */
#ifdef CONFIG_PM
static int qcom_slim_runtime_suspend(struct device *device)
{
	struct qcom_slim_ctrl *ctrl = dev_get_drvdata(device);
	int ret;

	/* The sound may go on while the system sleeps */
	if (ctrl->chan_active)
		return -EBUSY;

	dev_dbg(device, "pm_runtime: suspending...\n");
	ret = slim_ctrl_clk_pause(&ctrl->ctrl, false, SLIM_CLK_UNSPECIFIED);
	if (ret) {
		dev_err(device, "clk pause not entered:%d", ret);
	} else {
		disable_irq(ctrl->irq);
		clk_disable_unprepare(ctrl->hclk);
		clk_disable_unprepare(ctrl->rclk);
	}
	return ret;
}

static int qcom_slim_runtime_resume(struct device *device)
{
	struct qcom_slim_ctrl *ctrl = dev_get_drvdata(device);
	int ret = 0;

	dev_dbg(device, "pm_runtime: resuming...\n");
	ret = slim_ctrl_clk_pause(&ctrl->ctrl, true, 0);
	if (ret)
		dev_err(device, "clk pause not exited:%d", ret);
	return ret;
}
#endif

#ifdef CONFIG_PM_SLEEP
static int qcom_slim_suspend(struct device *dev)
{
	int ret = 0;

	if (!pm_runtime_enabled(dev) ||
		(!pm_runtime_suspended(dev))) {
		dev_dbg(dev, "system suspend");
		ret = qcom_slim_runtime_suspend(dev);
		if (ret == -EBUSY)
			ret = 0;
	}

	return ret;
}

static int qcom_slim_resume(struct device *dev)
{
	if (!pm_runtime_enabled(dev) || !pm_runtime_suspended(dev)) {
		int ret;

		dev_dbg(dev, "system resume");
		ret = qcom_slim_runtime_resume(dev);
		if (!ret) {
			pm_runtime_mark_last_busy(dev);
			pm_request_autosuspend(dev);
		}
		return ret;

	}
	return 0;
}
#endif /* CONFIG_PM_SLEEP */

static const struct dev_pm_ops qcom_slim_dev_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(qcom_slim_suspend, qcom_slim_resume)
	SET_RUNTIME_PM_OPS(
			   qcom_slim_runtime_suspend,
			   qcom_slim_runtime_resume,
			   NULL
	)
};

static const struct of_device_id qcom_slim_dt_match[] = {
	{ .compatible = "qcom,slim", },
	{}
};
MODULE_DEVICE_TABLE(of, qcom_slim_dt_match);

static struct platform_driver qcom_slim_driver = {
	.probe = qcom_slim_probe,
	.remove = qcom_slim_remove,
	.driver	= {
		.name = "qcom_slim_ctrl",
		.of_match_table = qcom_slim_dt_match,
		.pm = &qcom_slim_dev_pm_ops,
	},
};
module_platform_driver(qcom_slim_driver);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Qualcomm SLIMbus Controller");
