/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_VOICE_COMMON_H
#define _Q6_VOICE_COMMON_H

#include <linux/soc/qcom/apr.h>
#include "q6voice.h"

enum q6voice_service_type {
	Q6VOICE_SERVICE_MVM,
	Q6VOICE_SERVICE_CVP,
	Q6VOICE_SERVICE_CVS,
	Q6VOICE_SERVICE_COUNT
};

#define VSS_IMEMORY_CMD_MAP_PHYSICAL	0x00011334
#define VSS_IMEMORY_RSP_MAP		0x00011336
#define VSS_IMEMORY_CMD_UNMAP		0x00011337

#define VSS_ISTREAM_EVT_OOB_NOTIFY_ENC_BUFFER_READY	0x0001136C
#define VSS_ISTREAM_EVT_OOB_NOTIFY_ENC_BUFFER_CONSUMED	0x0001136D
#define VSS_ISTREAM_EVT_OOB_NOTIFY_DEC_BUFFER_REQUEST	0x0001136E
#define VSS_ISTREAM_EVT_OOB_NOTIFY_DEC_BUFFER_READY	0x0001136F

/* The first version, of the APQ8064: a region at a time, the packets in-band */
#define VSS_ICOMMON_CMD_MAP_MEMORY	0x00011025
#define VSS_ICOMMON_CMD_UNMAP_MEMORY	0x00011026
#define VSS_ISTREAM_EVT_SEND_ENC_BUFFER		0x00011015
#define VSS_ISTREAM_EVT_SEND_DEC_BUFFER		0x00011016
#define VSS_ISTREAM_EVT_REQUEST_DEC_BUFFER	0x00011017

struct q6voice_service;

struct q6voice_session {
	struct device *dev;
	struct q6voice_service *svc;
	struct kref refcount;

	u16 port;
	u16 handle;
	/* The DSP has the first version of the commands */
	bool v1;

	wait_queue_head_t wait;

	/* Protect expected_opcode and result */
	spinlock_t lock;
	u32 expected_opcode;
	u32 result;
	/* Handle of the memory a map command gave */
	u32 mem_handle;

	/* Takes the events the DSP sends on its own */
	void (*event)(struct q6voice_session *s, const struct apr_resp_pkt *data,
		      void *priv);
	void *event_priv;
};

int q6voice_common_probe(struct apr_device *adev, enum q6voice_service_type type);
void q6voice_common_remove(struct apr_device *adev);

int q6voice_common_callback(struct apr_device *adev, const struct apr_resp_pkt *data);
int q6voice_common_send(struct q6voice_session *s, struct apr_hdr *hdr);
int q6voice_common_send_nowait(struct q6voice_session *s, struct apr_hdr *hdr);
int q6voice_common_map_v1(struct q6voice_session *s, dma_addr_t addr, u32 size);
int q6voice_common_unmap_v1(struct q6voice_session *s, dma_addr_t addr);
bool q6voice_common_is_v1(enum q6voice_service_type type);

struct q6voice_session *q6voice_session_create(enum q6voice_service_type type,
					       enum q6voice_path_type path,
					       struct apr_hdr *hdr);
void q6voice_session_release(struct q6voice_session *s);

#endif /*_Q6_VOICE_COMMON_H */
