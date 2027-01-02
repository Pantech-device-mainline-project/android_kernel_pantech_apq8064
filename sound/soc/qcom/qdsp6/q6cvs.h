/* SPDX-License-Identifier: GPL-2.0 */
#ifndef _Q6_CVS_H
#define _Q6_CVS_H

#include <linux/types.h>
#include "q6voice.h"

#define VSS_MEDIA_ID_PCM_NB		0x00010FCB
#define VSS_MEDIA_ID_PCM_WB		0x00010FCC

#define VSS_NETWORK_ID_VOIP_NB		0x00011240
#define VSS_NETWORK_ID_VOIP_WB		0x00011241

struct q6voice_session;

struct q6voice_session *q6cvs_session_create(enum q6voice_path_type path,
					     u32 media_type, u32 network_id);
struct q6voice_session *q6cvs_passive_session_create(enum q6voice_path_type path,
						     const char *name);
int q6cvs_record(struct q6voice_session *cvs, bool record);
int q6cvs_set_media_type(struct q6voice_session *cvs, u32 media_type);
int q6cvs_set_oob_exchange(struct q6voice_session *cvs, u32 mem_handle,
			   dma_addr_t enc, dma_addr_t dec, u32 size);
int q6cvs_notify(struct q6voice_session *cvs, u32 opcode);

/* 20 ms of wide band PCM */
#define Q6CVS_MAX_PACKET		640

int q6cvs_send_packet_v1(struct q6voice_session *cvs, u32 media_type,
			 const void *data, size_t size);
int q6cvs_register_cal_v1(struct q6voice_session *cvs, dma_addr_t addr,
			  u32 size);
int q6cvs_deregister_cal_v1(struct q6voice_session *cvs);

#endif /*_Q6_CVS_H */
