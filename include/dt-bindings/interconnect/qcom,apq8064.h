/* SPDX-License-Identifier: (GPL-2.0 OR BSD-2-Clause) */
/*
 * Interconnect IDs of the Qualcomm APQ8064
 */

#ifndef __DT_BINDINGS_INTERCONNECT_QCOM_APQ8064_H
#define __DT_BINDINGS_INTERCONNECT_QCOM_APQ8064_H

/* Applications fabric */
#define AFAB_MAS_AMPSS_M0		0
#define AFAB_MAS_MMFAB			1
#define AFAB_SLV_EBI_CH0		2
#define AFAB_MAS_SFAB			3

/* Multimedia fabric */
#define MMFAB_MAS_MDP_PORT0		0
#define MMFAB_MAS_GRAPHICS_3D		1
#define MMFAB_SLV_AFAB			2
#define MMFAB_MAS_VIDEO_ENC		3
#define MMFAB_MAS_VIDEO_DEC		4
#define MMFAB_MAS_VFE			5

/* System fabric */
#define SFAB_MAS_SPS			0
#define SFAB_SLV_AFAB			1

#endif
