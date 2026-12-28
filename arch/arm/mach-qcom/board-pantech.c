// SPDX-License-Identifier: GPL-2.0-only
/*
 * The name of the SoC of the Pantech phones for "Hardware" in /proc/cpuinfo:
 * that is where applications take the one they show from. All the rest is as
 * in the generic machine of setup_machine_fdt().
 */

#include <linux/init.h>

#include <asm/mach/arch.h>

static const char * const ef52_dt_match[] __initconst = {
	"pantech,ef52",
	NULL
};

DT_MACHINE_START(EF52_DT, "Qualcomm APQ8064")
	.l2c_aux_val	= 0x0,
	.l2c_aux_mask	= ~0x0,
	.dt_compat	= ef52_dt_match,
MACHINE_END
