// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2026 Technologic Systems, Inc. dba embeddedTS
 */

/*
 * Parses strap configurations on a TS-7970 across all PCB revisions, and
 * normalizes them to a consistent meaning across all hardware revisions
 * and build configurations.
 */

#include <asm/mach-imx/sys_proto.h>
#include <asm/types.h>
#include <fuse.h>
#include <stddef.h>
#include <stdio.h>

#include "strap_decode.h"

/* There are a few quirks of straps through the history of the TS-7970.
 *
 * The most significant are with PCB revisions C, D, E, F, and G
 *
 * Rev C:
 *   Not released to production, there is no Rev C
 *
 * Rev D/E:
 *   The change from Rev D to E was minor; major enough to require a board spin,
 *   but minor enough to not have a reasonable need to distinguish the two
 *   from each other programmatically. Most of the changes were for internal
 *   production process requirements.
 *
 * Rev F:
 *   This was the move to the Silex Wi-Fi module, however, a PCB strap was not
 *   implemented. Instead, this relies on a CPU OTP fuse bit burned by our
 *   production process.
 *
 * Rev G:
 *   Exact same mechanical layout as Rev F, grounds a CPU pin as strap indicator.
 *   Therefore, no longer need to check for the OTP fuse.
 */

#define B_BIT	BIT(0)
#define D_BIT	BIT(1)
#define G_BIT	BIT(2)
#define H_BIT	BIT(3)
static inline char normalize_pcb_rev(u8 cpu_strap)
{
	u32 fuse;

	/* This whole table is pulled from the original mapping done in
	 * the original u-boot-imx BSP.
	 *
	 * NOTE! The straps are active low, a value of 0 means the strap is
	 * asserted/set!
	 */
	if (!(cpu_strap & H_BIT))
		return 'H';

	if (!(cpu_strap & G_BIT))
		return 'G';

	/* If we made it here, then we need to test for the Rev F bit that is
	 * set in OTP fuses.
	 *
	 * It is set in GP1, bit 0. GP1 is bank 4, word 6.
	 */
	if (IS_ENABLED(CONFIG_MXC_OCOTP)) {
		if (fuse_read(4, 6, &fuse)) {
			printf("\nUNABLE TO READ GP1 FUSE\n");
		} else {
			if (fuse & BIT(0))
				return 'F';
		}
	} else {
		printf("\nCannot determine exact PCB rev without MXC_OCOTP\n");
	}

	/* Note that we diverge slightly from the original implementation here.
	 * The original u-boot-imx strap decoding would verify B_BIT is low before
	 * checking for D_BIT. If D_BIT was low, then it was rev D, if just B_BIT,
	 * rev B. If B_BIT was high, it would skip and just assume rev A.
	 *
	 * Since we're simplifying the logic here, we keep checking for the
	 * highest revision value strap until we end up at A. Rev D boards (and
	 * later) all have both B and D bits grounded. There is no functional
	 * reason to retain the nested if/else statements when we are just
	 * returning as soon as we find a match.
	 */

	if (!(cpu_strap & D_BIT))
		return 'D'; // Both D and E return this.

	if (!(cpu_strap & B_BIT))
		return 'B';

	return 'A';
}

/* The order of cpu_strap is MSB is the highest PCB lettered strap. i.e. the
 * leftmost bit is the strap pin to indicate Rev H, and the rightmost bit is
 * the strap pin that indicates Rev B (there is no A strap bit). This is so
 * that new strap bits can be added later more easily.
 */
char ts7970_pcb_rev_char(u8 cpu_strap)
{
	return normalize_pcb_rev(cpu_strap);
}
