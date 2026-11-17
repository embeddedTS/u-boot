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
 *
 * Since the strap meaning has been otherwise uniform in use through history,
 * with any specific bit in the normalized output not having any real meaning,
 * the full space is arbitrarily remapped to an enum and we just match it from
 * that.
 */
enum rev_normal {
	REV_A = 0,
	REV_B,
	REV_C, // Unused, but, here for completeness
	REV_D,
	REV_E, // Indistinguishable from Rev D
	REV_F,
	REV_G,
	REV_H,
};

#define B_BIT	BIT(0)
#define D_BIT	BIT(1)
#define G_BIT	BIT(2)
#define H_BIT	BIT(3)
static inline enum rev_normal normalize_pcb_rev(u8 cpu_strap)
{
	/* This whole table is pulled from the original mapping done in
	 * the original u-boot-imx BSP.
	 *
	 * NOTE! The straps are active low, a value of 0 means the strap is
	 * asserted/set!
	 */
	if (!(cpu_strap & H_BIT))
		return REV_H;

	if (!(cpu_strap & G_BIT))
		return REV_G;

	/* If we made it here, then we need to test for the Rev F bit that is
	 * set in OTP fuses.
	 */
	/* TODO */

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
		return REV_D; // Both D and E return this.

	if (!(cpu_strap & B_BIT))
		return REV_B;

	return REV_A;
}

/* The order of cpu_strap is MSB is the highest PCB lettered strap. i.e. the
 * leftmost bit is the strap pin to indicate Rev H, and the rightmost bit is
 * the strap pin that indicates Rev B (there is no A strap bit). This is so
 * that new strap bits can be added later more easily.
 */
char ts7970_pcb_rev_char(u8 cpu_strap)
{
	/* Since we normalize to a linear enum and the normalization process
	 * returns the correct value from that, our rev char can simply add the
	 * enum offset to the 'A' character and that is the correct Rev.
	 */
	return ('A' + (char)normalize_pcb_rev(cpu_strap));
}
