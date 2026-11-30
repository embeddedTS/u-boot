/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2016-2026 Technologic Systems, Inc. dba embeddedTS
 */

#ifndef STRAP_DECODE_H
#define STRAP_DECODE_H

#include <asm/types.h>

/* Return a single character that reflects the PCB revision.
 *
 * @param cpu_strap A bit field that is the raw value of the IO copper straps
 *		    with the LSB being the strap matching the lowest value Rev
 *		    strap, i.e. the Rev B strap. And the MSB being the higest
 *                  value Rev strap.
 * @returns A single character that is the PCB revision, uppercase.
 */
char ts7970_pcb_rev_char(u8 cpu_strap);

#endif // STRAP_DECODE_H
