/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Copyright (C) 2016, 2021-2022 Technologic Systems, Inc. dba embeddedTS
 *
 */

#ifndef __TSFPGA_H__
#define __TSFPGA_H__

int fpga_get_rev(void);
char fpga_get_pcb_rev(void);
void fpga_reset(void);

#endif // __TSFPGA_H__
