// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2016, 2021-2022 Technologic Systems, Inc. dba embeddedTS
 *
 */

#include <linux/delay.h>
#include <asm/mach-imx/mxc_i2c.h>
#include <i2c.h>

#include <configs/ts7180.h>
#include "tsfpga.h"

#define FPGA_RESETN		IMX_GPIO_NR(4, 11)

#ifndef CONFIG_SPL_BUILD
static int fpga_read_byte(unsigned int reg)
{
	struct udevice *dev;
	uint8_t val = 0;
	int ret;

	ret = i2c_get_chip_for_busnum(2, 0x28, 2, &dev);
	if (ret) {
		pr_err("FPGA: couldn't access i2c bus index 2 for FPGA\n");
		return ret;
	}

	ret = dm_i2c_read(dev, reg, &val, 1);
	if (ret != 0)
		return ret;
	return val;
}

int fpga_get_rev(void)
{
	return fpga_read_byte(306);
}

char fpga_get_pcb_rev(void)
{
	int rev = fpga_read_byte(312);

	return rev == 'A' || rev == 'B' ? rev : '0';
}
#endif /* !SPL */

void fpga_reset(void)
{
	/* reset the FGPA */
	gpio_direction_output(FPGA_RESETN, 0);
	mdelay(1);
	gpio_direction_output(FPGA_RESETN, 1);
}
