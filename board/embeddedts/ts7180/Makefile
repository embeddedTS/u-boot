# SPDX-License-Identifier: GPL-2.0+

# (C) Copyright 2021-2022 Technologic Systems, Inc. dba embeddedTS

obj-y  := ts7180.o

ifdef CONFIG_XPL_BUILD
	obj-y += spl.o
endif

ifndef CONFIG_SPL_BUILD
	obj-y += ../common/micro/micro.o ../common/imx6ul_imu.o ../common/fdt_board_info.o ../common/parse_gpio_straps.o
endif

obj-y += led.o
obj-y += fpga.o
