# SPDX-License-Identifier: GPL-2.0+

obj-y := ts7553v2.o

ifdef CONFIG_XPL_BUILD
obj-y += spl.o
else
obj-y += ../common/parse_gpio_straps.o ../common/fdt_board_info.o
endif
