# SPDX-License-Identifier: GPL-2.0+

obj-y := ts4100.o

ifdef CONFIG_XPL_BUILD
obj-y += spl.o
else
obj-y += ../common/bbdetect.o ../common/fdt_board_info.o
endif
