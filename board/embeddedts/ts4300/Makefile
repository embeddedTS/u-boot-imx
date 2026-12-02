#
# Copyright 2023-2024 embeddedTS
#
# SPDX-License-Identifier:      GPL-2.0+
#

obj-y += ts4300.o
obj-y += ../../../board/nxp/common/

ifdef CONFIG_XPL_BUILD
obj-y += spl.o
obj-y += lpddr4x-8gb.o
obj-y += lpddr4x-16gb.o
else
obj-y += ../common/ts-macs.o
endif

obj-y += ../common/fpga_bootloader.o ../common/wizard.o
obj-y += baseboards.o
obj-y += bbdetect.o
