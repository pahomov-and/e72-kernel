# SPDX-License-Identifier: GPL-2.0
# Nokia E72 (RM-530, RapuYama). e72.dts includes e5.dts (the E5 board, the base of
# the shared RapuYama blocks); e72-cell.dts = e72.dts + the modem runtime nodes (MDI
# rings, cbus semaphore, SIM bridge) for the e72_cell_defconfig kernel; e72-level.dts =
# test variant with the wl1251 interrupt as a level interrupt.
dtb-$(CONFIG_ARCH_RAPUYAMA) += \
	e72.dtb \
	e72-cell.dtb \
	e72-level.dtb
