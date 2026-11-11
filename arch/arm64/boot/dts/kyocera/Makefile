# SPDX-License-Identifier: GPL-2.0
# BALMUDA Phone (A101BM, kyoto) - Kyocera MIZUKI04

dtb-$(CONFIG_MACH_BALMUDA_KYOTO) += \
	lito.dtb \
	lito-v2.dtb

ifeq ($(CONFIG_BUILD_ARM64_DT_OVERLAY),y)
dtbo-$(CONFIG_MACH_BALMUDA_KYOTO) += \
	sm7250-MIZUKI04-rev00-overlay.dtbo \
	sm7250-MIZUKI04-rev10-overlay.dtbo \
	sm7250-MIZUKI04-rev12-overlay.dtbo \
	sm7250-MIZUKI04-rev50-overlay.dtbo

sm7250-MIZUKI04-rev00-overlay.dtbo-base := lito.dtb lito-v2.dtb
sm7250-MIZUKI04-rev10-overlay.dtbo-base := lito.dtb lito-v2.dtb
sm7250-MIZUKI04-rev12-overlay.dtbo-base := lito.dtb lito-v2.dtb
sm7250-MIZUKI04-rev50-overlay.dtbo-base := lito.dtb lito-v2.dtb
endif

always		:= $(dtb-y)
subdir-y	:= $(dts-dirs)
clean-files	:= *.dtb *.dtbo
