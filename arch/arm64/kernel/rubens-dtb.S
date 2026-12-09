/* SPDX-License-Identifier: GPL-2.0-only */
/* Firmware supplies the SKU-specific ISEE reservation before paging. */
.section .data..ro_after_init, "aw"
.balign 8
.global _binary_arch_arm64_boot_dts_mediatek_mt6895_xiaomi_rubens_dtb_start
.global _binary_arch_arm64_boot_dts_mediatek_mt6895_xiaomi_rubens_dtb_end
_binary_arch_arm64_boot_dts_mediatek_mt6895_xiaomi_rubens_dtb_start:
.incbin "arch/arm64/kernel/rubens-board.dtb"
_binary_arch_arm64_boot_dts_mediatek_mt6895_xiaomi_rubens_dtb_end:
