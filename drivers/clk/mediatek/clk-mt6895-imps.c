// SPDX-License-Identifier: GPL-2.0-only
/* MT6895 south I2C wrapper. */
#include <dt-bindings/clock/mt6895-clk.h>
#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs imps_regs = {
	.sta_ofs = 0xe00,
	.clr_ofs = 0xe04,
	.set_ofs = 0xe08,
};

/*
 * The PMIC and fuel-gauge buses still use boot-enabled clocks and a
 * fixed 26 MHz DT clock. Keep their shared i2c_ck parent running when
 * I2C2/4/8 drop their last vote, and preserve the other boot gates.
 */
#define IMPS_GATE(bus, bit, flags) \
	GATE_MTK_FLAGS(CLK_IMPS_AP_CLOCK_I2C##bus, "imps_i2c" #bus, "i2c_ck", \
		       &imps_regs, bit, &mtk_clk_gate_ops_setclr, flags)

static const struct mtk_gate imps_gates[] = {
	IMPS_GATE(1, 0, CLK_IGNORE_UNUSED),
	IMPS_GATE(2, 1, 0),
	IMPS_GATE(3, 2, CLK_IGNORE_UNUSED),
	IMPS_GATE(4, 3, 0),
	IMPS_GATE(7, 4, CLK_IS_CRITICAL),
	IMPS_GATE(8, 5, 0),
	IMPS_GATE(9, 6, CLK_IGNORE_UNUSED),
};

static const struct mtk_clk_desc imps_desc = {
	.clks = imps_gates,
	.num_clks = ARRAY_SIZE(imps_gates),
};

static const struct of_device_id imps_match[] = {
	{ .compatible = "mediatek,mt6895-imp_iic_wrap_s", .data = &imps_desc },
	{ }
};

static struct platform_driver imps_driver = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6895-imps",
		.of_match_table = imps_match,
	},
};
builtin_platform_driver(imps_driver);

MODULE_LICENSE("GPL");
