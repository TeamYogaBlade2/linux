// SPDX-License-Identifier: GPL-2.0-only
/*
 * Author: Akari Tsuyukusa <akkun11.open@gmail.com>
 */
#include <linux/platform_device.h>
#include <linux/mod_devicetable.h>

#include "clk-mtk.h"
#include "clk-gate.h"

#include <dt-bindings/clock/mediatek,mt6589-mfgtop.h>

#define MFG_CG_CON	0x0000
#define MFG_CG_SET	0x0004
#define MFG_CG_CLR	0x0008
#define MFG_RESET	0x000c

static const struct mtk_gate_regs mfg_cg_regs = {
	.set_ofs = MFG_CG_SET,
	.clr_ofs = MFG_CG_CLR,
	.sta_ofs = MFG_CG_CON,
};

#define GATE_MFG(_id, _name, _parent, _shift)				\
	GATE_MTK(_id, _name, _parent, &mfg_cg_regs, _shift, &mtk_clk_gate_ops_setclr)

static const struct mtk_gate mfg_clks[] = {
	GATE_MFG(CLK_MFG_AXI, "mfg_axi", "axi_sel", 0), /* mt8135 (or infra_mfgaxi) */
	GATE_MFG(CLK_MFG_MEM, "mfg_mem", "smi_mfg_as_sel", 1),
	GATE_MFG(CLK_MFG_G3D, "mfg_g3d", "mfg_sel", 2),
	GATE_MFG(CLK_MFG_HYD, "mfg_hyd", "hyd_sel", 3),
};

static u16 mfg_rst_ofs[] = { MFG_RESET };

static const struct mtk_clk_rst_desc mfg_clk_rst_desc = {
	.version = MTK_RST_SIMPLE,
	.rst_bank_ofs = mfg_rst_ofs,
	.rst_bank_nr = ARRAY_SIZE(mfg_rst_ofs),
};

static const struct mtk_clk_desc mfg_desc = {
	.clks = mfg_clks,
	.num_clks = ARRAY_SIZE(mfg_clks),
	.rst_desc = &mfg_clk_rst_desc,
};

static const struct of_device_id of_match_clk_mt6589_mfg[] = {
	{
		.compatible = "mediatek,mt6589-mfgtop",
		.data = &mfg_desc,
	}, {
		/* sentinel */
	}
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6589_mfg);

static struct platform_driver clk_mt6589_mfg_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6589-mfg",
		.of_match_table = of_match_clk_mt6589_mfg,
	},
};
module_platform_driver(clk_mt6589_mfg_drv);

MODULE_DESCRIPTION("MediaTek MT6589 MFG_TOP clocks driver");
MODULE_LICENSE("GPL");
