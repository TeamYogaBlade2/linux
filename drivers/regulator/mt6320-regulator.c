// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2026 Akari Tsuyukusa <akkun11.open@gmail.com>
 *
 * based on mt6323-regulator.c
 *     Copyright (c) 2016 MediaTek Inc.
 *     Author: Chen Zhong <chen.zhong@mediatek.com>
 */

#include <linux/module.h>
#include <linux/bits.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mfd/mt6320/registers.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/mt6320-regulator.h>
#include <linux/regulator/of_regulator.h>
#include <linux/string.h>

/*
 * LDO low-power control:
 *   LP_MODE_SET (digital LDOs) / LP_SET (analog LDOs), BIT(1):
 *     software low-power mode setting
 *     0 = Normal
 *     1 = Low-power
 *   LP_SEL (BIT(0)): selects the control source
 *     0 = Software control
 *     1 = SRCLKEN control
 *
 * Mode callbacks only operate when LP_SEL selects software control.
 */
#define MT6320_LDO_MODE_NORMAL	0
#define MT6320_LDO_MODE_LP	1

/*
 * BUCK MODESET (BIT(8) in CON2):
 *   0 = Auto PFM/PWM mode (normal operation, light-load power saving)
 *   1 = Forced PWM mode   (heavy load, fast response)
 *
 * Follows the same convention as MT6397:
 *   REGULATOR_MODE_FAST   → Forced PWM → MODESET=1
 *   REGULATOR_MODE_NORMAL → Auto PFM   → MODESET=0
 *
 * This matches the downstream GPU driver usage:
 *   upmu_set_rg_vrf18_2_modeset(1)  // GPU active: force PWM for stable voltage
 *   upmu_set_rg_vrf18_2_modeset(0)  // GPU idle:   return to auto PFM
 */
#define MT6320_BUCK_MODE_AUTO		0  /* REGULATOR_MODE_NORMAL */
#define MT6320_BUCK_MODE_FORCE_PWM	1  /* REGULATOR_MODE_FAST   */

/*
 * MT6320 regulators' information
 *
 * @desc: standard fields of regulator description.
 * @vselon_reg: CON10 — BUCK voltage register used in HW-control mode.
 * @vselctrl_reg: CON5 — selects SW vs HW voltage control for BUCKs.
 * @vselctrl_mask: BIT(1) — VOSEL_CTRL bit in vselctrl_reg (all BUCKs).
 * @modeset_reg: Register for Normal/Low-Power mode selection.
 * @modeset_mask: Mask for the mode bit in modeset_reg.
 */
struct mt6320_regulator_info {
	struct regulator_desc desc;
	u32 vselon_reg;
	u32 vselctrl_reg;
	u32 vselctrl_mask;
	u32 modeset_reg;
	u32 modeset_mask;
	u32 lp_sel_mask;
	bool vsram_tracking;
};

struct mt6320_suspend_config {
	u32 vsel_reg;
	u32 vsleep_reg;
	u32 vsleep_enable_mask;
	u32 transition_mask;
	u32 transition_value;
};

struct mt6320_regulator_status {
	u32 reg;
	u32 mask;
};

struct mt6320_regulator_enable_control {
	u32 reg;
	u32 mask;
};

/*
 * Regulator output status is read from STATUS0/STATUS1 for both BUCKs
 * and LDOs.
 */
static const struct mt6320_regulator_status
mt6320_regulator_statuses[MT6320_MAX_REGULATOR] = {
	[MT6320_ID_VPROC] = { MT6320_STATUS0, BIT(0) },
	[MT6320_ID_VSRAM] = { MT6320_STATUS0, BIT(1) },
	[MT6320_ID_VCORE] = { MT6320_STATUS0, BIT(2) },
	[MT6320_ID_VM] = { MT6320_STATUS0, BIT(3) },
	[MT6320_ID_VIO18] = { MT6320_STATUS0, BIT(4) },
	[MT6320_ID_VPA] = { MT6320_STATUS0, BIT(5) },
	[MT6320_ID_VRF18] = { MT6320_STATUS0, BIT(6) },
	[MT6320_ID_VRF18_2] = { MT6320_STATUS0, BIT(7) },

	[MT6320_ID_VIO28] = { MT6320_STATUS1, BIT(2) },
	[MT6320_ID_VUSB] = { MT6320_STATUS0, BIT(8) },
	[MT6320_ID_VMC1] = { MT6320_STATUS1, BIT(1) },
	[MT6320_ID_VMCH1] = { MT6320_STATUS1, BIT(0) },
	[MT6320_ID_VEMC_3V3] = { MT6320_STATUS1, BIT(10) },
	[MT6320_ID_VEMC_1V8] = { MT6320_STATUS1, BIT(11) },
	[MT6320_ID_VGP1] = { MT6320_STATUS1, BIT(9) },
	[MT6320_ID_VGP2] = { MT6320_STATUS1, BIT(8) },
	[MT6320_ID_VGP3] = { MT6320_STATUS1, BIT(7) },
	[MT6320_ID_VGP4] = { MT6320_STATUS1, BIT(6) },
	[MT6320_ID_VGP5] = { MT6320_STATUS1, BIT(5) },
	[MT6320_ID_VGP6] = { MT6320_STATUS1, BIT(4) },
	[MT6320_ID_VSIM1] = { MT6320_STATUS0, BIT(12) },
	[MT6320_ID_VSIM2] = { MT6320_STATUS0, BIT(11) },
	[MT6320_ID_VIBR] = { MT6320_STATUS1, BIT(3) },
	[MT6320_ID_VRTC] = { MT6320_STATUS0, BIT(15) },
	[MT6320_ID_VAST] = { MT6320_STATUS1, BIT(14) },

	[MT6320_ID_VRF28] = { MT6320_STATUS0, BIT(13) },
	[MT6320_ID_VRF28_2] = { MT6320_STATUS0, BIT(14) },
	[MT6320_ID_VTCXO] = { MT6320_STATUS0, BIT(9) },
	[MT6320_ID_VTCXO_2] = { MT6320_STATUS0, BIT(10) },
	[MT6320_ID_VA] = { MT6320_STATUS1, BIT(13) },
	[MT6320_ID_VA28] = { MT6320_STATUS1, BIT(15) },
	[MT6320_ID_VCAMA] = { MT6320_STATUS1, BIT(12) },
};

/*
 * EN_CTRL / ON_CTRL selects software or hardware control of the regulator
 * enable state. When hardware control is selected, RG_EN is not authoritative.
 *
 * BUCK EN_CTRL=BIT(0) is in CON5.
 * LDO ON_CTRL fields are either in the individual ANALDO register or in
 * DIGLDO_CON44.
 */
static const struct mt6320_regulator_enable_control
mt6320_regulator_enable_controls[MT6320_MAX_REGULATOR] = {
	[MT6320_ID_VPROC] = { MT6320_VPROC_CON5, BIT(0) },
	[MT6320_ID_VSRAM] = { MT6320_VSRAM_CON5, BIT(0) },
	[MT6320_ID_VCORE] = { MT6320_VCORE_CON5, BIT(0) },
	[MT6320_ID_VM] = { MT6320_VM_CON5, BIT(0) },
	[MT6320_ID_VIO18] = { MT6320_VIO18_CON5, BIT(0) },
	[MT6320_ID_VPA] = { MT6320_VPA_CON5, BIT(0) },
	[MT6320_ID_VRF18] = { MT6320_VRF18_CON5, BIT(0) },
	[MT6320_ID_VRF18_2] = { MT6320_VRF18_2_CON5, BIT(0) },

	[MT6320_ID_VRF28] = { MT6320_ANALDO_CON0, BIT(14) },
	[MT6320_ID_VRF28_2] = { MT6320_ANALDO_CON13, BIT(14) },
	[MT6320_ID_VTCXO] = { MT6320_ANALDO_CON1, BIT(11) },
	[MT6320_ID_VTCXO_2] = { MT6320_ANALDO_CON14, BIT(11) },

	[MT6320_ID_VGP1] = { MT6320_DIGLDO_CON44, BIT(15) },
	[MT6320_ID_VGP2] = { MT6320_DIGLDO_CON44, BIT(14) },
	[MT6320_ID_VGP3] = { MT6320_DIGLDO_CON44, BIT(13) },
	[MT6320_ID_VGP4] = { MT6320_DIGLDO_CON44, BIT(12) },
	[MT6320_ID_VGP5] = { MT6320_DIGLDO_CON44, BIT(11) },
	[MT6320_ID_VGP6] = { MT6320_DIGLDO_CON44, BIT(10) },
	[MT6320_ID_VSIM1] = { MT6320_DIGLDO_CON44, BIT(9) },
	[MT6320_ID_VSIM2] = { MT6320_DIGLDO_CON44, BIT(8) },
	[MT6320_ID_VIBR] = { MT6320_DIGLDO_CON44, BIT(7) },
};

/*
 * Sleep selector and transition controls verified against the MT6589
 * downstream register definitions. VSRAM's sleep selector can be used as an
 * independent suspend target unless the optional VPROC/VSRAM tracking profile
 * is enabled, in which case it becomes a tracking lower bound.
 */
static const struct mt6320_suspend_config
mt6320_suspend_configs[MT6320_MAX_REGULATOR] = {
	[MT6320_ID_VPROC] = {
		.vsel_reg = MT6320_VPROC_CON11,
		.vsleep_reg = MT6320_VPROC_CON18,
		.vsleep_enable_mask = BIT(8),
		.transition_mask = GENMASK(5, 4) | GENMASK(1, 0),
		.transition_value = BIT(4) | GENMASK(1, 0),
	},
	[MT6320_ID_VSRAM] = {
		.vsel_reg = MT6320_VSRAM_CON11,
		.vsleep_reg = MT6320_VSRAM_CON18,
		.vsleep_enable_mask = BIT(8),
		.transition_mask = GENMASK(5, 4) | GENMASK(1, 0),
		.transition_value = BIT(4) | GENMASK(1, 0),
	},
	[MT6320_ID_VCORE] = {
		.vsel_reg = MT6320_VCORE_CON11,
		.vsleep_reg = MT6320_VCORE_CON18,
		.vsleep_enable_mask = BIT(8),
		.transition_mask = GENMASK(1, 0),
		.transition_value = BIT(0),
	},
	[MT6320_ID_VM] = {
		.vsel_reg = MT6320_VM_CON11,
		.vsleep_reg = MT6320_VM_CON18,
		.vsleep_enable_mask = BIT(8),
		.transition_mask = GENMASK(1, 0),
		.transition_value = BIT(0),
	},
	[MT6320_ID_VIO18] = {
		.vsel_reg = MT6320_VIO18_CON11,
		.vsleep_reg = MT6320_VIO18_CON18,
		.vsleep_enable_mask = BIT(8),
	},
};

/*
 * BUCK register map (all addresses confirmed from upmu_hw.h CON definitions)
 * --------------------------------------------------------------------------
 *           CON2     CON5     CON7          CON9     CON10
 *           modeset  vselctrl enable+status vosel_sw voselon
 * VPROC     0x020A   0x0210   0x0214        0x0218   0x021A
 * VSRAM     0x0230   0x0236   0x023A        0x023E   0x0240
 * VCORE     0x025C   0x0262   0x0266        0x026A   0x026C
 * VM        0x0282   0x0288   0x028C        0x0290   0x0292
 * VIO18     0x0304   0x030A   0x030E        0x0312   0x0314
 * VPA       0x032A   0x0330   0x0334        0x0338   0x033A
 * VRF18     0x0354   0x035A   0x035E        0x0362   0x0364
 * VRF18_2   0x037E   0x0384   0x0388        0x038C   0x038E
 *
 * CON7 dual purpose: EN=BIT(0) (enable), qi=BIT(13) (HW status readback)
 * CON5: VOSEL_CTRL=BIT(1)
 * CON2: MODESET=BIT(8) (confirmed from PMIC_RG_Vxxx_MODESET_SHIFT=8)
 *
 * LDO register map (all confirmed from upmu_hw.h + upmu_common.c)
 * ----------------------------------------------------------------
 * enable_reg  = ANALDO_CONn or DIGLDO_CONn (see individual entries)
 * EN bit      = PMIC_RG_Vxxx_EN_SHIFT (each confirmed)
 * modeset_reg = same as enable_reg (LP_SEL=BIT(0) in same register)
 * vosel_reg   = separate CON register per LDO
 * vosel_mask  = pre-shifted: raw_mask << shift
 */

#define MT6320_BUCK(match, vreg, min, max, step, volt_ranges, enreg,	\
		vosel, vosel_mask, voselon, vosel_ctrl, modesetreg)	\
[MT6320_ID_##vreg] = {							\
	.desc = {							\
		.name = #vreg,						\
		.of_match = of_match_ptr(match),			\
		.ops = &mt6320_volt_range_ops,				\
		.type = REGULATOR_VOLTAGE,				\
		.id = MT6320_ID_##vreg,					\
		.owner = THIS_MODULE,					\
		.n_voltages = (max - min)/step + 1,			\
		.linear_ranges = volt_ranges,				\
		.n_linear_ranges = ARRAY_SIZE(volt_ranges),		\
		.vsel_reg = vosel,					\
		.vsel_mask = vosel_mask,				\
		.enable_reg = enreg,					\
		.enable_mask = BIT(0),					\
		.of_map_mode = mt6320_map_mode,				\
	},								\
	.vselon_reg = voselon,						\
	.vselctrl_reg = vosel_ctrl,					\
	.vselctrl_mask = BIT(1),					\
	.modeset_reg = modesetreg,					\
	.modeset_mask = BIT(8),					\
}

/*
 * MT6320_LDO — variable-voltage LDO with software LP mode support.
 *
 * LP_MODE_SET is BIT(1) in the enable register.
 */
#define MT6320_LDO(match, vreg, ldo_volt_table, enreg, enbit, vosel,	\
		vosel_mask)						\
[MT6320_ID_##vreg] = {							\
	.desc = {							\
		.name = #vreg,						\
		.of_match = of_match_ptr(match),			\
		.ops = &mt6320_volt_table_ops,				\
		.type = REGULATOR_VOLTAGE,				\
		.id = MT6320_ID_##vreg,					\
		.owner = THIS_MODULE,					\
		.n_voltages = ARRAY_SIZE(ldo_volt_table),		\
		.volt_table = ldo_volt_table,				\
		.vsel_reg = vosel,					\
		.vsel_mask = vosel_mask,				\
		.enable_reg = enreg,					\
		.enable_mask = BIT(enbit),				\
	},								\
	.modeset_reg = enreg,						\
	.modeset_mask = BIT(1),					\
	.lp_sel_mask = BIT(0),						\
}

/*
 * Variable-voltage LDO without software low-power mode support.
 */
#define MT6320_LDO_NOMODE(match, vreg, ldo_volt_table, enreg, enbit, vosel, \
		vosel_mask)						\
[MT6320_ID_##vreg] = {							\
	.desc = {							\
		.name = #vreg,						\
		.of_match = of_match_ptr(match),			\
		.ops = &mt6320_volt_table_no_mode_ops,			\
		.type = REGULATOR_VOLTAGE,				\
		.id = MT6320_ID_##vreg,					\
		.owner = THIS_MODULE,					\
		.n_voltages = ARRAY_SIZE(ldo_volt_table),		\
		.volt_table = ldo_volt_table,				\
		.vsel_reg = vosel,					\
		.vsel_mask = vosel_mask,				\
		.enable_reg = enreg,					\
		.enable_mask = BIT(enbit),				\
	},								\
}

/*
 * MT6320_REG_FIXED — fixed-voltage LDO
 *
 * Fixed-voltage LDO with software LP mode support.
 */
#define MT6320_REG_FIXED(match, vreg, enreg, enbit, volt)		\
[MT6320_ID_##vreg] = {							\
	.desc = {							\
		.name = #vreg,						\
		.of_match = of_match_ptr(match),			\
		.ops = &mt6320_volt_fixed_ops,				\
		.type = REGULATOR_VOLTAGE,				\
		.id = MT6320_ID_##vreg,					\
		.owner = THIS_MODULE,					\
		.n_voltages = 1,					\
		.enable_reg = enreg,					\
		.enable_mask = BIT(enbit),				\
		.min_uV = volt,						\
	},								\
	.modeset_reg = enreg,						\
	.modeset_mask = BIT(1),					\
	.lp_sel_mask = BIT(0),						\
}

#define MT6320_REG_FIXED_NOMODE(match, vreg, enreg, enbit, volt)	\
[MT6320_ID_##vreg] = {							\
	.desc = {							\
		.name = #vreg,						\
		.of_match = of_match_ptr(match),			\
		.ops = &mt6320_volt_fixed_no_mode_ops,			\
		.type = REGULATOR_VOLTAGE,				\
		.id = MT6320_ID_##vreg,					\
		.owner = THIS_MODULE,					\
		.n_voltages = 1,					\
		.enable_reg = enreg,					\
		.enable_mask = BIT(enbit),				\
		.min_uV = volt,						\
	},								\
	.modeset_reg = 0,						\
	.modeset_mask = 0,						\
}

/*
 * BUCK voltage ranges
 * -------------------
 * All vosel masks confirmed from PMIC_Vxxx_VOSEL_MASK in upmu_hw.h.
 * Base voltages confirmed by back-calculating from real hardware readings.
 *
 * buck_volt_range1: 700 mV, 6.25 mV/step, 7-bit (mask=0x7F)
 *   VPROC: vosel=0x50 -> 700+80*6.25=1200 mV ✓ (real: 1200 mV)
 *   VSRAM: vosel=0x5A -> 700+90*6.25=1262.5 mV ✓ (real: 1262 mV, display truncated)
 *   VCORE: vosel=0x38 -> 700+56*6.25=1050 mV ✓ (real: 1050 mV)
 *   VM:    vosel=0x52 -> 700+82*6.25=1212.5 mV ✓ (real: 1212 mV, display truncated)
 *   Applies to: VPROC, VSRAM, VCORE, VM
 *
 * buck_volt_range2: 500 mV, 50 mV/step, 6-bit (mask=0x3F)
 *   VPA: vosel=0 -> 500 mV ✓ (real: 500 mV = minimum)
 *   Applies to: VPA
 *
 * buck_volt_range3: 1500 mV, 20 mV/step, 5-bit (mask=0x1F)
 *   Confirmed from show_BUCK_VIO18_VOLTAGE() in pmic_mt6320.c:
 *     ret_value = 1500 + (reg_val * 20)
 *   Cross-check: real reading=1800 mV -> reg_val=(1800-1500)/20=15=0x0F ✓
 *   Range: 1500 mV (vosel=0x00) to 2120 mV (vosel=0x1F)
 *   Applies to: VIO18
 *
 * buck_volt_range4: 1050 mV, 25 mV/step, 5-bit (mask=0x1F)
 *   Confirmed by pmic_vrf18_2_usage_protection() in pmic_mt6320.c:
 *     gpu_status_bit=1 -> val=0x1F -> 1050 + 31*25 = 1825 mV (RF mode) ✓
 *     gpu_status_bit=0 -> val=0x04 -> 1050 +  4*25 = 1150 mV (GPU OD mode)
 *   vosel=0x00 gives 1050 mV (GPU OD minimum per datasheet).
 *   VRF18 (1st RF) shares the same CON9 structure; it always operates at
 *   vosel=0x1F=1825 mV and never uses GPU OD mode.
 *   Applies to: VRF18, VRF18_2
 */
static const struct linear_range buck_volt_range1[] = {
	REGULATOR_LINEAR_RANGE(700000, 0, 0x7f, 6250),
};

static const struct linear_range buck_volt_range2[] = {
	REGULATOR_LINEAR_RANGE(500000, 0, 0x3f, 50000),
};

static const struct linear_range buck_volt_range3[] = {
	REGULATOR_LINEAR_RANGE(1500000, 0, 0x1f, 20000),
};

static const struct linear_range buck_volt_range4[] = {
	REGULATOR_LINEAR_RANGE(1050000, 0, 0x1f, 25000),
};

/*
 * LDO voltage tables
 * ------------------
 * All tables confirmed from dct_pmic_XXX_sel() in pmic_mt6320.c.
 * Real hardware readings are noted where available.
 *
 * ldo_volt_table1: VMC  — vosel BIT(4)
 *   Real: 3300 mV (vosel=1)
 */
static const unsigned int ldo_volt_table1[] = {
	1800000, 3300000,
};

/*
 * ldo_volt_table2: VMCH, VEMC_3V3  — vosel BIT(7)
 *   Real: VMCH=3300 mV (vosel=1), VEMC_3V3=3300 mV (vosel=1)
 */
static const unsigned int ldo_volt_table2[] = {
	3000000, 3300000,
};

/*
 * ldo_volt_table3: VEMC_1V8, VGP1-VGP6, VSIM1, VSIM2, VIBR  — vosel [7:5]
 *   Real: VGP1=2800, VGP2=2800, VGP3=2800, VGP4=2800, VGP5=2800, VGP6=1800,
 *         VSIM1=1200, VSIM2=1200, VIBR=2800, VEMC_1V8=1800 mV
 */
static const unsigned int ldo_volt_table3[] = {
	1200000, 1300000, 1500000, 1800000, 2500000, 2800000, 3000000, 3300000,
};

/*
 * ldo_volt_table4: VAST  — vosel [14:13] (descending)
 *   Real: 1200 mV (vosel=0)
 */
static const unsigned int ldo_volt_table4[] = {
	1200000, 1100000, 1000000, 900000,
};

/*
 * VRF28_1 / VRF28_2: selector BIT(3), 1.8/2.85 V.
 */
static const unsigned int ldo_vrf28_voltages[] = {
	1800000, 2850000,
};

/* VTCXO_2: selector BIT(3), 1.8/2.8 V. */
static const unsigned int ldo_vtcxo_2_voltages[] = {
	1800000, 2800000,
};

/*
 * ldo_volt_table6: VA  — vosel BIT(6)
 *   Real: 1800 mV (vosel=0)
 */
static const unsigned int ldo_volt_table6[] = {
	1800000, 2500000,
};

/*
 * ldo_volt_table7: VCAMA  — vosel [7:6] = 0xC0
 *   Real: 2800 mV (vosel=3)
 */
static const unsigned int ldo_volt_table7[] = {
	1500000, 1800000, 2500000, 2800000,
};

static int mt6320_get_status(struct regulator_dev *rdev)
{
	const struct mt6320_regulator_status *status;
	int ret;
	u32 regval;
	struct mt6320_regulator_info *info = rdev_get_drvdata(rdev);

	if (info->desc.id >= ARRAY_SIZE(mt6320_regulator_statuses))
		return -EINVAL;

	status = &mt6320_regulator_statuses[info->desc.id];
	if (!status->mask)
		return -EINVAL;

	ret = regmap_read(rdev->regmap, status->reg, &regval);
	if (ret != 0) {
		dev_err(&rdev->dev, "Failed to read status register: %d\n", ret);
		return ret;
	}

	return (regval & status->mask) ?
		REGULATOR_STATUS_ON : REGULATOR_STATUS_OFF;
}

/*
 * Return 1 when the enable state is controlled by hardware, 0 when it is
 * software-controlled, or a negative errno on read failure.
 */
static int mt6320_enable_is_hw_controlled(struct regulator_dev *rdev)
{
	struct mt6320_regulator_info *info = rdev_get_drvdata(rdev);
	const struct mt6320_regulator_enable_control *control;
	unsigned int regval;
	int ret;

	if ((unsigned int)info->desc.id >=
	    ARRAY_SIZE(mt6320_regulator_enable_controls))
		return -EINVAL;

	control = &mt6320_regulator_enable_controls[info->desc.id];
	if (!control->mask)
		return 0;

	ret = regmap_read(rdev->regmap, control->reg, &regval);
	if (ret)
		return ret;

	return !!(regval & control->mask);
}

static int mt6320_enable(struct regulator_dev *rdev)
{
	int ret;

	ret = mt6320_enable_is_hw_controlled(rdev);
	if (ret < 0)
		return ret;
	if (ret)
		return -EBUSY;

	return regulator_enable_regmap(rdev);
}

static int mt6320_disable(struct regulator_dev *rdev)
{
	int ret;

	ret = mt6320_enable_is_hw_controlled(rdev);
	if (ret < 0)
		return ret;
	if (ret)
		return -EBUSY;

	return regulator_disable_regmap(rdev);
}

static int mt6320_is_enabled(struct regulator_dev *rdev)
{
	int ret;

	ret = mt6320_enable_is_hw_controlled(rdev);
	if (ret < 0)
		return ret;
	if (ret)
		return mt6320_get_status(rdev);

	return regulator_is_enabled_regmap(rdev);
}

static int mt6320_buck_set_voltage_sel(struct regulator_dev *rdev,
				       unsigned int sel)
{
	struct mt6320_regulator_info *info = rdev_get_drvdata(rdev);

	/* VSRAM is a hardware-tracked follower of VPROC in this mode. */
	if (info->vsram_tracking)
		return -EBUSY;

	return regulator_set_voltage_sel_regmap(rdev, sel);
}

static unsigned int mt6320_map_mode(unsigned int mode)
{
	switch (mode) {
	case MT6320_BUCK_MODE_AUTO:
		return REGULATOR_MODE_NORMAL;
	case MT6320_BUCK_MODE_FORCE_PWM:
		return REGULATOR_MODE_FAST;
	default:
		return REGULATOR_MODE_INVALID;
	}
}

static int mt6320_buck_set_mode(struct regulator_dev *rdev, unsigned int mode)
{
	int ret;
	unsigned int val;
	struct mt6320_regulator_info *info = rdev_get_drvdata(rdev);

	switch (mode) {
	case REGULATOR_MODE_FAST:
		/* Force PWM: heavy load, stable voltage (e.g. GPU active) */
		val = MT6320_BUCK_MODE_FORCE_PWM;
		break;
	case REGULATOR_MODE_NORMAL:
		/* Auto PFM: light load, power saving */
		val = MT6320_BUCK_MODE_AUTO;
		break;
	default:
		return -EINVAL;
	}

	val <<= ffs(info->modeset_mask) - 1;

	ret = regmap_update_bits(rdev->regmap, info->modeset_reg,
				 info->modeset_mask, val);
	return ret;
}

static unsigned int mt6320_buck_get_mode(struct regulator_dev *rdev)
{
	unsigned int val;
	int ret;
	struct mt6320_regulator_info *info = rdev_get_drvdata(rdev);

	ret = regmap_read(rdev->regmap, info->modeset_reg, &val);
	if (ret < 0)
		return ret;

	val &= info->modeset_mask;
	val >>= ffs(info->modeset_mask) - 1;

	switch (val) {
	case MT6320_BUCK_MODE_FORCE_PWM:
		return REGULATOR_MODE_FAST;
	case MT6320_BUCK_MODE_AUTO:
		return REGULATOR_MODE_NORMAL;
	default:
		return -EINVAL;
	}
}

static int mt6320_ldo_set_mode(struct regulator_dev *rdev, unsigned int mode)
{
	unsigned int val, regval;
	int ret;
	struct mt6320_regulator_info *info = rdev_get_drvdata(rdev);

	if (!info->modeset_mask || !info->lp_sel_mask) {
		dev_err(&rdev->dev, "regulator %s doesn't support set_mode\n",
			info->desc.name);
		return -EINVAL;
	}

	switch (mode) {
	case REGULATOR_MODE_STANDBY:
		val = MT6320_LDO_MODE_LP;
		break;
	case REGULATOR_MODE_NORMAL:
		val = MT6320_LDO_MODE_NORMAL;
		break;
	default:
		return -EINVAL;
	}

	ret = regmap_read(rdev->regmap, info->modeset_reg, &regval);
	if (ret)
		return ret;

	if (regval & info->lp_sel_mask)
		return -EBUSY;

	val <<= ffs(info->modeset_mask) - 1;

	return regmap_update_bits(rdev->regmap, info->modeset_reg,
				  info->modeset_mask, val);
}

static unsigned int mt6320_ldo_get_mode(struct regulator_dev *rdev)
{
	unsigned int val;
	int ret;
	struct mt6320_regulator_info *info = rdev_get_drvdata(rdev);

	if (!info->modeset_mask || !info->lp_sel_mask) {
		dev_err(&rdev->dev, "regulator %s doesn't support get_mode\n",
			info->desc.name);
		return -EINVAL;
	}

	ret = regmap_read(rdev->regmap, info->modeset_reg, &val);
	if (ret)
		return ret;

	if (val & info->lp_sel_mask)
		return -EBUSY;

	val &= info->modeset_mask;
	val >>= ffs(info->modeset_mask) - 1;

	return val ? REGULATOR_MODE_STANDBY : REGULATOR_MODE_NORMAL;
}

static int mt6320_set_suspend_voltage(struct regulator_dev *rdev, int uV)
{
	struct mt6320_regulator_info *info = rdev_get_drvdata(rdev);
	const struct mt6320_suspend_config *config;
	int selector, ret;

	if (info->desc.id >= ARRAY_SIZE(mt6320_suspend_configs))
		return -EOPNOTSUPP;

	/* The VSRAM sleep selector is a lower bound while tracking is active. */
	if (info->vsram_tracking)
		return -EOPNOTSUPP;

	config = &mt6320_suspend_configs[info->desc.id];
	if (!config->vsel_reg)
		return -EOPNOTSUPP;

	selector = regulator_map_voltage_linear_range(rdev, uV, uV);
	if (selector < 0)
		return selector;

	ret = regmap_update_bits(rdev->regmap, config->vsel_reg,
				 rdev->desc->vsel_mask, selector);
	if (ret)
		return ret;

	if (config->transition_mask) {
		ret = regmap_update_bits(rdev->regmap, config->vsleep_reg,
					 config->transition_mask,
					 config->transition_value);
		if (ret)
			return ret;
	}

	/* Enable sleep-voltage transition after programming its parameters. */
	return regmap_update_bits(rdev->regmap, config->vsleep_reg,
				  config->vsleep_enable_mask,
				  config->vsleep_enable_mask);
}

static const struct regulator_ops mt6320_volt_range_ops = {
	.list_voltage		= regulator_list_voltage_linear_range,
	.map_voltage		= regulator_map_voltage_linear_range,
	.set_voltage_sel	= mt6320_buck_set_voltage_sel,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
	.enable			= mt6320_enable,
	.disable		= mt6320_disable,
	.is_enabled		= mt6320_is_enabled,
	.get_status		= mt6320_get_status,
	.set_mode		= mt6320_buck_set_mode,
	.get_mode		= mt6320_buck_get_mode,
	.set_suspend_voltage	= mt6320_set_suspend_voltage,
};

static const struct regulator_ops mt6320_volt_table_ops = {
	.list_voltage		= regulator_list_voltage_table,
	.map_voltage		= regulator_map_voltage_iterate,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
	.enable			= mt6320_enable,
	.disable		= mt6320_disable,
	.is_enabled		= mt6320_is_enabled,
	.get_status		= mt6320_get_status,
	.set_mode		= mt6320_ldo_set_mode,
	.get_mode		= mt6320_ldo_get_mode,
};

static const struct regulator_ops mt6320_volt_table_no_mode_ops = {
	.list_voltage		= regulator_list_voltage_table,
	.map_voltage		= regulator_map_voltage_iterate,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
	.enable			= mt6320_enable,
	.disable		= mt6320_disable,
	.is_enabled		= mt6320_is_enabled,
	.get_status		= mt6320_get_status,
};

static const struct regulator_ops mt6320_volt_fixed_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.enable			= mt6320_enable,
	.disable		= mt6320_disable,
	.is_enabled		= mt6320_is_enabled,
	.get_status		= mt6320_get_status,
	.set_mode		= mt6320_ldo_set_mode,
	.get_mode		= mt6320_ldo_get_mode,
};

static const struct regulator_ops mt6320_volt_fixed_no_mode_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.enable			= mt6320_enable,
	.disable		= mt6320_disable,
	.is_enabled		= mt6320_is_enabled,
	.get_status		= mt6320_get_status,
};

/* The array is indexed by id (MT6320_ID_XXX) */
static const struct mt6320_regulator_info mt6320_regulators[] = {
	/*
	 * BUCKs
	 * -----
	 * All addresses confirmed from upmu_hw.h VPROC_CONn etc.
	 * enable_reg = CON7  EN=BIT(0), qi=BIT(13)
	 * vselctrl   = CON5  VOSEL_CTRL=BIT(1)
	 * vosel_sw   = CON9
	 * voselon    = CON10
	 * modeset    = CON2  MODESET=BIT(8)
	 */

	/* VPROC  CPU  0.7-1.493 V  (6.25 mV/step, mask=0x7F) */
	MT6320_BUCK("buck_vproc", VPROC, 700000, 1493750, 6250,
		buck_volt_range1,
		MT6320_VPROC_CON7,
		MT6320_VPROC_CON9, 0x7f,
		MT6320_VPROC_CON10,
		MT6320_VPROC_CON5,
		MT6320_VPROC_CON2),

	/* VSRAM  Memory  0.7-1.493 V  (6.25 mV/step, mask=0x7F) */
	MT6320_BUCK("buck_vsram", VSRAM, 700000, 1493750, 6250,
		buck_volt_range1,
		MT6320_VSRAM_CON7, MT6320_VSRAM_CON9, 0x7f,
		MT6320_VSRAM_CON10, MT6320_VSRAM_CON5, MT6320_VSRAM_CON2),

	/* VCORE  MDSYS/Infra  0.7-1.493 V  (6.25 mV/step, mask=0x7F) */
	MT6320_BUCK("buck_vcore", VCORE, 700000, 1493750, 6250,
		buck_volt_range1,
		MT6320_VCORE_CON7, MT6320_VCORE_CON9, 0x7f,
		MT6320_VCORE_CON10, MT6320_VCORE_CON5, MT6320_VCORE_CON2),

	/* VM  0.7-1.493 V  (6.25 mV/step, mask=0x7F) */
	MT6320_BUCK("buck_vm", VM, 700000, 1493750, 6250,
		buck_volt_range1,
		MT6320_VM_CON7, MT6320_VM_CON9, 0x7f,
		MT6320_VM_CON10, MT6320_VM_CON5, MT6320_VM_CON2),

	/* VIO18  IO App.  1.5-2.12 V  (20 mV/step, mask=0x1F, real: vosel=0x0F=1800 mV) */
	MT6320_BUCK("buck_vio18", VIO18, 1500000, 2120000, 20000,
		buck_volt_range3,
		MT6320_VIO18_CON7, MT6320_VIO18_CON9, 0x1f,
		MT6320_VIO18_CON10, MT6320_VIO18_CON5, MT6320_VIO18_CON2),

	/* VPA  3GPA  0.5-3.65 V  (50 mV/step, mask=0x3F) */
	MT6320_BUCK("buck_vpa", VPA, 500000, 3650000, 50000,
		buck_volt_range2,
		MT6320_VPA_CON7, MT6320_VPA_CON9, 0x3f,
		MT6320_VPA_CON10, MT6320_VPA_CON5, MT6320_VPA_CON2),

	/* VRF18  1st RF  1.825 V nominal  (25 mV/step, mask=0x1F, vosel=0x1F=1825 mV) */
	MT6320_BUCK("buck_vrf18", VRF18, 1050000, 1825000, 25000,
		buck_volt_range4,
		MT6320_VRF18_CON7, MT6320_VRF18_CON9, 0x1f,
		MT6320_VRF18_CON10, MT6320_VRF18_CON5, MT6320_VRF18_CON2),

	/*
	 * VRF18_2  2nd RF / GPU OD  (25 mV/step, mask=0x1F)
	 * vosel=0x1F -> 1825 mV (RF mode, confirmed from real hardware + usage_protection)
	 * vosel=0x04 -> 1150 mV (GPU OD mode, set by pmic_vrf18_2_usage_protection)
	 * vosel=0x00 -> 1050 mV (GPU OD minimum per datasheet)
	 */
	MT6320_BUCK("buck_vrf18_2", VRF18_2, 1050000, 1825000, 25000,
		buck_volt_range4,
		MT6320_VRF18_2_CON7, MT6320_VRF18_2_CON9, 0x1f,
		MT6320_VRF18_2_CON10, MT6320_VRF18_2_CON5,
		MT6320_VRF18_2_CON2),

	/*
	 * Analog LDOs
	 * -----------
	 * enable_reg = ANALDO_CONn  (confirmed from upmu_hw.h)
	 * EN bit     = confirmed from PMIC_RG_Vxxx_EN_SHIFT
	 * LP_SEL     = BIT(0) in same enable_reg (confirmed from upmu_common.c)
	 * vosel_reg  = separate ANALDO_CONn
	 * vosel_mask = pre-shifted (raw_mask << shift)
	 *
	 * VRF28_1 / VRF28_2: datasheet 2.85 V; downstream uses same vosel
	 * encoding (0=1800/1=2850). Real hardware reads back 2800 mV for
	 * vosel=1 due to display truncation; 2850 mV is the correct spec value.
	 */

	/* VRF28_1  MDSYS  1.8/2.85 V  (ANALDO_CON0=0x0400, EN=BIT(12)) */
	MT6320_LDO_NOMODE("ldo_vrf28", VRF28, ldo_vrf28_voltages,
		MT6320_ANALDO_CON0, 12, MT6320_ANALDO_CON9, BIT(3)),

	/* VTCXO_1  MDSYS  2.8 V fixed (ANALDO_CON1=0x0402, EN=BIT(10)) */
	MT6320_REG_FIXED("ldo_vtcxo", VTCXO,
		MT6320_ANALDO_CON1, 10, 2800000),

	/* VA  1.8/2.5 V  (ANALDO_CON2=0x0404, EN=BIT(14)) */
	MT6320_LDO("ldo_va", VA, ldo_volt_table6,
		MT6320_ANALDO_CON2, 14, MT6320_ANALDO_CON8, BIT(6)),

	/* VA28  2.8 V fixed  (ANALDO_CON3=0x0406, EN=BIT(14)) */
	MT6320_REG_FIXED("ldo_va28", VA28,
		MT6320_ANALDO_CON3, 14, 2800000),

	/* VCAMA  1.5/1.8/2.5/2.8 V  (ANALDO_CON4=0x0408, EN=BIT(15)) */
	MT6320_LDO_NOMODE("ldo_vcama", VCAMA, ldo_volt_table7,
		MT6320_ANALDO_CON4, 15, MT6320_ANALDO_CON10, 0x3 << 6),

	/* VRF28_2  General  1.8/2.85 V  (ANALDO_CON13=0x041A, EN=BIT(12)) */
	MT6320_LDO_NOMODE("ldo_vrf28_2", VRF28_2, ldo_vrf28_voltages,
		MT6320_ANALDO_CON13, 12, MT6320_ANALDO_CON12, BIT(3)),

	/* VTCXO_2  MDSYS  1.8/2.8 V  (ANALDO_CON14=0x041C, EN=BIT(10)) */
	MT6320_LDO("ldo_vtcxo_2", VTCXO_2, ldo_vtcxo_2_voltages,
		MT6320_ANALDO_CON14, 10, MT6320_ANALDO_CON11, BIT(3)),

	/*
	 * Digital LDOs
	 * ------------
	 * enable_reg = DIGLDO_CONn  (confirmed from upmu_hw.h)
	 * EN bit     = confirmed from PMIC_RG_Vxxx_EN_SHIFT / PMIC_Vxxx_EN_SHIFT
	 * LP_SEL     = BIT(0) in same enable_reg (confirmed from upmu_common.c)
	 * vosel_reg  = separate DIGLDO_CONn
	 * vosel_mask = pre-shifted (raw_mask << shift)
	 */

	/* VIO28  2.8 V fixed  (DIGLDO_CON0=0x0420, EN=BIT(14)) */
	MT6320_REG_FIXED("ldo_vio28", VIO28, MT6320_DIGLDO_CON0, 14, 2800000),

	/* VUSB  3.3 V fixed  (DIGLDO_CON2=0x0422, EN=BIT(14)) */
	MT6320_REG_FIXED("ldo_vusb", VUSB, MT6320_DIGLDO_CON2, 14, 3300000),

	/* VMC1  T-Card  1.8/3.3 V  (DIGLDO_CON3=0x0424, EN=BIT(12)) */
	MT6320_LDO("ldo_vmc1", VMC1, ldo_volt_table1,
		MT6320_DIGLDO_CON3, 12, MT6320_DIGLDO_CON24, BIT(4)),

	/* VMCH1  T-Card  3.0/3.3 V  (DIGLDO_CON5=0x0426, EN=BIT(14)) */
	MT6320_LDO("ldo_vmch1", VMCH1, ldo_volt_table2,
		MT6320_DIGLDO_CON5, 14, MT6320_DIGLDO_CON26, BIT(7)),

	/* VEMC_3V3  eMMC Core  3.0/3.3 V  (DIGLDO_CON6=0x0428, EN=BIT(14)) */
	MT6320_LDO("ldo_vemc_3v3", VEMC_3V3, ldo_volt_table2,
		MT6320_DIGLDO_CON6, 14, MT6320_DIGLDO_CON27, BIT(7)),

	/* VEMC_1V8  eMMC  1.2-3.3 V  (DIGLDO_CON37=0x0462, EN=BIT(14)) */
	MT6320_LDO("ldo_vemc_1v8", VEMC_1V8, ldo_volt_table3,
		MT6320_DIGLDO_CON37, 14, MT6320_DIGLDO_CON38, 0x7 << 5),

	/* VGP1  VCAMD  1.2-3.3 V  (DIGLDO_CON7=0x042A, EN=BIT(15)) */
	MT6320_LDO("ldo_vgp1", VGP1, ldo_volt_table3,
		MT6320_DIGLDO_CON7, 15, MT6320_DIGLDO_CON28, 0x7 << 5),

	/* VGP2  VCAM_IO  1.2-3.3 V  (DIGLDO_CON8=0x042C, EN=BIT(15)) */
	MT6320_LDO("ldo_vgp2", VGP2, ldo_volt_table3,
		MT6320_DIGLDO_CON8, 15, MT6320_DIGLDO_CON29, 0x7 << 5),

	/* VGP3  VCAM_AF  1.2-3.3 V  (DIGLDO_CON9=0x042E, EN=BIT(15)) */
	MT6320_LDO("ldo_vgp3", VGP3, ldo_volt_table3,
		MT6320_DIGLDO_CON9, 15, MT6320_DIGLDO_CON30, 0x7 << 5),

	/* VGP4  CTP/CMMB  1.2-3.3 V  (DIGLDO_CON10=0x0430, EN=BIT(15)) */
	MT6320_LDO("ldo_vgp4", VGP4, ldo_volt_table3,
		MT6320_DIGLDO_CON10, 15, MT6320_DIGLDO_CON31, 0x7 << 5),

	/* VGP5  CTP/CMMB  1.2-3.3 V  (DIGLDO_CON11=0x0432, EN=BIT(15)) */
	MT6320_LDO("ldo_vgp5", VGP5, ldo_volt_table3,
		MT6320_DIGLDO_CON11, 15, MT6320_DIGLDO_CON32, 0x7 << 5),

	/* VGP6  CTP/CMMB  1.2-3.3 V  (DIGLDO_CON12=0x0434, EN=BIT(15)) */
	MT6320_LDO("ldo_vgp6", VGP6, ldo_volt_table3,
		MT6320_DIGLDO_CON12, 15, MT6320_DIGLDO_CON33, 0x7 << 5),

	/* VSIM1  1.2-3.3 V  (DIGLDO_CON13=0x0436, EN=BIT(15)) */
	MT6320_LDO("ldo_vsim1", VSIM1, ldo_volt_table3,
		MT6320_DIGLDO_CON13, 15, MT6320_DIGLDO_CON34, 0x7 << 5),

	/* VSIM2  1.2-3.3 V  (DIGLDO_CON14=0x0438, EN=BIT(15)) */
	MT6320_LDO("ldo_vsim2", VSIM2, ldo_volt_table3,
		MT6320_DIGLDO_CON14, 15, MT6320_DIGLDO_CON35, 0x7 << 5),

	/* VIBR  Vibrator  1.2-3.3 V  (DIGLDO_CON39=0x0466, EN=BIT(15)) */
	MT6320_LDO("ldo_vibr", VIBR, ldo_volt_table3,
		MT6320_DIGLDO_CON39, 15, MT6320_DIGLDO_CON40, 0x7 << 5),

	/*
	 * VRTC  RTC Block  2.8 V fixed  (DIGLDO_CON15=0x043A, EN=BIT(8))
	 * No LP_SEL function in upmu_common.c for VRTC.
	 */
	MT6320_REG_FIXED_NOMODE("ldo_vrtc", VRTC,
		MT6320_DIGLDO_CON15, 8, 2800000),

	/*
	 * VAST  MT6168  0.9-1.2 V  (DIGLDO_CON20=0x0444, EN=BIT(12))
	 * enable_reg and vosel_reg share the same address (DIGLDO_CON20).
	 * LP_SEL=BIT(0) also in DIGLDO_CON20.
	 */
	MT6320_LDO("ldo_vast", VAST, ldo_volt_table4,
		MT6320_DIGLDO_CON20, 12, MT6320_DIGLDO_CON20, 0x3 << 13),
};

static int mt6320_set_buck_vosel_reg(struct platform_device *pdev,
				     struct mt6320_regulator_info *regulators)
{
	struct mt6397_chip *mt6320 = dev_get_drvdata(pdev->dev.parent);
	int i, ret;
	u32 regval;

	for (i = 0; i < MT6320_MAX_REGULATOR; i++) {
		if (regulators[i].vselctrl_reg) {
			ret = regmap_read(mt6320->regmap,
					  regulators[i].vselctrl_reg, &regval);
			if (ret) {
				dev_err(&pdev->dev,
					"Failed to read buck ctrl register 0x%x: %d\n",
					regulators[i].vselctrl_reg, ret);
				return ret;
			}

			if (regval & regulators[i].vselctrl_mask) {
				regulators[i].desc.vsel_reg =
					regulators[i].vselon_reg;
			}
		}
	}

	return 0;
}

struct mt6320_reg_setting {
	u32 reg;
	u32 mask;
	u32 value;
};

static int mt6320_apply_reg_settings(struct device *dev, struct regmap *regmap,
				     const struct mt6320_reg_setting *settings,
				     size_t num_settings)
{
	size_t i;
	int ret;

	for (i = 0; i < num_settings; i++) {
		ret = regmap_update_bits(regmap, settings[i].reg,
					 settings[i].mask, settings[i].value);
		if (ret) {
			dev_err(dev, "failed to configure register 0x%x: %d\n",
				settings[i].reg, ret);
			return ret;
		}
	}

	return 0;
}

static int mt6320_prepare_tracking_vsel_on(struct device *dev,
					   struct regmap *regmap,
					   struct mt6320_regulator_info *info)
{
	u32 ctrl, selector;
	u32 selector_reg;
	int ret;

	ret = regmap_read(regmap, info->vselctrl_reg, &ctrl);
	if (ret)
		return ret;

	if (ctrl & info->vselctrl_mask)
		selector_reg = info->vselon_reg;
	else
		selector_reg = info->desc.vsel_reg;

	ret = regmap_read(regmap, selector_reg, &selector);
	if (ret)
		return ret;

	selector &= info->desc.vsel_mask;
	if (info->desc.id == MT6320_ID_VSRAM &&
	    (selector < 0x38 || selector > 0x58)) {
		dev_err(dev, "VSRAM selector 0x%x is outside tracking limits\n",
			selector);
		return -ERANGE;
	}

	if (selector_reg == info->vselon_reg)
		return 0;

	/* Preserve the active voltage when switching to the VOSEL_ON bank. */
	return regmap_update_bits(regmap, info->vselon_reg,
				  info->desc.vsel_mask, selector);
}

static int mt6320_configure_vproc_vsram_tracking(struct device *dev,
						struct regmap *regmap,
						unsigned int chip_id,
						struct mt6320_regulator_info *regulators)
{
	static const struct mt6320_reg_setting settings[] = {
		/* Program the tracking limits before enabling either tracker. */
		/* CON19: VOSEL offset/delta = 2/2 (low-power profile). */
		{ MT6320_VSRAM_CON19, GENMASK(14, 8) | GENMASK(6, 0),
		  (0x02 << 8) | 0x02 },
		/* CON20: VOSEL_ON high/low bounds = 0x58/0x38. */
		{ MT6320_VSRAM_CON20, GENMASK(14, 8) | GENMASK(6, 0),
		  (0x58 << 8) | 0x38 },
		/* CON21: VOSEL_SLEEP lower bound = 0x18 after low-power setup. */
		{ MT6320_VSRAM_CON21, GENMASK(6, 0), 0x18 },
		{ MT6320_VPROC_CON5, BIT(4), BIT(4) },
		{ MT6320_VPROC_CON5, BIT(1), BIT(1) },
		{ MT6320_VSRAM_CON5, BIT(5) | BIT(4), BIT(5) | BIT(4) },
		{ MT6320_VSRAM_CON5, BIT(1), BIT(1) },
	};
	int ret;

	if (!of_property_read_bool(dev->of_node,
				    "mediatek,enable-vproc-vsram-tracking"))
		return 0;

	/* The downstream tracking profile is defined for E1 and E2+. */
	if (chip_id != 0x1020 && chip_id < 0x2020)
		return -EOPNOTSUPP;

	ret = mt6320_prepare_tracking_vsel_on(dev, regmap,
					      &regulators[MT6320_ID_VPROC]);
	if (ret)
		return ret;

	ret = mt6320_prepare_tracking_vsel_on(dev, regmap,
					      &regulators[MT6320_ID_VSRAM]);
	if (ret)
		return ret;

	ret = mt6320_apply_reg_settings(dev, regmap, settings,
					ARRAY_SIZE(settings));
	if (ret)
		return ret;

	regulators[MT6320_ID_VSRAM].vsram_tracking = true;

	return 0;
}

static int mt6320_init_sfchg(struct device *dev, struct regmap *regmap,
			     unsigned int chip_id)
{
	static const struct mt6320_reg_setting settings[] = {
		/* pmic_low_power_setting() overrides the init rates with 0x08. */
		{ MT6320_VPROC_CON8,
		  BIT(15) | GENMASK(14, 8) | BIT(7) | GENMASK(6, 0),
		  BIT(15) | (0x08 << 8) | BIT(7) | 0x08 },
		{ MT6320_VSRAM_CON8,
		  BIT(15) | GENMASK(14, 8) | BIT(7) | GENMASK(6, 0),
		  BIT(15) | (0x08 << 8) | BIT(7) | 0x08 },
		{ MT6320_VCORE_CON8,
		  BIT(15) | GENMASK(14, 8) | BIT(7) | GENMASK(6, 0),
		  BIT(15) | (0x08 << 8) | BIT(7) | 0x08 },
		{ MT6320_VPA_CON8, BIT(15) | BIT(7), BIT(15) | BIT(7) },
	};

	if (!of_property_read_bool(dev->of_node, "mediatek,enable-sfchg"))
		return 0;

	/* The downstream profile configures these fields on E1 and E2+. */
	if (chip_id != 0x1020 && chip_id < 0x2020)
		return -EOPNOTSUPP;

	return mt6320_apply_reg_settings(dev, regmap, settings,
					 ARRAY_SIZE(settings));
}

static int mt6320_init_burst_dlc(struct device *dev, struct regmap *regmap,
				 unsigned int chip_id)
{
	static const struct mt6320_reg_setting e1_settings[] = {
		{ MT6320_VPROC_CON5, BIT(2), BIT(2) },
		{ MT6320_VPROC_CON15, GENMASK(9, 8), 0 },
		{ MT6320_VCORE_CON5, BIT(2), BIT(2) },
		{ MT6320_VCORE_CON15, GENMASK(9, 8), 0 },
		{ MT6320_VM_CON5, BIT(2), BIT(2) },
		{ MT6320_VM_CON15, GENMASK(9, 8), 0 },
		{ MT6320_VPA_CON16, GENMASK(1, 0), GENMASK(1, 0) },
		{ MT6320_VPA_CON19, BIT(0), BIT(0) },
	};
	static const struct mt6320_reg_setting e2_settings[] = {
		{ MT6320_VPA_CON16, GENMASK(5, 4) | GENMASK(1, 0),
		  GENMASK(5, 4) | GENMASK(1, 0) },
		{ MT6320_VPA_CON19, BIT(0), BIT(0) },
	};

	if (!of_property_read_bool(dev->of_node,
				    "mediatek,enable-static-burst-dlc"))
		return 0;

	if (chip_id == 0x1020)
		return mt6320_apply_reg_settings(dev, regmap, e1_settings,
						 ARRAY_SIZE(e1_settings));

	if (chip_id >= 0x2020)
		return mt6320_apply_reg_settings(dev, regmap, e2_settings,
						 ARRAY_SIZE(e2_settings));

	return -EOPNOTSUPP;
}

static int mt6320_configure_vtcxo(struct device *dev, struct regmap *regmap)
{
	const char *source;
	u32 mask, value;
	int ret;

	if (!of_find_property(dev->of_node, "mediatek,vtcxo-clock-source",
			      NULL))
		return 0;

	ret = of_property_read_string(dev->of_node,
				      "mediatek,vtcxo-clock-source", &source);
	if (ret)
		return ret;

	if (!strcmp(source, "rtc32k")) {
		mask = GENMASK(14, 12) | BIT(11) | BIT(1) | BIT(0);
		value = (3 << 12) | BIT(11);
	} else if (!strcmp(source, "srclken")) {
		mask = BIT(11) | BIT(10) | GENMASK(6, 4) | BIT(0);
		value = BIT(10) | (3 << 4) | BIT(0);
	} else {
		dev_err(dev, "invalid VTCXO clock source '%s'\n", source);
		return -EINVAL;
	}

	return regmap_update_bits(regmap, MT6320_ANALDO_CON1, mask, value);
}

static int mt6320_regulator_probe(struct platform_device *pdev)
{
	struct mt6397_chip *mt6320 = dev_get_drvdata(pdev->dev.parent);
	struct regulator_config config = {};
	struct regulator_dev *rdev;
	struct mt6320_regulator_info *regulators;
	int i, ret;
	u32 reg_value;

	regulators = devm_kmemdup(&pdev->dev, mt6320_regulators,
				  sizeof(mt6320_regulators), GFP_KERNEL);
	if (!regulators)
		return -ENOMEM;

	/* Read PMIC chip revision */
	ret = regmap_read(mt6320->regmap, MT6320_CID, &reg_value);
	if (ret) {
		dev_err(&pdev->dev, "Failed to read Chip ID: %d\n", ret);
		return ret;
	}
	dev_info(&pdev->dev, "Chip ID = 0x%x\n", reg_value);

	ret = mt6320_configure_vproc_vsram_tracking(&pdev->dev,
						    mt6320->regmap, reg_value,
						    regulators);
	if (ret)
		return ret;

	/* Read VOSEL_CTRL after the tracking profile selects the ON banks. */
	ret = mt6320_set_buck_vosel_reg(pdev, regulators);
	if (ret)
		return ret;

	ret = mt6320_init_sfchg(&pdev->dev, mt6320->regmap, reg_value);
	if (ret)
		return ret;

	ret = mt6320_init_burst_dlc(&pdev->dev, mt6320->regmap, reg_value);
	if (ret)
		return ret;

	ret = mt6320_configure_vtcxo(&pdev->dev, mt6320->regmap);
	if (ret)
		return ret;

	for (i = 0; i < MT6320_MAX_REGULATOR; i++) {
		config.dev = &pdev->dev;
		config.driver_data = &regulators[i];
		config.regmap = mt6320->regmap;
		rdev = devm_regulator_register(&pdev->dev,
				&regulators[i].desc, &config);
		if (IS_ERR(rdev)) {
			dev_err(&pdev->dev, "failed to register %s\n",
				regulators[i].desc.name);
			return PTR_ERR(rdev);
		}
	}
	return 0;
}

static const struct platform_device_id mt6320_platform_ids[] = {
	{"mt6320-regulator", 0},
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(platform, mt6320_platform_ids);

static struct platform_driver mt6320_regulator_driver = {
	.driver = {
		.name = "mt6320-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = mt6320_regulator_probe,
	.id_table = mt6320_platform_ids,
};

module_platform_driver(mt6320_regulator_driver);

MODULE_AUTHOR("Akari Tsuyukusa <akkun11.open@gmail.com>");
MODULE_DESCRIPTION("Regulator Driver for MediaTek MT6320 PMIC");
MODULE_LICENSE("GPL v2");
