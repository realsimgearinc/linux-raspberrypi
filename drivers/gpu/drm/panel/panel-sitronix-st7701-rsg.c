// SPDX-License-Identifier: GPL-2.0+
/*
 * Copyright (C) 2019, Amarula Solutions.
 * Copyright (C) 2025, RealSimGear Inc.
 * Author: Chris Collins <chris@realsimgear.com>
*/

/* this is specifically to support our unusual DCS channel
 * for a ST7701 based display connected to a DPI interface.
 *
 * This is heavily adapted both from Jagan Teki's original st7701
 * driver and the panel-simple driver since the original st7701 driver
 * didn't seem to support DPI at all, nor unusual command channels.
 *
 * If there was a better abstraction for DCS command paths, this
 * probably wouldn't have been quite so necessary to split out.
 *
 * - CC.
*/

#include <linux/bitfield.h>
#include <linux/gpio/consumer.h>
#include <linux/delay.h>
#include <linux/media-bus-format.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <linux/mfd/rsg28-i2c.h>

#include <video/mipi_display.h>
#include <video/display_timing.h>
#include <video/of_display_timing.h>
#include <video/videomode.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_print.h>

/* Command2 BKx selection command */
#define DSI_CMD2BKX_SEL			0xFF
#define DSI_CMD1			0
#define DSI_CMD2			BIT(4)
#define DSI_CMD2BK_MASK			GENMASK(3, 0)

/* Command2, BK0 commands */
#define DSI_CMD2_BK0_PVGAMCTRL		0xB0 /* Positive Voltage Gamma Control */
#define DSI_CMD2_BK0_NVGAMCTRL		0xB1 /* Negative Voltage Gamma Control */
#define DSI_CMD2_BK0_LNESET		0xC0 /* Display Line setting */
#define DSI_CMD2_BK0_PORCTRL		0xC1 /* (Vertical) Porch control */
#define DSI_CMD2_BK0_INVSEL		0xC2 /* Inversion selection, Frame Rate Control */
#define DSI_CMD2_BK0_RGBCTRL		0xC3 /* RGB Mode control including Sync polarities and mode, and backporch widths */

/* Command2, BK1 commands */
#define DSI_CMD2_BK1_VRHS		0xB0 /* Vop amplitude setting */
#define DSI_CMD2_BK1_VCOM		0xB1 /* VCOM amplitude setting */
#define DSI_CMD2_BK1_VGHSS		0xB2 /* VGH Voltage setting */
#define DSI_CMD2_BK1_TESTCMD		0xB3 /* TEST Command Setting */
#define DSI_CMD2_BK1_VGLS		0xB5 /* VGL Voltage setting */
#define DSI_CMD2_BK1_PWCTLR1		0xB7 /* Power Control 1 */
#define DSI_CMD2_BK1_PWCTLR2		0xB8 /* Power Control 2 */
#define DSI_CMD2_BK1_SPD1		0xC1 /* Source pre_drive timing set1 */
#define DSI_CMD2_BK1_SPD2		0xC2 /* Source EQ2 Setting */
#define DSI_CMD2_BK1_MIPISET1		0xD0 /* MIPI Setting 1 */

/*
 * Command2 with BK function selection.
 *
 * BIT[4].....CN2
 * BIT[1:0]...BKXSEL
 * 1:00 = CMD2BK0, Command2 BK0
 * 1:01 = CMD2BK1, Command2 BK1
 * 1:11 = CMD2BK3, Command2 BK3
 * 0:00 = Command2 disable
 */
#define DSI_CMD2BK0_SEL			0x10
#define DSI_CMD2BK1_SEL			0x11
#define DSI_CMD2BK3_SEL			0x13
#define DSI_CMD2BKX_SEL_NONE		0x00
#define SPI_CMD2BK3_SEL			(SPI_DATA_FLAG | DSI_CMD2BK3_SEL)
#define SPI_CMD2BK1_SEL			(SPI_DATA_FLAG | DSI_CMD2BK1_SEL)
#define SPI_CMD2BK0_SEL			(SPI_DATA_FLAG | DSI_CMD2BK0_SEL)
#define SPI_CMD2BKX_SEL_NONE		(SPI_DATA_FLAG | DSI_CMD2BKX_SEL_NONE)

/* Command2, BK0 bytes */
#define DSI_CMD2_BK0_GAMCTRL_AJ_MASK	GENMASK(7, 6)
#define DSI_CMD2_BK0_GAMCTRL_VC0_MASK	GENMASK(3, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC4_MASK	GENMASK(5, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC8_MASK	GENMASK(5, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC16_MASK	GENMASK(4, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC24_MASK	GENMASK(4, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC52_MASK	GENMASK(3, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC80_MASK	GENMASK(5, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC108_MASK	GENMASK(3, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC147_MASK	GENMASK(3, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC175_MASK	GENMASK(5, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC203_MASK	GENMASK(3, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC231_MASK	GENMASK(4, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC239_MASK	GENMASK(4, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC247_MASK	GENMASK(5, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC251_MASK	GENMASK(5, 0)
#define DSI_CMD2_BK0_GAMCTRL_VC255_MASK	GENMASK(4, 0)
#define DSI_CMD2_BK0_LNESET_LINE_MASK	GENMASK(6, 0)
#define DSI_CMD2_BK0_LNESET_LDE_EN	BIT(7)
#define DSI_CMD2_BK0_LNESET_LINEDELTA	GENMASK(1, 0)
#define DSI_CMD2_BK0_PORCTRL_VBP_MASK	GENMASK(7, 0)
#define DSI_CMD2_BK0_PORCTRL_VFP_MASK	GENMASK(7, 0)
#define DSI_CMD2_BK0_INVSEL_ONES_MASK	GENMASK(5, 4)
#define DSI_CMD2_BK0_INVSEL_NLINV_MASK	GENMASK(2, 0)
#define DSI_CMD2_BK0_INVSEL_RTNI_MASK	GENMASK(4, 0)

/* Command2, BK1 bytes */
#define DSI_CMD2_BK1_VRHA_MASK		GENMASK(7, 0)
#define DSI_CMD2_BK1_VCOM_MASK		GENMASK(7, 0)
#define DSI_CMD2_BK1_VGHSS_MASK		GENMASK(3, 0)
#define DSI_CMD2_BK1_TESTCMD_VAL	BIT(7)
#define DSI_CMD2_BK1_VGLS_ONES		BIT(6)
#define DSI_CMD2_BK1_VGLS_MASK		GENMASK(3, 0)
#define DSI_CMD2_BK1_PWRCTRL1_AP_MASK	GENMASK(7, 6)
#define DSI_CMD2_BK1_PWRCTRL1_APIS_MASK	GENMASK(3, 2)
#define DSI_CMD2_BK1_PWRCTRL1_APOS_MASK	GENMASK(1, 0)
#define DSI_CMD2_BK1_PWRCTRL2_AVDD_MASK	GENMASK(5, 4)
#define DSI_CMD2_BK1_PWRCTRL2_AVCL_MASK	GENMASK(1, 0)
#define DSI_CMD2_BK1_SPD1_ONES_MASK	GENMASK(6, 4)
#define DSI_CMD2_BK1_SPD1_T2D_MASK	GENMASK(3, 0)
#define DSI_CMD2_BK1_SPD2_ONES_MASK	GENMASK(6, 4)
#define DSI_CMD2_BK1_SPD2_T3D_MASK	GENMASK(3, 0)
#define DSI_CMD2_BK1_MIPISET1_ONES	BIT(7)
#define DSI_CMD2_BK1_MIPISET1_EOT_EN	BIT(3)

#define CFIELD_PREP(_mask, _val)					\
	(((typeof(_mask))(_val) << (__builtin_ffsll(_mask) - 1)) & (_mask))

enum op_bias {
	OP_BIAS_OFF = 0,
	OP_BIAS_MIN,
	OP_BIAS_MIDDLE,
	OP_BIAS_MAX
};

struct st7701_rsg;

struct st7701_rsg_panel_desc {
	unsigned int lanes;
	u32 mediabus_format;
	unsigned int panel_sleep_delay;
	void (*init_sequence)(struct st7701_rsg *st7701);
	unsigned int conn_type;

	/* TFT matrix driver configuration, panel specific. */
	const u8	pv_gamma[16];	/* Positive voltage gamma control */
	const u8	nv_gamma[16];	/* Negative voltage gamma control */
	const u8	nlinv;		/* Inversion selection */
	const u32	vop_uv;		/* Vop in uV */
	const u32	vcom_uv;	/* Vcom in uV */
	const u16	vgh_mv;		/* Vgh in mV */
	const s16	vgl_mv;		/* Vgl in mV */
	const u16	avdd_mv;	/* Avdd in mV */
	const s16	avcl_mv;	/* Avcl in mV */
	const enum op_bias	gamma_op_bias;
	const enum op_bias	input_op_bias;
	const enum op_bias	output_op_bias;
	const u16	t2d_ns;		/* T2D in ns */
	const u16	t3d_ns;		/* T3D in ns */
	const bool	eot_en;

	/* GIP sequence, fully custom and undocumented. */
	void		(*gip_sequence)(struct st7701_rsg *st7701);
};

struct st7701_rsg {
	struct drm_panel panel;
	struct display_timing timing;
	u32 width_mm;
	u32 height_mm;

	struct rsg28_i2c_data *rsg28_device;
	struct mipi_dsi_device *dsi;
	const struct device *dev;
	const struct st7701_rsg_panel_desc *desc;

	/* derived automatically from the timing */
	u32 bus_flags;

	struct regulator_bulk_data supplies[2];
	unsigned int sleep_delay;
	enum drm_panel_orientation orientation;
};

static inline struct st7701_rsg *panel_to_st7701_rsg(struct drm_panel *panel)
{
	return container_of(panel, struct st7701_rsg, panel);
}

static inline int st7701_rsg_dsi_write(struct st7701_rsg *st7701, const void *seq,
				   size_t len)
{
	return rsg28_i2c_dcs_tx(st7701->rsg28_device, seq, len);
}

#define ST7701_RSG_DSI(st7701, seq...)				\
	{							\
		const u8 d[] = { seq };				\
		st7701_rsg_dsi_write(st7701, d, ARRAY_SIZE(d));	\
	}

static u8 st7701_rsg_vgls_map(struct st7701_rsg *st7701)
{
	const struct st7701_rsg_panel_desc *desc = st7701->desc;
	struct {
		s32	vgl;
		u8	val;
	} map[16] = {
		{ -7060, 0x0 }, { -7470, 0x1 },
		{ -7910, 0x2 }, { -8140, 0x3 },
		{ -8650, 0x4 }, { -8920, 0x5 },
		{ -9210, 0x6 }, { -9510, 0x7 },
		{ -9830, 0x8 }, { -10170, 0x9 },
		{ -10530, 0xa }, { -10910, 0xb },
		{ -11310, 0xc }, { -11730, 0xd },
		{ -12200, 0xe }, { -12690, 0xf }
	};
	int i;

	for (i = 0; i < ARRAY_SIZE(map); i++)
		if (desc->vgl_mv == map[i].vgl)
			return map[i].val;

	return 0;
}

static void st7701_rsg_switch_cmd_bkx(struct st7701_rsg *st7701, bool cmd2, u8 bkx)
{
	u8 val;

	if (cmd2)
		val = DSI_CMD2 | FIELD_PREP(DSI_CMD2BK_MASK, bkx);
	else
		val = DSI_CMD1;

	ST7701_RSG_DSI(st7701, DSI_CMD2BKX_SEL, 0x77, 0x01, 0x00, 0x00, val);
}


static void st7701_rsg_generic_init_sequence(struct st7701_rsg *st7701)
{
	const struct st7701_rsg_panel_desc *desc = st7701->desc;

	// const struct drm_display_mode *mode = desc->mode;
	const struct display_timing *timing = &st7701->timing;
	const u8 linecount8 = timing->vactive.typ / 8;
	const u8 linecountrem2 = (timing->vactive.typ % 8) / 2;

	u8 cmd_buf[31] = {0, };

	ST7701_RSG_DSI(st7701, MIPI_DCS_SOFT_RESET);

	/* We need to wait 5ms before sending new commands, but 120ms to exit sleep */
	msleep(120);

	ST7701_RSG_DSI(st7701, MIPI_DCS_EXIT_SLEEP_MODE);

	msleep(st7701->sleep_delay);

	/* Command2, BK0 */
	st7701_rsg_switch_cmd_bkx(st7701, true, 0);

	cmd_buf[0] = DSI_CMD2_BK0_PVGAMCTRL;
	memcpy(cmd_buf+1, desc->pv_gamma, ARRAY_SIZE(desc->pv_gamma));

	st7701_rsg_dsi_write(st7701, cmd_buf, ARRAY_SIZE(desc->pv_gamma)+1);

	cmd_buf[0] = DSI_CMD2_BK0_NVGAMCTRL;
	memcpy(cmd_buf+1, desc->nv_gamma, ARRAY_SIZE(desc->nv_gamma));

	st7701_rsg_dsi_write(st7701, cmd_buf, ARRAY_SIZE(desc->nv_gamma)+1);

	/*
	 * Vertical line count configuration:
	 * Line[6:0]: select number of vertical lines of the TFT matrix in
	 *            multiples of 8 lines
	 * LDE_EN: enable sub-8-line granularity line count
	 * Line_delta[1:0]: add 0/2/4/6 extra lines to line count selected
	 *                  using Line[6:0]
	 *
	 * Total number of vertical lines:
	 * LN = ((Line[6:0] + 1) * 8) + (LDE_EN ? Line_delta[1:0] * 2 : 0)
	 */
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK0_LNESET,
		       FIELD_PREP(DSI_CMD2_BK0_LNESET_LINE_MASK, linecount8 - 1) |
		       (linecountrem2 ? DSI_CMD2_BK0_LNESET_LDE_EN : 0),
		       FIELD_PREP(DSI_CMD2_BK0_LNESET_LINEDELTA, linecountrem2));
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK0_PORCTRL,
		       FIELD_PREP(DSI_CMD2_BK0_PORCTRL_VBP_MASK,
				  timing->vback_porch.typ),
		       FIELD_PREP(DSI_CMD2_BK0_PORCTRL_VFP_MASK,
				  timing->vfront_porch.typ));

	/*
	 * Horizontal pixel count configuration:
	 * PCLK = 512 + (RTNI[4:0] * 16)
	 * The PCLK is number of pixel clock per line, which matches
	 * mode htotal. The minimum is 512 PCLK.
	 */
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK0_INVSEL,
		       DSI_CMD2_BK0_INVSEL_ONES_MASK |
		       FIELD_PREP(DSI_CMD2_BK0_INVSEL_NLINV_MASK, desc->nlinv),
		       FIELD_PREP(DSI_CMD2_BK0_INVSEL_RTNI_MASK,
				  (clamp((u32)timing->hsync_len.typ, 512U, 1008U) - 512) / 16));

	/* if this is a DPI display, turn on HV sync explicitly if we
	 * have no DE flag polarity set and configure the back porch
	 * widths */
	if (desc->conn_type == DRM_MODE_CONNECTOR_DPI) {
		u8 flag_bits = 0;
		if (timing->flags & (DISPLAY_FLAGS_DE_LOW|DISPLAY_FLAGS_DE_HIGH)) {
			if (timing->flags & DISPLAY_FLAGS_DE_LOW) {
				flag_bits |= BIT(0);
			}
		} else {
			/* turn on HV sync mode (which uses the front porch widths */
			flag_bits |= BIT(7);
		}
		if (timing->flags & DISPLAY_FLAGS_HSYNC_HIGH) {
			flag_bits |= BIT(2);
		}
		if (timing->flags & DISPLAY_FLAGS_VSYNC_HIGH) {
			flag_bits |= BIT(3);
		}
		/* NOTE: the display flag is the driven edge, we want
		 * to sample on the reverse edge so the signals are
		 * stable.  BIT(1) enables negative edge sampling, to
		 * match the positive edge drive.
		*/
		if (timing->flags & DISPLAY_FLAGS_PIXDATA_POSEDGE) {
			flag_bits |= BIT(1);
		}
		ST7701_RSG_DSI(st7701, DSI_CMD2_BK0_RGBCTRL,
			       flag_bits, timing->vback_porch.typ, timing->hback_porch.typ);
	}

	/* Command2, BK1 */
	st7701_rsg_switch_cmd_bkx(st7701, true, 1);

	/* Vop = 3.5375V + (VRHA[7:0] * 0.0125V) */
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_VRHS,
		       FIELD_PREP(DSI_CMD2_BK1_VRHA_MASK,
				  DIV_ROUND_CLOSEST(desc->vop_uv - 3537500, 12500)));

	/* Vcom = 0.1V + (VCOM[7:0] * 0.0125V) */
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_VCOM,
		       FIELD_PREP(DSI_CMD2_BK1_VCOM_MASK,
				  DIV_ROUND_CLOSEST(desc->vcom_uv - 100000, 12500)));

	/* Vgh = 11.5V + (VGHSS[7:0] * 0.5V) */
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_VGHSS,
		       FIELD_PREP(DSI_CMD2_BK1_VGHSS_MASK,
				  DIV_ROUND_CLOSEST(clamp(desc->vgh_mv,
							  (u16)11500,
							  (u16)17000) - 11500,
						    500)));

	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_TESTCMD, DSI_CMD2_BK1_TESTCMD_VAL);

	/* Vgl is non-linear */
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_VGLS,
		       DSI_CMD2_BK1_VGLS_ONES |
		       FIELD_PREP(DSI_CMD2_BK1_VGLS_MASK, st7701_rsg_vgls_map(st7701)));

	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_PWCTLR1,
		   FIELD_PREP(DSI_CMD2_BK1_PWRCTRL1_AP_MASK,
			      desc->gamma_op_bias) |
		   FIELD_PREP(DSI_CMD2_BK1_PWRCTRL1_APIS_MASK,
			      desc->input_op_bias) |
		   FIELD_PREP(DSI_CMD2_BK1_PWRCTRL1_APOS_MASK,
			      desc->output_op_bias));

	/* Avdd = 6.2V + (AVDD[1:0] * 0.2V) , Avcl = -4.4V - (AVCL[1:0] * 0.2V) */
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_PWCTLR2,
		       FIELD_PREP(DSI_CMD2_BK1_PWRCTRL2_AVDD_MASK,
				  DIV_ROUND_CLOSEST(desc->avdd_mv - 6200, 200)) |
		       FIELD_PREP(DSI_CMD2_BK1_PWRCTRL2_AVCL_MASK,
				  DIV_ROUND_CLOSEST(-4400 - desc->avcl_mv, 200)));

	/* T2D = 0.2us * T2D[3:0] */
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_SPD1,
		       DSI_CMD2_BK1_SPD1_ONES_MASK |
		       FIELD_PREP(DSI_CMD2_BK1_SPD1_T2D_MASK,
				  DIV_ROUND_CLOSEST(desc->t2d_ns, 200)));

	/* T3D = 4us + (0.8us * T3D[3:0]) */
	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_SPD2,
		       DSI_CMD2_BK1_SPD2_ONES_MASK |
		       FIELD_PREP(DSI_CMD2_BK1_SPD2_T3D_MASK,
				  DIV_ROUND_CLOSEST(desc->t3d_ns - 4000, 800)));

	ST7701_RSG_DSI(st7701, DSI_CMD2_BK1_MIPISET1,
		       DSI_CMD2_BK1_MIPISET1_ONES |
		       (desc->eot_en ? DSI_CMD2_BK1_MIPISET1_EOT_EN : 0));
}

/* 480x480 panel with model# "ZL028-40RB-A1" from unknown mfg */
static void zl02840rba1_gip_sequence(struct st7701_rsg *st7701)
{
	/* issue the switch to Command 2, BK1 to make sure we're in
	 * the right preconditions for this initialisation block.
	*/
	st7701_rsg_switch_cmd_bkx(st7701, true, 1);

	ST7701_RSG_DSI(st7701, 0xE0, 0x00, 0x00, 0x02);
	ST7701_RSG_DSI(st7701, 0xE1, 0x06, 0x30, 0x08, 0x30, 0x05, 0x30, 0x07,
		       0x30, 0x00, 0x33, 0x33);
	ST7701_RSG_DSI(st7701, 0xE2, 0x11, 0x11, 0x33, 0x33, 0xF4, 0x00, 0x00,
		       0x00, 0xF4, 0x00, 0x00, 0x00);
	ST7701_RSG_DSI(st7701, 0xE3, 0x00, 0x00, 0x11, 0x11);
	ST7701_RSG_DSI(st7701, 0xE4, 0x44, 0x44);
	ST7701_RSG_DSI(st7701, 0xE5, 0x0D, 0xF5, 0x30, 0xF0, 0x0F, 0xF7, 0x30,
		       0xF0, 0x09, 0xF1, 0x30, 0xF0, 0x0B, 0xF3, 0x30, 0xF0);
	ST7701_RSG_DSI(st7701, 0xE6, 0x00, 0x00, 0x11, 0x11);
	ST7701_RSG_DSI(st7701, 0xE7, 0x44, 0x44);
	ST7701_RSG_DSI(st7701, 0xE8, 0x0C, 0xF4, 0x30, 0xF0, 0x0E, 0xF6, 0x30,
		       0xF0, 0x08, 0xF0, 0x30, 0xF0, 0x0A, 0xF2, 0x30, 0xF0);
	ST7701_RSG_DSI(st7701, 0xE9, 0x36, 0x01);
	ST7701_RSG_DSI(st7701, 0xEB, 0x00, 0x01, 0xE4, 0xE4, 0x44, 0x88, 0x40);
	ST7701_RSG_DSI(st7701, 0xED, 0xFF, 0x10, 0xAF, 0x76, 0x54, 0x2B, 0xCF,
		       0xFF, 0xFF, 0xFC, 0xB2, 0x45, 0x67, 0xFA, 0x01, 0xFF);
	ST7701_RSG_DSI(st7701, 0xEF, 0x08, 0x08, 0x08, 0x45, 0x3F, 0x54);

	/* and exit from command 2 mode */
	st7701_rsg_switch_cmd_bkx(st7701, false, 0);
}

static int st7701_rsg_prepare(struct drm_panel *panel)
{
	struct st7701_rsg *st7701 = panel_to_st7701_rsg(panel);
	int ret;

	rsg28_i2c_set_panel_rst(st7701->rsg28_device, true);

	ret = regulator_bulk_enable(ARRAY_SIZE(st7701->supplies),
				    st7701->supplies);
	if (ret < 0)
		return ret;
	msleep(20);

	rsg28_i2c_set_panel_rst(st7701->rsg28_device, false);

	msleep(150);

	if (st7701->desc->init_sequence) {
		st7701->desc->init_sequence(st7701);
	}

	if (st7701->desc->gip_sequence) {
		st7701->desc->gip_sequence(st7701);
	}

	/* Disable Command2 */
	st7701_rsg_switch_cmd_bkx(st7701, false, 0);

	printk(KERN_DEBUG "st7701-rsg: setting input mode\n");

	ST7701_RSG_DSI(st7701, MIPI_DCS_SET_PIXEL_FORMAT, 0x66);
	ST7701_RSG_DSI(st7701, MIPI_DCS_SET_ADDRESS_MODE, 0x00);
	ST7701_RSG_DSI(st7701, MIPI_DCS_SET_TEAR_ON, 0x00);

	printk(KERN_DEBUG "st7701-rsg: prepare finished\n");

	return 0;
}

static int st7701_rsg_enable(struct drm_panel *panel)
{
	struct st7701_rsg *st7701 = panel_to_st7701_rsg(panel);

	ST7701_RSG_DSI(st7701, MIPI_DCS_SET_DISPLAY_ON);

	return 0;
}

static int st7701_rsg_disable(struct drm_panel *panel)
{
	struct st7701_rsg *st7701 = panel_to_st7701_rsg(panel);

	ST7701_RSG_DSI(st7701, MIPI_DCS_SET_DISPLAY_OFF);

	return 0;
}

static int st7701_rsg_unprepare(struct drm_panel *panel)
{
	struct st7701_rsg *st7701 = panel_to_st7701_rsg(panel);

	ST7701_RSG_DSI(st7701, MIPI_DCS_ENTER_SLEEP_MODE);

	msleep(st7701->sleep_delay);

	rsg28_i2c_set_panel_rst(st7701->rsg28_device, true);

	/* During the Resetting period, the display will be blanked
	 * (The display is entering blanking sequence, which maximum
	 * time is 120 ms, when Reset Starts in Sleep Out –mode. The
	 * display remains the blank state in Sleep In –mode.) and
	 * then return to Default condition for Hardware Reset.
	 *
	 * So we need wait sleep_delay time to make sure reset completed.
	 */
	msleep(st7701->sleep_delay);

	regulator_bulk_disable(ARRAY_SIZE(st7701->supplies), st7701->supplies);

	return 0;
}

static int st7701_rsg_make_mode_from_timing(struct st7701_rsg *st7701, struct drm_connector *connector)
{
	struct videomode vm;
	struct drm_display_mode *mode = NULL;

	videomode_from_timing(&st7701->timing, &vm);
	mode = drm_mode_create(connector->dev);
	if (!mode) {
		dev_err(st7701->dev, "failed to add mode %ux%u\n",
			st7701->timing.hactive.typ, st7701->timing.vactive.typ);
		return -ENOMEM;
	}
	drm_display_mode_from_videomode(&vm, mode);
	mode->type |= DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	drm_mode_probed_add(connector, mode);

	return 0;
}

static int st7701_rsg_get_modes(struct drm_panel *panel,
				struct drm_connector *connector)
{
	struct st7701_rsg *st7701 = panel_to_st7701_rsg(panel);
	int ret;

	ret = st7701_rsg_make_mode_from_timing(st7701, connector);
	if (ret < 0) {
		return ret;
	}

	if (st7701->desc->mediabus_format)
		drm_display_info_set_bus_formats(&connector->display_info,
						 &st7701->desc->mediabus_format,
						 1);

	connector->display_info.bus_flags = st7701->bus_flags;
	connector->display_info.width_mm = st7701->width_mm;
	connector->display_info.height_mm = st7701->height_mm;

	/*
	 * TODO: Remove once all drm drivers call
	 * drm_connector_set_orientation_from_panel()
	 */
	drm_connector_set_panel_orientation(connector, st7701->orientation);

	return 1;
}

static enum drm_panel_orientation st7701_rsg_get_orientation(struct drm_panel *panel)
{
	struct st7701_rsg *st7701 = panel_to_st7701_rsg(panel);

	return st7701->orientation;
}

static const struct drm_panel_funcs st7701_rsg_funcs = {
	.disable	= st7701_rsg_disable,
	.unprepare	= st7701_rsg_unprepare,
	.prepare	= st7701_rsg_prepare,
	.enable		= st7701_rsg_enable,
	.get_modes	= st7701_rsg_get_modes,
	.get_orientation = st7701_rsg_get_orientation,
};

static const struct st7701_rsg_panel_desc zl02840rba1_desc = {
	.mediabus_format = MEDIA_BUS_FMT_RGB666_1X24_CPADHI,
	.init_sequence = st7701_rsg_generic_init_sequence,
	.conn_type = DRM_MODE_CONNECTOR_DPI,
	.pv_gamma = { 0x05, 0x12, 0x98, 0x0e, 0x0f, 0x07, 0x07, 0x09,
		      0x09, 0x23, 0x05, 0x52, 0x0f, 0x67, 0x2c, 0x11 },
	.nv_gamma = { 0x0b, 0x11, 0x97, 0x0c, 0x12, 0x06, 0x06, 0x08,
		      0x08, 0x22, 0x03, 0x51, 0x11, 0x66, 0x2b, 0x0f },
	.nlinv = 7,
	.vop_uv = 4700000,
	.vcom_uv = 662500,
	.vgh_mv = 12000,
	.vgl_mv = -12200,
	.avdd_mv = 6600,
	.avcl_mv = -4400,
	.gamma_op_bias = OP_BIAS_MAX,
	.input_op_bias = OP_BIAS_MIN,
	.output_op_bias = OP_BIAS_MIN,
	.t2d_ns = 1600,
	.t3d_ns = 6400,
	.eot_en = true,
	.gip_sequence = zl02840rba1_gip_sequence,
};

static int st7701_rsg_probe(struct device *dev, const struct st7701_rsg_panel_desc *desc)
{
	struct st7701_rsg *st7701;
	struct videomode vm;
	int ret;
	u32 bus_flags = 0;

	st7701 = devm_kzalloc(dev, sizeof(*st7701), GFP_KERNEL);
	if (!st7701)
		return -ENOMEM;

	drm_panel_init(&st7701->panel, dev, &st7701_rsg_funcs, desc->conn_type);

	st7701->dev = dev;
	st7701->desc = desc;

	st7701->supplies[0].supply = "VCC";
	st7701->supplies[1].supply = "IOVCC";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(st7701->supplies),
				      st7701->supplies);
	if (ret < 0) {
		dev_err(st7701->dev, "%pOF: failed to get regulators for \"st7701-rsg\" binding\n", st7701->dev->of_node);
		return ret;
	}

	ret = of_get_display_timing(dev->of_node, "panel-timing", &st7701->timing);
	if (ret < 0) {
		dev_err(st7701->dev, "%pOF: no panel-timing mode found for \"st7701-rsg\" binding\n", st7701->dev->of_node);
		return ret;
	}

	of_property_read_u32(dev->of_node, "width-mm", &st7701->width_mm);
	of_property_read_u32(dev->of_node, "height-mm", &st7701->height_mm);

	vm.flags = st7701->timing.flags;
	bus_flags = 0;
	drm_bus_flags_from_videomode(&vm, &bus_flags);
	st7701->bus_flags = bus_flags;
	st7701->rsg28_device = get_rsg28_i2c_by_phandle(dev->of_node, "rsg28-i2c");
	if (IS_ERR_VALUE(st7701->rsg28_device)) {
		ret = PTR_ERR(st7701->rsg28_device);
		st7701->rsg28_device = NULL;
		dev_err(st7701->dev, "%pOF: no rsg28-i2c device found for \"st7701-rsg\" binding\n", st7701->dev->of_node);
		return ret;
	}

	dev_set_drvdata(dev, st7701);

        pm_runtime_enable(dev);
        pm_runtime_set_autosuspend_delay(dev, 1000);
        pm_runtime_use_autosuspend(dev);

	/**
	 * Once sleep out has been issued, ST7701 IC required to wait 120ms
	 * before initiating new commands.
	 *
	 * On top of that some panels might need an extra delay to wait, so
	 * add panel specific delay for those cases. As now this panel specific
	 * delay information is referenced from those panel BSP driver, example
	 * ts8550b and there is no valid documentation for that.
	 */
	st7701->sleep_delay = 120 + desc->panel_sleep_delay;

	ret = drm_panel_of_backlight(&st7701->panel);
	if (ret) {
		printk(KERN_ERROR "st7701-rsg: couldn't find panel backlight: err %d\n", ret);

		pm_runtime_dont_use_autosuspend(dev);
		pm_runtime_disable(dev);

		return ret;
	}

	drm_panel_add(&st7701->panel);

	return 0;
}

static void st7701_rsg_remove(struct device *dev)
{
	struct st7701_rsg *st7701 = dev_get_drvdata(dev);

	drm_panel_remove(&st7701->panel);
	drm_panel_disable(&st7701->panel);
	drm_panel_unprepare(&st7701->panel);

	pm_runtime_dont_use_autosuspend(dev);
	pm_runtime_disable(dev);

	//FIXME: need to release the get on the rsg28-i2c device.
	//if (st7701->rsg28_device)
	//	put_device(&st7701->rsg28_device->dev);
}

static void st7701_rsg_shutdown(struct device *dev)
{
	struct st7701_rsg *st7701 = dev_get_drvdata(dev);

	drm_panel_disable(&st7701->panel);
	drm_panel_unprepare(&st7701->panel);
}

static int st7701_rsg_platform_probe(struct platform_device *pdev)
{
	const struct st7701_rsg_panel_desc *desc = NULL;

	desc = of_device_get_match_data(&pdev->dev);
	if (!desc) {
		return -ENODEV;
	}

	return st7701_rsg_probe(&pdev->dev, desc);
}

static void st7701_rsg_platform_remove(struct platform_device *pdev)
{
	st7701_rsg_remove(&pdev->dev);
}

static void st7701_rsg_platform_shutdown(struct platform_device *pdev)
{
	st7701_rsg_shutdown(&pdev->dev);
}


static const struct dev_pm_ops st7701_rsg_pm_ops = {
        SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
                                pm_runtime_force_resume)
};

static const struct of_device_id st7701_rsg_of_match[] = {
	{
		.compatible = "realsimgear,rsg28-panel",
		.data = &zl02840rba1_desc
	},
	{
		/* sentinel */
	}
};
MODULE_DEVICE_TABLE(of, st7701_rsg_of_match);

static struct platform_driver st7701_rsg_platform_driver = {
	.driver = {
		.name = "st7701-rsg",
		.of_match_table = st7701_rsg_of_match,
		.pm = &st7701_rsg_pm_ops,
	},
	.probe = st7701_rsg_platform_probe,
	.remove_new = st7701_rsg_platform_remove,
	.shutdown = st7701_rsg_platform_shutdown,
};

static int __init panel_st7701_rsg_init(void)
{
	int err;

	err = platform_driver_register(&st7701_rsg_platform_driver);
	if (err < 0) {
		return err;
	}

	return 0;
}
module_init(panel_st7701_rsg_init);

static void __exit panel_st7701_rsg_exit(void)
{
	platform_driver_unregister(&st7701_rsg_platform_driver);
}
module_exit(panel_st7701_rsg_exit);

MODULE_AUTHOR("Chris Collins <chris@realsimgear.com>");
MODULE_DESCRIPTION("Sitronix ST7701 for RSG28 LCD Panel Driver");
MODULE_LICENSE("GPL");
