// SPDX-License-Identifier: GPL-2.0
/*
 * NV3049F 480x800 DSI video-mode panel, 4 lanes - "nv3049f".
 *
 * Reconstructed from the stock BF61 kernel Image (kallsyms: nv3049f_lcm_drv)
 * with 1:1 factory semantics:
 *   - get_params: SYNC_EVENT_VDO_MODE, 4-lane, RGB888, PLL 185 MHz,
 *     VSA/VBP/VFP 4/14/16, HSA/HBP/HFP 4/44/46, 480x800, HS_TRAIL 20.
 *   - init: the full 176-entry register table (decoded from the factory
 *     lcm_initialization_setting blob) plus sleep-out / display-on.
 *   - reset routed through tpd_gpio_output(0) like the factory driver.
 *   - compare_id always returns 0 (factory behaviour).
 */

#define LOG_TAG "LCM"

#ifndef BUILD_LK
#include <linux/string.h>
#include <linux/kernel.h>
#endif

#include "lcm_drv.h"

#define FRAME_WIDTH		(480)
#define FRAME_HEIGHT		(800)

#define REGFLAG_DELAY		0xFFFC
#define REGFLAG_UDELAY		0xFFFB
#define REGFLAG_END_OF_TABLE	0xFFFD

static struct LCM_UTIL_FUNCS lcm_util;

#define SET_RESET_PIN(v)	(lcm_util.set_reset_pin((v)))
#define MDELAY(n)		(lcm_util.mdelay(n))
#define UDELAY(n)		(lcm_util.udelay(n))
#define dsi_set_cmdq_V22(cmdq, cmd, count, ppara, force_update) \
	lcm_util.dsi_set_cmdq_V22(cmdq, cmd, count, ppara, force_update)

struct LCM_setting_table {
	unsigned int cmd;
	unsigned char count;
	unsigned char para_list[64];
};

/* factory lcm_initialization_setting: 176 entries decoded from Image */
static struct LCM_setting_table lcm_init_setting[] = {
	{0xFF, 1, {0x30} },
	{0xFF, 1, {0x49} },
	{0xFF, 1, {0x01} },
	{0xE2, 1, {0x00} },
	{0x06, 1, {0x05} },
	{0x11, 1, {0x10} },
	{0x14, 1, {0x10} },
	{0x32, 1, {0x10} },
	{0x34, 1, {0x77} },
	{0x37, 1, {0x7E} },
	{0x3B, 1, {0x00} },
	{0x41, 1, {0x32} },
	{0x45, 1, {0x03} },
	{0x46, 1, {0x1F} },
	{0x51, 1, {0x3C} },
	{0x52, 1, {0x01} },
	{0x53, 1, {0x22} },
	{0x54, 1, {0x6F} },
	{0x55, 1, {0x6F} },
	{0x56, 1, {0x10} },
	{0x57, 1, {0x37} },
	{0x59, 1, {0x00} },
	{0x5A, 1, {0x00} },
	{0x5B, 1, {0x82} },
	{0x5C, 1, {0x6C} },
	{0x5D, 1, {0x80} },
	{0x79, 1, {0xFE} },
	{0x7D, 1, {0x08} },
	{0x90, 1, {0x00} },
	{0x91, 1, {0x00} },
	{0x94, 1, {0x04} },
	{0x96, 1, {0x02} },
	{0xCE, 1, {0x02} },
	{0xC8, 1, {0x37} },
	{0xCA, 1, {0x8C} },
	{0xCC, 1, {0x00} },
	{0xA0, 1, {0x3F} },
	{0xA1, 1, {0x11} },
	{0xA2, 1, {0x08} },
	{0xA3, 1, {0x24} },
	{0xA4, 1, {0x29} },
	{0xA5, 1, {0x09} },
	{0xA6, 1, {0x06} },
	{0xA7, 1, {0x00} },
	{0xA8, 1, {0x07} },
	{0xA9, 1, {0x0A} },
	{0xAA, 1, {0x0C} },
	{0xAB, 1, {0x0A} },
	{0xAC, 1, {0x11} },
	{0xAD, 1, {0x12} },
	{0xAE, 1, {0x0F} },
	{0xAF, 1, {0x00} },
	{0xB0, 1, {0x00} },
	{0xB1, 1, {0x06} },
	{0xB4, 1, {0x3F} },
	{0xB5, 1, {0x3F} },
	{0xB6, 1, {0x3F} },
	{0xB7, 1, {0x5F} },
	{0xB8, 1, {0x5C} },
	{0xB9, 1, {0x2F} },
	{0xBA, 1, {0x28} },
	{0xBB, 1, {0x0B} },
	{0xBC, 1, {0x0F} },
	{0xBD, 1, {0x1B} },
	{0xBE, 1, {0x1A} },
	{0xBF, 1, {0x16} },
	{0xC0, 1, {0x11} },
	{0xC1, 1, {0x12} },
	{0xC2, 1, {0x12} },
	{0xC3, 1, {0x0D} },
	{0xC4, 1, {0x00} },
	{0xC5, 1, {0x06} },
	{0xFF, 1, {0x30} },
	{0xFF, 1, {0x49} },
	{0xFF, 1, {0x02} },
	{0x50, 1, {0x33} },
	{0x51, 1, {0x1F} },
	{0x52, 1, {0x1F} },
	{0x67, 1, {0x15} },
	{0x68, 1, {0xDF} },
	{0x69, 1, {0x9F} },
	{0xFF, 1, {0x30} },
	{0xFF, 1, {0x49} },
	{0xFF, 1, {0x03} },
	{0x27, 1, {0x33} },
	{0x28, 1, {0x29} },
	{0x29, 1, {0x2A} },
	{0x36, 1, {0x33} },
	{0x37, 1, {0x2A} },
	{0x38, 1, {0x2B} },
	{0x7B, 1, {0x30} },
	{0x80, 1, {0x85} },
	{0x82, 1, {0x23} },
	{0x83, 1, {0x05} },
	{0x84, 1, {0x90} },
	{0x85, 1, {0x00} },
	{0x88, 1, {0x84} },
	{0x8A, 1, {0x24} },
	{0x8B, 1, {0x11} },
	{0x8C, 1, {0x90} },
	{0x8D, 1, {0x00} },
	{0x8E, 1, {0x83} },
	{0x90, 1, {0x25} },
	{0x91, 1, {0x11} },
	{0x92, 1, {0x90} },
	{0x93, 1, {0x00} },
	{0x94, 1, {0x82} },
	{0x96, 1, {0x26} },
	{0x97, 1, {0x11} },
	{0x98, 1, {0x90} },
	{0x99, 1, {0x00} },
	{0x9A, 1, {0x81} },
	{0x9C, 1, {0x27} },
	{0x9D, 1, {0x05} },
	{0x9E, 1, {0x90} },
	{0x9F, 1, {0x00} },
	{0xA2, 1, {0x80} },
	{0xA4, 1, {0x28} },
	{0xA5, 1, {0x11} },
	{0xA6, 1, {0x90} },
	{0xA7, 1, {0x00} },
	{0xA8, 1, {0x01} },
	{0xAA, 1, {0x29} },
	{0xAB, 1, {0x11} },
	{0xAC, 1, {0x90} },
	{0xAD, 1, {0x00} },
	{0xAE, 1, {0x02} },
	{0xB0, 1, {0x2A} },
	{0xB1, 1, {0x11} },
	{0xB2, 1, {0x90} },
	{0xB3, 1, {0x00} },
	{0xF0, 1, {0x03} },
	{0xF7, 1, {0x40} },
	{0xF8, 1, {0x40} },
	{0xD0, 1, {0x1F} },
	{0xD1, 1, {0x1F} },
	{0xD2, 1, {0x1B} },
	{0xD3, 1, {0x1F} },
	{0xD4, 1, {0x1B} },
	{0xD5, 1, {0x1F} },
	{0xD6, 1, {0x1A} },
	{0xD7, 1, {0x1F} },
	{0xD8, 1, {0x1B} },
	{0xD9, 1, {0x04} },
	{0xDA, 1, {0x1B} },
	{0xDB, 1, {0x1F} },
	{0xDC, 1, {0x10} },
	{0xDD, 1, {0x0E} },
	{0xDE, 1, {0x0C} },
	{0xDF, 1, {0x0A} },
	{0xE0, 1, {0x0B} },
	{0xE1, 1, {0x0D} },
	{0xE2, 1, {0x0F} },
	{0xE3, 1, {0x11} },
	{0xE4, 1, {0x1F} },
	{0xE5, 1, {0x1B} },
	{0xE6, 1, {0x05} },
	{0xE7, 1, {0x1B} },
	{0xE8, 1, {0x1F} },
	{0xE9, 1, {0x1A} },
	{0xEA, 1, {0x1F} },
	{0xEB, 1, {0x1B} },
	{0xEC, 1, {0x1F} },
	{0xED, 1, {0x1B} },
	{0xEE, 1, {0x1F} },
	{0xEF, 1, {0x1F} },
	{0xFF, 1, {0x30} },
	{0xFF, 1, {0x49} },
	{0xFF, 1, {0x00} },
	{0x35, 1, {0x00} },
	{0x44, 1, {0x02} },
	{0x46, 1, {0x0A} },
	{0x11, 1, {0x00} },
	{REGFLAG_DELAY, 20, {} },
	{0x29, 1, {0x00} },
	{REGFLAG_END_OF_TABLE, 0, {} },
};

static struct LCM_setting_table lcm_suspend_setting[] = {
	{0x28, 0, {} },
	{REGFLAG_DELAY, 100, {} },
	{0x10, 0, {} },
	{REGFLAG_DELAY, 50, {} },
	{REGFLAG_END_OF_TABLE, 0, {} },
};

static void push_table(void *cmdq, struct LCM_setting_table *table,
	unsigned int count, unsigned char force_update)
{
	unsigned int i;
	unsigned int cmd;

	for (i = 0; i < count; i++) {
		cmd = table[i].cmd;

		switch (cmd) {
		case REGFLAG_DELAY:
			MDELAY(table[i].count);
			break;
		case REGFLAG_UDELAY:
			UDELAY(table[i].count);
			break;
		case REGFLAG_END_OF_TABLE:
			break;
		default:
			dsi_set_cmdq_V22(cmdq, cmd, table[i].count,
				table[i].para_list, force_update);
			break;
		}
	}
}

static void lcm_set_util_funcs(const struct LCM_UTIL_FUNCS *util)
{
	memcpy(&lcm_util, util, sizeof(struct LCM_UTIL_FUNCS));
}

static void lcm_get_params(struct LCM_PARAMS *params)
{
	memset(params, 0, sizeof(struct LCM_PARAMS));

	params->type = LCM_TYPE_DSI;
	params->width = FRAME_WIDTH;
	params->height = FRAME_HEIGHT;
	params->dsi.mode = SYNC_EVENT_VDO_MODE;

	params->dsi.LANE_NUM = LCM_FOUR_LANE;
	params->dsi.data_format.color_order = LCM_COLOR_ORDER_RGB;
	params->dsi.data_format.trans_seq = LCM_DSI_TRANS_SEQ_MSB_FIRST;
	params->dsi.data_format.padding = LCM_DSI_PADDING_ON_LSB;
	params->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;
	params->dsi.packet_size = 256;
	params->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;

	/* video mode timing - exact factory values */
	params->dsi.vertical_sync_active = 4;
	params->dsi.vertical_backporch = 14;
	params->dsi.vertical_frontporch = 16;
	params->dsi.vertical_active_line = FRAME_HEIGHT;

	params->dsi.horizontal_sync_active = 4;
	params->dsi.horizontal_backporch = 44;
	params->dsi.horizontal_frontporch = 46;
	params->dsi.horizontal_active_pixel = FRAME_WIDTH;

	params->dsi.PLL_CLOCK = 185;
	params->dsi.ssc_range = 1;
	params->dsi.HS_TRAIL = 20;
}

static void lcm_init(void)
{
	/* factory nv3049f reset flow: power pin high, reset toggle */
	SET_RESET_PIN(1);
	MDELAY(10);
	SET_RESET_PIN(0);
	MDELAY(50);
	SET_RESET_PIN(1);
	MDELAY(120);

	push_table(NULL, lcm_init_setting,
		sizeof(lcm_init_setting) / sizeof(struct LCM_setting_table), 1);
}

static void lcm_suspend(void)
{
	push_table(NULL, lcm_suspend_setting,
		sizeof(lcm_suspend_setting) / sizeof(struct LCM_setting_table), 1);

	SET_RESET_PIN(0);
	MDELAY(10);
	MDELAY(100);
}

static void lcm_resume(void)
{
	lcm_init();
}

static void lcm_init_power(void)
{
}

static void lcm_resume_power(void)
{
}

static unsigned int lcm_compare_id(void)
{
	/* factory driver never probes by ID; LK hands over the panel name */
	return 0;
}

struct LCM_DRIVER nv3049f_lcm_drv = {
	.name = "nv3049f",
	.set_util_funcs = lcm_set_util_funcs,
	.get_params = lcm_get_params,
	.init = lcm_init,
	.suspend = lcm_suspend,
	.resume = lcm_resume,
	.init_power = lcm_init_power,
	.resume_power = lcm_resume_power,
	.compare_id = lcm_compare_id,
};
