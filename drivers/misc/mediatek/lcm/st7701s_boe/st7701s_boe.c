// SPDX-License-Identifier: GPL-2.0
/*
 * ST7701S 480x800 DSI video-mode panel (BOE), 2 lanes - "st7701s_boe".
 *
 * Reconstructed from the stock BF61 kernel Image (kallsyms: st7701s_boe_lcm_drv)
 * with 1:1 factory semantics:
 *   - get_params: SYNC_EVENT_VDO_MODE, 2-lane, RGB888, PLL 220 MHz,
 *     VSA/VBP/VFP 2/20/125, HSA/HBP/HFP 10/70/70, 480x800.
 *   - init: minimal sleep-out + display-on; the panel is fully initialized by
 *     LK before the kernel boots and stays alive through the handoff.
 *   - reset is routed through tpd_gpio_output(0) which drives the
 *     state_rst_output0/1 pinctrl states from the touch DT node.
 *   - compare_id always returns 0 (factory behaviour); panel selection is done
 *     through the LK-passed LCM name, both factory drivers coexist.
 */

#define LOG_TAG "LCM"

#ifndef BUILD_LK
#include <linux/string.h>
#include <linux/kernel.h>
#include <tpd.h>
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

static struct LCM_setting_table lcm_init_setting[] = {
	{0x11, 1, {0x00} },
	{REGFLAG_DELAY, 120, {} },
	{0x29, 1, {0x00} },
	{REGFLAG_DELAY, 50, {} },
	{REGFLAG_END_OF_TABLE, 0, {} },
};

static struct LCM_setting_table lcm_suspend_setting[] = {
	{0x28, 1, {0x00} },
	{REGFLAG_DELAY, 100, {} },
	{0x10, 1, {0x00} },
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

	params->dsi.LANE_NUM = LCM_TWO_LANE;
	params->dsi.data_format.color_order = LCM_COLOR_ORDER_RGB;
	params->dsi.data_format.trans_seq = LCM_DSI_TRANS_SEQ_MSB_FIRST;
	params->dsi.data_format.padding = LCM_DSI_PADDING_ON_LSB;
	params->dsi.data_format.format = LCM_DSI_FORMAT_RGB888;
	params->dsi.packet_size = 256;
	params->dsi.PS = LCM_PACKED_PS_24BIT_RGB888;

	/* video mode timing - exact factory values */
	params->dsi.vertical_sync_active = 2;
	params->dsi.vertical_backporch = 20;
	params->dsi.vertical_frontporch = 125;
	params->dsi.vertical_active_line = FRAME_HEIGHT;

	params->dsi.horizontal_sync_active = 10;
	params->dsi.horizontal_backporch = 70;
	params->dsi.horizontal_frontporch = 70;
	params->dsi.horizontal_active_pixel = FRAME_WIDTH;

	params->dsi.PLL_CLOCK = 220;
	params->dsi.ufoe_enable = 1;
}

static void lcm_reset(void)
{
	/* factory reset flow via tpd pinctrl (pin 0 = LCM rst) */
	tpd_gpio_output(0, 1);
	MDELAY(10);
	SET_RESET_PIN(1);
	MDELAY(10);
	tpd_gpio_output(0, 0);
	MDELAY(10);
	SET_RESET_PIN(0);
	MDELAY(50);
	tpd_gpio_output(0, 1);
	MDELAY(10);
	SET_RESET_PIN(1);
	MDELAY(120);
}

static void lcm_init(void)
{
	lcm_reset();
	push_table(NULL, lcm_init_setting,
		sizeof(lcm_init_setting) / sizeof(struct LCM_setting_table), 1);
}

static void lcm_suspend(void)
{
	push_table(NULL, lcm_suspend_setting,
		sizeof(lcm_suspend_setting) / sizeof(struct LCM_setting_table), 1);

	tpd_gpio_output(0, 0);
	MDELAY(10);
	SET_RESET_PIN(0);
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

struct LCM_DRIVER st7701s_boe_lcm_drv = {
	.name = "st7701s_boe",
	.set_util_funcs = lcm_set_util_funcs,
	.get_params = lcm_get_params,
	.init = lcm_init,
	.suspend = lcm_suspend,
	.resume = lcm_resume,
	.init_power = lcm_init_power,
	.resume_power = lcm_resume_power,
	.compare_id = lcm_compare_id,
};
