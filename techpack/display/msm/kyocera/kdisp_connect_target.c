/* Copyright (c) 2010-2011, Code Aurora Forum. All rights reserved.
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 and
 * only version 2 as published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA
 * 02110-1301, USA.
 *
*/
/*
 * This software is contributed or developed by KYOCERA Corporation.
 * (C) 2020 KYOCERA Corporation
*/
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include "../dsi/dsi_parser.h"
#include "kdisp_com.h"

static int panel_detect				= PANEL_NOT_FOUND;

module_param(panel_detect, int, S_IRUGO );
MODULE_PARM_DESC(panel_detect, "Panel Detect");

static int __init set_panel_detect(char *buf)
{
	panel_detect = PANEL_FOUND;
	pr_err("%s: early_param_set! panel_detect=%d\n", __func__, panel_detect);
	return 0;
}
early_param("panel_detect", set_panel_detect);

void kdisp_connect_panel_detect_update(void)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	if (!kctrl_data->panel_detect_update) {
		return;
	}

	pr_err("%s\n", __func__);

	if (kctrl_data->panel_detect_dsi_read == PANEL_NOT_FOUND) {
		pr_err("%s: panel not detect\n", __func__);
		kctrl_data->panel_detect_status = PANEL_NOT_FOUND;
	}

	kctrl_data->panel_detect_update = 0;
}

void kdisp_connect_set_dsi_read_result(int result)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	if (!kctrl_data->panel_detect_1st) {
		return;
	}

	pr_err("%s: result=%d\n", __func__, result);

	kctrl_data->panel_detect_dsi_read = result;
	kctrl_data->panel_detect_1st = 0;
	kctrl_data->panel_detect_update = 1;
}

static void kdisp_connect_check_panel_detect(struct kcdisp_info *kctrl_data)
{
	if (!kctrl_data->panel_det_en) {
		pr_err("%s: panel detect disable\n", __func__);
		kctrl_data->panel_detect_status = PANEL_FOUND;
	} else {
		pr_err("%s: panel detect %d\n", __func__, panel_detect);
		kctrl_data->panel_detect_status = panel_detect;
	}
}

int kdisp_connect_get_panel_detect(void)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	return kctrl_data->panel_detect_status;
}
EXPORT_SYMBOL(kdisp_connect_get_panel_detect);

void kdisp_connect_init(struct dsi_panel *panel,
	struct kcdisp_info *kctrl_data)
{
	struct dsi_parser_utils *utils = &panel->utils;

	if (!panel || !kctrl_data) {
		pr_err("%s: Invalid arguments\n", __func__);
		return;
	}

	kctrl_data->panel_det_en = utils->read_bool(utils->data,
						"kc,panel-detect-enabled");
	kctrl_data->panel_detect_1st = 1;
	kctrl_data->panel_detect_dsi_read = 0;

	pr_notice("%s:panel_det_en=%d\n",
			__func__, kctrl_data->panel_det_en);

	kdisp_connect_check_panel_detect(kctrl_data);
}
