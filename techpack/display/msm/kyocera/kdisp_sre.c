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
 * (C) 2018 KYOCERA Corporation
*/
#include <linux/module.h>
#include <linux/interrupt.h>
#include <linux/spinlock.h>
#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/of_device.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/moduleparam.h>
#include "../dsi/dsi_defs.h"
#include "kdisp_com.h"

enum {
	DISP_EXT_SRE_OFF,
	DISP_EXT_SRE_WEAK,
	DISP_EXT_SRE_MEDIUM,
	DISP_EXT_SRE_STRONG,
};

extern int dsi_panel_tx_cmd_set(struct dsi_panel *panel,
				enum dsi_cmd_set_type type);

static int kdisp_sre_set(unsigned int mode)
{
	struct kcdisp_info *kctrl_data;
	struct dsi_panel *panel;
	int cmd_type;
	int rc = 0;

	pr_debug("%s+: mode=%d\n", __func__, mode);

	kctrl_data = kdisp_drv_get_data();

	switch(mode){
		case DISP_EXT_SRE_STRONG:
			cmd_type = KDISP_DSI_CMD_SRE_STRONG;
			break;
		case DISP_EXT_SRE_MEDIUM:
			cmd_type = KDISP_DSI_CMD_SRE_MEDIUM;
			break;
		case DISP_EXT_SRE_WEAK:
			cmd_type = KDISP_DSI_CMD_SRE_WEEK;
			break;
		case DISP_EXT_SRE_OFF:
			cmd_type = KDISP_DSI_CMD_SRE_OFF;
			break;
		default:
			pr_err("%s: invalid mode=%d\n", __func__, mode);
			return -EINVAL;
	}

	panel = kctrl_data->dsi_panel;
	rc = dsi_panel_tx_cmd_set(panel, cmd_type);
	if (rc) {
		DSI_ERR("[KCDISP] %s tx_error cmd_type=%d\n", __func__, cmd_type);
	}

	pr_debug("%s-: mode=%d\n", __func__, mode);
	return 0;
}


void kdisp_sre_update(void)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	if(!kctrl_data->sre_mode_en){
		pr_debug("%s: Mode does not support SRE\n", __func__);
		return;
	}

	kdisp_sre_set(kctrl_data->sre_mode);
}

void kdisp_sre_off(void)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	if(!kctrl_data->sre_mode_en){
		pr_debug("%s: Mode does not support SRE\n", __func__);
		return;
	}

	kdisp_sre_set(0);
}

int kdisp_sre_init(void)
{
	struct kcdisp_info *kctrl_data;
	struct dsi_panel *panel;
	struct dsi_parser_utils *utils;
	int rc;

	kctrl_data = kdisp_drv_get_data();

	panel = kctrl_data->dsi_panel;
	utils = &panel->utils;

	kctrl_data->sre_mode = 0;

	kctrl_data->sre_mode_en = utils->read_bool(utils->data,
						"kc,sre-mode-enabled");
	if (!kctrl_data->sre_mode_en) {
		pr_err("[KCDISP]%s: Mode does not support SRE\n", __func__);
		return 0;
	}
	rc = utils->read_u32(utils->data,
						"kc,sre-mode-max", &kctrl_data->sre_mode_max);
	if (rc) {
		pr_err("%s: sre mode max parse failed\n", __func__);
		goto read_error;
	}

	pr_debug("%s: max=%u\n", __func__, kctrl_data->sre_mode_max);

	return 0;
read_error:
	kctrl_data->sre_mode_en = 0;
	return -EINVAL;
}

ssize_t kdisp_sre_mode_store(struct device *dev,
	struct device_attribute *attr, const char *buf, size_t count)
{
	struct kcdisp_info *kctrl_data;
	struct dsi_panel *panel;
	int sre_mode = 0;
	int rc = 0;

	kctrl_data = kdisp_drv_get_data();

	rc = kstrtoint(buf, 10, &sre_mode);
	if (rc) {
		pr_err("kstrtoint failed. rc=%d\n", rc);
		return rc;
	}

	pr_debug("sre_mode = %d\n", sre_mode);

	if(!kctrl_data->sre_mode_en){
		pr_debug("%s: Mode does not support SRE\n", __func__);
		return 0;
	}
	if (sre_mode > kctrl_data->sre_mode_max) {
		pr_err("%s: invalid mode=%d\n", __func__, sre_mode);
		return -EINVAL;
	}

	if (sre_mode == kctrl_data->sre_mode) {
		pr_notice("%s: sre_mode is already %u\n", __func__, sre_mode);
		return count;
	}

	panel = kctrl_data->dsi_panel;

	mutex_lock(&panel->panel_lock);

	if (kdisp_com_get_panel_state()) {
		kdisp_sre_set(sre_mode);
	}
	kctrl_data->sre_mode = sre_mode;

	mutex_unlock(&panel->panel_lock);

	return count;

}

ssize_t kdisp_sre_mode_show(struct device *dev,
		struct device_attribute *attr, char *buf)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	return scnprintf(buf, PAGE_SIZE, "%d\n", kctrl_data->sre_mode);
}
