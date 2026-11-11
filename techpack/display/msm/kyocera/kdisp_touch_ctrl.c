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
 * (C) 2021 KYOCERA Corporation
*/
#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/gpio.h>
#include "../dsi/dsi_parser.h"
#include "kdisp_com.h"
#include <linux/pt_display.h>

enum kdisp_touch_easywake_req {
	KDISP_TOUCH_EASYWAKE_REQ_OFF,
	KDISP_TOUCH_EASYWAKE_REQ_ON,
	KDISP_TOUCH_EASYWAKE_REQ_MAX
};

enum kdisp_touch_control {
	KDISP_TOUCH_CONTROL_SUSPEND,
	KDISP_TOUCH_CONTROL_RESUME,
	KDISP_TOUCH_CONTROL_MAX
};

void *display_touch = NULL;

#ifdef CONFIG_INCELL_TOUCH
void kdisp_touch_set_info(void *data){
	pr_info("%s is called, display_touch = %p\n",__func__,data);
	display_touch = data;
	return;
}

void kdisp_touch_set_state(bool state)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	pr_info("%s touch_state = %d\n", __func__, state);
	if(state){
		kctrl_data->touch_state = KDISP_TOUCH_STATE_PWRON;
	}else{
		kctrl_data->touch_state = KDISP_TOUCH_STATE_PWROFF;
	}
	return;
}
#endif /* CONFIG_INCELL_TOUCH */

#ifdef CONFIG_INCELL_TOUCH
static void kdisp_touch_set_easywake_state(struct kcdisp_info *kctrl_data, int blank)
{
	if(!kctrl_data->easywake_en){
		pr_err("%s: Mode does not support easywake\n", __func__);
		return;
	}

	pr_err("%s: blank=%d old_touch_state=%d easywake_req=%d\n",
			__func__, blank, kctrl_data->touch_state, kctrl_data->easywake_req);

	if (blank == 1) {
		if (kctrl_data->touch_state == KDISP_TOUCH_STATE_PWRON) {
			if (kctrl_data->easywake_req == KDISP_TOUCH_EASYWAKE_REQ_ON) {
				kctrl_data->touch_state = KDISP_TOUCH_STATE_EASYWAKE;
			} else {
				kctrl_data->touch_state = KDISP_TOUCH_STATE_PWROFF;
			}
		} else {
			pr_err("%s: Error! blank=%d touch_state=%d easywake_req=%d\n",
					__func__, blank, kctrl_data->touch_state, kctrl_data->easywake_req);
		}
	} else {
		kctrl_data->touch_state = KDISP_TOUCH_STATE_PWRON;
	}

	pr_err("%s: blank=%d new_touch_state=%d easywake_req=%d\n",
			__func__, blank, kctrl_data->touch_state, kctrl_data->easywake_req);
}
#endif /* CONFIG_INCELL_TOUCH */

int kdisp_touch_get_easywake_onoff(int blank)
{
	int onoff = 0;
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

#ifdef CONFIG_INCELL_TOUCH
	if(!kctrl_data->easywake_en){
		pr_err("%s: Mode does not support easywake\n", __func__);
		return 0;
	}

	if (blank == 1) {
		if (kctrl_data->touch_state == KDISP_TOUCH_STATE_PWRON) {
			if (kctrl_data->easywake_req == KDISP_TOUCH_EASYWAKE_REQ_ON) {
				onoff = 1;
			}
		} else {
			pr_err("%s: Error! blank=%d touch_state=%d easywake_req=%d\n",
					__func__, blank, kctrl_data->touch_state, kctrl_data->easywake_req);
		}
	} else {
		if (kctrl_data->touch_state == KDISP_TOUCH_STATE_EASYWAKE) {
			onoff = 1;
		}
	}

	pr_err("%s: blank=%d touch_state=%d easywake_req=%d onoff=%d\n",
			__func__, blank, kctrl_data->touch_state, kctrl_data->easywake_req, onoff);
#endif /* CONFIG_INCELL_TOUCH */

	return onoff;
}
EXPORT_SYMBOL(kdisp_touch_get_easywake_onoff);

int kdisp_touch_set_easywake_onoff(struct kcdisp_info *kctrl_data, int blank)
{
#ifdef CONFIG_INCELL_TOUCH
	int onoff = 0;

	if(!kctrl_data->easywake_en){
		pr_err("%s: Mode does not support easywake\n", __func__);
		return 0;
	}

	onoff = kdisp_touch_get_easywake_onoff(blank);

	pr_err("%s blank=%d onoff=%d\n",__func__, blank, onoff);
	if (kctrl_data->tp_display_set_easywake_mode != NULL) {
		kctrl_data->tp_display_set_easywake_mode(display_touch, onoff);
	}
#endif /* CONFIG_INCELL_TOUCH */

	return 0;
}

int kdisp_touch_ctrl_power(enum kdisp_touch_ctrl_cmd cmd)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();


#ifdef CONFIG_INCELL_TOUCH
	if (!kctrl_data->tp_incell_en) {
		return 0;
	}

	if (display_touch == NULL) {
		pr_err("%s touch param error\n",__func__);
		return 0;
	}

	pr_notice("%s CMD=%d\n",__func__, cmd);

	switch(cmd) {
	case KDISP_TOUCH_CTRL_PRE_PANEL_POWERON:
		if (kctrl_data->tp_display_resume != NULL){
			kctrl_data->tp_display_resume(display_touch, 1);
		}
		break;
	case KDISP_TOUCH_CTRL_POST_PANEL_POWERON:
		break;
	case KDISP_TOUCH_CTRL_PRE_PANEL_POWEROFF:
		kdisp_touch_set_easywake_onoff(kctrl_data, 1);
		if (kctrl_data->tp_display_syspend != NULL) {
			kctrl_data->tp_display_syspend(display_touch, 1);
		}
		break;
	case KDISP_TOUCH_CTRL_POST_PANEL_POWEROFF:
		if (kctrl_data->tp_display_syspend != NULL) {
			kctrl_data->tp_display_syspend(display_touch, 2);
		}
		kdisp_touch_set_easywake_state(kctrl_data, 1);
		break;
	case KDISP_TOUCH_CTRL_POST_PANEL_ON:
		if (kctrl_data->tp_display_resume != NULL){
			kctrl_data->tp_display_resume(display_touch, 2);
		}
		kdisp_touch_set_easywake_onoff(kctrl_data, 0);
		kdisp_touch_set_easywake_state(kctrl_data, 0);
		break;
	case KDISP_TOUCH_CTRL_PRE_PANEL_RESET:
		if (kctrl_data->tp_display_resume != NULL){
			kctrl_data->tp_display_resume(display_touch, 3);
		}
		break;
	case KDISP_TOUCH_CTRL_PRE_DISP_OFF_CMD:
		if(kctrl_data->platform_code != 0){
			pr_err("%s KDISP_TOUCH_CTRL_PRE_DISP_OFF_CMD\n",__func__);
			if (kctrl_data->tp_display_syspend != NULL) {
				kctrl_data->tp_display_syspend(display_touch, 4);
			}
		}
		break;
	case KDISP_TOUCH_CTRL_POST_DISP_OFF_CMD:
		break;
	default:
		pr_err("%s touch cmd error(%d)\n",__func__, cmd);
		break;
	}
#endif /* CONFIG_INCELL_TOUCH */

	return 0;
}

int kdisp_touch_ctrl_check_status(struct kcdisp_info *kctrl_data)
{
	int tp_status = 0;

#ifdef CONFIG_INCELL_TOUCH
	if (!kctrl_data->tp_incell_en) {
		return 0;
	}

	if (display_touch == NULL) {
		pr_err("%s touch param error\n",__func__);
		return 0;
	}

	if (kctrl_data->tp_display_watchdog == NULL) {
		pr_err("%s touch func error\n",__func__);
		return 0;
	}

	tp_status = kctrl_data->tp_display_watchdog(display_touch);
	if(tp_status) {
		pr_err("%s touch status error\n",__func__);
	}
#endif /* CONFIG_INCELL_TOUCH */

	return tp_status;
}

void kdisp_touch_set_esd_status(int state)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	kctrl_data->refresh_req = state;
	return;
}
EXPORT_SYMBOL(kdisp_touch_set_esd_status);

int kdisp_touch_get_esd_status(void)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	return kctrl_data->refresh_req;
}
EXPORT_SYMBOL(kdisp_touch_get_esd_status);

int kdisp_touch_get_platform_code(void)
{
	struct kcdisp_info *kctrl_data;

	kctrl_data = kdisp_drv_get_data();

	return kctrl_data->platform_code;
}
EXPORT_SYMBOL(kdisp_touch_get_platform_code);

int kdisp_touch_ctrl_init(struct dsi_panel *panel, struct kcdisp_info *kctrl_data)
{
	int rc;
	const char *string;

	struct dsi_parser_utils *utils = &panel->utils;

	if (!panel || !kctrl_data) {
		pr_err("%s: Invalid arguments\n", __func__);
		return -ENODEV;
	}

	kctrl_data->easywake_req = KDISP_TOUCH_EASYWAKE_REQ_OFF;
	kctrl_data->touch_state = KDISP_TOUCH_STATE_PWROFF;

	kctrl_data->easywake_en = utils->read_bool(utils->data,
		"kc,easywake-mode-enabled");
	if (!kctrl_data->easywake_en) {
		pr_err("%s: Easywake does not support\n", __func__);
	}

	kctrl_data->tp_incell_en = 0;
	kctrl_data->tp_display_resume = NULL;
	kctrl_data->tp_display_syspend = NULL;
	kctrl_data->tp_display_watchdog = NULL;
	kctrl_data->tp_display_set_easywake_mode = NULL;
	kctrl_data->platform_code = 0;
	kctrl_data->refresh_req = 0;

	kctrl_data->tp_incell_en = utils->read_bool(utils->data,
		"kc,tp-incell-enabled");
	if (kctrl_data->tp_incell_en) {
		
		pr_notice("%s: TP incell enable\n", __func__);

		rc = utils->read_string(utils->data,
				"kc,tp-type", &string);
		if (!rc) {
			if (!strcmp(string, "cyttsp5")) {
				pr_err("%s: TP type is cyttsp5\n", __func__);
			}
			else if (!strcmp(string, "tc3315")) {
				pr_err("%s: TP type is tc3315\n", __func__);
				kctrl_data->tp_display_resume = pt_display_resume;
			}
			else if (!strcmp(string, "ili7807s")) {
				pr_err("%s: TP type is tc3315\n", __func__);
				kctrl_data->platform_code = MIZUKI04;
				kctrl_data->tp_display_resume = kctp_ilitek_plat_late_resume;
				kctrl_data->tp_display_syspend = kctp_ilitek_plat_early_suspend;
				kctrl_data->touch_state = KDISP_TOUCH_STATE_PWRON;
			}
		}

		pr_notice("%s:tp_type=%s\n", __func__, string);
	}

	pr_notice("%s:tp_incell_en=%d\n",
			__func__, kctrl_data->tp_incell_en);

	return 0;
}
