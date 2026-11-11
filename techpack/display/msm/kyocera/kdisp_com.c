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
#include <linux/interrupt.h>
#include <linux/spinlock.h>
#include <linux/kernel.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/of_device.h>
#include <linux/of_gpio.h>
#include <linux/gpio.h>
#include <linux/moduleparam.h>
#include "../dsi/dsi_panel.h"
#include "kdisp_com.h"

void kdisp_com_set_panel_state(int onoff)
{
	struct kcdisp_info *kcdisp_data;

	kcdisp_data = kdisp_drv_get_data();
	kcdisp_data->panel_state = onoff;
}

int kdisp_com_get_panel_state(void)
{
	struct kcdisp_info *kcdisp_data;

	kcdisp_data = kdisp_drv_get_data();
	return kcdisp_data->panel_state;
}

void kdisp_com_init(struct dsi_panel *panel)
{
	struct kcdisp_info *kcdisp_data;

	kcdisp_data = kdisp_drv_get_data();
	kcdisp_data->dsi_panel = panel;
	kdisp_connect_init(panel, kcdisp_data);
	kdisp_sre_init();
	kdisp_touch_ctrl_init(panel, kcdisp_data);

	if (!kdisp_connect_get_panel_detect()) {
		kdisp_com_set_panel_state(0);
	} else {
		kdisp_com_set_panel_state(1);
	}
}

