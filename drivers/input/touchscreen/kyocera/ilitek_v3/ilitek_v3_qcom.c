/*
 * This software is contributed or developed by KYOCERA Corporation.
 * (C) 2021 KYOCERA Corporation
 */
/*
 * ILITEK Touch IC driver
 *
 * Copyright (C) 2011 ILI Technology Corporation.
 *
 * Author: Dicky Chiang <dicky_chiang@ilitek.com>
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA 02111-1307 USA
 */

#include "ilitek_v3.h"

#define DTS_INT_GPIO	"touch,irq-gpio"
#define DTS_RESET_GPIO	"touch,reset-gpio"
#define DTS_OF_NAME	"tchip,ilitek"

#ifdef KCTP_CUST
#include <linux/kdisp_tp.h>
#include "firmware/fw_version.h"
#endif /* KCTP_CUST */


void ili_tp_reset(void)
{
	ILI_INFO("edge delay = %d\n", ilits->rst_edge_delay);

	/* Need accurate power sequence, do not change it to msleep */
	gpio_direction_output(ilits->tp_rst, 1);
	mdelay(1);
	gpio_set_value(ilits->tp_rst, 0);
	mdelay(5);
	gpio_set_value(ilits->tp_rst, 1);
	mdelay(ilits->rst_edge_delay);
}

void ili_input_register(void)
{
	ILI_INFO();

	ilits->input = input_allocate_device();
	if (ERR_ALLOC_MEM(ilits->input)) {
		ILI_ERR("Failed to allocate touch input device\n");
		input_free_device(ilits->input);
		return;
	}

	ilits->input->name = ilits->hwif->name;
	ilits->input->phys = ilits->phys;
	ilits->input->dev.parent = ilits->dev;
	ilits->input->id.bustype = ilits->hwif->bus_type;

	/* set the supported event type for input device */
	set_bit(EV_ABS, ilits->input->evbit);
	set_bit(EV_SYN, ilits->input->evbit);
	set_bit(EV_KEY, ilits->input->evbit);
	set_bit(BTN_TOUCH, ilits->input->keybit);
	set_bit(BTN_TOOL_FINGER, ilits->input->keybit);
	set_bit(INPUT_PROP_DIRECT, ilits->input->propbit);

	input_set_abs_params(ilits->input, ABS_MT_POSITION_X, TOUCH_SCREEN_X_MIN, ilits->panel_wid - 1, 0, 0);
	input_set_abs_params(ilits->input, ABS_MT_POSITION_Y, TOUCH_SCREEN_Y_MIN, ilits->panel_hei - 1, 0, 0);
	input_set_abs_params(ilits->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(ilits->input, ABS_MT_WIDTH_MAJOR, 0, 255, 0, 0);

	if (MT_PRESSURE)
		input_set_abs_params(ilits->input, ABS_MT_PRESSURE, 0, 255, 0, 0);

	if (MT_B_TYPE) {
#if KERNEL_VERSION(3, 7, 0) <= LINUX_VERSION_CODE
		input_mt_init_slots(ilits->input, MAX_TOUCH_NUM, INPUT_MT_DIRECT);
#else
		input_mt_init_slots(ilits->input, MAX_TOUCH_NUM);
#endif /* LINUX_VERSION_CODE */
	} else {
		input_set_abs_params(ilits->input, ABS_MT_TRACKING_ID, 0, MAX_TOUCH_NUM, 0, 0);
	}

	/* Gesture keys register */
	input_set_capability(ilits->input, EV_KEY, KEY_POWER);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_UP);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_DOWN);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_LEFT);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_RIGHT);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_O);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_E);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_M);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_W);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_S);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_V);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_Z);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_C);
	input_set_capability(ilits->input, EV_KEY, KEY_GESTURE_F);

	__set_bit(KEY_GESTURE_POWER, ilits->input->keybit);
	__set_bit(KEY_GESTURE_UP, ilits->input->keybit);
	__set_bit(KEY_GESTURE_DOWN, ilits->input->keybit);
	__set_bit(KEY_GESTURE_LEFT, ilits->input->keybit);
	__set_bit(KEY_GESTURE_RIGHT, ilits->input->keybit);
	__set_bit(KEY_GESTURE_O, ilits->input->keybit);
	__set_bit(KEY_GESTURE_E, ilits->input->keybit);
	__set_bit(KEY_GESTURE_M, ilits->input->keybit);
	__set_bit(KEY_GESTURE_W, ilits->input->keybit);
	__set_bit(KEY_GESTURE_S, ilits->input->keybit);
	__set_bit(KEY_GESTURE_V, ilits->input->keybit);
	__set_bit(KEY_GESTURE_Z, ilits->input->keybit);
	__set_bit(KEY_GESTURE_C, ilits->input->keybit);
	__set_bit(KEY_GESTURE_F, ilits->input->keybit);
#ifdef KCTP_CUST
	input_set_capability(ilits->input, EV_KEY, KEY_F3);
	__set_bit(KEY_F3, ilits->input->keybit);
#endif /* KCTP_CUST */

	/* register the input device to input sub-system */
	if (input_register_device(ilits->input) < 0) {
		ILI_ERR("Failed to register touch input device\n");
		input_unregister_device(ilits->input);
		input_free_device(ilits->input);
	}
}

#if REGULATOR_POWER
void ili_plat_regulator_power_on(bool status)
{
	ILI_INFO("%s\n", status ? "POWER ON" : "POWER OFF");

	if (status) {
		if (ilits->vdd) {
			if (regulator_enable(ilits->vdd) < 0)
				ILI_ERR("regulator_enable VDD fail\n");
		}
		if (ilits->vcc) {
			if (regulator_enable(ilits->vcc) < 0)
				ILI_ERR("regulator_enable VCC fail\n");
		}
	} else {
		if (ilits->vdd) {
			if (regulator_disable(ilits->vdd) < 0)
				ILI_ERR("regulator_enable VDD fail\n");
		}
		if (ilits->vcc) {
			if (regulator_disable(ilits->vcc) < 0)
				ILI_ERR("regulator_enable VCC fail\n");
		}
	}
	atomic_set(&ilits->ice_stat, DISABLE);
	mdelay(5);
}

static void ilitek_plat_regulator_power_init(void)
{
	const char *vdd_name = "vdd";
	const char *vcc_name = "vcc";

	ilits->vdd = regulator_get(ilits->dev, vdd_name);
	if (ERR_ALLOC_MEM(ilits->vdd)) {
		ILI_ERR("regulator_get VDD fail\n");
		ilits->vdd = NULL;
	}
	if (regulator_set_voltage(ilits->vdd, VDD_VOLTAGE, VDD_VOLTAGE) < 0)
		ILI_ERR("Failed to set VDD %d\n", VDD_VOLTAGE);

	ilits->vcc = regulator_get(ilits->dev, vcc_name);
	if (ERR_ALLOC_MEM(ilits->vcc)) {
		ILI_ERR("regulator_get VCC fail.\n");
		ilits->vcc = NULL;
	}
	if (regulator_set_voltage(ilits->vcc, VCC_VOLTAGE, VCC_VOLTAGE) < 0)
		ILI_ERR("Failed to set VCC %d\n", VCC_VOLTAGE);

	ili_plat_regulator_power_on(true);
}
#endif

static int ilitek_plat_gpio_register(void)
{
	int ret = 0;
	u32 flag;
	struct device_node *dev_node = ilits->dev->of_node;

	ilits->tp_int = of_get_named_gpio_flags(dev_node, DTS_INT_GPIO, 0, &flag);
	ilits->tp_rst = of_get_named_gpio_flags(dev_node, DTS_RESET_GPIO, 0, &flag);

	ILI_INFO("TP INT: %d\n", ilits->tp_int);
	ILI_INFO("TP RESET: %d\n", ilits->tp_rst);

#ifdef KCTP_CUST
	ret = of_property_read_u32(dev_node, "kc,func_mode", &flag);
	if(!ret){
		ILI_INFO("TP MODE: Valid data = %d\n", flag);
		ilits->kc_func_mode = flag;
	}else{
		ILI_INFO("TP MODE: INVALID!\n");
		ilits->kc_func_mode = 0;
	}
	ILI_INFO("TP MODE: %d\n", ilits->kc_func_mode);
#endif /* KCTP_CUST */

	if (!gpio_is_valid(ilits->tp_int)) {
		ILI_ERR("Invalid INT gpio: %d\n", ilits->tp_int);
		return -EBADR;
	}

	if (!gpio_is_valid(ilits->tp_rst)) {
		ILI_ERR("Invalid RESET gpio: %d\n", ilits->tp_rst);
		return -EBADR;
	}

	ret = gpio_request(ilits->tp_int, "TP_INT");
	if (ret < 0) {
		ILI_ERR("Request IRQ GPIO failed, ret = %d\n", ret);
		gpio_free(ilits->tp_int);
		ret = gpio_request(ilits->tp_int, "TP_INT");
		if (ret < 0) {
			ILI_ERR("Retrying request INT GPIO still failed , ret = %d\n", ret);
			goto out;
		}
	}

	ret = gpio_request(ilits->tp_rst, "TP_RESET");
	if (ret < 0) {
		ILI_ERR("Request RESET GPIO failed, ret = %d\n", ret);
		gpio_free(ilits->tp_rst);
		ret = gpio_request(ilits->tp_rst, "TP_RESET");
		if (ret < 0) {
			ILI_ERR("Retrying request RESET GPIO still failed , ret = %d\n", ret);
			goto out;
		}
	}

out:
	gpio_direction_input(ilits->tp_int);
	return ret;
}

void ili_irq_disable(void)
{
	unsigned long flag;

	spin_lock_irqsave(&ilits->irq_spin, flag);

	if (atomic_read(&ilits->irq_stat) == DISABLE)
		goto out;

	if (!ilits->irq_num) {
		ILI_ERR("gpio_to_irq (%d) is incorrect\n", ilits->irq_num);
		goto out;
	}

	disable_irq_nosync(ilits->irq_num);
	atomic_set(&ilits->irq_stat, DISABLE);
	ILI_DBG("Disable irq success\n");

out:
	spin_unlock_irqrestore(&ilits->irq_spin, flag);
}

void ili_irq_enable(void)
{
	unsigned long flag;

	spin_lock_irqsave(&ilits->irq_spin, flag);

	if (atomic_read(&ilits->irq_stat) == ENABLE)
		goto out;

	if (!ilits->irq_num) {
		ILI_ERR("gpio_to_irq (%d) is incorrect\n", ilits->irq_num);
		goto out;
	}

	enable_irq(ilits->irq_num);
	atomic_set(&ilits->irq_stat, ENABLE);
	ILI_DBG("Enable irq success\n");

out:
	spin_unlock_irqrestore(&ilits->irq_spin, flag);
}

static irqreturn_t ilitek_plat_isr_top_half(int irq, void *dev_id)
{
	if (irq != ilits->irq_num) {
		ILI_ERR("Incorrect irq number (%d)\n", irq);
		return IRQ_NONE;
	}

	if (atomic_read(&ilits->cmd_int_check) == ENABLE) {
		atomic_set(&ilits->cmd_int_check, DISABLE);
		ILI_DBG("CMD INT detected, ignore\n");
		wake_up(&(ilits->inq));
		return IRQ_HANDLED;
	}

	if (ilits->prox_near) {
		ILI_INFO("Proximity event, ignore interrupt!\n");
		return IRQ_HANDLED;
	}

	ILI_DBG("report: %d, rst: %d, fw: %d, switch: %d, mp: %d, sleep: %d, esd: %d, igr:%d\n",
			ilits->report,
			atomic_read(&ilits->tp_reset),
			atomic_read(&ilits->fw_stat),
			atomic_read(&ilits->tp_sw_mode),
			atomic_read(&ilits->mp_stat),
			atomic_read(&ilits->tp_sleep),
			atomic_read(&ilits->esd_stat),
			atomic_read(&ilits->ignore_report));

	if (!ilits->report || atomic_read(&ilits->tp_reset) ||  atomic_read(&ilits->ignore_report) ||
		atomic_read(&ilits->fw_stat) || atomic_read(&ilits->tp_sw_mode) ||
		atomic_read(&ilits->mp_stat) || atomic_read(&ilits->tp_sleep) ||
		atomic_read(&ilits->esd_stat)) {
			ILI_DBG("ignore interrupt !\n");
			return IRQ_HANDLED;
	}

	return IRQ_WAKE_THREAD;
}

static irqreturn_t ilitek_plat_isr_bottom_half(int irq, void *dev_id)
{
	if (mutex_is_locked(&ilits->touch_mutex)) {
		ILI_DBG("touch is locked, ignore\n");
		return IRQ_HANDLED;
	}
	mutex_lock(&ilits->touch_mutex);
	ili_report_handler();
	mutex_unlock(&ilits->touch_mutex);
	return IRQ_HANDLED;
}

void ili_irq_unregister(void)
{
	devm_free_irq(ilits->dev, ilits->irq_num, NULL);
}

int ili_irq_register(int type)
{
	int ret = 0;
	static bool get_irq_pin;

	atomic_set(&ilits->irq_stat, DISABLE);

	if (get_irq_pin == false) {
		ilits->irq_num  = gpio_to_irq(ilits->tp_int);
		get_irq_pin = true;
	}

	ILI_INFO("ilits->irq_num = %d\n", ilits->irq_num);

	ret = devm_request_threaded_irq(ilits->dev, ilits->irq_num,
				   ilitek_plat_isr_top_half,
				   ilitek_plat_isr_bottom_half,
				   type | IRQF_ONESHOT, "ilitek", NULL);

	if (type == IRQF_TRIGGER_FALLING)
		ILI_INFO("IRQ TYPE = IRQF_TRIGGER_FALLING\n");
	if (type == IRQF_TRIGGER_RISING)
		ILI_INFO("IRQ TYPE = IRQF_TRIGGER_RISING\n");

	if (ret != 0)
		ILI_ERR("Failed to register irq handler, irq = %d, ret = %d\n", ilits->irq_num, ret);

	atomic_set(&ilits->irq_stat, ENABLE);

	return ret;
}

#if SPRD_SYSFS_SUSPEND_RESUME
static ssize_t ts_suspend_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sprintf(buf, "%s\n", ilits->tp_suspend ? "true" : "false");
}

static ssize_t ts_suspend_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	if ((buf[0] == '1') && !ilits->tp_suspend)
		ili_sleep_handler(TP_DEEP_SLEEP);
	else if ((buf[0] == '0') && ilits->tp_suspend)
		ili_sleep_handler(TP_RESUME);

	return count;
}
static DEVICE_ATTR_RW(ts_suspend);

static struct attribute *ilitek_dev_suspend_atts[] = {
	&dev_attr_ts_suspend.attr,
	NULL
};

static const struct attribute_group ilitek_dev_suspend_atts_group = {
	.attrs = ilitek_dev_suspend_atts,
};

static const struct attribute_group *ilitek_dev_attr_groups[] = {
	&ilitek_dev_suspend_atts_group,
	NULL
};

int ili_sysfs_add_device(struct device *dev)
{
	int ret = 0, i;

	for (i = 0; ilitek_dev_attr_groups[i]; i++) {
		ret = sysfs_create_group(&dev->kobj, ilitek_dev_attr_groups[i]);
		if (ret) {
			while (--i >= 0) {
				sysfs_remove_group(&dev->kobj, ilitek_dev_attr_groups[i]);
			}
			break;
		}
	}

	return ret;
}

int ili_sysfs_remove_device(struct device *dev)
{
	int i;

	sysfs_remove_link(NULL, "touchscreen");
	for (i = 0; ilitek_dev_attr_groups[i]; i++) {
		sysfs_remove_group(&dev->kobj, ilitek_dev_attr_groups[i]);
	}

	return 0;
}
#else


#ifdef KCTP_CUST
#define KCTOUCH_FW_STAT_TIMEOUT		1000
static ssize_t kctp_fw_version_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	u32 length = 0;
	int status = STATUS_FAIL;
	u32 fw_ic_ver = 0;
	u32 fw_img_ver = 0;
	int i;

	ILI_INFO("kctp_fw_version_show\n");

	if (atomic_read(&ilits->fw_stat)) {
		ILI_INFO("Not ready...\n");
		for (i=0;i<KCTOUCH_FW_STAT_TIMEOUT;i++) {
			if (atomic_read(&ilits->fw_stat) == END) {
				ILI_INFO("FW version check ready! count=%d\n", i);
				break;
			}
			msleep(10);
		}
	}else{
		ILI_INFO("FW version check ready!\n");
	}

	fw_ic_ver = ilits->chip->fw_ver;
	fw_img_ver = KCTOUCH_FW_BIN_VERSION;

	ILI_INFO("fw_ic_ver: 0x%x\n", fw_ic_ver);
	ILI_INFO("fw_img_ver: 0x%x\n", fw_img_ver);

	if(fw_img_ver != fw_ic_ver) {
		ILI_ERR("FW version is not same!\n");
		status = 1;
	}else{
		ILI_INFO("FW version is same.\n");
		status = STATUS_SUCCESS;
	}

	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "Result: %s\n", (status==STATUS_SUCCESS) ? KTP_RET_OK : KTP_RET_NG);

	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "CHIP ID = %x\n", ilits->chip->id);
	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "FW version = %d.%d.%d.%d\n",
			ilits->chip->fw_ver >> 24, (ilits->chip->fw_ver >> 16) & 0xFF,
			(ilits->chip->fw_ver >> 8) & 0xFF, ilits->chip->fw_ver & 0xFF);

	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "FW IMG version = %d.%d.%d.%d\n",
			ilits->kctp_data.fw_img_ver >> 24, (ilits->kctp_data.fw_img_ver >> 16) & 0xFF,
			(ilits->kctp_data.fw_img_ver >> 8) & 0xFF, ilits->kctp_data.fw_img_ver & 0xFF);

	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "FW MP version = %d.%d.%d.%d\n",
			ilits->chip->fw_mp_ver >> 24, (ilits->chip->fw_mp_ver >> 16) & 0xFF,
			(ilits->chip->fw_mp_ver >> 8) & 0xFF, ilits->chip->fw_mp_ver & 0xFF);

	if (ilits->protocol->core_ver_len == P5_X_CORE_VER_THREE_LENGTH)
		length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "Core version = %d.%d.%d\n",
			(ilits->chip->core_ver >> 24) & 0xFF, (ilits->chip->core_ver >> 16) & 0xFF,
			(ilits->chip->core_ver >> 8) & 0xFF);
	else
		length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "Core version = %d.%d.%d.%d\n",
			(ilits->chip->core_ver >> 24) & 0xFF, (ilits->chip->core_ver >> 16) & 0xFF,
			(ilits->chip->core_ver >> 8) & 0xFF, ilits->chip->core_ver & 0xFF);

	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "Protocol version = %d.%d.%d\n",
			ilits->protocol->ver >> 16, (ilits->protocol->ver >> 8) & 0xFF,
			ilits->protocol->ver & 0xFF);
	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "Driver version = %s\n", DRIVER_VERSION);

	return length;
}

static ssize_t kctp_fw_version_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	ILI_INFO("kctp_fw_version_store\n");

	return count;
}
static DEVICE_ATTR_RW(kctp_fw_version);


static ssize_t kctp_gesture_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	u32 length = 0;

	ILI_INFO("kctp_gesture_mode_show\n");

	ILI_INFO("gesture = %d\n", ilits->gesture);

	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "gesture_mode=%d\n", ilits->gesture);

	return length;
}

static ssize_t kctp_gesture_mode_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	ILI_INFO("kctp_gesture_mode_store\n");

	if(buf[0] == '1'){
		ilits->gesture = 1;
	}else{
		ilits->gesture = 0;
	}
	ILI_INFO("gesture = %d\n", ilits->gesture);

	return count;
}
static DEVICE_ATTR_RW(kctp_gesture_mode);

static ssize_t kctp_charge_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	u32 length = 0;

	ILI_INFO("%s\n", __func__);

	ILI_INFO("kc_usb_plug_status = %d\n", ilits->kc_usb_plug_status);

	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "kc_usb_plug_status=%d\n", ilits->kc_usb_plug_status);

	return length;
}

static ssize_t kctp_charge_mode_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	int ret = 0;

	ILI_INFO("%s\n", __func__);

	mutex_lock(&ilits->touch_mutex);

	if(buf[0] == '0'){
		ilits->kc_usb_plug_status = KTP_CHARGE_MODE_USB_PLUGIN;
	}else if(buf[0] == '1'){
		ilits->kc_usb_plug_status = KTP_CHARGE_MODE_NONE;
	}else if(buf[0] == '2'){
		ilits->kc_usb_plug_status = KTP_CHARGE_MODE_WIRELESS;
	}else{
		ILI_INFO("invalid value!\n");
	}
	ILI_INFO("kc_usb_plug_status = %d\n", ilits->kc_usb_plug_status);

	ret = ili_ic_func_ctrl("plug", ilits->kc_usb_plug_status);
	if (ret < 0) {
		ILI_ERR("Write plug in failed\n");
	} else if (!ilits->tp_suspend && ilits->kc_glove_mode > 0) {
		ili_ic_apply_glove_thresholds(ilits->kc_glove_mode);
	}

	mutex_unlock(&ilits->touch_mutex);

	return count;
}
static DEVICE_ATTR_RW(kctp_charge_mode);

static ssize_t kctp_event_ctrl_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	u32 length = 0;

	ILI_INFO("%s\n", __func__);

	ILI_INFO("kc_event_ctrl = %d\n", ilits->kc_event_ctrl);

	length += snprintf(buf+length, KTP_MAX_PRBUF_SIZE-length, "kc_event_ctrl=%d\n", ilits->kc_event_ctrl);

	return length;
}

static ssize_t kctp_event_ctrl_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	ILI_INFO("%s\n", __func__);

	if(buf[0] == '1'){
		ilits->kc_event_ctrl = 1;
	}else{
		ilits->kc_event_ctrl = 0;
	}
	ILI_INFO("kc_event_ctrl = %d\n", ilits->kc_event_ctrl);

	return count;
}
static DEVICE_ATTR_RW(kctp_event_ctrl);

static ssize_t kctp_glove_mode_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return snprintf(buf, PAGE_SIZE, "%d\n", ilits->kc_glove_mode);
}

static ssize_t kctp_glove_mode_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	int val, target, ret = 0;
	bool esd_en;

	ret = kstrtoint(buf, 10, &val);
	if (ret < 0 || (val != 0 && val != 1))
		return -EINVAL;

	mutex_lock(&ilits->touch_mutex);
	ili_ic_cancel_glove_apply();
	ilits->kc_glove_mode = val;
	target = val ? ilits->kc_glove_level : 0;

	if (!ilits->tp_suspend) {
		esd_en = ilits->wq_esd_ctrl;
		if (esd_en)
			ili_wq_ctrl(WQ_ESD, DISABLE);
		ret = ili_ic_apply_glove_thresholds(target);
		if (esd_en)
			ili_wq_ctrl(WQ_ESD, ENABLE);
	} else {
		ILI_INFO("glove_mode = %d (level=%d) deferred until resume\n",
			 val, ilits->kc_glove_level);
	}

	mutex_unlock(&ilits->touch_mutex);

	return ret < 0 ? ret : count;
}
static DEVICE_ATTR(kctp_glove_mode, 0664, kctp_glove_mode_show, kctp_glove_mode_store);

static ssize_t kctp_glove_level_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return snprintf(buf, PAGE_SIZE, "%d\n", ilits->kc_glove_level);
}

static ssize_t kctp_glove_level_store(struct device *dev, struct device_attribute *attr, const char *buf, size_t count)
{
	int val, ret = 0;
	bool esd_en;

	ret = kstrtoint(buf, 10, &val);
	if (ret < 0 || val < KCTP_GLOVE_LEVEL_MIN || val > KCTP_GLOVE_LEVEL_MAX)
		return -EINVAL;

	mutex_lock(&ilits->touch_mutex);
	ilits->kc_glove_level = val;

	if (!ilits->tp_suspend && ilits->kc_glove_mode > 0) {
		ili_ic_cancel_glove_apply();
		esd_en = ilits->wq_esd_ctrl;
		if (esd_en)
			ili_wq_ctrl(WQ_ESD, DISABLE);
		ret = ili_ic_apply_glove_thresholds(val);
		if (esd_en)
			ili_wq_ctrl(WQ_ESD, ENABLE);
	} else {
		ILI_INFO("glove_level = %d stored (mode=%d, suspend=%d)\n",
			 val, ilits->kc_glove_mode, ilits->tp_suspend);
	}

	mutex_unlock(&ilits->touch_mutex);

	return ret < 0 ? ret : count;
}
static DEVICE_ATTR(kctp_glove_level, 0664, kctp_glove_level_show, kctp_glove_level_store);


static struct attribute *ilitek_dev_syscomd_atts[] = {
	&dev_attr_kctp_fw_version.attr,
	&dev_attr_kctp_gesture_mode.attr,
	&dev_attr_kctp_charge_mode.attr,
	&dev_attr_kctp_event_ctrl.attr,
	&dev_attr_kctp_glove_mode.attr,
	&dev_attr_kctp_glove_level.attr,
	NULL
};

static const struct attribute_group ilitek_dev_syscomd_atts_group = {
	.attrs = ilitek_dev_syscomd_atts,
};

static const struct attribute_group *ilitek_dev_attr_groups[] = {
	&ilitek_dev_syscomd_atts_group,
	NULL
};

int ili_sysfs_add_device(struct device *dev)
{
	int ret = 0, i;

	for (i = 0; ilitek_dev_attr_groups[i]; i++) {
		ret = sysfs_create_group(&dev->kobj, ilitek_dev_attr_groups[i]);
		if (ret) {
			while (--i >= 0) {
				sysfs_remove_group(&dev->kobj, ilitek_dev_attr_groups[i]);
			}
			break;
		}
	}

	return ret;
}

int ili_sysfs_remove_device(struct device *dev)
{
	int i;

	sysfs_remove_link(NULL, "touchscreen");
	for (i = 0; ilitek_dev_attr_groups[i]; i++) {
		sysfs_remove_group(&dev->kobj, ilitek_dev_attr_groups[i]);
	}

	return 0;
}
#endif /* KCTP_CUST */

#if defined(CONFIG_FB) || defined(CONFIG_DRM_MSM)
#ifdef __DRM_PANEL_H__
static struct drm_panel *active_panel;

static int ili_v3_drm_check_dt(struct device_node *np)
{
	int i = 0;
	int count = 0;
	struct device_node *node = NULL;
	struct drm_panel *panel = NULL;

	count = of_count_phandle_with_args(np, "panel", NULL);
	if (count <= 0) {
		ILI_ERR("find drm_panel count(%d) fail", count);
		return 0;
	}
	ILI_INFO("find drm_panel count(%d) ", count);
	for (i = 0; i < count; i++) {
		node = of_parse_phandle(np, "panel", i);
		ILI_INFO("node%p", node);
		panel = of_drm_find_panel(node);
		ILI_INFO("panel%p ", panel);

		of_node_put(node);
		if (!IS_ERR(panel)) {
			ILI_INFO("find drm_panel successfully");
			active_panel = panel;
			return 0;
		}
	}

	ILI_ERR("no find drm_panel");
	return -ENODEV;
}

static int drm_notifier_callback(struct notifier_block *self, unsigned long event, void *data)
{
	struct drm_panel_notifier *evdata = data;
	int *blank = NULL;

	if (!evdata) {
		ILI_ERR("evdata is null");
		return 0;
	}

	if (!((event == DRM_PANEL_EARLY_EVENT_BLANK)
			|| (event == DRM_PANEL_EVENT_BLANK))) {
		ILI_INFO("event(%lu) do not need process\n", event);
		return 0;
	}

	blank = evdata->data;
	ILI_INFO("DRM event:%lu,blank:%d", event, *blank);
	switch (*blank) {
	case DRM_PANEL_BLANK_UNBLANK:
		if (DRM_PANEL_EARLY_EVENT_BLANK == event) {
			ILI_INFO("resume: event = %lu, not care\n", event);
		} else if (DRM_PANEL_EVENT_BLANK == event) {
			ILI_INFO("resume: event = %lu, TP_RESUME\n", event);
		if (ili_sleep_handler(TP_RESUME) < 0)
			ILI_ERR("TP resume failed\n");
		}
		break;
	case DRM_PANEL_BLANK_POWERDOWN:
		if (DRM_PANEL_EARLY_EVENT_BLANK == event) {
			ILI_INFO("suspend: event = %lu, TP_SUSPEND\n", event);
			if (ili_sleep_handler(TP_DEEP_SLEEP) < 0)
				ILI_ERR("TP suspend failed\n");
		} else if (DRM_PANEL_EVENT_BLANK == event) {
			ILI_INFO("suspend: event = %lu, not care\n", event);
		}
		break;
	default:
		ILI_INFO("DRM BLANK(%d) do not need process\n", *blank);
		break;
	}

	return 0;
}
#else
static int ilitek_plat_notifier_fb(struct notifier_block *self, unsigned long event, void *data)
{
	int *blank;
	struct fb_event *evdata = data;

	ILI_INFO("Notifier's event = %ld\n", event);

	/*
	 *	FB_EVENT_BLANK(0x09): A hardware display blank change occurred.
	 *	FB_EARLY_EVENT_BLANK(0x10): A hardware display blank early change occurred.
	 */
	if (evdata && evdata->data) {
		blank = evdata->data;
		switch (*blank) {
#ifdef CONFIG_DRM_MSM
		case MSM_DRM_BLANK_POWERDOWN:
#else
		case FB_BLANK_POWERDOWN:
#endif
#if CONFIG_PLAT_SPRD
		case DRM_MODE_DPMS_OFF:
#endif /* CONFIG_PLAT_SPRD */
			if (TP_SUSPEND_PRIO) {
#ifdef CONFIG_DRM_MSM
				if (event != MSM_DRM_EARLY_EVENT_BLANK)
#else
				if (event != FB_EARLY_EVENT_BLANK)
#endif
					return NOTIFY_DONE;
			} else {
#ifdef CONFIG_DRM_MSM
				if (event != MSM_DRM_EVENT_BLANK)
#else
				if (event != FB_EVENT_BLANK)
#endif
					return NOTIFY_DONE;
			}
			if (ili_sleep_handler(TP_DEEP_SLEEP) < 0)
				ILI_ERR("TP suspend failed\n");
			break;
#ifdef CONFIG_DRM_MSM
		case MSM_DRM_BLANK_UNBLANK:
		case MSM_DRM_BLANK_NORMAL:
#else
		case FB_BLANK_UNBLANK:
		case FB_BLANK_NORMAL:
#endif

#if CONFIG_PLAT_SPRD
		case DRM_MODE_DPMS_ON:
#endif /* CONFIG_PLAT_SPRD */

#ifdef CONFIG_DRM_MSM
			if (event == MSM_DRM_EVENT_BLANK)
#else
			if (event == FB_EVENT_BLANK)
#endif
			{
				if (ili_sleep_handler(TP_RESUME) < 0)
					ILI_ERR("TP resume failed\n");

			}
			break;
		default:
			ILI_ERR("Unknown event, blank = %d\n", *blank);
			break;
		}
	}
	return NOTIFY_OK;
}
#endif/*#ifdef __DRM_PANEL_H__*/
#else
static void ilitek_plat_early_suspend(struct early_suspend *h)
{
	if (ili_sleep_handler(TP_DEEP_SLEEP) < 0)
		ILI_ERR("TP suspend failed\n");
}

static void ilitek_plat_late_resume(struct early_suspend *h)
{
	if (ili_sleep_handler(TP_RESUME) < 0)
		ILI_ERR("TP resume failed\n");
}
#endif/*defined(CONFIG_FB) || defined(CONFIG_DRM_MSM)*/

#ifdef KCTP_CUST
int kctp_ilitek_plat_early_suspend(void *pdata, int order)
{

	ILI_DBG("touch order case=%d\n", order);
	switch(order){
	case 0:
		break;
	case 1:
		break;
	case 2:
		if(ilits->gesture){
			pr_info("%s TP LPWG\n",__func__);
			mdelay(100);
		}
		break;
	case 3:
		break;
	case 4:
		pr_info("%s TP suspend\n",__func__);
		if (ili_sleep_handler(TP_DEEP_SLEEP) < 0)
			ILI_ERR("TP suspend failed\n");
		mdelay(20);
		break;
	default:
		pr_err("%s touch order error(%d)\n",__func__, order);
		break;
	}

	return 0;
}

int kctp_ilitek_plat_late_resume(void *pdata, int order)
{
	ILI_DBG("touch order case=%d\n", order);
	switch(order){
	case 0:
		break;
	case 1:
		break;
	case 2:
		break;
	case 3:
		pr_info("%s TP resume\n",__func__);
		if (ili_sleep_handler(TP_RESUME) < 0)
			ILI_ERR("TP resume failed\n");
		break;
	case 4:
		break;
	case 5:
		break;
	default:
		pr_err("%s touch order error(%d)\n",__func__, order);
		break;
	}
	return 0;
}
#endif /* KCTP_CUST */

static void ilitek_plat_sleep_init(void)
{
#if defined(CONFIG_FB) || defined(CONFIG_DRM_MSM)
	ILI_INFO("Init notifier_fb struct\n");
#ifdef __DRM_PANEL_H__
	ilits->notifier_fb.notifier_call = drm_notifier_callback;
	if (active_panel) {
		if (drm_panel_notifier_register(active_panel, &ilits->notifier_fb))
		ILI_ERR("[DRM]drm_panel_notifier_register fail\n");
	}
#else
	ilits->notifier_fb.notifier_call = ilitek_plat_notifier_fb;
#if defined(CONFIG_DRM_MSM)
		if (msm_drm_register_client(&ilits->notifier_fb)) {
			ILI_ERR("msm_drm_register_client Unable to register fb_notifier\n");
		}
#else
#if CONFIG_PLAT_SPRD
	if (adf_register_client(&ilits->notifier_fb))
		ILI_ERR("Unable to register notifier_fb\n");
#else
	if (fb_register_client(&ilits->notifier_fb))
		ILI_ERR("Unable to register notifier_fb\n");
#endif /* CONFIG_PLAT_SPRD */
#endif /* CONFIG_DRM_MSM */
#endif/*__DRM_PANEL_H__*/
#else
	ILI_INFO("Init eqarly_suspend struct\n");
	ilits->early_suspend.suspend = ilitek_plat_early_suspend;
	ilits->early_suspend.resume = ilitek_plat_late_resume;
	ilits->early_suspend.level = EARLY_SUSPEND_LEVEL_BLANK_SCREEN + 1;
	register_early_suspend(&ilits->early_suspend);
#endif
}
#endif/*SPRD_SYSFS_SUSPEND_RESUME*/

static int ilitek_plat_probe(void)
{
#ifdef __DRM_PANEL_H__
	int ret = 0;
#endif
	ILI_INFO("platform probe\n");

#if REGULATOR_POWER
	ilitek_plat_regulator_power_init();
#endif
#ifdef __DRM_PANEL_H__
	ret = ili_v3_drm_check_dt(ilits->dev->of_node);
	if (ret) {
		ILI_ERR("[ili_v3_drm_check_dt] parse drm-panel fail");
	}
#endif
	if (ilitek_plat_gpio_register() < 0)
		ILI_ERR("Register gpio failed\n");

	ili_irq_register(ilits->irq_tirgger_type);

	if (ili_tddi_init() < 0) {
		ILI_ERR("ILITEK Driver probe failed\n");
		ili_irq_unregister();
		ili_dev_remove(DISABLE);
		return -ENODEV;
	}
#if SPRD_SYSFS_SUSPEND_RESUME
	ili_sysfs_add_device(ilits->dev);
	if (sysfs_create_link(NULL, &ilits->dev->kobj, "touchscreen") < 0)
		ILI_INFO("Failed to create link!\n");
#else
#ifdef KCTP_CUST
	ILI_INFO("create sysfs node +\n");
	ili_sysfs_add_device(ilits->dev);
	if (sysfs_create_link(NULL, &ilits->dev->kobj, "touchscreen") < 0)
		ILI_INFO("Failed to sysfs node create link!\n");
	ILI_INFO("create sysfs node -\n");
#endif /* KCTP_CUST */
	ilitek_plat_sleep_init();
#endif
#ifndef KCTP_CUST
	ilits->pm_suspend = false;
	init_completion(&ilits->pm_completion);
#endif /* KCTP_CUST */
#if CHARGER_NOTIFIER_CALLBACK
#if KERNEL_VERSION(4, 1, 0) <= LINUX_VERSION_CODE
	/* add_for_charger_start */
	ilitek_plat_charger_init();
	/* add_for_charger_end */
#endif
#endif

#ifdef KCTP_CUST
	kctp_ctrl_pinctrl_init();
	kctp_ctrl_pinctrl_select(true);
	kdisp_touch_set_info(ilits);
	kdisp_touch_set_state(1);
#endif /* KCTP_CUST */
	ILI_INFO("ILITEK Driver loaded successfully!#");
	return 0;
}
#ifndef KCTP_CUST
static int ilitek_tp_pm_suspend(struct device *dev)
{
	ILI_INFO("CALL BACK TP PM SUSPEND");
	ilits->pm_suspend = true;
#if KERNEL_VERSION(3, 12, 0) >= LINUX_VERSION_CODE
	ilits->pm_completion.done = 0;
#else
	reinit_completion(&ilits->pm_completion);
#endif
	return 0;
}

static int ilitek_tp_pm_resume(struct device *dev)
{
	ILI_INFO("CALL BACK TP PM RESUME");
	ilits->pm_suspend = false;
	complete(&ilits->pm_completion);
	return 0;
}
#endif /* KCTP_CUST */
static int ilitek_plat_remove(void)
{
	ILI_INFO("remove plat dev\n");
#if SPRD_SYSFS_SUSPEND_RESUME
	ili_sysfs_remove_device(ilits->dev);
#endif
	ili_dev_remove(ENABLE);
	return 0;
}

#ifndef KCTP_CUST
static const struct dev_pm_ops tp_pm_ops = {
	.suspend = ilitek_tp_pm_suspend,
	.resume = ilitek_tp_pm_resume,
};
#endif /* KCTP_CUST */

static const struct of_device_id tp_match_table[] = {
	{.compatible = DTS_OF_NAME},
	{},
};

#ifdef ROI
struct ts_device_ops ilitek_ops = {
    .chip_roi_rawdata = ili_knuckle_roi_rawdata,
    .chip_roi_switch = ili_knuckle_roi_switch,
};
#endif

static struct ilitek_hwif_info hwif = {
	.bus_type = TDDI_INTERFACE,
	.plat_type = TP_PLAT_QCOM,
	.owner = THIS_MODULE,
	.name = TDDI_DEV_ID,
	.of_match_table = of_match_ptr(tp_match_table),
	.plat_probe = ilitek_plat_probe,
	.plat_remove = ilitek_plat_remove,
#ifndef KCTP_CUST
	.pm = &tp_pm_ops,
#endif /* KCTP_CUST */
};

static int __init ilitek_plat_dev_init(void)
{
	ILI_INFO("ILITEK TP driver init for QCOM\n");
	if (ili_dev_init(&hwif) < 0) {
		ILI_ERR("Failed to register i2c/spi bus driver\n");
		return -ENODEV;
	}
	return 0;
}

static void __exit ilitek_plat_dev_exit(void)
{
	ILI_INFO("remove plat dev\n");
	ili_dev_remove(ENABLE);
}

module_init(ilitek_plat_dev_init);
module_exit(ilitek_plat_dev_exit);
MODULE_AUTHOR("ILITEK");
MODULE_LICENSE("GPL");
