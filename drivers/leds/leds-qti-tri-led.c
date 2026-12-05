// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2018-2019, The Linux Foundation. All rights reserved.
 */
/*
 * This software is contributed or developed by KYOCERA Corporation.
 * (C) 2021 KYOCERA Corporation
*/

#include <linux/bitops.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/pwm-qti-lpg.h>
#include <linux/slab.h>
#include <linux/regmap.h>
#include <linux/types.h>
#include <linux/kc_leds_drv.h>
#include "kc_leds_drv.h"

#define TRILED_REG_TYPE			0x04
#define TRILED_REG_SUBTYPE		0x05
#define TRILED_REG_EN_CTL		0x46

/* TRILED_REG_EN_CTL */
#define TRILED_EN_CTL_MASK		GENMASK(7, 5)
#define TRILED_EN_CTL_MAX_BIT		7

#define TRILED_TYPE			0x19
#define TRILED_SUBTYPE_LED3H0L12	0x02
#define TRILED_SUBTYPE_LED2H0L12	0x03
#define TRILED_SUBTYPE_LED1H2L12	0x04

#define TRILED_NUM_MAX			3

#define PWM_PERIOD_DEFAULT_NS		1000000
#define TRILED_LUT_MAX_ENTRIES		16
#define TRILED_BREATH_STEP_MS		65
#define TRILED_BREATH_PAUSE_LO		6
#define TRILED_BREATH_PAUSE_HI		2

static const u8 triled_breath_curve[TRILED_LUT_MAX_ENTRIES] = {
	0, 1, 3, 6, 11, 18, 27, 38, 50, 63, 75, 85, 92, 97, 99, 100,
};

struct pwm_setting {
	u64	pre_period_ns;
	u64	period_ns;
	u64	duty_ns;
};

struct led_setting {
	u64			on_ms;
	u64			off_ms;
	enum led_brightness	brightness;
	bool			blink;
	bool			breath;
};

struct qpnp_led_dev {
	struct led_classdev	cdev;
	struct pwm_device	*pwm_dev;
	struct pwm_setting	pwm_setting;
	struct led_setting	led_setting;
	struct qpnp_tri_led_chip	*chip;
	struct mutex		lock;
	const char		*label;
	const char		*default_trigger;
	u8			id;
	bool			blinking;
	bool			breathing;
	bool			lut_blink;
	u8			lut_start_idx;
	u32			lut_duty_pcts[TRILED_LUT_MAX_ENTRIES];
	u32			lut_duty_len;
	u32			lut_pause_lo_ms;
	u32			lut_pause_hi_ms;
	u16			lut_ramp_step_ms;
};

struct qpnp_tri_led_chip {
	struct device		*dev;
	struct regmap		*regmap;
	struct qpnp_led_dev	*leds;
	struct nvmem_device	*pbs_nvmem;
	struct mutex		bus_lock;
	int			num_leds;
	u16			reg_base;
	u8			subtype;
	u8			bitmap;
};

static int qpnp_tri_led_read(struct qpnp_tri_led_chip *chip, u16 addr, u8 *val)
{
	int rc;
	unsigned int tmp;

	mutex_lock(&chip->bus_lock);
	rc = regmap_read(chip->regmap, chip->reg_base + addr, &tmp);
	if (rc < 0)
		dev_err(chip->dev, "Read addr 0x%x failed, rc=%d\n", addr, rc);
	else
		*val = (u8)tmp;
	mutex_unlock(&chip->bus_lock);

	return rc;
}

static int qpnp_tri_led_masked_write(struct qpnp_tri_led_chip *chip,
				u16 addr, u8 mask, u8 val)
{
	int rc;

	mutex_lock(&chip->bus_lock);
	rc = regmap_update_bits(chip->regmap, chip->reg_base + addr, mask, val);
	if (rc < 0)
		dev_err(chip->dev, "Update addr 0x%x to val 0x%x with mask 0x%x failed, rc=%d\n",
					addr, val, mask, rc);
	mutex_unlock(&chip->bus_lock);

	return rc;
}

static int __tri_led_config_pwm(struct qpnp_led_dev *led,
				struct pwm_setting *pwm)
{
	struct pwm_state pstate;
	int rc;

	pwm_get_state(led->pwm_dev, &pstate);
	pstate.enabled = !!(pwm->duty_ns != 0);
	pstate.period = pwm->period_ns;
	pstate.duty_cycle = pwm->duty_ns;
	pstate.output_type = (led->led_setting.breath || led->lut_blink) ?
		PWM_OUTPUT_MODULATED : PWM_OUTPUT_FIXED;
	/* Use default pattern in PWM device */
	pstate.output_pattern = NULL;
	rc = pwm_apply_state(led->pwm_dev, &pstate);

	if (rc < 0)
		dev_err(led->chip->dev, "Apply PWM state for %s led failed, rc=%d\n",
					led->cdev.name, rc);

	return rc;
}

#define PBS_ENABLE	1
#define PBS_DISABLE	2
#define PBS_ARG		0x42
#define PBS_TRIG_CLR	0xE6
#define PBS_TRIG_SET	0xE5
static int __tri_led_set(struct qpnp_led_dev *led)
{
	int rc = 0;
	u8 val = 0, mask = 0, pbs_val;
	u8 prev_bitmap;

	rc = __tri_led_config_pwm(led, &led->pwm_setting);
	if (rc < 0) {
		dev_err(led->chip->dev, "Configure PWM for %s led failed, rc=%d\n",
					led->cdev.name, rc);
		return rc;
	}

	mask |= 1 << (TRILED_EN_CTL_MAX_BIT - led->id);

	if (led->pwm_setting.duty_ns == 0)
		val = 0;
	else
		val = mask;

	if (led->chip->subtype == TRILED_SUBTYPE_LED2H0L12 &&
		led->chip->pbs_nvmem) {
		/*
		 * Control BOB_CONFIG_EXT_CTRL2_FORCE_EN for HR_LED through
		 * PBS trigger. PBS trigger for enable happens if any one of
		 * LEDs are turned on. PBS trigger for disable happens only
		 * if both LEDs are turned off.
		 */

		prev_bitmap = led->chip->bitmap;
		if (val)
			led->chip->bitmap |= (1 << led->id);
		else
			led->chip->bitmap &= ~(1 << led->id);

		if (!(led->chip->bitmap & prev_bitmap)) {
			pbs_val = led->chip->bitmap ? PBS_ENABLE : PBS_DISABLE;
			rc = nvmem_device_write(led->chip->pbs_nvmem, PBS_ARG,
				1, &pbs_val);
			if (rc < 0) {
				dev_err(led->chip->dev, "Couldn't set PBS_ARG, rc=%d\n",
					rc);
				return rc;
			}

			pbs_val = 1;
			rc = nvmem_device_write(led->chip->pbs_nvmem,
				PBS_TRIG_CLR, 1, &pbs_val);
			if (rc < 0) {
				dev_err(led->chip->dev, "Couldn't set PBS_TRIG_CLR, rc=%d\n",
					rc);
				return rc;
			}

			pbs_val = 1;
			rc = nvmem_device_write(led->chip->pbs_nvmem,
				PBS_TRIG_SET, 1, &pbs_val);
			if (rc < 0) {
				dev_err(led->chip->dev, "Couldn't set PBS_TRIG_SET, rc=%d\n",
					rc);
				return rc;
			}
		}
	}

	rc = qpnp_tri_led_masked_write(led->chip, TRILED_REG_EN_CTL,
							mask, val);
	if (rc < 0)
		dev_err(led->chip->dev, "Update addr 0x%x failed, rc=%d\n",
					TRILED_REG_EN_CTL, rc);

	return rc;
}

static int qpnp_tri_led_set(struct qpnp_led_dev *led)
{
	u64 on_ms, off_ms, period_ns, duty_ns;
	enum led_brightness brightness = led->led_setting.brightness;
	int rc = 0;

	if (led->led_setting.blink) {
		on_ms = led->led_setting.on_ms;
		off_ms = led->led_setting.off_ms;

		duty_ns = on_ms * NSEC_PER_MSEC;
		period_ns = (on_ms + off_ms) * NSEC_PER_MSEC;

		if (period_ns < duty_ns && duty_ns != 0)
			period_ns = duty_ns + 1;
	} else if (led->lut_blink) {
		u32 pat[TRILED_LUT_MAX_ENTRIES];
		struct qpnp_lpg_lut_params lp = {};
		u32 i, step_ms, len = led->lut_duty_len;
		bool any_nonzero = false;

		period_ns = led->pwm_setting.pre_period_ns ?
			led->pwm_setting.pre_period_ns : PWM_PERIOD_DEFAULT_NS;
		if (len == 0 || len > TRILED_LUT_MAX_ENTRIES)
			len = 0;
		for (i = 0; i < len; i++) {
			u32 pct = min_t(u32, led->lut_duty_pcts[i], 100);
			pat[i] = (pct * QPNP_LPG_LUT_MAX_VAL + 50) / 100;
			if (pat[i] > 0)
				any_nonzero = true;
		}
		if (!any_nonzero) {
			duty_ns = 0;
		} else {
			step_ms = led->lut_ramp_step_ms ? led->lut_ramp_step_ms : 50;
			lp.lo_idx = led->lut_start_idx;
			if ((u32)lp.lo_idx + len > QPNP_LPG_LUT_MAX_SLOTS)
				lp.lo_idx = (led->id * 8) % (QPNP_LPG_LUT_MAX_SLOTS - len);
			lp.hi_idx = lp.lo_idx + len - 1;
			lp.step_ms = (u16)min_t(u32, step_ms, 0xffff);
			lp.pause_lo_count = (u8)min_t(u32, led->lut_pause_lo_ms / step_ms, 255);
			lp.pause_hi_count = (u8)min_t(u32, led->lut_pause_hi_ms / step_ms, 255);
			lp.ramp_dir_low_to_hi = true;
			lp.pattern_repeat = true;
			lp.toggle = true;
			lp.pattern = pat;
			lp.pattern_length = len;
			rc = qpnp_lpg_set_custom_lut(led->pwm_dev, &lp);
			if (rc < 0)
				return rc;
			duty_ns = period_ns;
		}
	} else if (led->led_setting.breath) {
		u32 pat[TRILED_LUT_MAX_ENTRIES];
		struct qpnp_lpg_lut_params lp = {};
		u32 i, level = brightness;

		period_ns = led->pwm_setting.pre_period_ns ?
			led->pwm_setting.pre_period_ns : PWM_PERIOD_DEFAULT_NS;
		if (level == LED_OFF) {
			duty_ns = 0;
		} else {
			if (level > LED_FULL)
				level = LED_FULL;
			for (i = 0; i < TRILED_LUT_MAX_ENTRIES; i++) {
				pat[i] = ((u32)triled_breath_curve[i] * level *
					  QPNP_LPG_LUT_MAX_VAL + (100 * LED_FULL / 2)) /
					 (100 * LED_FULL);
			}
			if (pat[TRILED_LUT_MAX_ENTRIES - 1] == 0)
				pat[TRILED_LUT_MAX_ENTRIES - 1] = 1;
			lp.lo_idx = led->id * TRILED_LUT_MAX_ENTRIES;
			lp.hi_idx = lp.lo_idx + TRILED_LUT_MAX_ENTRIES - 1;
			lp.step_ms = TRILED_BREATH_STEP_MS;
			lp.pause_lo_count = TRILED_BREATH_PAUSE_LO;
			lp.pause_hi_count = TRILED_BREATH_PAUSE_HI;
			lp.ramp_dir_low_to_hi = true;
			lp.pattern_repeat = true;
			lp.toggle = true;
			lp.pattern = pat;
			lp.pattern_length = TRILED_LUT_MAX_ENTRIES;
			rc = qpnp_lpg_set_custom_lut(led->pwm_dev, &lp);
			if (rc < 0)
				return rc;
			duty_ns = period_ns;
		}
	} else {
		/* Use initial period if no blinking is required */
		period_ns = led->pwm_setting.pre_period_ns;

		if (brightness == LED_OFF)
			duty_ns = 0;

		duty_ns = period_ns * brightness;
		do_div(duty_ns, LED_FULL);

		if (period_ns < duty_ns && duty_ns != 0)
			period_ns = duty_ns + 1;
	}
	dev_dbg(led->chip->dev, "PWM settings for %s led: period = %lluns, duty = %lluns\n",
				led->cdev.name, period_ns, duty_ns);

	led->pwm_setting.duty_ns = duty_ns;
	led->pwm_setting.period_ns = period_ns;

	rc = __tri_led_set(led);
	if (rc < 0) {
		dev_err(led->chip->dev, "__tri_led_set %s failed, rc=%d\n",
				led->cdev.name, rc);
		return rc;
	}

	if (led->led_setting.blink) {
		led->cdev.brightness = led->led_setting.brightness ?
			led->led_setting.brightness : LED_FULL;
		led->blinking = true;
		led->breathing = false;
	} else if (led->lut_blink) {
		led->blinking = (duty_ns != 0);
		led->breathing = false;
	} else if (led->led_setting.breath) {
		led->cdev.brightness = led->led_setting.brightness;
		led->blinking = false;
		led->breathing = (duty_ns != 0);
	} else {
		led->cdev.brightness = led->led_setting.brightness;
		led->blinking = false;
		led->breathing = false;
	}

	kc_qti_led_info_get(led->id, &led->cdev);

	return rc;
}

int qpnp_tri_led_brightness_set(struct led_classdev *led_cdev,
		int brightness)
{
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);
	int rc = 0;

	dev_dbg(led->chip->dev, "[TRICOLOR]:%s brightness=%d\n", __func__, brightness);
	mutex_lock(&led->lock);
	if (brightness > LED_FULL)
		brightness = LED_FULL;

	if (brightness == led->led_setting.brightness &&
			!led->blinking && !led->breathing && !led->lut_blink) {
		mutex_unlock(&led->lock);
		return 0;
	}

	led->led_setting.brightness = brightness;
	if (!!brightness)
		led->led_setting.off_ms = 0;
	else
		led->led_setting.on_ms = 0;
	led->led_setting.blink = false;
	led->led_setting.breath = false;
	led->lut_blink = false;

	rc = qpnp_tri_led_set(led);
	if (rc)
		dev_err(led->chip->dev, "Set led failed for %s, rc=%d\n",
				led->label, rc);

	mutex_unlock(&led->lock);

	return rc;
}

int qpnp_tri_led_set_brightness(struct led_classdev *led_cdev,
		enum led_brightness brightness)
{
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);
	int rc = 0;

	dev_dbg(led->chip->dev, "[TRICOLOR]:%s brightness=%d\n", __func__, brightness);
	mutex_lock(&led->lock);
	if (brightness > LED_FULL)
		brightness = LED_FULL;

	if (brightness == led->led_setting.brightness &&
			!led->blinking && !led->breathing && !led->lut_blink) {
		mutex_unlock(&led->lock);
		return 0;
	}

	led->led_setting.brightness = brightness;
	if (!!brightness)
		led->led_setting.off_ms = 0;
	else
		led->led_setting.on_ms = 0;
	led->led_setting.blink = false;
	led->led_setting.breath = false;
	led->lut_blink = false;

	rc = qpnp_tri_led_set(led);
	if (rc)
		dev_err(led->chip->dev, "Set led failed for %s, rc=%d\n",
				led->label, rc);

	mutex_unlock(&led->lock);

	return rc;
}

static enum led_brightness qpnp_tri_led_get_brightness(
			struct led_classdev *led_cdev)
{
    // struct qpnp_led_dev *led =
		// container_of(led_cdev, struct qpnp_led_dev, cdev);
	return led_cdev->brightness;
}

void kc_leds_set_lightparam(struct led_classdev *led_cdev, bool blink, bool breath, int brightness)
{
    struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);

    led->led_setting.blink = blink;
    led->led_setting.breath = breath;
	led->led_setting.brightness = brightness;
}

int qpnp_tri_led_set_blink(struct led_classdev *led_cdev,
		unsigned long *on_ms, unsigned long *off_ms)
{
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);
	int rc = 0;

	mutex_lock(&led->lock);
	if (led->blinking && *on_ms == led->led_setting.on_ms &&
			*off_ms == led->led_setting.off_ms) {
		dev_dbg(led_cdev->dev, "Ignore, on/off setting is not changed: on %lums, off %lums\n",
						*on_ms, *off_ms);
		mutex_unlock(&led->lock);
		return 0;
	}

	if (*on_ms == 0) {
		led->led_setting.blink = false;
		led->led_setting.breath = false;
		led->led_setting.brightness = LED_OFF;
	} else if (*off_ms == 0) {
		led->led_setting.blink = false;
		led->led_setting.breath = false;
		led->led_setting.brightness = led->cdev.brightness;
	} else {
		led->led_setting.on_ms = *on_ms;
		led->led_setting.off_ms = *off_ms;
		led->led_setting.brightness = led->cdev.brightness ?
			led->cdev.brightness : LED_FULL;
		led->led_setting.blink = true;
		led->led_setting.breath = false;
		led->lut_blink = false;
	}

	rc = qpnp_tri_led_set(led);
	if (rc)
		dev_err(led->chip->dev, "Set led failed for %s, rc=%d\n",
				led->label, rc);

	mutex_unlock(&led->lock);
	return rc;
}

static ssize_t breath_show(struct device *dev, struct device_attribute *attr,
							char *buf)
{
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);

	return snprintf(buf, PAGE_SIZE, "%d\n", led->led_setting.breath);
}

static ssize_t breath_store(struct device *dev, struct device_attribute *attr,
						const char *buf, size_t count)
{
	int rc = 0;
	bool breath;
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);

	rc = kstrtobool(buf, &breath);
	if (rc < 0)
		return rc;

	/* Ensure any pending brightness write completes instead of dropping it */
	flush_work(&led_cdev->set_brightness_work);

	mutex_lock(&led->lock);
	if (!breath && !led->breathing && !led->lut_blink &&
	    led->led_setting.brightness == LED_OFF)
		goto unlock;

	led->led_setting.blink = false;
	led->lut_blink = false;
	led->led_setting.breath = breath;
	if (breath) {
		if (led->led_setting.brightness == LED_OFF)
			led->led_setting.brightness =
				led->cdev.brightness ? led->cdev.brightness : LED_FULL;
	} else {
		led->led_setting.brightness = LED_OFF;
	}
	rc = qpnp_tri_led_set(led);
	if (rc < 0)
		dev_err(led->chip->dev, "Set led failed for %s, rc=%d\n",
				led->label, rc);

unlock:
	mutex_unlock(&led->lock);
	return (rc < 0) ? rc : count;
}

static ssize_t start_idx_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	return scnprintf(buf, PAGE_SIZE, "%u\n", led->lut_start_idx);
}

static ssize_t start_idx_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	u32 val;
	int rc = kstrtou32(buf, 10, &val);
	if (rc < 0)
		return rc;
	if (val >= QPNP_LPG_LUT_MAX_SLOTS)
		return -EINVAL;
	mutex_lock(&led->lock);
	led->lut_start_idx = (u8)val;
	mutex_unlock(&led->lock);
	return count;
}

static ssize_t duty_pcts_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	size_t len = 0;
	u32 i;
	mutex_lock(&led->lock);
	for (i = 0; i < led->lut_duty_len; i++)
		len += scnprintf(buf + len, PAGE_SIZE - len, "%s%u",
				 i ? "," : "", led->lut_duty_pcts[i]);
	len += scnprintf(buf + len, PAGE_SIZE - len, "\n");
	mutex_unlock(&led->lock);
	return len;
}

static ssize_t duty_pcts_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	char *dup, *cur, *tok;
	u32 vals[TRILED_LUT_MAX_ENTRIES];
	u32 n = 0;
	int rc = 0;

	dup = kstrndup(buf, min_t(size_t, count, PAGE_SIZE - 1), GFP_KERNEL);
	if (!dup)
		return -ENOMEM;
	cur = strim(dup);
	while ((tok = strsep(&cur, ", ")) != NULL) {
		u32 v;
		if (*tok == '\0')
			continue;
		if (n >= TRILED_LUT_MAX_ENTRIES) {
			rc = -EINVAL;
			goto out;
		}
		rc = kstrtou32(tok, 10, &v);
		if (rc < 0)
			goto out;
		vals[n++] = min_t(u32, v, 100);
	}
	if (n == 0) {
		rc = -EINVAL;
		goto out;
	}
	mutex_lock(&led->lock);
	memcpy(led->lut_duty_pcts, vals, n * sizeof(u32));
	led->lut_duty_len = n;
	mutex_unlock(&led->lock);
out:
	kfree(dup);
	return rc < 0 ? rc : count;
}

static ssize_t pause_lo_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	return scnprintf(buf, PAGE_SIZE, "%u\n", led->lut_pause_lo_ms);
}

static ssize_t pause_lo_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	u32 val;
	int rc = kstrtou32(buf, 10, &val);
	if (rc < 0)
		return rc;
	mutex_lock(&led->lock);
	led->lut_pause_lo_ms = val;
	mutex_unlock(&led->lock);
	return count;
}

static ssize_t pause_hi_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	return scnprintf(buf, PAGE_SIZE, "%u\n", led->lut_pause_hi_ms);
}

static ssize_t pause_hi_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	u32 val;
	int rc = kstrtou32(buf, 10, &val);
	if (rc < 0)
		return rc;
	mutex_lock(&led->lock);
	led->lut_pause_hi_ms = val;
	mutex_unlock(&led->lock);
	return count;
}

static ssize_t ramp_step_ms_show(struct device *dev, struct device_attribute *attr,
				 char *buf)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	return scnprintf(buf, PAGE_SIZE, "%u\n", led->lut_ramp_step_ms);
}

static ssize_t ramp_step_ms_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	u32 val;
	int rc = kstrtou32(buf, 10, &val);
	if (rc < 0)
		return rc;
	mutex_lock(&led->lock);
	led->lut_ramp_step_ms = (u16)clamp_t(u32, val, 1, 0xffff);
	mutex_unlock(&led->lock);
	return count;
}

static ssize_t blink_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	return scnprintf(buf, PAGE_SIZE, "%d\n", led->lut_blink ? 1 : 0);
}

static ssize_t blink_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct led_classdev *led_cdev = dev_get_drvdata(dev);
	struct qpnp_led_dev *led = container_of(led_cdev,
						struct qpnp_led_dev, cdev);
	bool en;
	int rc = kstrtobool(buf, &en);
	if (rc < 0)
		return rc;

	flush_work(&led_cdev->set_brightness_work);

	mutex_lock(&led->lock);
	led->led_setting.blink = false;
	led->led_setting.breath = false;
	led->lut_blink = en;
	if (!en)
		led->led_setting.brightness = LED_OFF;
	rc = qpnp_tri_led_set(led);
	if (rc < 0)
		dev_err(led->chip->dev, "Set lut_blink failed for %s, rc=%d\n",
			led->label, rc);
	mutex_unlock(&led->lock);
	return (rc < 0) ? rc : count;
}

static DEVICE_ATTR_RW(breath);
static DEVICE_ATTR_RW(blink);
static DEVICE_ATTR_RW(start_idx);
static DEVICE_ATTR_RW(duty_pcts);
static DEVICE_ATTR_RW(pause_lo);
static DEVICE_ATTR_RW(pause_hi);
static DEVICE_ATTR_RW(ramp_step_ms);
static const struct attribute *breath_attrs[] = {
	&dev_attr_breath.attr,
	&dev_attr_blink.attr,
	&dev_attr_start_idx.attr,
	&dev_attr_duty_pcts.attr,
	&dev_attr_pause_lo.attr,
	&dev_attr_pause_hi.attr,
	&dev_attr_ramp_step_ms.attr,
	NULL
};

static int qpnp_tri_led_register(struct qpnp_tri_led_chip *chip)
{
	struct qpnp_led_dev *led;
	int rc, i, j, rgb_en[3];
	u8 val;

	rc = qpnp_tri_led_read(chip, TRILED_REG_EN_CTL, &val);
	if (rc < 0) {
		dev_err(chip->dev, "Read REG_SUBTYPE failed, rc=%d\n", rc);
		return rc;
	}

	rgb_en[0] = (val & 0x80);
	rgb_en[1] = (val & 0x40);
	rgb_en[2] = (val & 0x20);

	for (i = 0; i < chip->num_leds; i++) {
		led = &chip->leds[i];
		mutex_init(&led->lock);
		led->cdev.name = led->label;
		led->cdev.max_brightness = LED_FULL;
		led->cdev.brightness_set_blocking = qpnp_tri_led_set_brightness;
		led->cdev.brightness_get = qpnp_tri_led_get_brightness;
		led->cdev.blink_set = qpnp_tri_led_set_blink;
		led->cdev.default_trigger = led->default_trigger;
		led->cdev.brightness = LED_OFF;
		led->lut_start_idx = led->id * 8;
		led->lut_ramp_step_ms = 50;

		if (rgb_en[i]) {
			rc = qpnp_tri_led_set_brightness(&chip->leds[i].cdev, LED_FULL);

			if (rc < 0) {
				dev_err(chip->dev, "set_brightness error, rc=%d\n", rc);
				goto err_out;
			}


			led->led_setting.on_ms = 0;
			led->led_setting.off_ms = 0;
			led->blinking = true;
		}

		rc = devm_led_classdev_register(chip->dev, &led->cdev);
		if (rc < 0) {
			dev_err(chip->dev, "%s led class device registering failed, rc=%d\n",
							led->label, rc);
			goto err_out;
		}

		if (pwm_get_output_type_supported(led->pwm_dev)
				& PWM_OUTPUT_MODULATED) {
			rc = sysfs_create_files(&led->cdev.dev->kobj,
					breath_attrs);
			if (rc < 0) {
				dev_err(chip->dev, "Create breath file for %s led failed, rc=%d\n",
						led->label, rc);
				goto err_out;
			}
		}
	}

	return 0;

err_out:
	for (j = 0; j <= i; j++) {
		if (j < i)
			sysfs_remove_files(&chip->leds[j].cdev.dev->kobj,
					breath_attrs);
		mutex_destroy(&chip->leds[j].lock);
	}
	return rc;
}

static int qpnp_tri_led_hw_init(struct qpnp_tri_led_chip *chip)
{
	int rc = 0;
	u8 val;

	rc = qpnp_tri_led_read(chip, TRILED_REG_TYPE, &val);
	if (rc < 0) {
		dev_err(chip->dev, "Read REG_TYPE failed, rc=%d\n", rc);
		return rc;
	}

	if (val != TRILED_TYPE) {
		dev_err(chip->dev, "invalid subtype(%d)\n", val);
		return -ENODEV;
	}

	rc = qpnp_tri_led_read(chip, TRILED_REG_SUBTYPE, &val);
	if (rc < 0) {
		dev_err(chip->dev, "Read REG_SUBTYPE failed, rc=%d\n", rc);
		return rc;
	}

	chip->subtype = val;

	return 0;
}

static int qpnp_tri_led_parse_dt(struct qpnp_tri_led_chip *chip)
{
	struct device_node *node = chip->dev->of_node, *child_node;
	struct qpnp_led_dev *led;
	struct pwm_args pargs;
	const __be32 *addr;
	int rc = 0, id, i = 0;

	addr = of_get_address(chip->dev->of_node, 0, NULL, NULL);
	if (!addr) {
		dev_err(chip->dev, "Getting address failed\n");
		return -EINVAL;
	}
	chip->reg_base = be32_to_cpu(addr[0]);

	chip->num_leds = of_get_available_child_count(node);
	if (chip->num_leds == 0) {
		dev_err(chip->dev, "No led child node defined\n");
		return -ENODEV;
	}

	if (chip->num_leds > TRILED_NUM_MAX) {
		dev_err(chip->dev, "can't support %d leds(max %d)\n",
				chip->num_leds, TRILED_NUM_MAX);
		return -EINVAL;
	}

	if (of_find_property(chip->dev->of_node, "nvmem", NULL)) {
		chip->pbs_nvmem = devm_nvmem_device_get(chip->dev, "pbs_sdam");
		if (IS_ERR_OR_NULL(chip->pbs_nvmem)) {
			rc = PTR_ERR(chip->pbs_nvmem);
			if (rc != -EPROBE_DEFER) {
				dev_err(chip->dev, "Couldn't get nvmem device, rc=%d\n",
					rc);
				return -ENODEV;
			}
			chip->pbs_nvmem = NULL;
			return rc;
		}
	}

	chip->leds = devm_kcalloc(chip->dev, chip->num_leds,
			sizeof(struct qpnp_led_dev), GFP_KERNEL);
	if (!chip->leds)
		return -ENOMEM;

	for_each_available_child_of_node(node, child_node) {
		rc = of_property_read_u32(child_node, "led-sources", &id);
		if (rc) {
			dev_err(chip->dev, "Get led-sources failed, rc=%d\n",
							rc);
			return rc;
		}

		if (id >= TRILED_NUM_MAX) {
			dev_err(chip->dev, "only support 0~%d current source\n",
					TRILED_NUM_MAX - 1);
			return -EINVAL;
		}

		led = &chip->leds[i++];
		led->chip = chip;
		led->id = id;
		led->label =
			of_get_property(child_node, "label", NULL) ? :
							child_node->name;

		led->pwm_dev =
			devm_of_pwm_get(chip->dev, child_node, NULL);
		if (IS_ERR(led->pwm_dev)) {
			rc = PTR_ERR(led->pwm_dev);
			if (rc != -EPROBE_DEFER)
				dev_err(chip->dev, "Get pwm device for %s led failed, rc=%d\n",
							led->label, rc);
			return rc;
		}

		pwm_get_args(led->pwm_dev, &pargs);
		if (pargs.period == 0)
			led->pwm_setting.pre_period_ns = PWM_PERIOD_DEFAULT_NS;
		else
			led->pwm_setting.pre_period_ns = pargs.period;

		led->default_trigger = of_get_property(child_node,
				"linux,default-trigger", NULL);
	}

	return rc;
}

static int qpnp_tri_led_probe(struct platform_device *pdev)
{
	struct qpnp_tri_led_chip *chip;
	int rc = 0;

    chip = devm_kzalloc(&pdev->dev, sizeof(*chip), GFP_KERNEL);
	if (!chip)
		return -ENOMEM;

	chip->dev = &pdev->dev;
	chip->regmap = dev_get_regmap(chip->dev->parent, NULL);
	if (!chip->regmap) {
		dev_err(chip->dev, "Getting regmap failed\n");
		return -EINVAL;
	}

	rc = qpnp_tri_led_parse_dt(chip);
	if (rc < 0) {
		dev_err(chip->dev, "Devicetree properties parsing failed, rc=%d\n",
								rc);
		return rc;
	}

	mutex_init(&chip->bus_lock);

	rc = qpnp_tri_led_hw_init(chip);
	if (rc) {
		dev_err(chip->dev, "HW initialization failed, rc=%d\n", rc);
		goto destroy;
	}

	dev_set_drvdata(chip->dev, chip);
	rc = qpnp_tri_led_register(chip);
	if (rc < 0) {
		dev_err(chip->dev, "Registering LED class devices failed, rc=%d\n",
								rc);
		goto destroy;
	}

	dev_dbg(chip->dev, "Tri-led module with subtype 0x%x is detected\n",
					chip->subtype);
	return 0;
destroy:
	mutex_destroy(&chip->bus_lock);
	dev_set_drvdata(chip->dev, NULL);

	return rc;
}

static int qpnp_tri_led_remove(struct platform_device *pdev)
{
	int i;
	struct qpnp_tri_led_chip *chip = dev_get_drvdata(&pdev->dev);

	mutex_destroy(&chip->bus_lock);
	for (i = 0; i < chip->num_leds; i++) {
		sysfs_remove_files(&chip->leds[i].cdev.dev->kobj, breath_attrs);
		mutex_destroy(&chip->leds[i].lock);
	}
	dev_set_drvdata(chip->dev, NULL);
	return 0;
}

static const struct of_device_id qpnp_tri_led_of_match[] = {
	{ .compatible = "qcom,tri-led",},
	{ },
};

static struct platform_driver qpnp_tri_led_driver = {
	.driver		= {
		.name		= "qcom,tri-led",
		.of_match_table	= qpnp_tri_led_of_match,
	},
	.probe		= qpnp_tri_led_probe,
	.remove		= qpnp_tri_led_remove,
};
module_platform_driver(qpnp_tri_led_driver);

MODULE_DESCRIPTION("QTI TRI_LED driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("leds:qpnp-tri-led");
