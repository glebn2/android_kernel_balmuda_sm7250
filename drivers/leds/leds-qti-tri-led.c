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
#define TRILED_BREATH_ENTRIES		16
#define TRILED_LUT_MAX_ENTRIES		QPNP_LPG_LUT_MAX_SLOTS
#define TRILED_BREATH_STEP_MS		65
#define TRILED_BREATH_PAUSE_LO		6
#define TRILED_BREATH_PAUSE_HI		2
#define TRILED_STOCK_STEP_MS		41
#define TRILED_STOCK_ENTRIES		47

static const u8 triled_breath_curve[TRILED_BREATH_ENTRIES] = {
	0, 1, 3, 6, 11, 18, 27, 38, 50, 63, 75, 85, 92, 97, 99, 100,
};

/* Stock Kyocera/BALMUDA Phone notification fade (MIZUKI04 DT / pwm-qti-lpg fade1) */
static const u16 triled_stock_curve[TRILED_STOCK_ENTRIES] = {
	120, 120, 120, 120, 118, 116, 114, 112, 110, 108, 106, 104, 102, 100,
	 98,  96,  94,  92,  90,  88,  86,  84,  82,  80,  78,  75,  72,  69,
	 66,  63,  60,  57,  54,  50,  46,  42,  38,  34,  30,  26,  22,  18,
	 15,  12,   9,   5,   2,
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
	bool			lut_toggle;
	bool			lut_raw;
	u8			lut_pwm_size;
	u8			breath_lo_idx;
	u32			breath_level;
};

#define TRILED_LUT_FIRST_SLOT		1
#define TRILED_STOCK_SLIDE_SLOTS	48
#define TRILED_STOCK_MAX_SHIFT		18
#define TRILED_STOCK_MIN_WINDOW		30
#define TRILED_STOCK_PERIOD_MS		1927
#define TRILED_STOCK_MAX_SCALE		426

struct triled_stock_plan {
	u32	pat[TRILED_STOCK_SLIDE_SLOTS];
	u32	eff[TRILED_NUM_MAX];
	u8	lo[TRILED_NUM_MAX];
	u8	psz[TRILED_NUM_MAX];
	u8	shift[TRILED_NUM_MAX];
	u32	win_len;
	u16	step_ms;
	u8	tier;
};

struct qpnp_tri_led_chip {
	struct device		*dev;
	struct regmap		*regmap;
	struct qpnp_led_dev	*leds;
	struct nvmem_device	*pbs_nvmem;
	struct led_classdev	rgb_cdev;
	struct mutex		bus_lock;
	struct mutex		sync_lock;
	struct triled_stock_plan stock_plan;
	int			num_leds;
	u16			reg_base;
	u8			subtype;
	u8			bitmap;
	bool			rgb_sync_hold;
	bool			rgb_cdev_registered;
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
static int __tri_led_apply_en_ctl(struct qpnp_tri_led_chip *chip,
				  u8 mask, u8 val)
{
	int rc = 0, i;
	u8 pbs_val, prev_bitmap;

	if (chip->subtype == TRILED_SUBTYPE_LED2H0L12 && chip->pbs_nvmem) {
		/*
		 * Control BOB_CONFIG_EXT_CTRL2_FORCE_EN for HR_LED through
		 * PBS trigger. PBS trigger for enable happens if any one of
		 * LEDs are turned on. PBS trigger for disable happens only
		 * if all LEDs are turned off.
		 */
		prev_bitmap = chip->bitmap;
		for (i = 0; i < chip->num_leds; i++) {
			u8 id = chip->leds[i].id;
			u8 en_bit = 1 << (TRILED_EN_CTL_MAX_BIT - id);

			if (!(mask & en_bit))
				continue;
			if (val & en_bit)
				chip->bitmap |= (1 << id);
			else
				chip->bitmap &= ~(1 << id);
		}

		if ((prev_bitmap == 0) != (chip->bitmap == 0)) {
			pbs_val = chip->bitmap ? PBS_ENABLE : PBS_DISABLE;
			rc = nvmem_device_write(chip->pbs_nvmem, PBS_ARG,
				1, &pbs_val);
			if (rc < 0) {
				dev_err(chip->dev, "Couldn't set PBS_ARG, rc=%d\n",
					rc);
				return rc;
			}

			pbs_val = 1;
			rc = nvmem_device_write(chip->pbs_nvmem,
				PBS_TRIG_CLR, 1, &pbs_val);
			if (rc < 0) {
				dev_err(chip->dev, "Couldn't set PBS_TRIG_CLR, rc=%d\n",
					rc);
				return rc;
			}

			pbs_val = 1;
			rc = nvmem_device_write(chip->pbs_nvmem,
				PBS_TRIG_SET, 1, &pbs_val);
			if (rc < 0) {
				dev_err(chip->dev, "Couldn't set PBS_TRIG_SET, rc=%d\n",
					rc);
				return rc;
			}
		}
	}

	rc = qpnp_tri_led_masked_write(chip, TRILED_REG_EN_CTL, mask, val);
	if (rc < 0)
		dev_err(chip->dev, "Update addr 0x%x failed, rc=%d\n",
			TRILED_REG_EN_CTL, rc);

	return rc;
}

static int __tri_led_set(struct qpnp_led_dev *led)
{
	int rc = 0;
	u8 val = 0, mask = 0;

	rc = __tri_led_config_pwm(led, &led->pwm_setting);
	if (rc < 0) {
		dev_err(led->chip->dev, "Configure PWM for %s led failed, rc=%d\n",
					led->cdev.name, rc);
		return rc;
	}

	mask = 1 << (TRILED_EN_CTL_MAX_BIT - led->id);
	val = (led->pwm_setting.duty_ns == 0) ? 0 : mask;

	return __tri_led_apply_en_ctl(led->chip, mask, val);
}

static int qpnp_tri_led_prepare(struct qpnp_led_dev *led)
{
	u64 on_ms, off_ms, period_ns, duty_ns;
	enum led_brightness brightness = led->led_setting.brightness;
	int rc = 0;

	if (!led->led_setting.breath || brightness == LED_OFF)
		led->breath_level = 0;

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
			if (led->lut_raw) {
				pat[i] = min_t(u32, led->lut_duty_pcts[i], QPNP_LPG_LUT_MAX_VAL);
			} else {
				u32 pct = min_t(u32, led->lut_duty_pcts[i], 100);
				pat[i] = (pct * QPNP_LPG_LUT_MAX_VAL + 50) / 100;
			}
			if (pat[i] > 0)
				any_nonzero = true;
		}
		if (!any_nonzero) {
			duty_ns = 0;
		} else {
			step_ms = led->lut_ramp_step_ms ? led->lut_ramp_step_ms : 50;
			lp.lo_idx = led->lut_start_idx;
			if ((u32)lp.lo_idx + len > QPNP_LPG_LUT_MAX_SLOTS) {
				u32 slack = QPNP_LPG_LUT_MAX_SLOTS - len;
				lp.lo_idx = (slack > 1) ?
					(u8)(1 + ((led->id * 8) % (slack - 1))) :
					(slack ? TRILED_LUT_FIRST_SLOT : 0);
			}
			lp.hi_idx = lp.lo_idx + len - 1;
			lp.step_ms = (u16)min_t(u32, step_ms, 0xffff);
			lp.pause_lo_count = (u8)min_t(u32, led->lut_pause_lo_ms / step_ms, 255);
			lp.pause_hi_count = (u8)min_t(u32, led->lut_pause_hi_ms / step_ms, 255);
			lp.ramp_dir_low_to_hi = true;
			lp.pattern_repeat = true;
			lp.toggle = led->lut_toggle;
			lp.pwm_size = led->lut_pwm_size;
			lp.pattern = pat;
			lp.pattern_length = len;
			rc = qpnp_lpg_set_custom_lut(led->pwm_dev, &lp);
			if (rc < 0)
				return rc;
			duty_ns = period_ns;
		}
	} else if (led->led_setting.breath) {
		u32 pat[TRILED_BREATH_ENTRIES];
		struct qpnp_lpg_lut_params lp = {};
		u32 i, level = brightness;

		period_ns = led->pwm_setting.pre_period_ns ?
			led->pwm_setting.pre_period_ns : PWM_PERIOD_DEFAULT_NS;
		if (level == LED_OFF) {
			led->breath_level = 0;
			duty_ns = 0;
		} else {
			if (level > LED_FULL)
				level = LED_FULL;
			for (i = 0; i < TRILED_BREATH_ENTRIES; i++) {
				pat[i] = ((u32)triled_breath_curve[i] * level *
					  QPNP_LPG_LUT_MAX_VAL + (100 * LED_FULL / 2)) /
					 (100 * LED_FULL);
			}
			if (pat[TRILED_BREATH_ENTRIES - 1] == 0)
				pat[TRILED_BREATH_ENTRIES - 1] = 1;
			{
				struct qpnp_tri_led_chip *chip = led->chip;
				int k, chosen = -1;
				bool used[TRILED_NUM_MAX] = {};

				for (k = 0; k < chip->num_leds; k++) {
					struct qpnp_led_dev *o = &chip->leds[k];
					int slot;

					if (o == led || !o->breath_level)
						continue;
					if (o->breath_level == level) {
						chosen = o->breath_lo_idx;
						break;
					}
					if (o->breath_lo_idx >= TRILED_LUT_FIRST_SLOT) {
						slot = (o->breath_lo_idx - TRILED_LUT_FIRST_SLOT) /
							TRILED_BREATH_ENTRIES;
						if (slot >= 0 && slot < TRILED_NUM_MAX)
							used[slot] = true;
					}
				}
				if (chosen < 0) {
					for (k = 0; k < TRILED_NUM_MAX; k++) {
						if (!used[k]) {
							chosen = TRILED_LUT_FIRST_SLOT +
								 k * TRILED_BREATH_ENTRIES;
							break;
						}
					}
				}
				if (chosen < 0)
					chosen = TRILED_LUT_FIRST_SLOT +
						 led->id * TRILED_BREATH_ENTRIES;
				lp.lo_idx = (u8)chosen;
				led->breath_lo_idx = lp.lo_idx;
				led->breath_level = level;
			}
			lp.hi_idx = lp.lo_idx + TRILED_BREATH_ENTRIES - 1;
			lp.step_ms = TRILED_BREATH_STEP_MS;
			lp.pause_lo_count = TRILED_BREATH_PAUSE_LO;
			lp.pause_hi_count = TRILED_BREATH_PAUSE_HI;
			lp.ramp_dir_low_to_hi = true;
			lp.pattern_repeat = true;
			lp.toggle = true;
			lp.pwm_size = led->lut_pwm_size;
			lp.pattern = pat;
			lp.pattern_length = TRILED_BREATH_ENTRIES;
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
	return 0;
}

static void qpnp_tri_led_update_state(struct qpnp_led_dev *led)
{
	u64 duty_ns = led->pwm_setting.duty_ns;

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
}

static int qpnp_tri_led_set(struct qpnp_led_dev *led)
{
	int rc;

	rc = qpnp_tri_led_prepare(led);
	if (rc < 0)
		return rc;

	rc = __tri_led_set(led);
	if (rc < 0) {
		dev_err(led->chip->dev, "__tri_led_set %s failed, rc=%d\n",
				led->cdev.name, rc);
		return rc;
	}

	qpnp_tri_led_update_state(led);

	return 0;
}

int qpnp_tri_led_brightness_set(struct led_classdev *led_cdev,
		int brightness)
{
	struct qpnp_led_dev *led =
		container_of(led_cdev, struct qpnp_led_dev, cdev);
	struct qpnp_tri_led_chip *chip = led->chip;
	int rc = 0;

	dev_dbg(chip->dev, "[TRICOLOR]:%s brightness=%d\n", __func__, brightness);
	mutex_lock(&chip->sync_lock);
	mutex_lock(&led->lock);
	if (brightness > LED_FULL)
		brightness = LED_FULL;

	if (chip->rgb_sync_hold) {
		if (brightness == LED_OFF) {
			led->led_setting.brightness = LED_OFF;
			led->led_setting.on_ms = 0;
			led->led_setting.blink = false;
			led->led_setting.breath = false;
			led->lut_blink = false;
			led->cdev.brightness = LED_OFF;
			goto unlock;
		}
		chip->rgb_sync_hold = false;
	}

	if (brightness == led->led_setting.brightness &&
			!led->blinking && !led->breathing && !led->lut_blink)
		goto unlock;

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
		dev_err(chip->dev, "Set led failed for %s, rc=%d\n",
				led->label, rc);

unlock:
	mutex_unlock(&led->lock);
	mutex_unlock(&chip->sync_lock);

	return rc;
}

int qpnp_tri_led_set_brightness(struct led_classdev *led_cdev,
		enum led_brightness brightness)
{
	return qpnp_tri_led_brightness_set(led_cdev, (int)brightness);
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
	struct qpnp_tri_led_chip *chip = led->chip;
	int rc = 0;

	mutex_lock(&chip->sync_lock);
	mutex_lock(&led->lock);
	if (chip->rgb_sync_hold) {
		if (*on_ms == 0) {
			led->led_setting.blink = false;
			led->led_setting.breath = false;
			led->led_setting.brightness = LED_OFF;
			led->lut_blink = false;
			goto unlock;
		}
		chip->rgb_sync_hold = false;
	}

	if (led->blinking && *on_ms == led->led_setting.on_ms &&
			*off_ms == led->led_setting.off_ms) {
		dev_dbg(led_cdev->dev, "Ignore, on/off setting is not changed: on %lums, off %lums\n",
						*on_ms, *off_ms);
		goto unlock;
	}

	if (*on_ms == 0) {
		led->led_setting.blink = false;
		led->led_setting.breath = false;
		led->led_setting.brightness = LED_OFF;
		led->lut_blink = false;
	} else if (*off_ms == 0) {
		led->led_setting.blink = false;
		led->led_setting.breath = false;
		led->lut_blink = false;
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
		dev_err(chip->dev, "Set led failed for %s, rc=%d\n",
				led->label, rc);

unlock:
	mutex_unlock(&led->lock);
	mutex_unlock(&chip->sync_lock);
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

	mutex_lock(&led->chip->sync_lock);
	mutex_lock(&led->lock);
	if (led->chip->rgb_sync_hold) {
		if (!breath) {
			led->led_setting.breath = false;
			led->led_setting.brightness = LED_OFF;
			goto unlock;
		}
		led->chip->rgb_sync_hold = false;
	}

	if (!breath && !led->breathing && !led->blinking && !led->lut_blink &&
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
	mutex_unlock(&led->chip->sync_lock);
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
	led->lut_raw = false;
	led->lut_toggle = true;
	led->lut_pwm_size = 9;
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
	struct qpnp_tri_led_chip *chip = led->chip;
	bool en;
	int rc = kstrtobool(buf, &en);
	if (rc < 0)
		return rc;

	flush_work(&led_cdev->set_brightness_work);

	mutex_lock(&chip->sync_lock);
	mutex_lock(&led->lock);
	if (chip->rgb_sync_hold) {
		led->led_setting.blink = false;
		led->led_setting.breath = false;
		led->led_setting.brightness = LED_OFF;
		led->lut_blink = en;
		goto unlock;
	}

	if (!en && !led->lut_blink && !led->blinking && !led->breathing &&
	    led->led_setting.brightness == LED_OFF)
		goto unlock;

	led->led_setting.blink = false;
	led->led_setting.breath = false;
	led->lut_blink = en;
	if (!en)
		led->led_setting.brightness = LED_OFF;
	rc = qpnp_tri_led_set(led);
	if (rc < 0)
		dev_err(chip->dev, "Set lut_blink failed for %s, rc=%d\n",
			led->label, rc);
unlock:
	mutex_unlock(&led->lock);
	mutex_unlock(&chip->sync_lock);
	return (rc < 0) ? rc : count;
}

static void qpnp_tri_led_rgb_brightness_set(struct led_classdev *led_cdev,
					    enum led_brightness brightness)
{
	/* Virtual sync node (/sys/class/leds/rgb/rgb_blink) */
}

static ssize_t rgb_blink_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct qpnp_tri_led_chip *chip = container_of(dev_get_drvdata(dev),
						      struct qpnp_tri_led_chip,
						      rgb_cdev);
	bool active = false;
	int i;

	mutex_lock(&chip->sync_lock);
	if (!chip->rgb_sync_hold) {
		for (i = 0; i < chip->num_leds; i++) {
			mutex_lock(&chip->leds[i].lock);
			if (chip->leds[i].lut_blink && chip->leds[i].blinking)
				active = true;
			mutex_unlock(&chip->leds[i].lock);
		}
	}
	mutex_unlock(&chip->sync_lock);
	return scnprintf(buf, PAGE_SIZE, "%d\n", active ? 1 : 0);
}

static noinline void triled_solve_stock_rgb(struct triled_stock_plan *plan,
					    const u32 eff[TRILED_NUM_MAX],
					    int num_leds)
{
	u32 cur_pat[TRILED_STOCK_SLIDE_SLOTS];
	u32 u_vals[TRILED_NUM_MAX] = {};
	u8 ch_slice[TRILED_NUM_MAX] = {};
	int slice_rep[TRILED_NUM_MAX] = { -1, -1, -1 };
	u32 dmax = 0, min_eff = U32_MAX, tol_eq;
	int i, m, n_u = 0, ref_i = 0;
	u32 best_score = U32_MAX;

	memset(plan, 0, sizeof(*plan));
	if (num_leds > TRILED_NUM_MAX)
		num_leds = TRILED_NUM_MAX;

	for (i = 0; i < num_leds; i++) {
		plan->eff[i] = eff[i];
		plan->psz[i] = 9;
		if (eff[i] > 0 && eff[i] < min_eff)
			min_eff = eff[i];
		if (eff[i] > dmax) {
			dmax = eff[i];
			ref_i = i;
		}
	}
	if (dmax == 0)
		return;

	tol_eq = max_t(u32, 1U, dmax / 50U);
	for (i = 0; i < num_leds; i++) {
		int s, matched = -1;

		if (eff[i] == 0)
			continue;
		for (s = 0; s < n_u; s++) {
			u32 diff = (eff[i] > u_vals[s]) ?
				   (eff[i] - u_vals[s]) : (u_vals[s] - eff[i]);

			if (diff <= tol_eq) {
				matched = s;
				break;
			}
		}
		if (matched < 0) {
			matched = n_u;
			u_vals[n_u++] = eff[i];
		}
		ch_slice[i] = (u8)matched;
		if (slice_rep[matched] < 0 ||
		    eff[i] > eff[slice_rep[matched]])
			slice_rep[matched] = i;
	}

	/*
	 * Tier 1: single channel or equalized channels (e.g. Cyan, Magenta)
	 * share the exact 47-step stock curve in LUT[1..47].
	 */
	if (n_u <= 1) {
		u32 k;

		plan->tier = 1;
		plan->win_len = TRILED_STOCK_ENTRIES;
		plan->step_ms = TRILED_STOCK_STEP_MS;
		for (k = 0; k < TRILED_STOCK_ENTRIES; k++) {
			u32 v = ((u32)triled_stock_curve[k] * dmax + 60U) / 120U;

			if (k == 0 && v == 0)
				v = 1;
			plan->pat[k] = min_t(u32, v, QPNP_LPG_LUT_MAX_VAL);
		}
		for (i = 0; i < num_leds; i++) {
			if (eff[i] > 0) {
				plan->lo[i] = TRILED_LUT_FIRST_SLOT;
				plan->psz[i] = 9;
				plan->shift[i] = 0;
			}
		}
		return;
	}

	/*
	 * Tier 2A: low and default brightness (dmax <= 144, or medium
	 * brightness with a small weak channel min_eff <= 32).
	 * At low codes the weaker channel has only a handful of integer 9-bit
	 * levels; sliding a 1-LSB-stepping brighter channel across flat integer
	 * weak-channel plateaus creates an alternating chromaticity sawtooth.
	 * Instead, partition LUT[1..48] (strictly LO_INDEX >= 1, so zero phase
	 * drift) into 2x24 @ 80 ms or 3x16 @ 120 ms slices along the concave
	 * stock curve and lock brighter channels directly to the quantized
	 * weakest channel, eliminating tail hue oscillation completely.
	 */
	if (dmax <= 144U || (dmax <= 192U && min_eff <= 32U)) {
		u32 win_len = (n_u == 2) ? 24U : 16U;
		u32 w_seq[24];
		u32 k;
		int s;

		for (k = 0; k < win_len; k++) {
			u32 idx47 = (k * (TRILED_STOCK_ENTRIES - 1U) +
				     (win_len - 1U) / 2U) / (win_len - 1U);

			w_seq[k] = ((u32)triled_stock_curve[idx47] * min_eff +
				    60U) / 120U;
		}
		w_seq[0] = min_eff;
		for (k = 1; k < win_len; k++) {
			if (w_seq[k] > w_seq[k - 1])
				w_seq[k] = w_seq[k - 1];
		}
		if (win_len >= 2U && w_seq[win_len - 1] == 0U &&
		    w_seq[win_len - 2] >= 2U)
			w_seq[win_len - 1] = 1U;

		for (s = 0; s < n_u; s++) {
			u32 base_off = (u32)s * win_len;
			u32 ei = eff[slice_rep[s]];
			u32 diff = (ei > min_eff) ?
				   (ei - min_eff) : (min_eff - ei);

			if (diff <= tol_eq) {
				for (k = 0; k < win_len; k++)
					plan->pat[base_off + k] = min_t(u32,
						w_seq[k], QPNP_LPG_LUT_MAX_VAL);
			} else {
				u32 prev_w = 0, prev_v = 0;
				bool have_prev = false;

				for (k = 0; k < win_len; k++) {
					u32 w = w_seq[k];
					u32 v_i, bias;

					if (k == 0) {
						v_i = ei;
					} else if (w == 0U) {
						plan->pat[base_off + k] = 0U;
						continue;
					} else {
						bias = (w <= 4U) ?
						       ((min_eff * 65U) / 100U) :
						       (min_eff / 2U);
						v_i = (w * ei + bias) / min_eff;
						if (v_i < 1U)
							v_i = 1U;
						if (w <= 6U && have_prev) {
							while (w * prev_v > prev_w * v_i &&
							       v_i < plan->pat[base_off + k - 1])
								v_i++;
						}
					}
					if (k > 0 && v_i > plan->pat[base_off + k - 1])
						v_i = plan->pat[base_off + k - 1];
					v_i = clamp_t(u32, v_i, 1U,
						      QPNP_LPG_LUT_MAX_VAL);
					plan->pat[base_off + k] = v_i;
					prev_w = w;
					prev_v = v_i;
					have_prev = true;
				}
			}
		}

		plan->tier = 2;
		plan->win_len = win_len;
		plan->step_ms = (u16)DIV_ROUND_CLOSEST(TRILED_STOCK_PERIOD_MS,
						       win_len);
		for (i = 0; i < num_leds; i++) {
			if (eff[i] > 0) {
				plan->shift[i] = (u8)((u32)ch_slice[i] * win_len);
				plan->lo[i] = (u8)(TRILED_LUT_FIRST_SLOT +
						   plan->shift[i]);
				plan->psz[i] = 9;
			}
		}
		return;
	}

	/*
	 * Tier 2B: high-brightness mixed RGB ratios (dmax > 144).
	 * Synthesize one monotonic exponential decay curve in LUT[1..48] with
	 * overlapping windows [1 + d_i .. L + d_i], then rewrite private weak-
	 * channel tail slots directly from the brightest channel using floor-
	 * biased low-code rounding so the tail never flashes green.
	 */
	for (m = 0; m < 8; m++) {
		u32 req_lut[TRILED_NUM_MAX] = {};
		u8 cand_psz[TRILED_NUM_MAX] = { 9, 9, 9 };
		u32 cmax = 0;
		u32 alpha_q10;

		for (i = 0; i < num_leds; i++) {
			if (eff[i] == 0)
				continue;
			if ((m >> i) & 1) {
				u32 v6 = (eff[i] + 4U) >> 3;

				v6 = clamp_t(u32, v6, 1U, 63U);
				cand_psz[i] = 6;
				req_lut[i] = v6;
			} else {
				cand_psz[i] = 9;
				req_lut[i] = eff[i];
			}
			if (req_lut[i] > cmax)
				cmax = req_lut[i];
		}
		if (cmax == 0)
			continue;

		for (alpha_q10 = 870; alpha_q10 <= 984; alpha_q10 += 2) {
			u64 acc = 1ULL << 30;
			u8 cand_d[TRILED_NUM_MAX] = {};
			int weak_ord[TRILED_NUM_MAX];
			int n_weak = 0, w_idx;
			u32 max_d = 0, d_top = TRILED_STOCK_SLIDE_SLOTS;
			u32 max_rel_err_pm = 0;
			u32 k, win_len, tail_val, tail_pct10;
			u32 tail_pen = 0, q6_pen = 0, chroma_pen = 0;
			u32 len_pen, score;
			u32 e_ref = eff[ref_i];
			u8 d_ref, s_ref;
			bool possible = true;

			for (k = 0; k < TRILED_STOCK_SLIDE_SLOTS; k++) {
				u32 v = (u32)(((u64)cmax * acc + (1ULL << 29)) >> 30);

				if (k == 0 && v == 0)
					v = 1U;
				else if (v > QPNP_LPG_LUT_MAX_VAL)
					v = QPNP_LPG_LUT_MAX_VAL;
				cur_pat[k] = v;
				acc = (acc * alpha_q10 + 512ULL) >> 10;
			}

			for (i = 0; i < num_leds; i++) {
				u32 di, best_err = U32_MAX;
				int best_di = -1;

				if (eff[i] == 0)
					continue;
				for (di = 0; di <= TRILED_STOCK_MAX_SHIFT; di++) {
					u32 val = cur_pat[di];
					u32 actual_eff, diff, err;

					if (val == 0U || (cand_psz[i] == 6 && val > 63U))
						continue;
					actual_eff = (cand_psz[i] == 6) ? (val << 3) : val;
					diff = (actual_eff > eff[i]) ?
					       (actual_eff - eff[i]) : (eff[i] - actual_eff);
					err = (diff * 10000U) / eff[i];
					if (err < best_err) {
						best_err = err;
						best_di = (int)di;
					}
				}
				if (best_di < 0) {
					possible = false;
					break;
				}
				cand_d[i] = (u8)best_di;
				if ((u32)best_di > max_d)
					max_d = (u32)best_di;
				if ((u32)best_di < d_top)
					d_top = (u32)best_di;
				if (best_err > max_rel_err_pm)
					max_rel_err_pm = best_err;
			}
			if (!possible || max_d >= TRILED_STOCK_SLIDE_SLOTS)
				continue;

			win_len = min_t(u32, TRILED_STOCK_ENTRIES,
					TRILED_STOCK_SLIDE_SLOTS - max_d);
			if (win_len < TRILED_STOCK_MIN_WINDOW)
				continue;

			d_ref = cand_d[ref_i];
			s_ref = (cand_psz[ref_i] == 6) ? 3 : 0;

			for (i = 0; i < num_leds; i++) {
				if (eff[i] > 0 && cand_d[i] > d_ref)
					weak_ord[n_weak++] = i;
			}
			if (n_weak == 2 &&
			    cand_d[weak_ord[0]] > cand_d[weak_ord[1]])
				swap(weak_ord[0], weak_ord[1]);

			for (w_idx = 0; w_idx < n_weak; w_idx++) {
				int w_ch = weak_ord[w_idx];
				u32 dw = cand_d[w_ch];
				u32 ew = eff[w_ch];
				u8 sw = (cand_psz[w_ch] == 6) ? 3 : 0;
				u32 idx;

				for (k = 0; k < win_len; k++) {
					u32 g_slot = dw + k;
					bool priv = true;
					int o;
					u32 rv, g_num, g_eff, gv;

					for (o = 0; o < num_leds; o++) {
						if (eff[o] > 0 &&
						    cand_d[o] < dw &&
						    g_slot >= cand_d[o] &&
						    g_slot < cand_d[o] + win_len) {
							priv = false;
							break;
						}
					}
					if (!priv)
						continue;
					rv = cur_pat[d_ref + k] << s_ref;
					g_num = rv * ew;
					if (g_num < 5U * e_ref)
						g_eff = (g_num + (e_ref * 15U) / 100U) /
							e_ref;
					else
						g_eff = (g_num + e_ref / 2U) / e_ref;
					gv = g_eff >> sw;
					if (cand_psz[w_ch] == 6 && gv > 63U)
						gv = 63U;
					cur_pat[g_slot] = gv;
				}
				for (idx = dw + 1; idx < dw + win_len; idx++) {
					if (cur_pat[idx] > cur_pat[idx - 1])
						cur_pat[idx] = cur_pat[idx - 1];
				}
			}

			tail_val = cur_pat[d_top + win_len - 1];
			tail_pct10 = (tail_val * 1000U) / max_t(u32, 1U, cur_pat[d_top]);
			if (tail_pct10 > 55U)
				tail_pen += (tail_pct10 - 55U) * 28U;
			else if (tail_pct10 > 35U)
				tail_pen += (tail_pct10 - 35U) * 6U;
			else if (tail_pct10 < 10U)
				tail_pen += (10U - tail_pct10) * 40U;

			for (k = 0; k < win_len; k++) {
				if (cur_pat[d_ref + k] == 0U)
					tail_pen += 200U;
			}

			for (i = 0; i < num_leds; i++) {
				if (eff[i] > 0 && cand_psz[i] == 6) {
					q6_pen += 120U;
					if (cur_pat[cand_d[i]] < 24U)
						q6_pen += (24U - cur_pat[cand_d[i]]) * 30U;
				}
			}

			for (i = 0; i < num_leds; i++) {
				u32 ei = eff[i];
				u8 di = cand_d[i];
				u8 si = (cand_psz[i] == 6) ? 3 : 0;
				u32 prev_ratio = 0;
				bool have_prev_r = false;

				if (ei == 0 || i == ref_i)
					continue;
				for (k = 0; k < win_len; k++) {
					u32 rv = cur_pat[d_ref + k] << s_ref;
					u32 iv = cur_pat[di + k] << si;
					u32 denom, ratio_pct;

					if (rv == 0U && iv == 0U)
						continue;
					if (iv == 0U && rv > 0U) {
						chroma_pen += 90U + rv * 15U;
						prev_ratio = 0;
						have_prev_r = true;
						continue;
					}
					denom = max_t(u32, 1U, rv * ei);
					ratio_pct = min_t(u32, 300U,
							  (iv * e_ref * 100U) / denom);
					if (ratio_pct > 105U)
						chroma_pen += (ratio_pct - 105U) * 18U;
					else if (ratio_pct < 80U)
						chroma_pen += (80U - ratio_pct) * 6U;
					if (have_prev_r &&
					    ratio_pct > prev_ratio + 8U)
						chroma_pen += (ratio_pct - prev_ratio) * 18U;
					prev_ratio = ratio_pct;
					have_prev_r = true;
				}
			}

			len_pen = (TRILED_STOCK_ENTRIES - win_len) * 12U;
			score = max_rel_err_pm * 3U + tail_pen + q6_pen +
				len_pen + chroma_pen;
			if (score < best_score) {
				best_score = score;
				plan->tier = 2;
				plan->win_len = win_len;
				plan->step_ms = (u16)DIV_ROUND_CLOSEST(
					TRILED_STOCK_PERIOD_MS, win_len);
				memcpy(plan->pat, cur_pat,
				       TRILED_STOCK_SLIDE_SLOTS * sizeof(u32));
				for (i = 0; i < num_leds; i++) {
					if (eff[i] > 0) {
						plan->lo[i] = (u8)(TRILED_LUT_FIRST_SLOT +
								   cand_d[i]);
						plan->psz[i] = cand_psz[i];
						plan->shift[i] = cand_d[i];
					} else {
						plan->lo[i] = 0;
						plan->psz[i] = 9;
						plan->shift[i] = 0;
					}
				}
			}
		}
	}
}

static noinline bool triled_try_apply_stock_rgb(struct qpnp_tri_led_chip *chip,
						u8 *en_mask_out, int *rc_out)
{
	u32 eff[TRILED_NUM_MAX] = {};
	int i, n_active = 0;
	bool is_stock = true;
	struct triled_stock_plan *plan = &chip->stock_plan;

	for (i = 0; i < chip->num_leds; i++) {
		struct qpnp_led_dev *led = &chip->leds[i];
		u32 j, peak = 0;

		mutex_lock(&led->lock);
		if (led->lut_blink && led->lut_duty_len > 0 &&
		    led->lut_duty_len <= TRILED_LUT_MAX_ENTRIES) {
			for (j = 0; j < led->lut_duty_len; j++) {
				u32 v = led->lut_raw ?
					min_t(u32, led->lut_duty_pcts[j],
					      QPNP_LPG_LUT_MAX_VAL) :
					min_t(u32, led->lut_duty_pcts[j], 100U);
				if (v > peak)
					peak = v;
			}
			if (peak > 0) {
				n_active++;
				if (!led->lut_raw || led->lut_toggle ||
				    led->lut_duty_len != TRILED_STOCK_ENTRIES ||
				    led->lut_pause_lo_ms != 0 ||
				    led->lut_pause_hi_ms != 0 ||
				    led->lut_ramp_step_ms != TRILED_STOCK_STEP_MS) {
					is_stock = false;
				} else if (led->lut_pwm_size == 6) {
					eff[i] = min_t(u32,
						min_t(u32, peak, 63U) * 8U,
						QPNP_LPG_LUT_MAX_VAL);
				} else {
					eff[i] = peak;
				}
			}
		}
		mutex_unlock(&led->lock);
	}

	if (n_active == 0 || !is_stock)
		return false;

	triled_solve_stock_rgb(plan, eff, chip->num_leds);
	if (plan->tier == 0 || plan->win_len == 0)
		return false;

	for (i = 0; i < chip->num_leds; i++) {
		struct qpnp_led_dev *led = &chip->leds[i];
		int lrc;

		mutex_lock(&led->lock);
		if (led->lut_blink && plan->eff[i] > 0) {
			struct qpnp_lpg_lut_params lp = {};
			u64 period_ns = led->pwm_setting.pre_period_ns ?
				led->pwm_setting.pre_period_ns :
				PWM_PERIOD_DEFAULT_NS;

			lp.lo_idx = plan->lo[i];
			lp.hi_idx = (u8)(plan->lo[i] + plan->win_len - 1);
			lp.step_ms = plan->step_ms;
			lp.pause_lo_count = 0;
			lp.pause_hi_count = 0;
			lp.ramp_dir_low_to_hi = true;
			lp.pattern_repeat = true;
			lp.toggle = false;
			lp.pwm_size = plan->psz[i];
			lp.pattern = &plan->pat[plan->shift[i]];
			lp.pattern_length = plan->win_len;

			lrc = qpnp_lpg_set_custom_lut(led->pwm_dev, &lp);
			if (lrc < 0) {
				*rc_out = lrc;
				mutex_unlock(&led->lock);
				continue;
			}
			led->pwm_setting.period_ns = period_ns;
			led->pwm_setting.duty_ns = period_ns;
			lrc = __tri_led_config_pwm(led, &led->pwm_setting);
			if (lrc < 0) {
				*rc_out = lrc;
				mutex_unlock(&led->lock);
				continue;
			}
			*en_mask_out |= 1 << (TRILED_EN_CTL_MAX_BIT - led->id);
			qpnp_tri_led_update_state(led);
		} else {
			led->pwm_setting.period_ns =
				led->pwm_setting.pre_period_ns ?
				led->pwm_setting.pre_period_ns :
				PWM_PERIOD_DEFAULT_NS;
			led->pwm_setting.duty_ns = 0;
			__tri_led_config_pwm(led, &led->pwm_setting);
			qpnp_tri_led_update_state(led);
		}
		mutex_unlock(&led->lock);
	}

	return true;
}

static ssize_t rgb_blink_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct qpnp_tri_led_chip *chip = container_of(dev_get_drvdata(dev),
						      struct qpnp_tri_led_chip,
						      rgb_cdev);
	bool en;
	int i, rc = kstrtobool(buf, &en);
	u8 en_mask = 0;

	if (rc < 0)
		return rc;

	for (i = 0; i < chip->num_leds; i++)
		flush_work(&chip->leds[i].cdev.set_brightness_work);

	mutex_lock(&chip->sync_lock);
	if (!en) {
		chip->rgb_sync_hold = true;
		/* Turn off all physical current sinks atomically before reconfig */
		rc = __tri_led_apply_en_ctl(chip, TRILED_EN_CTL_MASK, 0);
		for (i = 0; i < chip->num_leds; i++) {
			struct qpnp_led_dev *led = &chip->leds[i];

			mutex_lock(&led->lock);
			led->led_setting.blink = false;
			led->led_setting.breath = false;
			led->led_setting.brightness = LED_OFF;
			led->lut_blink = false;
			led->blinking = false;
			led->breathing = false;
			led->breath_level = 0;
			led->cdev.brightness = LED_OFF;
			led->pwm_setting.period_ns = led->pwm_setting.pre_period_ns ?
				led->pwm_setting.pre_period_ns : PWM_PERIOD_DEFAULT_NS;
			led->pwm_setting.duty_ns = 0;
			__tri_led_config_pwm(led, &led->pwm_setting);
			kc_qti_led_info_get(led->id, &led->cdev);
			mutex_unlock(&led->lock);
		}
		goto unlock;
	}

	chip->rgb_sync_hold = false;
	if (triled_try_apply_stock_rgb(chip, &en_mask, &rc))
		goto apply_sinks;

	/*
	 * Pass 0: inspect active LUT channels under sync_lock.
	 * PM8150L LPG ramp generators start from LUT index 0 and step up to
	 * lo_idx before entering [lo_idx..hi_idx], causing a permanent phase
	 * skew of (lo_idx_b - lo_idx_a) * step_ms when channels use different
	 * lo_idx slices.
	 *  - Equal curves (e.g. #FF00FF, #00FFFF, #FFFF00, #FFFFFF) share a
	 *    single slice at lo_idx=0 -> full smooth fade with 0 ms skew.
	 *  - Unequal curves (e.g. #FF8000) need distinct LUT slices; compact
	 *    them to 2-entry [0, peak] slices with the smallest step_ms that
	 *    fits pause_lo/pause_hi in u8, reducing skew ~50x (400ms -> ~8ms)
	 *    while preserving on/off timing and full PMIC hardware offload.
	 */
	{
		u32 seen_pat[TRILED_NUM_MAX][TRILED_LUT_MAX_ENTRIES];
		u32 seen_len[TRILED_NUM_MAX];
		u32 seen_peak[TRILED_NUM_MAX];
		bool seen_raw[TRILED_NUM_MAX];
		bool seen_toggle[TRILED_NUM_MAX];
		u8 seen_lo[TRILED_NUM_MAX];
		int num_seen = 0;
		u32 max_pause = 0;
		bool compact;
		u32 compact_step = 1;
		u8 next_lo = TRILED_LUT_FIRST_SLOT;

		for (i = 0; i < chip->num_leds; i++) {
			struct qpnp_led_dev *led = &chip->leds[i];
			u32 len, j, peak = 0;
			int s, matched = -1;

			mutex_lock(&led->lock);
			if (led->lut_blink && led->lut_duty_len > 0 &&
			    led->lut_duty_len <= TRILED_LUT_MAX_ENTRIES) {
				len = led->lut_duty_len;
				for (j = 0; j < len; j++) {
					u32 v = led->lut_raw ?
						min_t(u32, led->lut_duty_pcts[j], QPNP_LPG_LUT_MAX_VAL) :
						min_t(u32, led->lut_duty_pcts[j], 100);
					if (v > peak)
						peak = v;
				}
				if (peak > 0) {
					u32 peak_pct = led->lut_raw ?
						((peak * 100 + QPNP_LPG_LUT_MAX_VAL / 2) / QPNP_LPG_LUT_MAX_VAL) :
						peak;
					u32 orig_step = led->lut_ramp_step_ms ?
							led->lut_ramp_step_ms : 50;
					u32 passes = led->lut_toggle ? 2 : 1;
					u32 orig_on = led->lut_pause_hi_ms +
						      orig_step * len * passes;
					u32 orig_off = led->lut_pause_lo_ms;

					max_pause = max3(max_pause, orig_on, orig_off);
					for (s = 0; s < num_seen; s++) {
						if (seen_len[s] == len &&
						    seen_raw[s] == led->lut_raw &&
						    seen_toggle[s] == led->lut_toggle &&
						    !memcmp(seen_pat[s],
							    led->lut_duty_pcts,
							    len * sizeof(u32))) {
							matched = s;
							break;
						}
					}
					if (matched < 0 && num_seen < TRILED_NUM_MAX) {
						memcpy(seen_pat[num_seen],
						       led->lut_duty_pcts,
						       len * sizeof(u32));
						seen_len[num_seen] = len;
						seen_peak[num_seen] = peak_pct;
						seen_raw[num_seen] = led->lut_raw;
						seen_toggle[num_seen] = led->lut_toggle;
						num_seen++;
					}
				}
			}
			mutex_unlock(&led->lock);
		}

		compact = (num_seen > 1);
		if (compact) {
			compact_step = max_t(u32, 1, DIV_ROUND_UP(max_pause, 255));
			num_seen = 0;
		}

		/*
		 * Pass 1: configure deduplicated LUT slices and enable LPG
		 * ramp generators while physical current sinks stay off.
		 */
		for (i = 0; i < chip->num_leds; i++) {
			struct qpnp_led_dev *led = &chip->leds[i];
			int lrc, s;

			mutex_lock(&led->lock);
			if (led->lut_blink) {
				u32 len = led->lut_duty_len;
				u8 saved_start = led->lut_start_idx;
				u32 saved_len = led->lut_duty_len;
				u32 saved_step = led->lut_ramp_step_ms;
				u32 saved_phi = led->lut_pause_hi_ms;
				u32 saved_d0 = led->lut_duty_pcts[0];
				u32 saved_d1 = led->lut_duty_pcts[1];
				bool saved_toggle = led->lut_toggle;
				bool saved_raw = led->lut_raw;

				if (len > 0 && len <= TRILED_LUT_MAX_ENTRIES) {
					if (!compact) {
						led->lut_start_idx =
							(len < QPNP_LPG_LUT_MAX_SLOTS) ?
							TRILED_LUT_FIRST_SLOT : 0;
					} else {
						u32 j, peak = 0;
						int matched = -1;

						for (j = 0; j < len; j++) {
							u32 v = saved_raw ?
								min_t(u32, led->lut_duty_pcts[j], QPNP_LPG_LUT_MAX_VAL) :
								min_t(u32, led->lut_duty_pcts[j], 100);
							if (v > peak)
								peak = v;
						}
						if (peak > 0) {
							u32 peak_pct = saved_raw ?
								((peak * 100 + QPNP_LPG_LUT_MAX_VAL / 2) / QPNP_LPG_LUT_MAX_VAL) :
								peak;
							u32 orig_step = saved_step ? saved_step : 50;
							u32 passes = saved_toggle ? 2 : 1;
							u32 orig_on = saved_phi + orig_step * len * passes;

							for (s = 0; s < num_seen; s++) {
								if (seen_peak[s] == peak_pct) {
									matched = s;
									break;
								}
							}
							if (matched >= 0) {
								led->lut_start_idx = seen_lo[matched];
							} else if ((u32)next_lo + 2 <= QPNP_LPG_LUT_MAX_SLOTS &&
								   num_seen < TRILED_NUM_MAX) {
								led->lut_start_idx = next_lo;
								seen_peak[num_seen] = peak_pct;
								seen_lo[num_seen] = next_lo;
								num_seen++;
								next_lo += 2;
							}
							led->lut_duty_len = 2;
							led->lut_duty_pcts[0] = 0;
							led->lut_duty_pcts[1] = peak_pct;
							led->lut_raw = false;
							led->lut_toggle = true;
							led->lut_ramp_step_ms = compact_step;
							led->lut_pause_hi_ms =
								(orig_on > compact_step * 4) ?
								(orig_on - compact_step * 4) : 0;
						}
					}
				}

				lrc = qpnp_tri_led_prepare(led);
				led->lut_start_idx = saved_start;
				led->lut_duty_len = saved_len;
				led->lut_ramp_step_ms = saved_step;
				led->lut_pause_hi_ms = saved_phi;
				led->lut_duty_pcts[0] = saved_d0;
				led->lut_duty_pcts[1] = saved_d1;
				led->lut_toggle = saved_toggle;
				led->lut_raw = saved_raw;
				if (lrc < 0) {
					rc = lrc;
					mutex_unlock(&led->lock);
					continue;
				}
				lrc = __tri_led_config_pwm(led, &led->pwm_setting);
				if (lrc < 0) {
					rc = lrc;
					mutex_unlock(&led->lock);
					continue;
				}
				if (led->pwm_setting.duty_ns != 0)
					en_mask |= 1 << (TRILED_EN_CTL_MAX_BIT - led->id);
				qpnp_tri_led_update_state(led);
			} else {
				led->pwm_setting.period_ns = led->pwm_setting.pre_period_ns ?
					led->pwm_setting.pre_period_ns : PWM_PERIOD_DEFAULT_NS;
				led->pwm_setting.duty_ns = 0;
				__tri_led_config_pwm(led, &led->pwm_setting);
				qpnp_tri_led_update_state(led);
			}
			mutex_unlock(&led->lock);
		}
	}

apply_sinks:
	/* Pass 2: enable all active LED sinks in a single SPMI write */
	{
		int erc = __tri_led_apply_en_ctl(chip, TRILED_EN_CTL_MASK, en_mask);
		if (erc < 0)
			rc = erc;
	}

unlock:
	mutex_unlock(&chip->sync_lock);
	return (rc < 0) ? rc : count;
}

static ssize_t ramp_toggle_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	return scnprintf(buf, PAGE_SIZE, "%d\n", led->lut_toggle ? 1 : 0);
}

static ssize_t ramp_toggle_store(struct device *dev,
				 struct device_attribute *attr,
				 const char *buf, size_t count)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	bool val;
	int rc = kstrtobool(buf, &val);
	if (rc < 0)
		return rc;
	mutex_lock(&led->lock);
	led->lut_toggle = val;
	mutex_unlock(&led->lock);
	return count;
}

static ssize_t stock_pattern_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	u32 i, scale;
	int rc = kstrtou32(buf, 10, &scale);
	if (rc < 0)
		return rc;
	if (scale > TRILED_STOCK_MAX_SCALE)
		return -EINVAL;
	mutex_lock(&led->lock);
	for (i = 0; i < TRILED_STOCK_ENTRIES; i++)
		led->lut_duty_pcts[i] = min_t(u32,
			(triled_stock_curve[i] * scale + 50) / 100,
			QPNP_LPG_LUT_MAX_VAL);
	led->lut_duty_len = TRILED_STOCK_ENTRIES;
	led->lut_start_idx = TRILED_LUT_FIRST_SLOT;
	led->lut_ramp_step_ms = TRILED_STOCK_STEP_MS;
	led->lut_pause_lo_ms = 0;
	led->lut_pause_hi_ms = 0;
	led->lut_toggle = false;
	led->lut_raw = true;
	led->lut_pwm_size = 9;
	mutex_unlock(&led->lock);
	return count;
}

static DEVICE_ATTR_RW(rgb_blink);
static DEVICE_ATTR_RW(breath);
static DEVICE_ATTR_RW(blink);
static DEVICE_ATTR_RW(start_idx);
static DEVICE_ATTR_RW(duty_pcts);
static DEVICE_ATTR_RW(pause_lo);
static DEVICE_ATTR_RW(pause_hi);
static DEVICE_ATTR_RW(ramp_step_ms);
static ssize_t lut_pwm_size_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	return scnprintf(buf, PAGE_SIZE, "%u\n", led->lut_pwm_size);
}

static ssize_t lut_pwm_size_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct qpnp_led_dev *led = container_of(dev_get_drvdata(dev),
						struct qpnp_led_dev, cdev);
	u32 val;
	int rc = kstrtou32(buf, 10, &val);
	if (rc < 0)
		return rc;
	if (val != 6 && val != 9)
		return -EINVAL;
	mutex_lock(&led->lock);
	led->lut_pwm_size = (u8)val;
	mutex_unlock(&led->lock);
	return count;
}

static DEVICE_ATTR_RW(ramp_toggle);
static DEVICE_ATTR_WO(stock_pattern);
static DEVICE_ATTR_RW(lut_pwm_size);
static const struct attribute *breath_attrs[] = {
	&dev_attr_breath.attr,
	&dev_attr_blink.attr,
	&dev_attr_start_idx.attr,
	&dev_attr_duty_pcts.attr,
	&dev_attr_pause_lo.attr,
	&dev_attr_pause_hi.attr,
	&dev_attr_ramp_step_ms.attr,
	&dev_attr_ramp_toggle.attr,
	&dev_attr_stock_pattern.attr,
	&dev_attr_lut_pwm_size.attr,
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
		led->lut_toggle = true;
		led->lut_raw = false;
		led->lut_pwm_size = 9;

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

	if (chip->num_leds > 1) {
		bool any_modulated = false;

		for (j = 0; j < chip->num_leds; j++) {
			if (pwm_get_output_type_supported(chip->leds[j].pwm_dev)
					& PWM_OUTPUT_MODULATED) {
				any_modulated = true;
				break;
			}
		}
		if (any_modulated) {
			chip->rgb_cdev.name = "rgb";
			chip->rgb_cdev.max_brightness = LED_FULL;
			chip->rgb_cdev.brightness_set =
				qpnp_tri_led_rgb_brightness_set;
			rc = devm_led_classdev_register(chip->dev,
							&chip->rgb_cdev);
			if (rc < 0) {
				dev_err(chip->dev, "Register rgb sync led failed, rc=%d\n",
					rc);
				i = chip->num_leds - 1;
				goto err_out;
			}
			rc = sysfs_create_file(&chip->rgb_cdev.dev->kobj,
					       &dev_attr_rgb_blink.attr);
			if (rc < 0) {
				dev_err(chip->dev, "Create rgb_blink file failed, rc=%d\n",
					rc);
				i = chip->num_leds - 1;
				goto err_out;
			}
			chip->rgb_cdev_registered = true;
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
	mutex_init(&chip->sync_lock);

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
	mutex_destroy(&chip->sync_lock);
	mutex_destroy(&chip->bus_lock);
	dev_set_drvdata(chip->dev, NULL);

	return rc;
}

static int qpnp_tri_led_remove(struct platform_device *pdev)
{
	int i;
	struct qpnp_tri_led_chip *chip = dev_get_drvdata(&pdev->dev);

	if (chip->rgb_cdev_registered)
		sysfs_remove_file(&chip->rgb_cdev.dev->kobj,
				  &dev_attr_rgb_blink.attr);
	for (i = 0; i < chip->num_leds; i++) {
		sysfs_remove_files(&chip->leds[i].cdev.dev->kobj, breath_attrs);
		mutex_destroy(&chip->leds[i].lock);
	}
	mutex_destroy(&chip->sync_lock);
	mutex_destroy(&chip->bus_lock);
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
