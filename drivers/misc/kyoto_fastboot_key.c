// SPDX-License-Identifier: GPL-2.0-only
/*
 * Reboot into the bootloader (fastboot) when volume-down is held during the
 * first seconds of the kernel boot, or when the bootloader started us in
 * FFBM mode.
 *
 * The BALMUDA Phone (A101BM, kyoto) bootloader cannot be modified and offers
 * no key path into fastboot, so recovery or the running OS were the only
 * ways in. The kernel provides its own key path that depends only on
 * boot.img, not on recovery or on the Android userspace.
 *
 * On this device volume-down is not the PMIC RESIN (that one is volume-up)
 * but a PMIC GPIO handled by gpio-keys. The GPIO is taken from the gpio-keys
 * node whose linux,code is KEY_VOLUMEDOWN and read directly, so a key that
 * was already held before gpio-keys probed is seen too (the input device
 * only reports edges). It is only read once gpio-keys owns it, so the pin is
 * known to be configured as an input. It is polled for a short window after
 * late init so the user only has to hold the key once the boot logo is up;
 * the poll runs from a workqueue and does not delay the boot.
 */

#define pr_fmt(fmt) "kyoto_fastboot_key: " fmt

#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/gpio/driver.h>
#include <linux/init.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/pstore_ram.h>
#include <linux/reboot.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/input/qpnp-power-on.h>
#include <asm/system_misc.h>

/* How long after late init volume-down is still watched (ms). 0 disables. */
static unsigned int window_ms = 8000;
module_param(window_ms, uint, 0444);
MODULE_PARM_DESC(window_ms, "Watch volume-down for this many ms after late init");

/* Poll interval and how many consecutive polls must see the key down. */
static unsigned int poll_ms = 100;
module_param(poll_ms, uint, 0444);
static unsigned int hold_polls = 3;
module_param(hold_polls, uint, 0444);

static struct delayed_work poll_work;
static unsigned long deadline;
static unsigned int pressed_polls;

static struct gpio_desc *voldown_desc;
static bool voldown_active_low;

/* True when the bootloader passed androidboot.mode=ffbm-xx */
static bool __init ffbm_in_cmdline(void)
{
	static const char key[] = "androidboot.mode=";
	const char *p = saved_command_line;

	if (!p)
		return false;

	while ((p = strstr(p, key)) != NULL) {
		bool at_token_start = (p == saved_command_line || p[-1] == ' ');

		p += sizeof(key) - 1;
		if (at_token_start)
			return strncmp(p, "ffbm", 4) == 0;
	}

	return false;
}

/* Find the volume-down GPIO in the gpio-keys device tree nodes. */
static int __init find_voldown_gpio(void)
{
	struct device_node *keys, *child;
	enum of_gpio_flags flags;
	u32 code;
	int gpio;

	for_each_compatible_node(keys, NULL, "gpio-keys") {
		if (!of_device_is_available(keys))
			continue;

		for_each_available_child_of_node(keys, child) {
			if (of_property_read_u32(child, "linux,code", &code) ||
			    code != KEY_VOLUMEDOWN)
				continue;

			gpio = of_get_named_gpio_flags(child, "gpios", 0,
						       &flags);
			of_node_put(child);
			of_node_put(keys);
			if (!gpio_is_valid(gpio))
				return gpio < 0 ? gpio : -EINVAL;

			voldown_desc = gpio_to_desc(gpio);
			if (!voldown_desc)
				return -EPROBE_DEFER;

			voldown_active_low = flags & OF_GPIO_ACTIVE_LOW;
			return 0;
		}
	}

	return -ENODEV;
}

/*
 * Returns 1 if volume-down is pressed, 0 if it is not, -EAGAIN while
 * gpio-keys has not claimed the GPIO yet, or the read error.
 */
static int voldown_is_pressed(void)
{
	struct gpio_chip *chip = gpiod_to_chip(voldown_desc);
	int val;

	if (!chip ||
	    !gpiochip_is_requested(chip, desc_to_gpio(voldown_desc) - chip->base))
		return -EAGAIN;

	val = gpiod_get_raw_value_cansleep(voldown_desc);
	if (val < 0)
		return val;

	return !!val ^ voldown_active_low;
}

/*
 * Only reboot when the restart reason can actually be recorded. A reboot
 * without a reason just boots normally, which with the key still held would
 * be a boot loop.
 */
static bool reboot_path_ready(void)
{
	return qpnp_pon_check_hard_reset_stored() && arm_pm_restart;
}

static void reboot_to_bootloader(const char *why)
{
	if (!reboot_path_ready()) {
		pr_err("%s, but reboot path not ready; booting normally\n", why);
		return;
	}

	/*
	 * This boot is usually an escape from a boot that just failed.
	 * Put that boot's pstore logs back so recovery can still read
	 * them, instead of this short boot's logs replacing them.
	 */
	ramoops_keep_old_logs();

	pr_emerg("%s, rebooting into bootloader\n", why);
	kernel_restart("bootloader");
}

static void fastboot_key_poll(struct work_struct *work)
{
	int voldown = voldown_is_pressed();

	if (voldown == -EAGAIN) {
		pressed_polls = 0;
	} else if (voldown < 0) {
		pr_err("cannot read volume-down state (%d); giving up\n",
		       voldown);
		return;
	} else if (voldown) {
		if (++pressed_polls >= hold_polls) {
			reboot_to_bootloader("volume-down held");
			return;
		}
	} else {
		pressed_polls = 0;
	}

	if (time_before(jiffies, deadline))
		schedule_delayed_work(&poll_work, msecs_to_jiffies(poll_ms));
	else if (voldown == -EAGAIN)
		pr_err("volume-down GPIO never claimed by gpio-keys\n");
}

static int __init kyoto_fastboot_key_init(void)
{
	int rc;

	if (ffbm_in_cmdline()) {
		reboot_to_bootloader("FFBM boot mode");
		return 0;
	}

	if (!window_ms)
		return 0;

	rc = find_voldown_gpio();
	if (rc) {
		pr_err("no volume-down GPIO found (%d)\n", rc);
		return 0;
	}

	if (!hold_polls)
		hold_polls = 1;

	INIT_DELAYED_WORK(&poll_work, fastboot_key_poll);
	deadline = jiffies + msecs_to_jiffies(window_ms);
	schedule_delayed_work(&poll_work, 0);

	return 0;
}
late_initcall_sync(kyoto_fastboot_key_init);
