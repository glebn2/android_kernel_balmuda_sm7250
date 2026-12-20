/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _LINUX_PWM_QTI_LPG_H
#define _LINUX_PWM_QTI_LPG_H

#include <linux/types.h>

struct pwm_device;

#define QPNP_LPG_LUT_MAX_VAL	511
#define QPNP_LPG_LUT_MAX_SLOTS	48

struct qpnp_lpg_lut_params {
	u8		lo_idx;
	u8		hi_idx;
	u16		step_ms;
	u8		pause_lo_count;
	u8		pause_hi_count;
	bool		ramp_dir_low_to_hi;
	bool		pattern_repeat;
	bool		toggle;
	u8		pwm_size;
	const u32	*pattern;
	u32		pattern_length;
};

#ifdef CONFIG_PWM_QTI_LPG
int qpnp_lpg_set_custom_lut(struct pwm_device *pwm,
			    const struct qpnp_lpg_lut_params *params);
#else
static inline int qpnp_lpg_set_custom_lut(struct pwm_device *pwm,
					  const struct qpnp_lpg_lut_params *params)
{
	return -ENOTSUPP;
}
#endif

#endif /* _LINUX_PWM_QTI_LPG_H */
