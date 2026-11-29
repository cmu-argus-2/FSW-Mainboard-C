/* SPDX-License-Identifier: Apache-2.0 */
#include "argus/tasks/coil_hardware.h"

#include <errno.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "argus/drivers/drv8235.h"

LOG_MODULE_REGISTER(coil_hardware);

static const struct device *const coils[COIL_HW_COUNT] = {
	DEVICE_DT_GET_OR_NULL(DT_NODELABEL(torque_xp)),
	DEVICE_DT_GET_OR_NULL(DT_NODELABEL(torque_xm)),
	DEVICE_DT_GET_OR_NULL(DT_NODELABEL(torque_yp)),
	DEVICE_DT_GET_OR_NULL(DT_NODELABEL(torque_ym)),
	DEVICE_DT_GET_OR_NULL(DT_NODELABEL(torque_zp)),
	DEVICE_DT_GET_OR_NULL(DT_NODELABEL(torque_zm)),
};
static const char *const names[COIL_HW_COUNT] = {"XP", "XM", "YP", "YM", "ZP", "ZM"};
static const struct device *const supply = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(coil_power));

/* Serializes power changes; EPS and ADCS run on different threads. */
static K_MUTEX_DEFINE(lock);
static bool ready[COIL_HW_COUNT];

int coil_hw_power_on(void)
{
	if (!device_is_ready(supply)) {
		return -ENODEV;
	}
	k_mutex_lock(&lock, K_FOREVER);
	/* Enable only from off, so the reference count stays at one and
	 * coil_hw_power_off really cuts the rail. The regulator waits for the rail
	 * to settle before returning.
	 */
	int ret = regulator_is_enabled(supply) ? 0 : regulator_enable(supply);

	if (ret != 0) {
		LOG_WRN("COIL_EN enable failed (%d)", ret);
	}
	for (int i = 0; ret == 0 && i < COIL_HW_COUNT; ++i) {
		if (ready[i] || !device_is_ready(coils[i])) {
			continue;
		}
		int init = drv8235_init(coils[i]);

		ready[i] = init == 0;
		if (init != 0) {
			LOG_WRN("DRV8235 %s initialization failed (%d)", names[i], init);
		}
	}
	k_mutex_unlock(&lock);
	return ret;
}

int coil_hw_power_off(void)
{
	if (!device_is_ready(supply)) {
		return 0;
	}
	k_mutex_lock(&lock, K_FOREVER);
	int ret = regulator_disable(supply);

	if (ret == 0 && regulator_is_enabled(supply)) {
		ret = -EBUSY; /* another reference still holds the rail on */
	}
	if (ret == 0) {
		for (int i = 0; i < COIL_HW_COUNT; ++i) {
			ready[i] = false;
		}
	} else {
		/* Still powered, so the drivers keep their configuration. */
		LOG_WRN("COIL_EN disable failed (%d)", ret);
	}
	k_mutex_unlock(&lock);
	return ret;
}

bool coil_hw_ready(unsigned int coil)
{
	return coil < COIL_HW_COUNT && ready[coil];
}

int coil_hw_set_throttle(unsigned int coil, float throttle)
{
	const struct device *dev = coil_hw_device(coil);

	if (dev == NULL) {
		return -ENODEV;
	}
	int ret = drv8235_set_throttle(dev, throttle);

	if (ret != -EAGAIN) {
		return ret;
	}
	k_mutex_lock(&lock, K_FOREVER);
	/* With COIL_EN off, -EAGAIN just means unpowered; power-on initializes. */
	if (device_is_ready(supply) && regulator_is_enabled(supply)) {
		int init = drv8235_init(dev);

		ready[coil] = init == 0;
		if (init == 0) {
			LOG_INF("DRV8235 %s reset; re-initialized", names[coil]);
			ret = drv8235_set_throttle(dev, throttle);
		} else {
			LOG_WRN("DRV8235 %s reset; re-initialization failed (%d)", names[coil], init);
			ret = init;
		}
	}
	k_mutex_unlock(&lock);
	return ret;
}

const struct device *coil_hw_device(unsigned int coil)
{
	return coil < COIL_HW_COUNT ? coils[coil] : NULL;
}
