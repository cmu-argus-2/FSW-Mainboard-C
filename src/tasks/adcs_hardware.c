/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Driver-backed ADCS callbacks: the IMU (BMX160), the nine light sensors (OPT4003)
 * and the six torque coils (DRV8235, shared with EPS through coil_hardware.c). The
 * satellite state still comes from adcs_console_only_io().
 */
#include "argus/tasks/adcs.h"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "argus/drivers/bmx160.h"
#include "argus/drivers/drv8235.h"
#include "argus/tasks/coil_hardware.h"

LOG_MODULE_REGISTER(adcs_hardware);

static const struct device *const imu = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(imu));

/* Python sun.py _FACES order, as enum adcs_face. */
static const struct device *const lights[ADCS_LIGHT_COUNT] = {
	[ADCS_FACE_XP] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(light_xp)),
	[ADCS_FACE_XM] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(light_xm)),
	[ADCS_FACE_YP] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(light_yp)),
	[ADCS_FACE_YM] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(light_ym)),
	[ADCS_FACE_ZP_XP] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(light_zp_xp)),
	[ADCS_FACE_ZP_YM] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(light_zp_ym)),
	[ADCS_FACE_ZP_XM] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(light_zp_xm)),
	[ADCS_FACE_ZP_YP] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(light_zp_yp)),
	[ADCS_FACE_ZM] = DEVICE_DT_GET_OR_NULL(DT_NODELABEL(light_zm)),
};
static const char *const light_names[ADCS_LIGHT_COUNT] = {
	"XP", "XM", "YP", "YM", "ZP_XP", "ZP_YM", "ZP_XM", "ZP_YP", "ZM",
};
static const char *const coil_names[ADCS_COIL_COUNT] = {"XP", "XM", "YP", "YM", "ZP", "ZM"};

BUILD_ASSERT(ADCS_COIL_COUNT == COIL_HW_COUNT && ADCS_COIL_XP == 0 && ADCS_COIL_ZM == 5,
	     "ADCS coils must use the coil_hardware order");

static struct {
	int gyro_error;
	int mag_error;
	int range_error;
	int light_errors[ADCS_LIGHT_COUNT];
	int coil_errors[ADCS_COIL_COUNT];
	int power_error;
} hardware;

/* Log the first failure and each change of errno, like eps_hardware.c. A success clears
 * the last error, so the next outage is logged again.
 */
static int report_result(const char *device, const char *operation, int ret, int *last_error)
{
	if (ret != 0 && ret != *last_error) {
		LOG_WRN("%s %s failed (%d)", device, operation, ret);
	}
	*last_error = ret;
	return ret;
}

static int report_io_result(const char *operation, int ret, int *last_error)
{
	return report_result("BMX160", operation, ret, last_error);
}

/* Python SATELLITE.IMU_AVAILABLE: no IMU means every IMU callback fails. */
static int fetch_xyz(enum sensor_channel chan, float out[3], double scale)
{
	struct sensor_value v[3];

	int ret = device_is_ready(imu) ? sensor_sample_fetch_chan(imu, chan) : -ENODEV;

	if (ret == 0) {
		ret = sensor_channel_get(imu, chan, v);
	}
	if (ret == 0) {
		for (int i = 0; i < 3; ++i) {
			out[i] = (float)(sensor_value_to_double(&v[i]) * scale);
		}
	}
	return ret;
}

/* Python IMU.gyro(): rad/s, scaled with the range the sample was taken in. */
static int read_gyro(void *context, float rad_s[3])
{
	ARG_UNUSED(context);
	return report_io_result("gyro read", fetch_xyz(SENSOR_CHAN_GYRO_XYZ, rad_s, 1.0),
				&hardware.gyro_error);
}

/* Python IMU.mag() is in uT; the Zephyr channel is in gauss (1 G = 100 uT). */
static int read_mag(void *context, float ut[3])
{
	ARG_UNUSED(context);
	return report_io_result("mag read", fetch_xyz(SENSOR_CHAN_MAGN_XYZ, ut, 100.0),
				&hardware.mag_error);
}

/* Python IMU.gyro_range setter. The driver reads the register back and waits until the
 * next sample is in the new range, so the following read_gyro is scaled correctly.
 */
static int set_gyro_range(void *context, enum adcs_gyro_range range)
{
	enum bmx160_gyro_range code;

	ARG_UNUSED(context);
	switch (range) {
	case ADCS_GYRO_RANGE_2000DPS:
		code = BMX160_GYRO_RANGE_2000DPS;
		break;
	case ADCS_GYRO_RANGE_125DPS:
		code = BMX160_GYRO_RANGE_125DPS;
		break;
	default:
		return -EINVAL;
	}
	int ret = device_is_ready(imu) ? bmx160_set_gyro_range(imu, code) : -ENODEV;

	return report_io_result("gyro range write", ret, &hardware.range_error);
}

/* Python sun.read_light_sensors: OPT4003.lux(). A sensor that failed to boot fails
 * every read, like Python LIGHT_SENSOR_AVAILABLE false.
 */
static int read_lux(void *context, enum adcs_face face, float *lux)
{
	struct sensor_value v;

	ARG_UNUSED(context);
	if (face < 0 || face >= ADCS_LIGHT_COUNT) {
		return -EINVAL;
	}
	const struct device *dev = lights[face];
	int ret = device_is_ready(dev) ? sensor_sample_fetch_chan(dev, SENSOR_CHAN_LIGHT) : -ENODEV;

	if (ret == 0) {
		ret = sensor_channel_get(dev, SENSOR_CHAN_LIGHT, &v);
	}
	if (ret == 0) {
		*lux = (float)sensor_value_to_double(&v);
	}
	return report_result(light_names[face], "light read", ret, &hardware.light_errors[face]);
}

/* Python TORQUE_DRIVERS_AVAILABLE: the driver initialized, and COIL_EN is on. */
static bool coil_available(void *context, enum adcs_coil coil)
{
	ARG_UNUSED(context);
	return coil_hw_ready(coil);
}

/* Python APPLY_MAGNETIC_CONTROL: DRV8235.set_throttle. 0 brakes the coil. */
static int set_coil(void *context, enum adcs_coil coil, float throttle)
{
	ARG_UNUSED(context);
	if (coil < 0 || coil >= ADCS_COIL_COUNT) {
		return -EINVAL;
	}
	const struct device *dev = coil_hw_device(coil);
	int ret = dev != NULL ? drv8235_set_throttle(dev, throttle) : -ENODEV;

	return report_result(coil_names[coil], "coil command", ret, &hardware.coil_errors[coil]);
}

/* Python zero_all_coils(hw_disable=True) and enable_coils(). */
static int set_coil_power(void *context, bool on)
{
	ARG_UNUSED(context);
	return report_result("COIL_EN", on ? "on" : "off",
			     on ? coil_hw_power_on() : coil_hw_power_off(), &hardware.power_error);
}

bool adcs_hardware_imu_ready(void)
{
	return device_is_ready(imu);
}

unsigned int adcs_hardware_light_sensors_ready(void)
{
	unsigned int n = 0;

	for (int i = 0; i < ADCS_LIGHT_COUNT; ++i) {
		n += device_is_ready(lights[i]) ? 1 : 0;
	}
	return n;
}

unsigned int adcs_hardware_coils_ready(void)
{
	unsigned int n = 0;

	for (int i = 0; i < ADCS_COIL_COUNT; ++i) {
		n += coil_hw_ready(i) ? 1 : 0;
	}
	return n;
}

const struct adcs_io *adcs_hardware_io(void)
{
	static struct adcs_io io;

	if (!device_is_ready(imu)) {
		LOG_WRN("BMX160 not ready; ADCS gyro and magnetometer reads will fail");
	}
	/* Python turns COIL_EN on at boot. Idempotent: EPS does the same. */
	int ret = coil_hw_power_on();

	if (ret != 0 && ret != -ENODEV) {
		LOG_WRN("COIL_EN on failed (%d); ADCS has no coils until it powers them", ret);
	}
	io = *adcs_console_only_io();
	io.read_gyro = read_gyro;
	io.read_mag = read_mag;
	io.set_gyro_range = set_gyro_range;
	io.read_lux = read_lux;
	io.coil_available = coil_available;
	io.set_coil = set_coil;
	io.set_coil_power = set_coil_power;
	return &io;
}
