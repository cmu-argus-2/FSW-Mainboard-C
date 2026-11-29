/* SPDX-License-Identifier: Apache-2.0 */
/*
 * ADCS hardware callbacks (adcs_hardware_io) with the real BMX160, OPT4003 and DRV8235
 * drivers against the fakes from tests/drivers. Expected magnetometer values are the
 * ones the BMX160 test takes from flight/hal/drivers/bmx160.py for the same raw
 * registers and trim.
 */
#include <string.h>

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/regulator.h>
#include <zephyr/ztest.h>

#include "argus/drivers/bmx160.h"
#include "argus/drivers/drv8235.h"
#include "argus/drivers/opt4003.h"
#include "argus/tasks/adcs.h"
#include "argus/tasks/coil_hardware.h"
#include "bmx160_emul.h"
#include "drv8235_emul.h"
#include "opt4003_emul.h"

#define IMU_NODE DT_NODELABEL(imu)

static const struct device *const imu = DEVICE_DT_GET(IMU_NODE);
static const struct emul *const imu_emul = EMUL_DT_GET(IMU_NODE);
static const struct device *const coil_power = DEVICE_DT_GET(DT_NODELABEL(coil_power));

/* enum adcs_face order; ZM is never initialized (a sensor that failed to boot). */
static const struct emul *const light_emuls[ADCS_LIGHT_COUNT - 1] = {
	EMUL_DT_GET(DT_NODELABEL(light_xp)),    EMUL_DT_GET(DT_NODELABEL(light_xm)),
	EMUL_DT_GET(DT_NODELABEL(light_yp)),    EMUL_DT_GET(DT_NODELABEL(light_ym)),
	EMUL_DT_GET(DT_NODELABEL(light_zp_xp)), EMUL_DT_GET(DT_NODELABEL(light_zp_ym)),
	EMUL_DT_GET(DT_NODELABEL(light_zp_xm)), EMUL_DT_GET(DT_NODELABEL(light_zp_yp)),
};
static const struct emul *const coil_emuls[ADCS_COIL_COUNT] = {
	EMUL_DT_GET(DT_NODELABEL(torque_xp)), EMUL_DT_GET(DT_NODELABEL(torque_xm)),
	EMUL_DT_GET(DT_NODELABEL(torque_yp)), EMUL_DT_GET(DT_NODELABEL(torque_ym)),
	EMUL_DT_GET(DT_NODELABEL(torque_zp)), EMUL_DT_GET(DT_NODELABEL(torque_zm)),
};

#define PI_F            3.14159265f
#define DEG_TO_RAD(dps) ((dps) * PI_F / 180.0f)

/* Python mag() for these registers, in uT */
#define MAG_X_UT 304.22502f
#define MAG_Y_UT (-179.75915f)
#define MAG_Z_UT 794.31542f

static void set_xyz(uint8_t reg, int16_t x, int16_t y, int16_t z)
{
	bmx160_emul_set_reg16(imu_emul, reg, x);
	bmx160_emul_set_reg16(imu_emul, reg + 2, y);
	bmx160_emul_set_reg16(imu_emul, reg + 4, z);
}

static void set_mag_registers(void)
{
	set_xyz(BMX160_EMUL_REG_DATA_MAG, (1000 << 3) | 1, (-500 * 8) | 2, (2000 << 1) | 1);
	bmx160_emul_set_reg16(imu_emul, BMX160_EMUL_REG_DATA_MAG + 6, (6500 << 2) | 1);
}

static void before(void *fixture)
{
	ARG_UNUSED(fixture);
	bmx160_emul_set_fail(imu_emul, false);
	bmx160_emul_force_err(imu_emul, 0);
	bmx160_emul_ignore_writes(imu_emul, BMX160_EMUL_NO_REG);
	bmx160_emul_fail_reads_of(imu_emul, BMX160_EMUL_NO_REG);
	zassert_ok(bmx160_set_gyro_range(imu, BMX160_GYRO_RANGE_500DPS));
	for (int i = 0; i < ARRAY_SIZE(light_emuls); ++i) {
		opt4003_emul_set_reg(light_emuls[i], OPT4003_EMUL_REG_RESULT_MSB_CH0, 0);
		opt4003_emul_set_reg(light_emuls[i], OPT4003_EMUL_REG_RESULT_LSB_CH0, 0);
		opt4003_emul_set_reg(light_emuls[i], OPT4003_EMUL_REG_FLAGS,
				     BIT(OPT4003_FLAG_CONVERSION_READY));
	}
	for (int i = 0; i < ADCS_COIL_COUNT; ++i) {
		drv8235_emul_set_error(coil_emuls[i], 0);
	}
	zassert_ok(coil_hw_power_on());
}

/* The first adcs_hardware_io() turns COIL_EN on and initializes every coil driver,
 * as Python does at boot.
 */
static void *setup(void)
{
	zassert_false(regulator_is_enabled(coil_power), "COIL_EN starts off");
	(void)adcs_hardware_io();
	zassert_true(regulator_is_enabled(coil_power));
	zassert_equal(adcs_hardware_coils_ready(), ADCS_COIL_COUNT);
	return NULL;
}

ZTEST_SUITE(adcs_hardware, NULL, setup, before, NULL, NULL);

/* Python IMU.mag() is in uT; the driver channel is in gauss. */
ZTEST(adcs_hardware, test_mag_in_microtesla)
{
	const struct adcs_io *io = adcs_hardware_io();
	float ut[3];

	set_mag_registers();
	zassert_ok(io->read_mag(io->context, ut));
	zassert_within(ut[0], MAG_X_UT, 1e-2f);
	zassert_within(ut[1], MAG_Y_UT, 1e-2f);
	zassert_within(ut[2], MAG_Z_UT, 1e-2f);
}

/* Python IMU.gyro() is in rad/s. */
ZTEST(adcs_hardware, test_gyro_in_rad_s)
{
	const struct adcs_io *io = adcs_hardware_io();
	float g[3];

	set_xyz(BMX160_EMUL_REG_DATA_GYR, 16384, -16384, 0);
	zassert_ok(io->read_gyro(io->context, g));
	zassert_within(g[0], DEG_TO_RAD(250.0f), 1e-4f);
	zassert_within(g[1], DEG_TO_RAD(-250.0f), 1e-4f);
	zassert_within(g[2], 0.0f, 1e-6f);
}

/* The two ranges the task uses map to the Python gyro_range codes, and the next gyro
 * read is scaled with the new range.
 */
ZTEST(adcs_hardware, test_gyro_range)
{
	const struct adcs_io *io = adcs_hardware_io();
	float g[3];

	set_xyz(BMX160_EMUL_REG_DATA_GYR, 16384, 0, 0);

	zassert_ok(io->set_gyro_range(io->context, ADCS_GYRO_RANGE_2000DPS));
	zassert_equal(bmx160_emul_get_reg(imu_emul, BMX160_EMUL_REG_GYR_RANGE), 0x00);
	zassert_ok(io->read_gyro(io->context, g));
	zassert_within(g[0], DEG_TO_RAD(1000.0f), 1e-4f);

	zassert_ok(io->set_gyro_range(io->context, ADCS_GYRO_RANGE_125DPS));
	zassert_equal(bmx160_emul_get_reg(imu_emul, BMX160_EMUL_REG_GYR_RANGE), 0x04);
	zassert_ok(io->read_gyro(io->context, g));
	zassert_within(g[0], DEG_TO_RAD(62.5f), 1e-4f);
}

/* Not one of the task's ranges: rejected without touching the chip. */
ZTEST(adcs_hardware, test_gyro_range_invalid)
{
	const struct adcs_io *io = adcs_hardware_io();

	zassert_equal(io->set_gyro_range(io->context, (enum adcs_gyro_range)2), -EINVAL);
	zassert_equal(bmx160_emul_get_reg(imu_emul, BMX160_EMUL_REG_GYR_RANGE), 0x02);
}

/* An I2C failure reaches the task as an error, so it marks the reading invalid. */
ZTEST(adcs_hardware, test_i2c_failure)
{
	const struct adcs_io *io = adcs_hardware_io();
	float v[3];

	bmx160_emul_set_fail(imu_emul, true);
	zassert_not_equal(io->read_gyro(io->context, v), 0);
	zassert_not_equal(io->read_mag(io->context, v), 0);
	zassert_not_equal(io->set_gyro_range(io->context, ADCS_GYRO_RANGE_2000DPS), 0);
}

static struct {
	struct adcs_record record;
	uint16_t valid;
	int count;
} published;

static void capture(void *context, const struct adcs_record *record, uint16_t valid)
{
	ARG_UNUSED(context);
	published.record = *record;
	published.valid = valid;
	published.count++;
}

/*
 * One task step on the IMU callbacks. The state is fixed at DETUMBLING, so the step
 * records IMU readings in SI units and then switches the gyro to 2000 deg/s.
 */
ZTEST(adcs_hardware, test_imu_ready)
{
	zassert_true(adcs_hardware_imu_ready());
}

ZTEST(adcs_hardware, test_step_uses_imu)
{
	struct adcs_io io = *adcs_hardware_io();
	struct adcs_state state;

	io.publish = capture;
	memset(&published, 0, sizeof(published));
	set_mag_registers();
	set_xyz(BMX160_EMUL_REG_DATA_GYR, 1000, -2000, 3000); /* at 500 deg/s */

	adcs_init(&state, NULL);
	adcs_step(&state, &io, 1);

	zassert_equal(published.count, 1);
	zassert_equal(published.valid & (ADCS_VALID_GYRO | ADCS_VALID_MAG),
		      ADCS_VALID_GYRO | ADCS_VALID_MAG, "valid 0x%03x", published.valid);
	zassert_equal(published.valid, ADCS_VALID_ALL & ~ADCS_VALID_LIGHT(ADCS_FACE_ZM),
		      "every device but the unbooted ZM sensor: 0x%03x", published.valid);

	const float lsb = DEG_TO_RAD(500.0f / 32768.0f);

	zassert_within(published.record.gyro[0], 1000 * lsb, 1e-5f);
	zassert_within(published.record.gyro[1], -2000 * lsb, 1e-5f);
	zassert_within(published.record.gyro[2], 3000 * lsb, 1e-5f);
	/* The record holds tesla: no bias, unit scale */
	zassert_within(published.record.mag[0], MAG_X_UT * 1e-6f, 1e-8f);
	zassert_within(published.record.mag[1], MAG_Y_UT * 1e-6f, 1e-8f);
	zassert_within(published.record.mag[2], MAG_Z_UT * 1e-6f, 1e-8f);

	zassert_equal(bmx160_emul_get_reg(imu_emul, BMX160_EMUL_REG_GYR_RANGE), 0x00,
		      "DETUMBLING uses 2000 deg/s");
}

/* exponent 3, mantissa 0x12345 (CRC 0x3): 319.1382 lux, as in the OPT4003 test. */
ZTEST(adcs_hardware, test_light_sensor_lux)
{
	const struct adcs_io *io = adcs_hardware_io();
	float lux = 0.0f;

	opt4003_emul_set_reg(light_emuls[ADCS_FACE_ZP_YP], OPT4003_EMUL_REG_RESULT_MSB_CH0, 0x3123);
	opt4003_emul_set_reg(light_emuls[ADCS_FACE_ZP_YP], OPT4003_EMUL_REG_RESULT_LSB_CH0, 0x4503);
	zassert_ok(io->read_lux(io->context, ADCS_FACE_ZP_YP, &lux));
	zassert_within(lux, 319.1382f, 1e-3f, "lux %f", (double)lux);
}

/* Python LIGHT_SENSOR_AVAILABLE false: the task logs the -1 placeholder. */
ZTEST(adcs_hardware, test_unbooted_light_sensor_fails_reads)
{
	const struct adcs_io *io = adcs_hardware_io();
	float lux = 5.0f;

	zassert_equal(adcs_hardware_light_sensors_ready(), ADCS_LIGHT_COUNT - 1);
	zassert_equal(io->read_lux(io->context, ADCS_FACE_ZM, &lux), -ENODEV);
	zassert_equal(lux, 5.0f, "output untouched on failure");
	zassert_equal(io->read_lux(io->context, ADCS_LIGHT_COUNT, &lux), -EINVAL);
}

/* A bad CRC (the OPT4003 driver's check) fails only that face. */
ZTEST(adcs_hardware, test_light_read_error_is_per_face)
{
	const struct adcs_io *io = adcs_hardware_io();
	float lux;

	opt4003_emul_set_reg(light_emuls[ADCS_FACE_XM], OPT4003_EMUL_REG_RESULT_MSB_CH0, 0x3123);
	opt4003_emul_set_reg(light_emuls[ADCS_FACE_XM], OPT4003_EMUL_REG_RESULT_LSB_CH0, 0x4504);
	zassert_equal(io->read_lux(io->context, ADCS_FACE_XM, &lux), -EIO);
	zassert_ok(io->read_lux(io->context, ADCS_FACE_XP, &lux));
}

/* Throttle reaches the DRV8235: int(|t| * 6 / 42.67 * 255) codes, sign as direction,
 * 0 brakes.
 */
ZTEST(adcs_hardware, test_set_coil_drives_the_driver)
{
	const struct adcs_io *io = adcs_hardware_io();
	const struct device *xp = coil_hw_device(ADCS_COIL_XP);
	int16_t raw;

	zassert_true(io->coil_available(io->context, ADCS_COIL_XP));
	zassert_ok(io->set_coil(io->context, ADCS_COIL_XP, 0.5f));
	zassert_ok(drv8235_get_throttle_raw(xp, &raw));
	zassert_equal(raw, 17, "raw %d", raw);
	zassert_ok(io->set_coil(io->context, ADCS_COIL_XP, -1.0f));
	zassert_ok(drv8235_get_throttle_raw(xp, &raw));
	zassert_equal(raw, -35, "raw %d", raw);
	zassert_ok(io->set_coil(io->context, ADCS_COIL_XP, 0.0f));
	zassert_ok(drv8235_get_throttle_raw(xp, &raw));
	zassert_equal(raw, 0);
	zassert_equal(io->set_coil(io->context, ADCS_COIL_COUNT, 0.0f), -EINVAL);
}

/* An I2C failure reaches the task as a rejected command. */
ZTEST(adcs_hardware, test_coil_i2c_failure)
{
	const struct adcs_io *io = adcs_hardware_io();

	drv8235_emul_set_error(coil_emuls[ADCS_COIL_YM], -EIO);
	zassert_not_equal(io->set_coil(io->context, ADCS_COIL_YM, 0.3f), 0);
	zassert_ok(io->set_coil(io->context, ADCS_COIL_YP, 0.3f));
	zassert_ok(io->set_coil(io->context, ADCS_COIL_YP, 0.0f));
}

/* Python zero_all_coils(hw_disable=True), then enable_coils(): COIL_EN really goes off
 * (EPS shares it, so a second reference would keep it on), and power-on
 * re-initializes the drivers, which restart from reset.
 */
ZTEST(adcs_hardware, test_coil_power_cycle_reinitializes_drivers)
{
	const struct adcs_io *io = adcs_hardware_io();

	zassert_ok(coil_hw_power_on(), "a second power-on keeps one reference");
	zassert_ok(io->set_coil_power(io->context, false));
	zassert_false(regulator_is_enabled(coil_power));
	for (int i = 0; i < ADCS_COIL_COUNT; ++i) {
		zassert_false(io->coil_available(io->context, i));
		drv8235_emul_reset(coil_emuls[i]); /* unpowered: back to reset values */
	}
	zassert_equal(adcs_hardware_coils_ready(), 0);
	zassert_not_equal(io->set_coil(io->context, ADCS_COIL_XP, 0.5f), 0, "drivers unpowered");

	zassert_ok(io->set_coil_power(io->context, true));
	zassert_true(regulator_is_enabled(coil_power));
	zassert_equal(adcs_hardware_coils_ready(), ADCS_COIL_COUNT);
	zassert_ok(io->set_coil(io->context, ADCS_COIL_XP, 0.5f));
	zassert_ok(io->set_coil(io->context, ADCS_COIL_XP, 0.0f));
}

/* A task step actuates through the real drivers: B-dot sees a constant field, so every
 * coil gets 0, and the next record reports all six commands accepted.
 */
ZTEST(adcs_hardware, test_step_commands_every_coil)
{
	struct adcs_io io = *adcs_hardware_io();
	struct adcs_state state;

	io.publish = capture;
	memset(&published, 0, sizeof(published));
	set_mag_registers();
	/* DETUMBLING's range from the start, so both steps read about 1 rad/s (TUMBLING).
	 * Above 2.62 rad/s, VF_TUMBLING would cut COIL_EN instead.
	 */
	zassert_ok(bmx160_set_gyro_range(imu, BMX160_GYRO_RANGE_2000DPS));
	set_xyz(BMX160_EMUL_REG_DATA_GYR, 250, -500, 750);
	for (int i = 0; i < ADCS_COIL_COUNT; ++i) {
		drv8235_emul_clear_writes(coil_emuls[i]);
	}

	adcs_init(&state, NULL);
	adcs_step(&state, &io, 1);
	adcs_step(&state, &io, 2);

	zassert_equal(published.count, 2);
	for (int i = 0; i < ADCS_COIL_COUNT; ++i) {
		zassert_equal(published.record.coil_status[i], 1, "coil %d", i);
		zassert_true(drv8235_emul_write_count(coil_emuls[i]) > 0, "coil %d not written", i);
	}
	zassert_equal(state.mode, ADCS_MODE_TUMBLING);
	zassert_true(regulator_is_enabled(coil_power));
}

/* A DRV8235 that resets with COIL_EN on (brownout) comes back at its reset values with
 * NPOR set, and the driver refuses commands with -EAGAIN until re-initialized.
 */
ZTEST(adcs_hardware, test_coil_reset_with_power_on_is_reinitialized)
{
	const struct adcs_io *io = adcs_hardware_io();
	const struct device *xp = coil_hw_device(ADCS_COIL_XP);
	int16_t raw;

	drv8235_emul_reset(coil_emuls[ADCS_COIL_XP]);
	zassert_ok(io->set_coil(io->context, ADCS_COIL_XP, 0.5f), "re-initialized and retried");
	zassert_ok(drv8235_get_throttle_raw(xp, &raw));
	zassert_equal(raw, 17, "raw %d", raw);
	zassert_true(io->coil_available(io->context, ADCS_COIL_XP));
	zassert_ok(io->set_coil(io->context, ADCS_COIL_XP, 0.0f));
}

/* If re-initialization fails, the coil drops out until the next COIL_EN power-on. */
ZTEST(adcs_hardware, test_failed_coil_reinitialization_marks_it_unavailable)
{
	const struct adcs_io *io = adcs_hardware_io();

	drv8235_emul_reset(coil_emuls[ADCS_COIL_YP]);
	drv8235_emul_fail_next_write(coil_emuls[ADCS_COIL_YP], 0x09 /* CONFIG0 */, -EIO);
	zassert_not_equal(io->set_coil(io->context, ADCS_COIL_YP, 0.5f), 0);
	zassert_false(io->coil_available(io->context, ADCS_COIL_YP));
	zassert_true(io->coil_available(io->context, ADCS_COIL_YM), "other coils unaffected");

	zassert_ok(io->set_coil_power(io->context, false));
	zassert_ok(io->set_coil_power(io->context, true));
	zassert_true(io->coil_available(io->context, ADCS_COIL_YP));
	zassert_ok(io->set_coil(io->context, ADCS_COIL_YP, 0.5f));
	zassert_ok(io->set_coil(io->context, ADCS_COIL_YP, 0.0f));
}
