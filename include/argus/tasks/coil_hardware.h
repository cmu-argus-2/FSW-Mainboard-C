/* SPDX-License-Identifier: Apache-2.0 */
#ifndef ARGUS_TASKS_COIL_HARDWARE_H_
#define ARGUS_TASKS_COIL_HARDWARE_H_

#include <stdbool.h>
#include <zephyr/device.h>

/*
 * The six DRV8235 torque coil drivers and their shared supply, COIL_EN
 * (devicetree labels torque_xp ... torque_zm and coil_power). EPS reads their
 * voltage and current, and ADCS drives them and switches COIL_EN, as in Python.
 * COIL_EN is reference counted by Zephyr, so it is switched only here.
 *
 * Coils are indexed XP, XM, YP, YM, ZP, ZM, the order of enum eps_axis and
 * enum adcs_coil.
 */
#define COIL_HW_COUNT 6

/* Turn COIL_EN on if it is off, then initialize every coil driver that isn't
 * ready (Python enable_coils). Returns 0 if COIL_EN is on, even if some drivers
 * failed to initialize; those stay not ready.
 */
int coil_hw_power_on(void);

/* Turn COIL_EN off. Every driver is not ready until the next power-on. Returns 0
 * if COIL_EN is off, or if this board has no coil supply.
 */
int coil_hw_power_off(void);

/* COIL_EN is on and the coil's driver initialized since the last power-on. */
bool coil_hw_ready(unsigned int coil);

/* drv8235_set_throttle on the coil. If the chip reset while COIL_EN was on (the
 * driver returns -EAGAIN after seeing NPOR), re-initialize it and retry once. A
 * failed re-initialization leaves the coil not ready until the next power-on.
 */
int coil_hw_set_throttle(unsigned int coil, float throttle);

/* The coil's DRV8235, or NULL for a coil not in the devicetree. */
const struct device *coil_hw_device(unsigned int coil);

#endif
