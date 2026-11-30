#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "argus/tasks/adcs.h"
#include "argus/tasks/eps_task.h"
#include "argus_version.h"

/* As EPS. Measure with CONFIG_THREAD_ANALYZER before trimming. */
#define ADCS_STACK_SIZE 4096
/* Python runs ADCS at priority 1, ahead of EPS (2), which has its own thread. */
#define ADCS_PRIORITY K_PRIO_PREEMPT(1)

K_THREAD_STACK_DEFINE(adcs_stack, ADCS_STACK_SIZE);
static struct k_thread adcs_thread;

static void adcs_entry(void *p1, void *p2, void *p3)
{
	ARG_UNUSED(p2);
	ARG_UNUSED(p3);
	adcs_run(p1);
}

int main(void)
{
	printk("Argus FSW mainboard rev %s (%s)\n", CONFIG_BOARD_REVISION, ARGUS_GIT_VERSION);
	printk("EPS 1 Hz; time is uptime seconds; full record every fifth run\n");
	const struct adcs_io *adcs_io = adcs_hardware_io();
	/* Finish all hardware setup before ADCS runs. EPS setup sleeps while the radio
	 * rail settles, so an ADCS step could otherwise cut COIL_EN (VF_TUMBLING) and
	 * EPS setup would turn it back on behind ADCS's back.
	 */
	struct eps_io eps_io = eps_hardware_io();

	printk("ADCS: IMU %s; %u/%d light sensors; %u/%d coils; state fixed at DETUMBLING\n",
	       adcs_hardware_imu_ready() ? "connected" : "NOT READY (gyro and mag reads fail)",
	       adcs_hardware_light_sensors_ready(), ADCS_LIGHT_COUNT, adcs_hardware_coils_ready(),
	       ADCS_COIL_COUNT);
	k_thread_create(&adcs_thread, adcs_stack, K_THREAD_STACK_SIZEOF(adcs_stack), adcs_entry,
			(void *)adcs_io, NULL, NULL, ADCS_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&adcs_thread, "adcs");
	eps_start(eps_io);
#ifdef CONFIG_THREAD_ANALYZER
	/* Stay alive so the analyzer's periodic dump includes main's stack. */
	k_sleep(K_FOREVER);
#endif
	return 0;
}
