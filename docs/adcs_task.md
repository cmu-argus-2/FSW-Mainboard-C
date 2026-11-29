# ADCS task

The ADCS task is a port of the Python `tasks/adcs.py` and `apps/adcs`. It runs
at 1 Hz on its own thread. Each run takes a sensor snapshot (magnetometer, gyro,
nine light sensors), publishes an `ADCS` record, updates the ADCS mode and then
runs one blocking control cycle:

| Controller | Cycle |
| --- | --- |
| B-dot | 6 magnetometer samples 80 ms apart, coils on for 500 ms, coils off (0.9 s) |
| B-cross, sun pointing | Gyro re-read and coils updated every 50 ms for 1 s, coils off |

The satellite state gates the task. STARTUP does nothing. LOW_POWER skips
sensing and cuts COIL_EN. DETUMBLING and NOMINAL set the gyro range to
2000 and 125 deg/s respectively. The ACS_OFF and VF_TUMBLING modes also zero
the coils and cut COIL_EN, which is restored before the next control cycle.

The control laws, sun vector, coil allocator and mode logic are pure functions
in `src/apps/adcs`. The task and its runner are in `src/tasks`. Hardware
integration supplies driver-backed callbacks through `adcs_io`.

The allocator can return a throttle outside [-1, 1], when a single coil is left
on an axis and a failed axis is compensated along B. The task clamps each coil
to [-1, 1] before `set_coil`, as Python `DRV8235.set_throttle` does.

`adcs_hardware_io()` (`src/tasks/adcs_hardware.c`), which the app uses, reads the gyro,
magnetometer and gyro range from the BMX160 driver (devicetree label `imu`). The
magnetometer is converted from the driver's gauss to uT, as Python `IMU.mag()`
returns. The gyro range write waits until the next sample is in the new range (see
`include/argus/drivers/bmx160.h`). If the IMU isn't ready, its callbacks fail, like
Python with `IMU_AVAILABLE` false. The light sensors, coils and satellite state still
come from `adcs_console_only_io()`, which reports those devices as unavailable and
fixes the state at DETUMBLING.

## Record

`struct adcs_record` holds the 28 fields of Python `ADCS_IDX` with the data
handler format `LBBffffffBfffHHHHHHHHHBBBBBB`. As in Python, it is published
right after the snapshot, so `MODE` and the coil status describe the previous
control cycle. Light sensors are logged as `int(lux / 3) & 0xFFFF`.

Each console record is followed by `ADCS_VALIDITY,<time>,<mask>`. A set bit
means the field holds a measurement. A clear bit marks a zero placeholder.

| Bits | Read group |
| --- | --- |
| 0 | Gyro (read and plausibility check) |
| 1 | Magnetometer (read and plausibility check) |
| 2–10 | XP, XM, YP, YM, ZP_XP, ZP_YM, ZP_XM, ZP_YP, ZM light sensors |

## Differences from Python

- A failed coil command or COIL_EN write is not reported as successful. The
  coil status is set only for a coil whose command was accepted, and a failed
  zero or power-off is retried on the next run. A status of 1 means the command
  was accepted, even a 0 throttle (the controllers' fallback). Python logs
  coil availability, which is also 1 for a coil commanded to 0.
- Coil status is cleared after each record and in low power, so a record never
  reports a command from before the last record, e.g. when B-dot skips
  actuation after a failed magnetometer read.
- If turning COIL_EN back on fails, the step skips its control cycle and retries
  power-on on the next run.
- The task tracks which coils are driven: a coil is driven from an accepted
  non-zero command until an accepted zero or a COIL_EN cut. Zeroing covers the
  available coils, as in Python, and also any driven coil whose driver has since
  dropped out, since it may still be energized. In B-cross and sun pointing such a
  coil is zeroed at the next 50 ms update. A failed zero only counts if the coil
  was driven, so a driver that never accepts a command doesn't hold up the others.
- If a driven coil's zero failed in the last run, the step retries it before
  reading the sensors, so a coil left on doesn't disturb the magnetometer. If it
  still fails, the step cuts COIL_EN before sensing and restores it before the
  control cycle, so the drivers restart from reset. If the cut fails too, the step
  skips its control cycle and retries on the next run.
- Once COIL_EN has been cut the coils count as off, whatever the zero writes
  returned, so leaving low power turns COIL_EN back on first, as Python
  `enable_coils()` does, instead of retrying writes to unpowered drivers.
- B-dot sleeps to absolute deadlines, so its samples are 80 ms apart, as
  `adcs_bdot` assumes. Python sleeps 80 ms after each read, so its spacing is
  80 ms plus the read time and its B-dot is slightly overestimated.
- The gyro range is written only when it changes or the last write failed.
- Controller mode and magnetometer bias are set at init or through
  `adcs_set_controller` and `adcs_set_mag_bias_ut`. Persisting them to storage
  (Python `/sd/config/*.bin`) is left to the command integration.
- A B-cross or sun-pointing cycle fills the whole 1 s period. The runner then
  starts the next run immediately instead of skipping a period.

## Inherited from Python

- NOMINAL sets the gyro to 125 deg/s, which saturates at about 2.18 rad/s per
  axis. That is below the VF_TUMBLING thresholds (2.62 rad/s for B-dot, 3.05
  otherwise), so a spin about one axis can't reach VF_TUMBLING in NOMINAL, and a
  saturated sample passes the gyro check. Python leaves NOMINAL for DETUMBLING
  (2000 deg/s) when the mode reaches TUMBLING at 0.54 rad/s, well inside the
  range, unless the detumbling error flag is set. The C satellite state machine
  isn't ported yet.
- EXPERIMENT sets no gyro range, so it keeps the range it was entered with. It
  is entered only from NOMINAL, so that is normally 125 deg/s.

## Tests

`tests/tasks/adcs` checks the algorithms against vectors generated from the
Python flight software, and the task against fake hardware and a fake clock.
`tests/tasks/adcs_hardware` runs the IMU callbacks and one task step with the real
BMX160 driver against the fake IMU from `tests/drivers/bmx160`.
Regenerate the vectors with a Python environment that has numpy:

```sh
python3 test_vectors/adcs/gen_adcs_vectors.py <FSW-mainboard>/flight \
    > tests/tasks/adcs/src/adcs_vectors.h
west twister -T tests/tasks/adcs -p native_sim/native/64 --inline-logs
```
