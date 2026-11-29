# FSW memory profile

Measured on 2026-11-29 at fd2e1cf (main after PR #37), board `argus@4/rp2350b/m33_0`,
with the ADCS and EPS tasks running. kB = 1000 B.

| Metric | Whole image | ADCS task | EPS task |
| --- | --- | --- | --- |
| Flash | 89.2 kB (of 3 MB) | 5.4 kB | 2.6 kB |
| Static RAM | 30.4 kB (of 520 KB) | 4.8 kB | 4.3 kB |
| Peak RAM | 16.9 kB, at most 21.0 kB | 1.7 kB | 1.6 kB |

No heap is used. Picolibc's malloc heap is set up at boot, but nothing in the
image calls `malloc`, and `CONFIG_HEAP_MEM_POOL_SIZE` is 0.

## What each metric means

- **Flash** is the linker's FLASH total for the flight build (code and constants).
  The task columns are the task's own files from Zephyr's `rom_report`. The
  drivers they use (BMX160, DRV8235, OPT4003, ADM1176, MAX17205, heaters) add
  7.9 kB.
- **Static RAM** is the linker's RAM total (`.data`, `.bss`, `.noinit`). It
  includes every thread stack at its full configured size, since Zephyr reserves
  stacks statically. The task columns are the task's own variables plus its stack.
- **Peak RAM** is the static variables plus the highest stack use of each thread,
  measured on the board with the thread analyzer. It's the RAM actually touched,
  so the gap to static RAM is stack that was reserved but never used.

## Static RAM by owner

| Owner | Bytes |
| --- | --- |
| ADCS: stack 4096, record line buffer 512, thread and callbacks 212 | 4820 |
| EPS: stack 4096, thread and variables 244 | 4340 |
| Main stack (`CONFIG_MAIN_STACK_SIZE`) | 4096 |
| Interrupt stack | 2048 |
| System work queue, USB, logging and idle stacks | 3648 |
| Kernel, USB, logging and driver variables | about 11 500 |

## Stack peaks (thread analyzer)

| Thread | Peak | Size | Used |
| --- | --- | --- | --- |
| `adcs` | 964 | 4096 | 24% |
| `eps_thread` | 1352 | 4096 | 33% |
| `logging` | 600 | 768 | 78% |
| `usbd` | 540 | 1024 | 53% |
| `sysworkq` | 408 | 1024 | 40% |
| `usbd@50110000` | 256 | 512 | 50% |
| Interrupt stack | 256 | 2048 | 13% |
| `idle` | 64 | 320 | 20% |
| `main` | not measured | 4096 | |

The peak RAM total is 12 440 B of variables (static RAM minus the 17 984 B of
stacks) plus the stack peaks above. `main` runs device init, starts the ADCS
and EPS threads and returns, so it has exited before the analyzer's first
report. 16.9 kB leaves it out; 21.0 kB counts its whole 4096 B stack.

## Coverage

The board was at rest on USB and battery for 190 s. The IMU and EPS chips answered;
the light sensors and coils aren't connected to ADCS yet.

- ADCS ran one B-dot cycle (coils unavailable), then stayed in ACS_OFF, since
  the gyro read about 0.01 rad/s. B-cross and sun pointing didn't run, and no
  IMU read failed, so the ADCS warning path didn't run either. Their frames from
  `-fstack-usage` are smaller than the record formatting (`snprintf` `%.9g`),
  which sets the ADCS peak.
- EPS printed 38 full records. One EPS read failed every run (validity 0xff7),
  so its warning path did run.

The peaks are high-water marks over this run, not proven worst cases. Rerun after
connecting the coils and light sensors.

## Notes

- The `main` stack (4096 B) is idle once `main()` returns: the largest RAM saving
  available. Measure its peak during init before shrinking it.
- The logging thread used 600 of 768 B. That is the only stack above 60%.
- The ADCS and EPS stacks have about 3 kB spare each. Keep a margin for the
  coil and light-sensor drivers before trimming.

## Reproduce

Flight build, for flash and static RAM:

```sh
west build -p always -b argus@4/rp2350b/m33_0 -d build/argus_main . -- -DBOARD_ROOT=$PWD
west build -d build/argus_main -t ram_report
west build -d build/argus_main -t rom_report
```

Profiling build, for stack peaks: `memory_profile.conf` adds the thread analyzer,
which prints every thread's stack high-water mark every 10 s on the console.

```sh
west build -p always -b argus@4/rp2350b/m33_0 -d build/memory_profile . -- \
  -DBOARD_ROOT=$PWD -DEXTRA_CONF_FILE=memory_profile.conf
```

Flash `build/memory_profile/zephyr/zephyr.uf2`, capture the console for a few
minutes, and take each thread's highest `usage`.
