# Telemetry dashboard

`argus_dashboard.py` reads the `ADCS` and `EPS` console records the main app
prints over USB and shows them live in one window. It shows the ADCS mode,
gyro and magnetometer plots, light-sensor bars and the sun vector. It also
shows coil activity, power rails, battery and temperatures, and a health tile
for every device's validity bit. Console messages appear in a log panel. The
record formats are documented in `docs/adcs_task.md` and `docs/eps_task.md`.

Needs Python 3 with matplotlib, numpy and pyserial (Anaconda base has all three).

```sh
python tools/dashboard/argus_dashboard.py                     # first /dev/cu.usbmodem* port
python tools/dashboard/argus_dashboard.py --log demo.log      # also save the raw console
python tools/dashboard/argus_dashboard.py --replay demo.log   # play a saved console back
python tools/dashboard/argus_dashboard.py --simulate          # synthetic data, labelled on screen
```

The dashboard reconnects if the board resets or is unplugged. The boot
banner is usually printed before the port opens, so the firmware version only
appears if the board boots while the dashboard is connected.

Every 5 s the EPS records refresh the power rails, battery, coil currents
and CPU temperature. The ADCS fields refresh every second.
