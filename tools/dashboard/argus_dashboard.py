#!/usr/bin/env python3
"""Live telemetry dashboard for the Argus mainboard flight software.

Reads the ADCS and EPS console records the main app prints over USB
(see docs/adcs_task.md and docs/eps_task.md) and shows them as live plots,
indicator tiles and a log panel.

    python argus_dashboard.py                  # auto-detect the board's USB serial port
    python argus_dashboard.py --port /dev/cu.usbmodem1101 --log run.log
    python argus_dashboard.py --replay run.log # play back a saved log
    python argus_dashboard.py --simulate       # synthetic data, clearly labelled
"""

import argparse
import math
import queue
import random
import re
import threading
import time
from collections import deque
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FuncAnimation
from matplotlib.gridspec import GridSpec
from matplotlib.patches import FancyBboxPatch

# --- Firmware record layout -------------------------------------------------

ADCS_FIELD_COUNT = 28
EPS_WARNING_COUNT = 11
EPS_FIELD_COUNT = 44

MODE_NAMES = {0: "TUMBLING", 1: "STABLE", 2: "SUN POINTING", 3: "ACS OFF", 4: "VF TUMBLING"}
MODE_COLORS = {0: "#f59f00", 1: "#2f9e44", 2: "#1c7ed6", 3: "#495057", 4: "#e03131"}
CONTROLLER_NAMES = {0: "B-dot", 1: "B-cross", 2: "Sun pointing"}
SUN_STATUS = {0: "OK", 51: "no readings", 52: "not enough readings", 53: "eclipse",
              61: "zero norm"}
POWER_FLAG = {0: "unknown", 1: "LOW POWER", 2: "NOMINAL"}

# Telemetry order: adcs_face and adcs_coil in include/argus/apps/adcs/adcs.h
LIGHT_LABELS = ["+X", "-X", "+Y", "-Y", "+Z/XP", "+Z/YM", "+Z/XM", "+Z/YP", "-Z"]
COIL_LABELS = ["+X", "-X", "+Y", "-Y", "+Z", "-Z"]

# enum eps_field in include/argus/tasks/eps_task.h
EPS_POWER_FLAG, EPS_CPU_TEMP_CC, EPS_MAIN_MV = 1, 2, 3
EPS_PACK_TEMP_CC, EPS_SOC_PCT = 5, 9
EPS_PACK_MA, EPS_PACK_MV, EPS_TTE_S = 11, 12, 14
EPS_XP_MV = 16
EPS_JETSON_MV, EPS_RADIO_MV, EPS_PERIPHERAL_MV = 28, 30, 32
EPS_HEATER1, EPS_HEATER2 = 42, 43
# Rails in validity-bit / EPS_WARNING order: main, peripheral, radio, Jetson
RAIL_LABELS = ["Main", "Peripheral", "Radio", "Jetson"]
RAIL_MV_FIELDS = [EPS_MAIN_MV, EPS_PERIPHERAL_MV, EPS_RADIO_MV, EPS_JETSON_MV]

ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
LOG_STAMP_RE = re.compile(r"^\[\d+:\d+:\d+\.\d+,\d+\]\s*")

# --- Colours ----------------------------------------------------------------

BG = "#0b0f14"
PANEL = "#151b23"
GRID = "#2a323c"
TEXT = "#e6edf3"
MUTED = "#8b949e"
OK_GREEN = "#2f9e44"
BAD_RED = "#c92a2a"
UNKNOWN = "#343a40"
AXIS_COLORS = ["#ff6b6b", "#51cf66", "#4dabf7"]
COIL_ON = "#f59f00"


# --- Parsing ----------------------------------------------------------------

def _values(line, count):
    parts = line.split(",")
    if len(parts) != count + 1:
        raise ValueError(f"expected {count} fields, got {len(parts) - 1}")
    return parts[1:]


def parse_adcs(line):
    v = _values(line, ADCS_FIELD_COUNT)
    return {
        "time": int(v[0]),
        "mode": int(v[1]),
        "controller": int(v[2]),
        "gyro": [float(x) for x in v[3:6]],     # rad/s
        "mag": [float(x) for x in v[6:9]],      # T
        "sun_status": int(v[9]),
        "sun": [float(x) for x in v[10:13]],
        "lux": [int(x) * 3 for x in v[13:22]],  # logged as int(lux / 3)
        "coils": [int(x) for x in v[22:28]],
    }


def parse_validity(line):
    v = _values(line, 2)
    return int(v[0]), int(v[1], 16)


class Telemetry:
    """Latest state built from console lines. Only the GUI thread touches it."""

    def __init__(self, window_s):
        n = window_s + 5
        self.t = deque(maxlen=n)
        self.gyro = deque(maxlen=n)  # deg/s, NaN where invalid
        self.mag = deque(maxlen=n)   # uT, NaN where invalid
        self.adcs = None
        self.adcs_mask = None
        self.eps_warn = None
        self.eps_warn_mask = None
        self.eps = None
        self.eps_mask = None
        self.version = None
        self.hw_summary = None
        self.events = deque(maxlen=9)
        self.link = "starting"
        self.last_rx = None
        self.records = 0
        self.malformed = 0
        self.dirty = True

    def status(self, text):
        self.link = text
        self.event(f"[dashboard] {text}")

    def event(self, text):
        self.events.append(f"{time.strftime('%H:%M:%S')}  {text}")
        self.dirty = True

    def feed(self, raw):
        line = ANSI_RE.sub("", raw).strip()
        if not line:
            return
        self.last_rx = time.monotonic()
        head = line.split(",", 1)[0]
        try:
            if head == "ADCS":
                self._on_adcs(parse_adcs(line))
            elif head == "ADCS_VALIDITY":
                t, mask = parse_validity(line)
                if self.adcs is not None and self.adcs["time"] == t:
                    self.adcs_mask = mask
                    self.gyro[-1] = ([math.degrees(w) for w in self.adcs["gyro"]]
                                     if mask & 1 else [math.nan] * 3)
                    self.mag[-1] = ([b * 1e6 for b in self.adcs["mag"]]
                                    if mask & 2 else [math.nan] * 3)
            elif head == "EPS_WARNING":
                self.eps_warn = [int(x) for x in _values(line, EPS_WARNING_COUNT)]
                self.eps_warn_mask = None
                self.records += 1
            elif head == "EPS_WARNING_VALIDITY":
                t, mask = parse_validity(line)
                if self.eps_warn is not None and self.eps_warn[0] == t:
                    self.eps_warn_mask = mask
            elif head == "EPS":
                self.eps = [int(x) for x in _values(line, EPS_FIELD_COUNT)]
                self.eps_mask = None
                self.records += 1
            elif head == "EPS_VALIDITY":
                t, mask = parse_validity(line)
                if self.eps is not None and self.eps[0] == t:
                    self.eps_mask = mask
            else:
                if line.startswith("Argus FSW mainboard"):
                    self.version = line
                elif line.startswith("ADCS: IMU"):
                    self.hw_summary = line[len("ADCS: "):]
                self.event(LOG_STAMP_RE.sub("", line))
                return
        except ValueError:
            # printk and log output can interleave mid-line; drop the fragment.
            self.malformed += 1
            return
        self.dirty = True

    def _on_adcs(self, rec):
        if self.adcs is not None and rec["time"] < self.adcs["time"]:
            self.t.clear()
            self.gyro.clear()
            self.mag.clear()
            self.event("Uptime went backwards: the board restarted")
        # Leave a gap until this sample's validity line confirms each reading.
        self.t.append(rec["time"])
        self.gyro.append([math.nan] * 3)
        self.mag.append([math.nan] * 3)
        self.adcs = rec
        self.adcs_mask = None
        self.records += 1


# --- Data sources (background threads feeding a queue) ----------------------

def find_port():
    from serial.tools import list_ports
    ports = [p.device for p in list_ports.comports() if "usbmodem" in p.device]
    return sorted(ports)[0] if ports else None


def serial_source(port, baud, out, stop, log_path):
    import serial

    log = open(log_path, "a", buffering=1) if log_path else None
    waiting_said = False
    try:
        while not stop.is_set():
            device = port or find_port()
            if device is None:
                if not waiting_said:
                    out.put(("status", "waiting for the board (no /dev/cu.usbmodem* port)"))
                    waiting_said = True
                time.sleep(1)
                continue
            try:
                with serial.Serial(device, baud, timeout=0.5) as s:
                    out.put(("status", f"connected to {device}"))
                    waiting_said = False
                    partial = b""
                    while not stop.is_set():
                        partial += s.read(s.in_waiting or 1)
                        *lines, partial = partial.split(b"\n")
                        for raw in lines:
                            text = raw.decode("utf-8", "replace").rstrip("\r")
                            if log:
                                log.write(text + "\n")
                            out.put(("line", text))
            except (serial.SerialException, OSError) as e:
                out.put(("status", f"serial port lost ({e.__class__.__name__}); retrying"))
                time.sleep(1)
    finally:
        if log:
            log.close()


def replay_source(path, speed, out, stop):
    out.put(("status", f"replaying {path}"))
    last_t = None
    for raw in Path(path).read_text(errors="replace").splitlines():
        if stop.is_set():
            return
        line = ANSI_RE.sub("", raw).strip()
        if line.startswith("ADCS,"):
            t = line.split(",", 2)[1]
            if last_t is not None and t != last_t:
                time.sleep(1.0 / speed)
            last_t = t
        out.put(("line", raw))
    out.put(("status", "replay finished"))


def _rotate(v, w, dt):
    """Inertial vector v seen from a body spinning at w (rad/s) for dt seconds."""
    rate = np.linalg.norm(w)
    if rate < 1e-12:
        return v
    k = -w / rate
    th = rate * dt
    return v * math.cos(th) + np.cross(k, v) * math.sin(th) + k * np.dot(k, v) * (1 - math.cos(th))


def simulate_source(speed, out, stop):
    """Firmware-format lines for a board being detumbled by B-dot."""
    tilt = math.radians(30)
    s, c = math.sin(tilt), math.cos(tilt)
    normals = np.array([[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0],
                        [s, 0, c], [0, -s, c], [-s, 0, c], [0, s, c], [0, 0, -1]])
    omega = np.array([0.45, -0.30, 0.20])
    field = np.array([22e-6, -8e-6, 41e-6])
    sun = np.array([0.6, 0.3, 0.74]) / np.linalg.norm([0.6, 0.3, 0.74])
    emit = lambda text: out.put(("line", text))
    out.put(("status", "SIMULATED data (no hardware)"))
    emit("Argus FSW mainboard rev 4 (simulated)")
    emit("EPS 1 Hz; time is uptime seconds; full record every fifth run")
    emit("ADCS: IMU connected; 9/9 light sensors; 6/6 coils; state fixed at DETUMBLING")
    t = 0
    while not stop.is_set():
        t += 1
        omega = omega * 0.94 + np.random.normal(0, 0.003, 3)
        field = _rotate(field, omega, 1.0)
        sun = _rotate(sun, omega, 1.0)
        rate = np.linalg.norm(omega)
        mode = 0 if rate > 0.08 else 1
        coils = [1] * 6
        gyro = omega + np.random.normal(0, 0.002, 3)
        mag = field + np.random.normal(0, 0.3e-6, 3)
        lux = [max(0.0, 1100 * float(np.dot(n, sun))) + random.uniform(5, 15) for n in normals]
        f = lambda xs: ",".join(f"{x:.9g}" for x in xs)
        emit(f"ADCS,{t},{mode},0,{f(gyro)},{f(mag)},0,{f(sun)},"
             + ",".join(str(int(x / 3)) for x in lux) + "," + ",".join(map(str, coils)))
        emit(f"ADCS_VALIDITY,{t},0x7ff")
        emit(f"EPS_WARNING,{t}" + ",0" * 10)
        emit(f"EPS_WARNING_VALIDITY,{t},0x3f7")  # Jetson rail unpowered
        if t % 5 == 0:
            e = [0] * EPS_FIELD_COUNT
            e[0], e[EPS_POWER_FLAG], e[EPS_CPU_TEMP_CC] = t, 2, 3150 + random.randint(-20, 20)
            e[EPS_MAIN_MV], e[EPS_MAIN_MV + 1] = 7420, 180 + random.randint(-10, 10)
            e[EPS_PACK_TEMP_CC:EPS_PACK_TEMP_CC + 4] = [2410, 2350, 2380, 2600]
            e[EPS_SOC_PCT], e[EPS_SOC_PCT + 1] = 87, 5200
            e[EPS_PACK_MA], e[EPS_PACK_MV], e[EPS_PACK_MV + 1] = -230, 7420, 3710
            e[EPS_TTE_S] = 86400
            for i in range(6):
                e[EPS_XP_MV + 2 * i] = 5000
                e[EPS_XP_MV + 2 * i + 1] = random.randint(20, 90)
            e[EPS_RADIO_MV], e[EPS_RADIO_MV + 1] = 3300, 14
            e[EPS_PERIPHERAL_MV], e[EPS_PERIPHERAL_MV + 1] = 3310, 95
            emit("EPS," + ",".join(map(str, e)))
            emit(f"EPS_VALIDITY,{t},0xff7")  # Jetson rail unpowered
        time.sleep(1.0 / speed)


# --- GUI --------------------------------------------------------------------

def _style_panel(ax, title):
    ax.set_facecolor(PANEL)
    ax.set_title(title, loc="left", color=TEXT, fontsize=11, fontweight="bold", pad=8)
    for spine in ax.spines.values():
        spine.set_color(GRID)
    ax.tick_params(colors=MUTED, labelsize=8)
    ax.grid(True, color=GRID, linewidth=0.6)


def _tile_axes(ax, title):
    ax.set_facecolor(BG)
    ax.set_title(title, loc="left", color=TEXT, fontsize=11, fontweight="bold", pad=8)
    ax.set_xticks([])
    ax.set_yticks([])
    for spine in ax.spines.values():
        spine.set_visible(False)


def _tile(ax, x, y, w, h, label, size=9):
    patch = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.08",
                           fc=UNKNOWN, ec="none")
    ax.add_patch(patch)
    text = ax.text(x + w / 2, y + h / 2, label, ha="center", va="center", color=TEXT,
                   fontsize=size, fontweight="bold")
    return patch, text


def _bit(mask, n):
    if mask is None:
        return None
    return bool(mask & (1 << n))


def _autoscale(ax, rows, min_half):
    vals = np.asarray(rows, dtype=float)
    vals = vals[np.isfinite(vals)]
    if vals.size == 0:
        ax.set_ylim(-min_half, min_half)
        return
    lo, hi = vals.min(), vals.max()
    mid = (lo + hi) / 2
    half = max((hi - lo) / 2 * 1.2, min_half)
    ax.set_ylim(mid - half, mid + half)


class Dashboard:
    def __init__(self, tel, window_s, banner):
        self.tel = tel
        self.window_s = window_s
        self.banner = banner
        fig = self.fig = plt.figure(figsize=(16, 9), facecolor=BG)
        if fig.canvas.manager is not None:
            fig.canvas.manager.set_window_title("Argus FSW live telemetry")
        gs = GridSpec(4, 3, figure=fig, height_ratios=[0.5, 1.3, 1.05, 0.85],
                      hspace=0.6, wspace=0.2, left=0.045, right=0.985, top=0.975, bottom=0.03)
        self._build_header(fig.add_subplot(gs[0, :]))
        self._build_vector_plot(fig.add_subplot(gs[1, 0]), "gyro")
        self._build_vector_plot(fig.add_subplot(gs[1, 1]), "mag")
        self._build_light(fig.add_subplot(gs[1, 2]))
        self._build_coils(fig.add_subplot(gs[2, 0]))
        self._build_rails(fig.add_subplot(gs[2, 1]))
        self._build_battery(fig.add_subplot(gs[2, 2]))
        self._build_health(fig.add_subplot(gs[3, 0:2]))
        self._build_events(fig.add_subplot(gs[3, 2]))

    # Header: title, firmware version, link state, mode, uptime
    def _build_header(self, ax):
        ax.axis("off")
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)
        ax.text(0.0, 0.78, "ARGUS FLIGHT SOFTWARE", color=TEXT, fontsize=20, fontweight="bold",
                va="center")
        self.h_version = ax.text(0.0, 0.38, "", color=MUTED, fontsize=10, va="center")
        self.h_link = ax.text(0.0, 0.05, "", color=MUTED, fontsize=10, va="center")
        if self.banner:
            ax.text(0.29, 0.78, self.banner, color="#ffd43b", fontsize=11, fontweight="bold",
                    va="center")
        ax.text(0.62, 0.85, "ADCS MODE", color=MUTED, fontsize=9, ha="center")
        self.h_mode = ax.text(0.62, 0.38, "--", color="white", fontsize=20, fontweight="bold",
                              ha="center", va="center",
                              bbox=dict(boxstyle="round,pad=0.45", fc=UNKNOWN, ec="none"))
        ax.text(0.79, 0.85, "CONTROLLER", color=MUTED, fontsize=9, ha="center")
        self.h_ctrl = ax.text(0.79, 0.38, "--", color=TEXT, fontsize=16, ha="center", va="center")
        ax.text(0.94, 0.85, "UPTIME", color=MUTED, fontsize=9, ha="center")
        self.h_uptime = ax.text(0.94, 0.38, "--", color=TEXT, fontsize=16, ha="center",
                                va="center", family="monospace")

    def _build_vector_plot(self, ax, kind):
        if kind == "gyro":
            names, unit = ["ωx", "ωy", "ωz", "|ω|"], "deg/s"
        else:
            names, unit = ["Bx", "By", "Bz", "|B|"], "µT"
        _style_panel(ax, "")
        ax.set_ylabel(unit, color=MUTED, fontsize=9)
        ax.set_xlabel("uptime (s)", color=MUTED, fontsize=8)
        lines = [ax.plot([], [], color=c, lw=1.6, label=n)[0] for c, n in zip(AXIS_COLORS, names)]
        lines.append(ax.plot([], [], color="white", lw=2.2, ls="--", label=names[3])[0])
        ax.legend(loc="upper left", fontsize=8, ncol=4, facecolor=PANEL, edgecolor=GRID,
                  labelcolor=TEXT)
        setattr(self, f"{kind}_ax", ax)
        setattr(self, f"{kind}_lines", lines)

    def _build_light(self, ax):
        _style_panel(ax, "")
        ax.grid(axis="x", visible=False)
        ax.set_ylabel("lux", color=MUTED, fontsize=9)
        self.light_ax = ax
        self.light_bars = ax.bar(range(9), [0] * 9, color="#fcc419", width=0.7)
        ax.set_xticks(range(9), LIGHT_LABELS, fontsize=8, rotation=0)
        self.light_text = [ax.text(i, 0, "", ha="center", va="bottom", fontsize=7, color=TEXT)
                           for i in range(9)]

    def _build_coils(self, ax):
        _tile_axes(ax, "Magnetorquer coils   (lit = commanded last cycle)")
        ax.set_xlim(0, 3)
        ax.set_ylim(0, 2.1)
        self.coil_tiles = []
        for i, label in enumerate(COIL_LABELS):
            col, row = i // 2, 1 - (i % 2)  # +X/-X stacked in column X, etc.
            patch, text = _tile(ax, col + 0.06, row * 1.05 + 0.05, 0.88, 0.9, label, size=14)
            sub = ax.text(col + 0.5, row * 1.05 + 0.2, "", ha="center", va="center",
                          color=TEXT, fontsize=8)
            text.set_y(row * 1.05 + 0.6)
            self.coil_tiles.append((patch, sub))

    def _build_rails(self, ax):
        _style_panel(ax, "Power rails  (updated every 5 s)")
        ax.grid(axis="y", visible=False)
        ax.set_xlabel("W", color=MUTED, fontsize=8)
        self.rails_ax = ax
        self.rail_bars = ax.barh(range(4), [0] * 4, color="#4dabf7", height=0.6)
        ax.set_yticks(range(4), RAIL_LABELS, fontsize=9, color=TEXT)
        ax.invert_yaxis()
        ax.set_xlim(0, 2)
        self.rail_text = [ax.text(0, i, "", va="center", fontsize=8, color=TEXT) for i in range(4)]

    def _build_battery(self, ax):
        _tile_axes(ax, "Battery and thermal  (updated every 5 s)")
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)
        ax.add_patch(FancyBboxPatch((0, 0), 1, 1, boxstyle="round,pad=0,rounding_size=0.03",
                                    fc=PANEL, ec=GRID))
        ax.text(0.17, 0.82, "CHARGE", color=MUTED, fontsize=9, ha="center")
        self.b_soc = ax.text(0.17, 0.5, "--", color=TEXT, fontsize=30, fontweight="bold",
                             ha="center", va="center")
        self.b_flag = ax.text(0.17, 0.15, "", color=TEXT, fontsize=10, ha="center",
                              fontweight="bold")
        self.b_detail = ax.text(0.38, 0.5, "", color=TEXT, fontsize=10, va="center",
                                family="monospace", linespacing=1.5)

    def _build_health(self, ax):
        _tile_axes(ax, "Sensor and device health   (green = read OK, red = read failed,"
                       " grey = no data yet)")
        ax.set_xlim(-1.1, 12)
        ax.set_ylim(0, 2)
        adcs = ["Gyro", "Mag"] + [f"Sun\n{x}" for x in LIGHT_LABELS]
        eps = RAIL_LABELS[:1] + ["Periph", "Radio", "Jetson"] + \
            [f"Coil\n{x}" for x in COIL_LABELS] + ["CPU\ntemp", "Fuel\ngauge"]
        ax.text(-0.15, 1.5, "ADCS", ha="right", va="center", color=MUTED, fontsize=10,
                fontweight="bold")
        ax.text(-0.15, 0.5, "EPS", ha="right", va="center", color=MUTED, fontsize=10,
                fontweight="bold")
        self.health_adcs = [_tile(ax, i + 0.04, 1.05, 0.92, 0.88, n, 7.5)[0]
                            for i, n in enumerate(adcs)]
        self.health_eps = [_tile(ax, i + 0.04, 0.05, 0.92, 0.88, n, 7.5)[0]
                           for i, n in enumerate(eps)]

    def _build_events(self, ax):
        _tile_axes(ax, "Console messages")
        ax.set_xlim(0, 1)
        ax.set_ylim(0, 1)
        ax.add_patch(FancyBboxPatch((0, 0), 1, 1, boxstyle="round,pad=0,rounding_size=0.03",
                                    fc=PANEL, ec=GRID))
        self.events_text = ax.text(0.02, 0.95, "", va="top", ha="left", color=TEXT, fontsize=7.5,
                                   family="monospace", linespacing=1.35)

    # --- refresh ---

    def update(self, _frame):
        tel = self.tel
        self._update_link()
        if not tel.dirty:
            return
        tel.dirty = False
        self.h_version.set_text(tel.version or "firmware banner not seen (board booted before"
                                " the port opened)")
        self._update_adcs()
        self._update_eps()
        self._update_health()
        self.events_text.set_text("\n".join(e[:66] for e in tel.events))

    def _update_link(self):
        tel = self.tel
        if tel.last_rx is None:
            self.h_link.set_text(f"link: {tel.link}")
            self.h_link.set_color(MUTED)
            return
        age = time.monotonic() - tel.last_rx
        stale = age > 3
        self.h_link.set_text(f"link: {tel.link}  ·  last data {age:4.1f} s ago  ·  "
                             f"{tel.records} records" + (f", {tel.malformed} dropped lines"
                                                         if tel.malformed else ""))
        self.h_link.set_color(BAD_RED if stale else MUTED)

    def _update_adcs(self):
        tel, rec = self.tel, self.tel.adcs
        if rec is None:
            return
        mode = rec["mode"]
        self.h_mode.set_text(MODE_NAMES.get(mode, f"mode {mode}"))
        self.h_mode.get_bbox_patch().set_facecolor(MODE_COLORS.get(mode, UNKNOWN))
        self.h_ctrl.set_text(CONTROLLER_NAMES.get(rec["controller"], str(rec["controller"])))
        up = rec["time"]
        self.h_uptime.set_text(f"{up // 3600:d}:{up // 60 % 60:02d}:{up % 60:02d}")

        t = list(tel.t)
        for kind, series, min_half in (("gyro", tel.gyro, 5.0), ("mag", tel.mag, 30.0)):
            ax, lines = getattr(self, f"{kind}_ax"), getattr(self, f"{kind}_lines")
            data = np.array(series, dtype=float).reshape(-1, 3)
            norm = np.linalg.norm(data, axis=1)
            for i in range(3):
                lines[i].set_data(t, data[:, i])
            lines[3].set_data(t, norm)
            ax.set_xlim(t[-1] - self.window_s, t[-1] + 1)
            _autoscale(ax, np.concatenate([data.ravel(), norm]), min_half)
            now = norm[-1]
            shown = "no valid reading" if not np.isfinite(now) else (
                f"{now:.1f} deg/s" if kind == "gyro" else f"{now:.1f} µT")
            title = "Angular rate (BMX160 gyro)" if kind == "gyro" else \
                "Magnetic field (BMX160 magnetometer)"
            ax.set_title(f"{title}   {shown}", loc="left", color=TEXT, fontsize=11,
                         fontweight="bold", pad=8)

        mask = tel.adcs_mask
        top = 1.0
        for i, (bar, label) in enumerate(zip(self.light_bars, self.light_text)):
            ok = _bit(mask, 2 + i)
            lux = rec["lux"][i] if ok else 0
            bar.set_height(lux)
            bar.set_color("#fcc419" if ok else BAD_RED)
            label.set_text(f"{lux}" if ok else "no\ndata")
            label.set_y(lux)
            label.set_color(TEXT if ok else BAD_RED)
            top = max(top, lux)
        self.light_ax.set_ylim(0, max(200, top * 1.25))
        status = rec["sun_status"]
        sun = rec["sun"]
        if mask is None:
            sun_text = "sun: no data"
        elif status == 0:
            sun_text = f"sun [{sun[0]:+.2f} {sun[1]:+.2f} {sun[2]:+.2f}]"
        else:
            sun_text = f"sun: {SUN_STATUS.get(status, status)}"
        self.light_ax.set_title(f"Light sensors (OPT4003)   {sun_text}", loc="left", color=TEXT,
                                fontsize=11, fontweight="bold", pad=8)

        eps = tel.eps
        for i, (patch, sub) in enumerate(self.coil_tiles):
            on = bool(rec["coils"][i])
            patch.set_facecolor(COIL_ON if on else UNKNOWN)
            ok = _bit(tel.eps_mask, 4 + i)
            if eps is not None and ok:
                sub.set_text(f"{eps[EPS_XP_MV + 2 * i + 1]} mA")
            else:
                sub.set_text("current n/a")

    def _update_eps(self):
        tel, eps = self.tel, self.tel.eps
        if eps is None:
            return
        mask, warn = tel.eps_mask, tel.eps_warn
        top = 0.5
        for i, field in enumerate(RAIL_MV_FIELDS):
            ok = _bit(mask, i)
            mv, ma = eps[field], eps[field + 1]
            watts = mv * ma / 1e6 if ok else 0
            alert = warn is not None and _bit(tel.eps_warn_mask, i) and warn[1 + i]
            bar = self.rail_bars[i]
            bar.set_width(max(watts, 0))
            bar.set_color(BAD_RED if alert else "#4dabf7")
            text = f"  {mv / 1000:.2f} V  {ma} mA" if ok else "  no data"
            if alert:
                text += "  OVER LIMIT"
            self.rail_text[i].set_text(text)
            self.rail_text[i].set_x(max(watts, 0))
            self.rail_text[i].set_color(TEXT if ok else BAD_RED)
            top = max(top, watts)
        self.rails_ax.set_xlim(0, top * 1.9)

        fuel_ok = _bit(mask, 11)
        cpu_ok = _bit(mask, 10)
        flag = eps[EPS_POWER_FLAG]
        self.b_flag.set_text(POWER_FLAG.get(flag, str(flag)))
        self.b_flag.set_color({1: BAD_RED, 2: OK_GREEN}.get(flag, MUTED))
        if fuel_ok:
            self.b_soc.set_text(f"{eps[EPS_SOC_PCT]}%")
            tte = eps[EPS_TTE_S]
            rows = [f"Pack     {eps[EPS_PACK_MV] / 1000:6.2f} V  {eps[EPS_PACK_MA]:+5d} mA",
                    f"Pack T   {eps[EPS_PACK_TEMP_CC] / 100:6.1f} °C",
                    f"To empty {tte / 3600:6.1f} h" if tte > 0 else "To empty      --"]
        else:
            self.b_soc.set_text("--")
            rows = ["Fuel gauge: no data", "", ""]
        rows.append(f"CPU T    {eps[EPS_CPU_TEMP_CC] / 100:6.1f} °C" if cpu_ok
                    else "CPU T    no data")
        rows.append(f"Heaters  {'ON ' if eps[EPS_HEATER1] else 'off'} / "
                    f"{'ON' if eps[EPS_HEATER2] else 'off'}")
        self.b_detail.set_text("\n".join(rows))

    def _update_health(self):
        tel = self.tel
        for i, patch in enumerate(self.health_adcs):
            ok = _bit(tel.adcs_mask, i)
            patch.set_facecolor(UNKNOWN if ok is None else OK_GREEN if ok else BAD_RED)
        for i, patch in enumerate(self.health_eps):
            mask = tel.eps_warn_mask if i < 10 and tel.eps_warn is not None else tel.eps_mask
            ok = _bit(mask, i)
            patch.set_facecolor(UNKNOWN if ok is None else OK_GREEN if ok else BAD_RED)


def drain(q, tel):
    while True:
        try:
            kind, payload = q.get_nowait()
        except queue.Empty:
            return
        if kind == "status":
            tel.status(payload)
        else:
            tel.feed(payload)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--port", help="serial port (default: first /dev/cu.usbmodem*)")
    src.add_argument("--replay", metavar="LOG", help="play back a saved console log")
    src.add_argument("--simulate", action="store_true",
                     help="synthetic detumbling data, labelled SIMULATED on screen")
    ap.add_argument("--baud", type=int, default=115200, help="ignored by USB CDC ACM")
    ap.add_argument("--log", metavar="FILE", help="append the raw serial console to FILE")
    ap.add_argument("--speed", type=float, default=1.0, help="replay/simulation speed factor")
    ap.add_argument("--window", type=int, default=60, help="seconds of history to plot")
    args = ap.parse_args()

    q = queue.Queue()
    stop = threading.Event()
    if args.simulate:
        target, targs, banner = simulate_source, (args.speed, q, stop), \
            "SIMULATED DATA (not from hardware)"
    elif args.replay:
        target, targs, banner = replay_source, (args.replay, args.speed, q, stop), \
            f"REPLAY: {Path(args.replay).name}"
    else:
        target, targs, banner = serial_source, (args.port, args.baud, q, stop, args.log), None
    threading.Thread(target=target, args=targs, daemon=True).start()

    tel = Telemetry(args.window)
    dash = Dashboard(tel, args.window, banner)

    def tick(frame):
        drain(q, tel)
        dash.update(frame)

    anim = FuncAnimation(dash.fig, tick, interval=200, cache_frame_data=False)
    try:
        plt.show()
    finally:
        stop.set()
    del anim


if __name__ == "__main__":
    main()
