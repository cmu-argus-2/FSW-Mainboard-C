#!/usr/bin/env python3
"""Flash, RAM and stack profile of an Argus FSW build.

Reads a finished Zephyr build directory and prints a plain-text report:

  Flash        Bytes stored in flash: code, read-only data, and the initial
               values of .data. Matches the linker's "Memory region" summary.
  Static RAM   .data + .bss + .noinit, excluding thread stack buffers. Stacks
               are listed per thread so they are not counted twice.
  Stack peak   Per-thread high-water marks measured on the board by Zephyr's
               thread analyzer (--runtime).
  RAM peak     Static RAM + the sum of the measured stack peaks.

It also prints a flash/RAM breakdown, size by component, the largest symbols
and the dynamic allocation settings.

Usage, from the repo root with the Zephyr venv active:

  west build
  scripts/memprofile.py                       # flash and static RAM only

  # Stack and RAM peaks: build with the analyzer (scripts/memprofile.conf),
  # flash build-prof/zephyr/zephyr.uf2, run the board, save the console to log.txt
  west build -d build-prof -- -DEXTRA_CONF_FILE=scripts/memprofile.conf
  scripts/memprofile.py build --runtime log.txt

KB means 1024 bytes.
"""

from __future__ import annotations

import argparse
import io
import os
import re
import sys
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

try:
    from elftools.elf.constants import SH_FLAGS
    from elftools.elf.elffile import ELFFile
except ImportError:
    sys.exit("memprofile: needs pyelftools (in Zephyr's requirements; activate the venv)")


# Stack buffer symbol -> the thread name the analyzer prints (both regexes).
# Buffers from K_THREAD_DEFINE(name, ...) are called _k_thread_stack_<name> and
# match <name> without a row here.
THREAD_NAMES = {
    r"adcs_stack": r"adcs",
    r"z_main_stack": r"main",
    r"z_interrupt_stacks": r"ISR\d+",
    r"z_idle_stacks": r"idle(\s*\d+)?",
    r"sys_work_q_stack": r"sysworkq",
    r"logging_stack": r"logging",
    r"usbd_stack": r"usbd",
    r"udc_rpi_pico_stack_\d+": r"usbd?@[0-9a-f]+",
}
PROFILING_ONLY = {"_k_thread_stack_thread_analyzer"}   # left out of the totals

KB = 1024


# --------------------------------------------------------------------------
# Build directory
# --------------------------------------------------------------------------

def read_kconfig(build: Path) -> dict[str, str]:
    cfg = {}
    path = build / "zephyr" / ".config"
    if path.exists():
        for line in path.read_text().splitlines():
            if line.startswith("CONFIG_") and "=" in line:
                key, _, value = line.partition("=")
                cfg[key] = value.strip('"')
    return cfg


def git_version(build: Path) -> str | None:
    header = build / "include" / "generated" / "argus" / "argus_version.h"
    if header.exists():
        m = re.search(r'ARGUS_GIT_VERSION\s+"([^"]+)"', header.read_text())
        if m:
            return m.group(1)
    return None


@dataclass
class Region:
    name: str
    start: int
    size: int

    def __contains__(self, addr: int) -> bool:
        return self.start <= addr < self.start + self.size


def read_regions(map_text: str) -> dict[str, Region]:
    """The linker's MEMORY regions, from the map file's Memory Configuration."""
    block = map_text.split("Memory Configuration", 1)[1].split("Linker script and memory map", 1)[0]
    return {m.group(1): Region(m.group(1), int(m.group(2), 16), int(m.group(3), 16))
            for m in re.finditer(r"^(\w+)\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)", block, re.M)}


# --------------------------------------------------------------------------
# ELF image
# --------------------------------------------------------------------------

@dataclass
class Section:
    name: str
    vma: int        # run address
    lma: int        # load address (differs for .data: runs in RAM, stored in flash)
    size: int
    nobits: bool    # occupies no bytes in the image (.bss, .noinit)
    exec: bool


@dataclass
class Symbol:
    name: str
    addr: int
    size: int
    kind: str           # "func" or "object"
    file: str | None    # source file, for local (static) symbols only


def read_elf(elf_path: Path) -> tuple[list[Section], list[Symbol]]:
    elf = ELFFile(io.BytesIO(elf_path.read_bytes()))
    segments = [s for s in elf.iter_segments() if s["p_type"] == "PT_LOAD"]

    sections = []
    for sec in elf.iter_sections():
        if not sec["sh_flags"] & SH_FLAGS.SHF_ALLOC or sec["sh_size"] == 0:
            continue
        vma = lma = sec["sh_addr"]
        for seg in segments:
            if seg["p_vaddr"] <= vma < seg["p_vaddr"] + seg["p_memsz"]:
                lma = seg["p_paddr"] + (vma - seg["p_vaddr"])
                break
        sections.append(Section(sec.name, vma, lma, sec["sh_size"],
                                nobits=sec["sh_type"] == "SHT_NOBITS",
                                exec=bool(sec["sh_flags"] & SH_FLAGS.SHF_EXECINSTR)))

    symbols = []
    current_file = None
    for sym in elf.get_section_by_name(".symtab").iter_symbols():
        stype = sym["st_info"]["type"]
        if stype == "STT_FILE":
            current_file = re.sub(r"\.(obj|o)$", "", os.path.basename(sym.name))
        elif stype in ("STT_FUNC", "STT_OBJECT") and sym.name and sym["st_size"]:
            func = stype == "STT_FUNC"
            symbols.append(Symbol(
                name=sym.name,
                addr=sym["st_value"] & ~1 if func else sym["st_value"],   # drop the Thumb bit
                size=sym["st_size"],
                kind="func" if func else "object",
                file=current_file if sym["st_info"]["bind"] == "STB_LOCAL" else None))
    return sections, symbols


# --------------------------------------------------------------------------
# Size by component, from the map file
# --------------------------------------------------------------------------

COMPONENT_GROUPS = (
    (r"^app$", "app (src/)"),
    (r"^kernel$", "kernel"),
    (r"^zephyr$", "zephyr core lib"),
    (r"^arch", "arch (cortex-m)"),
    (r"^soc", "soc"),
    (r"^drivers", "drivers"),
    (r"^subsys__usb", "usb stack"),
    (r"^subsys", "subsys"),
    (r"^modules", "modules (hal)"),
    (r"^lib__libc|^c$|^m$", "libc"),
    (r"^gcc$", "libgcc"),
    (r"^lib", "lib"),
)


def component(obj: str) -> str:
    """'zephyr/kernel/libkernel.a(sched.c.obj)' -> 'kernel'."""
    m = re.search(r"lib([^/()]+)\.a\(", obj)
    if not m:
        if obj.endswith((".obj", ".o")):        # e.g. .../isr_tables.c.obj
            return re.sub(r"\.(obj|o)$", "", os.path.basename(obj))
        return "other"
    for pattern, label in COMPONENT_GROUPS:
        if re.search(pattern, m.group(1)):
            return label
    return m.group(1).replace("__", "/")


def components(map_text: str, sections: list[Section], flash: Region, ram: Region,
               stacks: list[Symbol]) -> dict[str, list[int]]:
    """{component: [flash bytes, RAM bytes excluding stacks]}."""
    where = {s.name: (s.lma in flash and not s.nobits, s.vma in ram) for s in sections}
    end_of = {s.name: s.vma + s.size for s in sections}

    def stack_bytes(lo: int, hi: int) -> int:
        return sum(max(0, min(hi, s.addr + s.size) - max(lo, s.addr)) for s in stacks)

    totals: dict[str, list[int]] = defaultdict(lambda: [0, 0])
    out_section = pending = None
    covered = 0                     # bytes of this output section already attributed
    for line in map_text.split("Linker script and memory map", 1)[1].splitlines():
        if line and not line[0].isspace():          # output section header
            out_section, pending, covered = line.split()[0], None, 0
            continue
        if out_section not in where:
            continue
        m = re.match(r"^ (\S+)\s*$", line)          # long input section name, details follow
        if m:
            pending = m.group(1)
            continue
        m = re.match(r"^ (\S+)?\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s*(\S.*)?$", line)
        if m and not m.group(1) and re.match(r"(BYTE|SHORT|LONG|QUAD) ", m.group(4) or ""):
            pending = "<linker data>"               # e.g. the boot header in rom_start
        name = m and (m.group(1) or pending)
        pending = None
        if not name:
            continue
        addr, size = int(m.group(2), 16), int(m.group(3), 16)
        # Mergeable strings are listed once per object at one address with
        # their pre-merge sizes, so count only bytes not counted yet.
        lo, hi = max(addr, covered), min(addr + size, end_of[out_section])
        if hi <= lo:
            continue
        covered = hi
        if name == "*fill*":
            owner = "alignment padding"
        elif name == "<linker data>":
            owner = "linker generated"
        elif re.search(r"\.(str|cst)\d", name):
            owner = "merged strings/constants"
        else:
            owner = component(m.group(4) or "")
        in_flash, in_ram = where[out_section]
        if in_flash:
            totals[owner][0] += hi - lo
        if in_ram:
            totals[owner][1] += hi - lo - stack_bytes(lo, hi)
    return totals


# --------------------------------------------------------------------------
# Thread analyzer output
# --------------------------------------------------------------------------

# Prefixes a capture tool may add before the analyzer's text, such as a tio -t
# timestamp "[10:42:01.123] " or "10:42:01.123 ".
LINE_PREFIX = re.compile(r"^\s*(?:\[[^\]]*\]\s*|\d[\d:.,T-]*\s+)*")
ANALYZER_LINE = re.compile(
    r"^\s*(?P<name>\S.*?)\s*:\s*(?:STACK:\s*)?unused\s+\d+\s+usage\s+(?P<used>\d+)\s*/\s*(?P<size>\d+)")


def read_runtime(text: str) -> dict[str, tuple[int, int]]:
    """{thread name: (peak bytes used, stack size)}, the max over every dump."""
    peaks: dict[str, tuple[int, int]] = {}
    for line in text.splitlines():
        line = re.sub(r"\x1b\[[0-9;]*m", "", line)                     # strip colors
        m = ANALYZER_LINE.match(LINE_PREFIX.sub("", line, count=1))
        if m:
            used, size = int(m.group("used")), int(m.group("size"))
            if used > peaks.get(m.group("name"), (-1, 0))[0]:
                peaks[m.group("name")] = (used, size)
    return peaks


# --------------------------------------------------------------------------
# Report
# --------------------------------------------------------------------------

def line(label: str, n: int | None, note: str = "") -> str:
    if n is None:
        return f"  {label:<38}{'-':>10}{'-':>10}   {note}".rstrip()
    return f"  {label:<38}{n:>10}{n / KB:>10.2f}   {note}".rstrip()


def share(n: int, region: Region) -> str:
    return f"{100 * n / region.size:4.1f}% of {region.size // KB} KB {region.name}"


def main() -> int:
    ap = argparse.ArgumentParser(
        description="Flash, static RAM and stack profile of an Argus FSW Zephyr build.",
        epilog="The workflow is described at the top of this script and in the README.")
    ap.add_argument("build", nargs="?", default="build", type=Path,
                    help="build directory (default: build)")
    ap.add_argument("--runtime", metavar="LOG",
                    help="console log with thread analyzer output, '-' for stdin")
    ap.add_argument("--top", type=int, default=10, metavar="N",
                    help="largest symbols to list (default 10, 0 for none)")
    args = ap.parse_args()

    elf_path = args.build / "zephyr" / "zephyr.elf"
    map_path = args.build / "zephyr" / "zephyr.map"
    for p in (elf_path, map_path):
        if not p.exists():
            sys.exit(f"memprofile: {p} not found; run `west build` first")

    runtime = None
    if args.runtime:
        try:
            text = sys.stdin.read() if args.runtime == "-" else Path(args.runtime).read_text(errors="replace")
        except OSError as e:
            sys.exit(f"memprofile: can't read {args.runtime}: {e.strerror}")
        runtime = read_runtime(text)
        if not runtime:
            sys.exit(f"memprofile: no thread analyzer output in {args.runtime} "
                     "(was it built with scripts/memprofile.conf?)")

    cfg = read_kconfig(args.build)
    map_text = map_path.read_text(errors="replace")
    regions = read_regions(map_text) if "Memory Configuration" in map_text else {}
    if "FLASH" not in regions or "RAM" not in regions:
        sys.exit(f"memprofile: {map_path} needs FLASH and RAM regions; "
                 f"found: {', '.join(regions) or 'none'}")
    flash, ram = regions["FLASH"], regions["RAM"]
    sections, symbols = read_elf(elf_path)

    # ---- sizes --------------------------------------------------------------
    flash_parts = dict.fromkeys(("code", "read-only data and tables", "initial values of .data"), 0)
    ram_parts = dict.fromkeys((".data (initialized)", ".bss (zeroed)", ".noinit"), 0)
    for sec in sections:
        if sec.lma in flash and not sec.nobits:
            key = ("initial values of .data" if sec.vma in ram
                   else "code" if sec.exec else "read-only data and tables")
            flash_parts[key] += sec.size
        if sec.vma in ram:
            key = (".data (initialized)" if not sec.nobits
                   else ".noinit" if "noinit" in sec.name else ".bss (zeroed)")
            ram_parts[key] += sec.size
    # Totals are the extent of each region in use, as the linker reports them.
    flash_total = max(s.lma + s.size for s in sections if s.lma in flash and not s.nobits) - flash.start
    ram_total = max(s.vma + s.size for s in sections if s.vma in ram) - ram.start

    uninit = [s for s in sections if s.vma in ram and s.nobits]
    stacks = sorted((s for s in symbols
                     if s.kind == "object" and "stack" in s.name.lower()
                     and any(u.vma <= s.addr < u.vma + u.size for u in uninit)),
                    key=lambda s: -s.size)
    stack_reserved = sum(s.size for s in stacks)
    static_ram = ram_total - stack_reserved
    # Stack bytes per RAM line, so each line drops only the stacks it holds.
    stacks_in: dict[str, int] = defaultdict(int)
    for sym in stacks:
        sec = next(u for u in uninit if u.vma <= sym.addr < u.vma + u.size)
        stacks_in[".noinit" if "noinit" in sec.name else ".bss (zeroed)"] += sym.size

    # ---- stack peaks: match each stack buffer to its analyzer line ----------
    measured: dict[str, tuple[int, int] | None] = {}     # buffer -> (peak, analyzer's size)
    claimed: set[str] = set()
    for sym in stacks:
        pattern = next((name for buf, name in THREAD_NAMES.items() if re.fullmatch(buf, sym.name)),
                       re.escape(sym.name.removeprefix("_k_thread_stack_")))
        measured[sym.name] = None
        for name, (used, size) in (runtime or {}).items():
            if name not in claimed and re.fullmatch(pattern, name):
                claimed.add(name)
                measured[sym.name] = max((used, size), measured[sym.name] or (0, 0))
    # The analyzer's own thread has no buffer in a flight build: not worth a row.
    unmatched = {n: v for n, v in (runtime or {}).items()
                 if n not in claimed and n != "thread_analyzer"}
    flight = [s for s in stacks if s.name not in PROFILING_ONLY]
    if runtime and all(measured[s.name] is None for s in flight):
        sys.exit("memprofile: no thread in the log matched a stack buffer. Threads seen: "
                 + ", ".join(sorted(runtime)))
    # A thread missing from the log counts at its full buffer size.
    stack_peak = None if runtime is None else sum(
        s.size if measured[s.name] is None else measured[s.name][0] for s in flight)

    # ---- report -------------------------------------------------------------
    print("Argus FSW memory profile")
    print(f"  build    {args.build}")
    if "CONFIG_BOARD_TARGET" in cfg:
        print(f"  board    {cfg['CONFIG_BOARD_TARGET']}")
    if version := git_version(args.build):
        print(f"  version  {version}")
    print()

    print(f"  {'':<38}{'bytes':>10}{'KB':>10}")
    print(line("Flash", flash_total, share(flash_total, flash)))
    print(line("Static RAM (excl. stacks)", static_ram, share(static_ram, ram)))
    print(line("Stack peak, measured", stack_peak, "" if runtime is not None else "(needs --runtime LOG)"))
    print(line("RAM peak (static + stack)", None if stack_peak is None else static_ram + stack_peak,
               "" if stack_peak is None else share(static_ram + stack_peak, ram)))
    print(line("RAM reserved (static + all stacks)", ram_total, share(ram_total, ram)))
    print(line("RAM never used by the image", ram.size - ram_total))
    print()

    print("Flash")
    for label, n in flash_parts.items():
        print(line(label, n))
    print(line("alignment padding", flash_total - sum(flash_parts.values())))
    print()
    print("RAM")
    for label, n in ram_parts.items():
        if stacks_in[label]:
            label, n = f"{label}, excluding stacks", n - stacks_in[label]
        print(line(label, n))
    print(line("thread stacks (reserved)", stack_reserved))
    print(line("alignment padding", ram_total - sum(ram_parts.values())))
    print()

    print("Stacks (bytes)")
    print(f"  {'buffer':<34}{'size':>7}{'peak':>8}{'free':>8}")
    for sym in stacks:
        # Free is measured against the size the analyzer reports, which can be
        # smaller than the buffer (TLS and guard areas sit inside it).
        peak, usable = measured[sym.name] or (None, sym.size)
        note = ""
        if peak is not None and peak >= usable:
            note = "  FULL: overflowed or about to"
        elif peak is not None and usable - peak < usable // 10:
            note = "  under 10% free"
        if sym.name in PROFILING_ONLY:
            note += "  (profiling build only, not in totals)"
        peak_s, free_s = ("-", "-") if peak is None else (str(peak), str(usable - peak))
        print(f"  {sym.name:<34}{sym.size:>7}{peak_s:>8}{free_s:>8}{note}")
    for name, (used, size) in sorted(unmatched.items()):
        print(f"  {name + ' (no buffer matched)':<34}{size:>7}{used:>8}{size - used:>8}")
    if runtime is None:
        print("  Peaks need a thread analyzer log: see scripts/memprofile.conf.")
    elif any(measured[s.name] is None for s in flight):
        print("  '-': not in the log, counted at full size. The analyzer lists only live")
        print("  threads (main stays alive in the profiling build so it is listed).")
    print()

    print("By component (bytes; RAM excludes stacks)")
    print(f"  {'component':<32}{'flash':>9}{'RAM':>9}")
    sum_flash = sum_ram = 0
    comps = components(map_text, sections, flash, ram, stacks)
    for name, (f, r) in sorted(comps.items(), key=lambda kv: (-kv[1][0], -kv[1][1])):
        if f or r:
            print(f"  {name:<32}{f:>9}{r:>9}")
            sum_flash, sum_ram = sum_flash + f, sum_ram + r
    if (sum_flash, sum_ram) != (flash_total, static_ram):
        print(f"  {'padding between sections':<32}{flash_total - sum_flash:>9}{static_ram - sum_ram:>9}")
    print()

    if args.top:
        stack_names = {s.name for s in stacks}
        in_flash = [s for s in symbols if any(
            sec.vma <= s.addr < sec.vma + sec.size and sec.vma in flash and not sec.nobits
            for sec in sections)]
        in_ram = [s for s in symbols if s.addr in ram and s.name not in stack_names]
        for title, group in (("flash", in_flash), ("RAM (excl. stacks)", in_ram)):
            print(f"Largest symbols in {title}")
            for s in sorted(group, key=lambda s: -s.size)[:args.top]:
                print(f"  {s.size:>7}  {s.kind:<7}{s.name}{f' ({s.file})' if s.file else ''}")
            print()

    print("Dynamic memory")
    names = {s.name for s in symbols}
    linked = [n for n in ("malloc", "calloc", "realloc", "aligned_alloc", "k_malloc", "k_calloc",
                          "k_aligned_alloc", "k_heap_alloc", "k_heap_aligned_alloc",
                          "sys_heap_alloc", "sys_heap_aligned_alloc") if n in names]
    print(f"  allocators linked: {', '.join(linked) if linked else 'none'}")
    if any(n.startswith(("k_heap", "sys_heap")) for n in linked):
        print("  k_heap/sys_heap pools are fixed buffers, counted at full size in static RAM")
    arena = cfg.get("CONFIG_COMMON_LIBC_MALLOC_ARENA_SIZE")
    if arena is not None:
        size = "all RAM left over, if malloc is linked" if arena == "-1" else f"{arena} B"
        print(f"  libc malloc arena: {size} (CONFIG_COMMON_LIBC_MALLOC_ARENA_SIZE={arena})")
    print(f"  kernel heap: CONFIG_HEAP_MEM_POOL_SIZE={cfg.get('CONFIG_HEAP_MEM_POOL_SIZE', 'unset')}")
    if cfg.get("CONFIG_THREAD_ANALYZER") == "y":
        print()
        print("Note: this build includes the thread analyzer, and its flash and RAM are in the")
        print("totals. Take flash and RAM from a normal build; use this one for --runtime.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
