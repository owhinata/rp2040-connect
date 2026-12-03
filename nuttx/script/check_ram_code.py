#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Check the code in RAM and the hot flash code after the link.

nuttx/script/build.sh runs it.

The board's linker script (scripts/arduino-nano-rp2040-connect-flash.ld)
lists, in .text's EXCLUDE_FILE between "RAM code begin" and "RAM code end",
the objects whose code (.text, .text.*) goes to .data, which the start-up
code copies to RAM.  This script reads that list, the link map and the
ELF, and fails when:

- a listed pattern matches no object with code, or a listed object's code
  is not in RAM, or code that is not listed is in RAM (only the
  .ram_code.* sections of the key-value flash routine are);
- code in RAM runs before .data is copied: what __start() calls before the
  copy (rp2040_clockconfig(), rp2040_boardearlyinitialize(),
  rp2040_lowsetup()) and what they call, leaving out the assertion paths;
- code in RAM executes "svc 0": on ARMv6-M an svc with interrupts masked
  (every context switch from a critical section) becomes a hard fault,
  which arch/arm/src/armv6-m/arm_hardfault.c forwards to the SVCall
  handler only when the PC is within _stext.._etext;
- code in RAM is on the fault path (FAULT_ROOTS and what they call);
- the heap (from the end of the IDLE stack after .bss to the end of RAM)
  is smaller than HEAP_MIN.

The same script lists, in .text between "Hot flash code begin" and "Hot
flash code end", the objects whose code is placed together right after the
vectors (__hot_flash_start..__hot_flash_end), so that it does not evict
itself from the XIP cache.  It fails when:

- a listed pattern matches no object with code (an object renamed
  upstream), or an object is in both lists;
- a listed object's code is not in the block, or code that is not listed
  is in it (veneers aside);
- the block takes more than HOT_LINES_MAX lines of the XIP cache.

It prints the RAM code's size, the number of long-branch veneers (between
RAM and flash), the heap, and the hot flash code's size.
"""

import argparse
import fnmatch
import re
import subprocess
import sys

# The heap holds every stack that is not a static array (the init task and
# the USB shell, the Telnet daemon and session, nina_event, each command
# while it runs, iperf's two threads, the NINA passthrough mode's two
# threads and its 16 KiB ring) and the TCBs, task groups and file lists.
# Their worst case together is estimated at about 55 KiB (see "Code in
# RAM" in design/nuttx-porting.md); the minimum keeps about 25 KiB more
# for fragmentation and for the ring's 16 KiB in one piece.

HEAP_MIN = 80 * 1024

# The XIP cache: 16 KiB, 2 ways of 8-byte lines, so 1024 sets whose index
# repeats every 8 KiB.  The hot flash code takes at most one line per set
# (one way), and leaves the other way to the rest of the flash.

XIP_LINE = 8
HOT_LINES_MAX = 1024

RAM_START = 0x20000000

# __start()'s direct calls: before the copy of .data, then after it.
START_BEFORE_COPY = ("rp2040_clockconfig", "rp2040_boardearlyinitialize",
                     "rp2040_lowsetup")
START_AFTER_COPY = ("arm_earlyserialinit", "rp2040_boardinitialize",
                    "nx_start")

# Not followed from the early code: the assertion and panic paths.
EARLY_STOP = ("_assert", "__assert", "abort")

# The fault path: the exception entry and dispatch that a hard fault goes
# through, the hard fault handler, the assertion and panic paths.  It
# stays in flash, so that a fault report does not depend on code in RAM
# that the fault may have overwritten.
FAULT_ROOTS = ("exception_common", "arm_doirq", "irq_dispatch",
               "arm_hardfault", "_assert", "__assert", "abort")


def fail(errors):
    print("check_ram_code.py: the code in RAM or the hot flash code is not "
          "as listed:", file=sys.stderr)
    for e in errors:
        print("  " + e, file=sys.stderr)
    sys.exit(1)


def read_list(path):
    text = open(path).read()
    m = re.search(r"/\* RAM code begin \*/(.*?)/\* RAM code end \*/", text,
                  re.S)
    if not m:
        fail(["no \"RAM code begin\" ... \"RAM code end\" in " + path])
    body = re.sub(r"/\*.*?\*/", " ", m.group(1), flags=re.S)
    patterns = body.split()
    for p in patterns:
        if ":" not in p:
            fail([f"{p}: not an archive:object pattern ({path})"])
    return patterns


def read_hot_list(path):
    """The patterns between "Hot flash code begin" and "Hot flash code end",
    each written as <archive>:<object>(.text .text.*)."""
    text = open(path).read()
    m = re.search(r"/\* Hot flash code begin \*/(.*?)/\* Hot flash code end "
                  r"\*/", text, re.S)
    if not m:
        fail(["no \"Hot flash code begin\" ... \"Hot flash code end\" in " +
              path])
    body = re.sub(r"/\*.*?\*/", " ", m.group(1), flags=re.S)
    entry = re.compile(r"(\S+)\(\.text \.text\.\*\)")
    patterns = entry.findall(body)
    rest = entry.sub(" ", body).split()
    if rest:
        fail([f"{' '.join(rest)}: not an <archive>:<object>(.text .text.*) "
              f"line ({path})"])
    for p in patterns:
        if ":" not in p:
            fail([f"{p}: not an archive:object pattern ({path})"])
    return patterns


def read_map(path):
    """The input sections with code: (address, size, archive, member)."""
    sections = []
    mapped = False
    name = None
    line_re = re.compile(
        r"^ (\.\S+)?\s+0x([0-9a-f]+)\s+0x([0-9a-f]+)\s+(\S.*)$")
    for line in open(path):
        if not mapped:
            mapped = line.startswith("Linker script and memory map")
            continue
        m = re.match(r"^ (\.\S+)$", line.rstrip("\n"))
        if m:
            name = m.group(1)
            continue
        m = line_re.match(line.rstrip("\n"))
        if not m:
            if not line.startswith("  "):
                name = None
            continue
        if m.group(1):
            name = m.group(1)
        size = int(m.group(3), 16)
        if name is None or size == 0:
            continue
        if not (name == ".text" or name.startswith(".text.")):
            continue
        obj = m.group(4)
        am = re.match(r"^(.*)\((.*)\)$", obj)
        archive, member = (am.group(1), am.group(2)) if am else ("", obj)
        sections.append((int(m.group(2), 16), size, archive, member))
    return sections


def read_elf(path):
    """Symbols, functions with their direct calls and svc, veneers.

    The direct calls are the bl instructions of the disassembly; calls
    through pointers are not seen.  objdump also disassembles the data
    of .data, so svc is looked for in functions only.
    """
    syms = {}
    nm = subprocess.run(["arm-none-eabi-nm", path], check=True,
                        capture_output=True, text=True).stdout
    for line in nm.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)
    elf = subprocess.run(["arm-none-eabi-readelf", "-sW", path], check=True,
                         capture_output=True, text=True).stdout
    func_names = set()
    for line in elf.splitlines():
        parts = line.split()
        if len(parts) >= 8 and parts[3] == "FUNC":
            func_names.add(parts[7])
    dis = subprocess.run(["arm-none-eabi-objdump", "-d", path], check=True,
                         capture_output=True, text=True).stdout
    funcs = {}
    calls = {}
    svc = set()
    current = None
    for line in dis.splitlines():
        m = re.match(r"^([0-9a-f]{8}) <([^>]+)>:$", line)
        if m:
            current = m.group(2)
            funcs[current] = int(m.group(1), 16)
            calls.setdefault(current, set())
            continue
        if current is None:
            continue
        if current in func_names and re.search(r"\tsvc\t", line):
            svc.add(current)
        m = re.search(r"\tbl\s+[0-9a-f]+ <([^>+]+)>", line)
        if m:
            # A call through a long-branch veneer is a call of its target.
            callee = m.group(1)
            v = re.match(r"^__(.+)_veneer$", callee)
            calls[current].add(v.group(1) if v else callee)
    veneers = [s for s in funcs if s.endswith("_veneer")]
    return syms, funcs, calls, svc, veneers


def config_value(path, name):
    for line in open(path):
        if line.startswith(name + "="):
            return int(line.split("=", 1)[1].strip().strip('"'), 0)
    fail([f"{name} is not set in {path}"])


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--ld", required=True, help="the board's linker script")
    ap.add_argument("--map", required=True, help="nuttx.map")
    ap.add_argument("--elf", required=True, help="nuttx (the ELF)")
    ap.add_argument("--config", required=True, help=".config")
    args = ap.parse_args()

    ram_end = (config_value(args.config, "CONFIG_RAM_START") +
               config_value(args.config, "CONFIG_RAM_SIZE"))
    idle = config_value(args.config, "CONFIG_IDLETHREAD_STACKSIZE")

    def in_ram(addr):
        return RAM_START <= addr < ram_end

    patterns = read_list(args.ld)
    hot_patterns = read_hot_list(args.ld)
    sections = read_map(args.map)
    syms, funcs, calls, svc, veneers = read_elf(args.elf)
    errors = []

    def listed(archive, member, patterns=patterns):
        for p in patterns:
            arch, mem = p.split(":", 1)
            if fnmatch.fnmatchcase(archive, arch) and \
               fnmatch.fnmatchcase(member, mem):
                return p
        return None

    matched = set()
    in_flash = set()
    not_listed = set()
    ram_bytes = 0
    stub_bytes = 0
    for addr, size, archive, member in sections:
        if member == "linker stubs":
            # The long-branch veneers that ld places next to their
            # callers, in flash or in RAM.
            if in_ram(addr):
                stub_bytes += size
            continue
        p = listed(archive, member)
        where = archive.rsplit("/", 1)[-1] + "(" + member + ")"
        if p:
            matched.add(p)
            if not in_ram(addr):
                in_flash.add(where)
        elif in_ram(addr):
            not_listed.add(where)
        if in_ram(addr):
            ram_bytes += size
    for where in sorted(in_flash):
        errors.append(f"{where}: listed, but (some of) its code is in "
                      "flash")
    for where in sorted(not_listed):
        errors.append(f"{where}: its code is in RAM but not listed")
    for p in patterns:
        if p not in matched:
            errors.append(f"{p}: matches no object with code")

    # The hot flash code: every listed object's code in the block, nothing
    # else in it but the veneers, the block within HOT_LINES_MAX lines.

    hot_start = syms.get("__hot_flash_start")
    hot_end = syms.get("__hot_flash_end")
    if hot_start is None or hot_end is None:
        errors.append("__hot_flash_start or __hot_flash_end is missing from "
                      "the ELF")
        hot_start = hot_end = 0
    hot_lines = ((hot_end - 1) // XIP_LINE - hot_start // XIP_LINE + 1
                 if hot_end > hot_start else 0)
    if in_ram(hot_start):
        errors.append("the hot flash code is in RAM")
    if hot_lines > HOT_LINES_MAX:
        errors.append(f"the hot flash code takes {hot_lines} lines of "
                      f"{XIP_LINE} bytes ({hot_end - hot_start} bytes), more "
                      f"than {HOT_LINES_MAX}: two of its lines share a set "
                      "of the XIP cache")
    hot_matched = set()
    hot_outside = set()
    hot_both = set()
    hot_other = set()
    for addr, size, archive, member in sections:
        inside = hot_start <= addr and addr + size <= hot_end
        if member == "linker stubs":
            continue
        where = archive.rsplit("/", 1)[-1] + "(" + member + ")"
        p = listed(archive, member, hot_patterns)
        if p:
            hot_matched.add(p)
            if listed(archive, member):
                hot_both.add(where)
            if not inside:
                hot_outside.add(where)
        elif hot_start <= addr < hot_end:
            hot_other.add(where)
    for where in sorted(hot_both):
        errors.append(f"{where}: in both the RAM code and the hot flash "
                      "code lists")
    for where in sorted(hot_outside):
        errors.append(f"{where}: listed as hot flash code, but (some of) "
                      "its code is not between __hot_flash_start and "
                      "__hot_flash_end")
    for where in sorted(hot_other):
        errors.append(f"{where}: its code is in the hot flash code but not "
                      "listed")
    for p in hot_patterns:
        if p not in hot_matched:
            errors.append(f"{p}: hot flash code, matches no object with "
                          "code")

    def in_ram_func(name):
        return name in funcs and in_ram(funcs[name])

    def reach(roots, stop=()):
        seen = set()
        stack = list(roots)
        while stack:
            f = stack.pop()
            if f in seen or f in stop:
                continue
            seen.add(f)
            stack.extend(calls.get(f, ()))
        return seen

    # The early code: __start() and what it calls before .data is copied.

    if "__start" not in calls:
        errors.append("__start is missing from the ELF")
    else:
        expected = set(START_BEFORE_COPY + START_AFTER_COPY)
        if not calls["__start"] <= expected:
            errors.append("__start calls " +
                          ", ".join(sorted(calls["__start"] - expected)) +
                          ", which this check does not know (before or "
                          "after the copy of .data?)")
        early = reach(["__start"] + list(START_BEFORE_COPY),
                      EARLY_STOP + START_AFTER_COPY)
        for f in sorted(early):
            if in_ram_func(f):
                errors.append(f"{f}: runs before .data is copied, but is "
                              "in RAM")

    for f in FAULT_ROOTS:
        if f not in funcs:
            errors.append(f"{f} is missing from the ELF")
    for f in sorted(reach(FAULT_ROOTS)):
        if in_ram_func(f):
            errors.append(f"{f}: on the fault path, but in RAM")

    for f in sorted(svc):
        if in_ram_func(f):
            errors.append(f"{f}: executes svc, but is in RAM (the hard "
                          "fault handler forwards svc only from flash)")

    heap_start = syms.get("_ebss", 0) + idle
    heap = ram_end - heap_start
    if "_ebss" not in syms:
        errors.append("_ebss is missing from the ELF")
    elif heap < HEAP_MIN:
        errors.append(f"the heap is {heap} bytes, less than HEAP_MIN "
                      f"({HEAP_MIN})")

    if errors:
        fail(errors)

    to_ram = sum(1 for v in veneers
                 if not in_ram(funcs[v]) and in_ram(
                     syms.get(v[2:-len("_veneer")], 0)))
    print(f"RAM code: {len(matched)} patterns, {ram_bytes} bytes and "
          f"{stub_bytes} bytes of veneers; veneers: {to_ram} from flash "
          f"to RAM, {len(veneers) - to_ram} from RAM to flash; heap "
          f"{heap} bytes (minimum {HEAP_MIN})")
    print(f"Hot flash code: {len(hot_matched)} patterns, "
          f"{hot_end - hot_start} bytes at 0x{hot_start:08x}, {hot_lines} "
          f"lines of the XIP cache (maximum {HOT_LINES_MAX})")


if __name__ == "__main__":
    main()
