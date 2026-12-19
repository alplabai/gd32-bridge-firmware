#!/usr/bin/env python3
# Copyright 2026 Alp Lab AB
# SPDX-License-Identifier: Apache-2.0
"""Verify that no FP instruction can run before the FPU is enabled.

The firmware is built hard-float (#353), but the Cortex-M33 FPU is off at
reset: any VFP instruction executed before SystemInit() sets CPACR CP10/CP11
and synchronises with ISB is a UsageFault (NOCP) before main().  Reset_Handler
calls SystemInit() first, so for every linked image this checks:

  * Reset_Handler contains no VFP instruction, and its first call is
    SystemInit;
  * SystemInit contains an ISB, and no VFP instruction before it.

The vendor wrapper compiles system_gd32g5x3.c with -mgeneral-regs-only, which
should make this hold by construction; this check is the proof on the
linked image.
"""

from __future__ import annotations

import argparse
import pathlib
import re
import subprocess

# objdump -d line: " 8013ff0:\t4a5e      \tldr\tr2, [pc, #376]\t@ ..."
INSN_RE = re.compile(r"^\s*([0-9a-f]+):\t[0-9a-f ]+\t(\S+)\s*(.*)$")


def is_vfp(mnemonic: str) -> bool:
    # Armv8-M Mainline has no MVE on this part, so every v* mnemonic is an
    # FP instruction (vldr, vmov, vpush, vadd.f32, vmrs, ...).
    return mnemonic.startswith("v")


def parse_disassembly(text: str) -> list[tuple[int, str, str]]:
    insns: list[tuple[int, str, str]] = []
    for line in text.splitlines():
        m = INSN_RE.match(line)
        if m:
            insns.append((int(m.group(1), 16), m.group(2), m.group(3)))
    return insns


def read_sizes(nm: str, elf: pathlib.Path) -> dict[str, tuple[int, int]]:
    out = subprocess.run(
        [nm, "-S", "--defined-only", "--format=posix", str(elf)],
        check=True,
        capture_output=True,
        text=True,
    ).stdout
    syms: dict[str, tuple[int, int]] = {}
    for line in out.splitlines():
        fields = line.split()
        if len(fields) >= 4:
            try:
                syms[fields[0]] = (int(fields[2], 16) & ~1, int(fields[3], 16))
            except ValueError:
                continue
    return syms


def in_range(insns, start: int, size: int):
    return [i for i in insns if start <= i[0] < start + size]


def check(insns, syms: dict[str, tuple[int, int]], name: str) -> list[str]:
    errors: list[str] = []
    for fn in ("Reset_Handler", "SystemInit"):
        if fn not in syms or syms[fn][1] == 0:
            errors.append(f"{name}: {fn} missing or has no size")
    if errors:
        return errors

    reset = in_range(insns, *syms["Reset_Handler"])
    sysinit_addr = syms["SystemInit"][0]
    for addr, mn, ops in reset:
        if is_vfp(mn):
            errors.append(f"{name}: VFP instruction in Reset_Handler at {addr:#x}: {mn} {ops}")
    calls = [(addr, ops) for addr, mn, ops in reset if mn in ("bl", "blx")]
    if not calls:
        errors.append(f"{name}: Reset_Handler makes no call")
    else:
        target = calls[0][1].split()[0]
        if int(target, 16) != sysinit_addr:
            errors.append(
                f"{name}: Reset_Handler's first call ({calls[0][1]}) is not "
                f"SystemInit ({sysinit_addr:#x})"
            )

    seen_isb = False
    for addr, mn, ops in in_range(insns, *syms["SystemInit"]):
        if mn == "isb":
            seen_isb = True
            break
        if is_vfp(mn):
            errors.append(f"{name}: VFP instruction in SystemInit before ISB at {addr:#x}: {mn} {ops}")
    if not seen_isb:
        errors.append(f"{name}: SystemInit has no ISB after the CPACR write")
    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--nm", default="arm-none-eabi-nm")
    parser.add_argument("--objdump", default="arm-none-eabi-objdump")
    parser.add_argument("elf", nargs="+", type=pathlib.Path)
    args = parser.parse_args()

    errors: list[str] = []
    for elf in args.elf:
        if not elf.is_file():
            errors.append(f"{elf}: image does not exist")
            continue
        text = subprocess.run(
            [args.objdump, "-d", str(elf)],
            check=True,
            capture_output=True,
            text=True,
        ).stdout
        image_errors = check(parse_disassembly(text), read_sizes(args.nm, elf), str(elf))
        if image_errors:
            errors.extend(image_errors)
        else:
            print(f"{elf}: no VFP instruction before the FPU enable")

    for error in errors:
        print(f"ERROR: {error}")
    return 1 if errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
