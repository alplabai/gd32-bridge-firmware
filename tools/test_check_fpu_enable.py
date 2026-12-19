#!/usr/bin/env python3
# Copyright 2026 Alp Lab AB
# SPDX-License-Identifier: Apache-2.0
"""Unit tests for tools/check_fpu_enable.py (synthetic disassembly)."""

from __future__ import annotations

import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import check_fpu_enable as c  # noqa: E402

SYMS = {"Reset_Handler": (0x100, 0x10), "SystemInit": (0x200, 0x10)}

GOOD = """
00000100 <Reset_Handler>:
     100:\t4815      \tldr\tr0, [pc, #84]
     102:\tf7ff ff14 \tbl\t200 <SystemInit>
     106:\tf002 fb9c \tbl\t300 <__libc_init_array>
00000200 <SystemInit>:
     200:\tf8c2 3088 \tstr.w\tr3, [r2, #136]
     204:\tf3bf 8f4f \tdsb\tsy
     208:\tf3bf 8f6f \tisb\tsy
     20c:\teeb0 0a40 \tvmov.f32\ts0, s0
"""


def run(text: str) -> list[str]:
    return c.check(c.parse_disassembly(text), SYMS, "img")


class CheckFpuEnable(unittest.TestCase):
    def test_good_image_passes(self) -> None:
        # a VFP instruction AFTER the isb is allowed
        self.assertEqual(run(GOOD), [])

    def test_vfp_in_reset_handler_fails(self) -> None:
        bad = GOOD.replace("ldr\tr0, [pc, #84]", "vldr\ts0, [pc, #84]")
        self.assertTrue(any("Reset_Handler" in e for e in run(bad)))

    def test_vfp_before_isb_fails(self) -> None:
        bad = GOOD.replace("dsb\tsy", "vpush\t{d8}")
        self.assertTrue(any("before ISB" in e for e in run(bad)))

    def test_missing_isb_fails(self) -> None:
        bad = GOOD.replace("isb\tsy", "nop")
        self.assertTrue(any("no ISB" in e for e in run(bad)))

    def test_first_call_not_systeminit_fails(self) -> None:
        bad = GOOD.replace("bl\t200 <SystemInit>", "bl\t300 <other>")
        self.assertTrue(any("first call" in e for e in run(bad)))

    def test_add_mnemonic_is_not_raw_bytes(self) -> None:
        # "add" is all hex digits; it must still parse as the mnemonic
        insns = c.parse_disassembly("     100:\t4408      \tadd\tr0, r1\n")
        self.assertEqual(insns, [(0x100, "add", "r0, r1")])


if __name__ == "__main__":
    unittest.main()
