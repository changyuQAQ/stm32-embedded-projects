# -*- coding: utf-8 -*-
r"""
Flash the F103 gateway hex over ST-Link SWD, with read-back verification.

Two traps this script already handles (both cost hours before):
  1. pyOCD only ships stm32f103rc (high density, 2 KB pages). The C8T6 is
     medium density with 1 KB pages; programming with the wrong page size
     fails with PGERR (FLASH_SR=0x24). f103c8_target.py defines the correct
     variant and registers it under 'stm32f103c8'.
  2. The running firmware must be halted with interrupts masked, otherwise it
     preempts the RAM flash algorithm (FlashFailure ... IPSR=3).

Usage
-----
    python flash_gw.py                     # default gateway hex
    python flash_gw.py --hex "<path>"
"""
import argparse
import os
import sys
import traceback

TOOLS = r"D:\yingyong\MDK\配置文件\CAN\_tools"
sys.path.insert(0, TOOLS)

from pyocd.core.helpers import ConnectHelper                # noqa: E402
from pyocd.flash.file_programmer import FileProgrammer     # noqa: E402
from f103c8_target import STM32F103C8                       # noqa: E402
import pyocd.target as _pytarget                            # noqa: E402

_pytarget.TARGET["stm32f103c8"] = STM32F103C8
_pytarget.BUILTIN_TARGETS["stm32f103c8"] = STM32F103C8

UID = "AE5A5BB50000000000043AD9"
# 默认取本工程 Output 下的 hex（相对本脚本：Tools/ -> 上一级 -> Output/）
DEFAULT_HEX = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "Output", "F103_网关.hex")


def segments(ih):
    addr = sorted(ih.addresses())
    if not addr:
        return
    start = prev = addr[0]
    for a in addr[1:]:
        if a != prev + 1:
            yield start, prev + 1
            start = a
        prev = a
    yield start, prev + 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--hex", default=DEFAULT_HEX)
    ap.add_argument("--freq", type=int, default=1000000)
    args = ap.parse_args()

    if not os.path.isfile(args.hex):
        print("hex not found: %s" % args.hex)
        return 2

    try:
        session = ConnectHelper.session_with_chosen_probe(
            unique_id=UID,
            target_override="stm32f103c8",
            connect_mode="halt",
            frequency=args.freq,
            options={
                "auto_unlock": False,
                "resume_on_disconnect": False,
                "flash.timeout.program": 30.0,
                "flash.timeout.erase_all": 60.0,
                "flash.timeout.erase_sector": 10.0,
            },
        )
        if session is None:
            print("NO SESSION (ST-Link not found?)")
            return 3

        with session:
            t = session.target

            t.reset_and_halt()
            print("halted, PC=0x%08X" % t.read_core_register("pc"))

            # mask all interrupts so the app cannot preempt the flash algo
            try:
                t.write32(0xE000E180, 0xFFFFFFFF)
                t.write32(0xE000E184, 0xFFFFFFFF)
                t.write32(0xE000E188, 0xFFFFFFFF)
            except Exception:
                pass

            print("DEV_ID=0x%03X FLASH_SIZE=%dKB"
                  % (t.read32(0xE0042000) & 0xFFF, t.read16(0x1FFFF7E0)))

            fp = FileProgrammer(session, chip_erase="sector", trust_crc=False)
            print("programming %s ..." % os.path.basename(args.hex))
            fp.program(args.hex, file_format="hex")
            print("program OK")
            print("FLASH_SR = 0x%08X" % t.read32(0x4002200C))

            from intelhex import IntelHex
            ih = IntelHex(args.hex)
            bad = 0
            total = 0
            for start, end in segments(ih):
                data = bytes(ih.tobinarray(start=start, end=end - 1))
                got = bytes(t.read_memory_block8(start, len(data)))
                total += len(data)
                if got != data:
                    bad += sum(1 for a, b in zip(got, data) if a != b)
            print("verify: %d mismatch bytes (of %d)" % (bad, total))

            t.reset_and_halt()
            print("after reset: PC=0x%08X SP=0x%08X"
                  % (t.read_core_register("pc"), t.read32(0x08000000)))
            t.resume()
            print("resumed -> app running")
        return 0 if bad == 0 else 1
    except Exception:
        traceback.print_exc()
        return 2


if __name__ == "__main__":
    sys.exit(main())
