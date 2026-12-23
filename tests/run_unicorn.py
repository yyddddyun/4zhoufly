#!/usr/bin/env python3
"""Run the compiled Cortex-M3 flight-logic tests under Unicorn.

This executes the real armclang-built test image; it is not a Python model of
the flight code. Only the test output/exit MMIO and normal SRAM are emulated.
"""
import os
from pathlib import Path
import struct
import sys


def main() -> int:
    if len(sys.argv) != 2:
        print("usage: run_unicorn.py test_flight.bin", file=sys.stderr)
        return 2

    project = Path(__file__).resolve().parents[1]
    deps = Path(os.environ.get("TOYFC_TEST_DEPS", project / "build" / "pydeps"))
    if deps.is_dir():
        sys.path.insert(0, str(deps))
    try:
        import unicorn
        from unicorn import Uc, UcError
        from unicorn.arm_const import UC_ARM_REG_PC, UC_ARM_REG_SP
    except ImportError as exc:
        print(f"Unicorn is not installed: {exc}", file=sys.stderr)
        print("Install unicorn==2.1.3 into ToyFC/build/pydeps or pass -Python with it available.")
        return 2

    image_path = Path(sys.argv[1]).resolve()
    image = image_path.read_bytes()
    if len(image) < 8:
        print("test image is too small", file=sys.stderr)
        return 2
    initial_sp, reset_pc = struct.unpack_from("<II", image, 0)

    code_base = 0x00000000
    data_base = 0x20000000
    mmio_base = 0x50000000
    mode = unicorn.UC_MODE_THUMB | getattr(unicorn, "UC_MODE_MCLASS", 0)
    emu = Uc(unicorn.UC_ARCH_ARM, mode)
    if hasattr(emu, "ctl_set_cpu_model") and hasattr(unicorn, "UC_CPU_ARM_CORTEX_M3"):
        emu.ctl_set_cpu_model(unicorn.UC_CPU_ARM_CORTEX_M3)
    emu.mem_map(code_base, 0x00040000, unicorn.UC_PROT_ALL)
    emu.mem_map(data_base, 0x00010000, unicorn.UC_PROT_ALL)
    emu.mem_map(mmio_base, 0x00001000, unicorn.UC_PROT_ALL)
    emu.mem_write(code_base, image)
    emu.reg_write(UC_ARM_REG_SP, initial_sp)

    output: list[str] = []
    exit_code: list[int | None] = [None]
    fault: list[str] = []

    def on_mmio(uc, access, address, size, value, _user_data):
        if address == mmio_base:
            output.append(chr(value & 0xFF))
        elif address == mmio_base + 4:
            exit_code[0] = value & 0xFFFFFFFF
            uc.emu_stop()

    def on_invalid(uc, access, address, size, value, _user_data):
        fault.append(
            f"invalid memory access type={access} addr=0x{address:08x} "
            f"size={size} value=0x{value:x} pc=0x{uc.reg_read(UC_ARM_REG_PC):08x}"
        )
        return False

    emu.hook_add(unicorn.UC_HOOK_MEM_WRITE, on_mmio, begin=mmio_base, end=mmio_base + 0xFFF)
    emu.hook_add(unicorn.UC_HOOK_MEM_INVALID, on_invalid)
    try:
        # Keep bit 0 set so Unicorn enters Thumb state and clears it internally.
        emu.emu_start(reset_pc, 0, timeout=20_000_000, count=250_000_000)
    except UcError as exc:
        fault.append(f"Unicorn error: {exc}")
        fault.append(
            f"PC=0x{emu.reg_read(UC_ARM_REG_PC):08x} SP=0x{emu.reg_read(UC_ARM_REG_SP):08x}"
        )

    text = "".join(output)
    if text:
        print(text, end="")
    if fault:
        for line in fault:
            print(line, file=sys.stderr)
        return 3
    if exit_code[0] is None:
        print("simulation stopped without reaching the test exit", file=sys.stderr)
        return 3
    return int(exit_code[0])


if __name__ == "__main__":
    raise SystemExit(main())

