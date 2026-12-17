"""Exercise Sync-to-Blink timing on the compiled DWM3001CDK tag.

Run with the same dependencies and ELF as check_sync_clock.py.
"""

from pathlib import Path
from struct import pack
import sys

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import (
    UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R1,
    UC_CPU_ARM_CORTEX_M4,
)


def verify(path):
    cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    cpu.mem_map(0, 512 * 1024)
    cpu.mem_map(0x20000000, 128 * 1024)
    with Path(path).open("rb") as file:
        elf = ELFFile(file)
        symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        for segment in elf.iter_segments():
            if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
                cpu.mem_write(segment["p_vaddr"], segment.data())

    obs = 0x2001e000
    cpu.mem_write(symbols["tag_mac"], pack("<H", 2))
    cpu.mem_write(symbols["blink"], bytes.fromhex("41 88 00 26 00 ff ff"))
    rx = 2**32 - 249600  # A delay of 1000 us wraps the scheduled timestamp to 0.
    sequence = 0

    def hook(cpu, address, size, name):
        arg = cpu.reg_read(UC_ARM_REG_R0)
        result = 0
        if name == "dwt_readsysstatuslo":
            result = 0x80 if starts else 0x4000
        elif name == "dwt_readsystimestamphi32":
            result = now
        elif name == "dwt_getframelength":
            result = len(frame) + 2
        elif name == "dwt_readrxtimestamp":
            cpu.mem_write(arg, pack("<BI", 0, rx))
        elif name == "dwt_readrxdata":
            cpu.mem_write(arg, frame)
        elif name == "perf_tag_begin":
            result = obs
        elif name == "board_accel_hz":
            result = 400
        elif name == "board_accel_peek":
            cpu.mem_write(arg, pack("<IhhhH", 50, 1, 2, 3, 4))
            result = 1
        elif name == "board_accel_consume":
            consumed.append(arg)
        elif name == "dwt_setdelayedtrxtime":
            targets.append(arg)
        elif name == "dwt_starttx":
            starts.append(arg)
            result = int(reject)
        elif name == "dwt_writetxdata":
            assert cpu.mem_read(cpu.reg_read(UC_ARM_REG_R1) + 2, 1)[0] == sequence
        cpu.reg_write(UC_ARM_REG_R0, result)
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

    for name in ("dwt_rxenable", "dwt_setrxtimeout", "dwt_readsysstatuslo", "dwt_writesysstatuslo",
                 "dwt_readsystimestamphi32", "dwt_getframelength", "dwt_readrxtimestamp",
                 "dwt_readrxdata", "dwt_forcetrxoff", "xTaskGetTickCount", "perf_tag_begin",
                 "board_accel_hz", "board_accel_drops", "board_accel_peek", "board_accel_consume",
                 "dwt_setdelayedtrxtime", "dwt_starttx", "dwt_writetxdata", "dwt_writetxfctrl",
                 "dwt_readtxtimestamp", "perf_finish"):
        pc = symbols[name] & ~1
        cpu.hook_add(UC_HOOK_CODE, hook, name, pc, pc)

    # Delay, preparation time, radio rejection, expected TX modes, failure flags.
    cases = [(0, 700, False, [0], 0), (1, 1, False, [], 256 | 512),
             (500, 700, False, [], 256 | 512), (500, 100, True, [1], 256 | 1024),
             (1000, 500, False, [1], 0), (1999, 1000, False, [1], 0),
             (2000, 1500, False, [1], 0), (0, 500, True, [0], 256)]
    for i, (delay, elapsed, reject, modes, flags) in enumerate(cases, 1):
        starts, targets, consumed = [], [], []
        now = (rx + elapsed * 1248 // 5) & 0xffffffff
        frame = (pack("<BBBHHH", 0x41, 0x88, i, 0x26, 0xffff, 1) + pack(">BBI", 0xa7, 1, i)
                 + pack("<BBHHHHH", 0xa9, 1, i, 20, 400, 2, delay))
        cpu.mem_write(obs, bytes(192))
        cpu.reg_write(UC_ARM_REG_SP, 0x20020000)
        cpu.reg_write(UC_ARM_REG_LR, 0x7fff1)
        cpu.emu_start(symbols["simpletx_cycle"], 0x7fff0, count=100000)
        assert cpu.reg_read(UC_ARM_REG_PC) == 0x7fff0
        assert starts == modes, (i, starts)
        assert targets == ([(rx + delay * 1248 // 5) & 0xffffffff] if delay else [])
        assert int.from_bytes(cpu.mem_read(obs + 12, 4), "little") == flags
        assert consumed == ([] if flags else [1])
        if not flags:
            sequence += 1
        assert cpu.mem_read(symbols["blink"] + 2, 1)[0] == sequence
    print(f"Blink timing verified: {len(cases)} cases")


if __name__ == "__main__":
    verify(sys.argv[1])
