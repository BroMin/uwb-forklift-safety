"""Run the DWM3001CDK CIR path through the SDK's actual SPI staging buffers.

Pass an unstripped ELF. Requires unicorn and pyelftools as in check_sync_clock.py.
"""

from pathlib import Path
from random import Random
from struct import pack, unpack
import sys

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import (
    UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R1,
    UC_ARM_REG_R2, UC_ARM_REG_R3, UC_CPU_ARM_CORTEX_M4,
)


def verify(path, chunk=160):
    """Supply synthetic accumulator samples at the SPIM boundary, below QPlatform."""
    cpu = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    cpu.mem_map(0, 512 * 1024)
    cpu.mem_map(0x20000000, 128 * 1024)
    with Path(path).open("rb") as file:
        elf = ELFFile(file)
        symbols = {s.name: s for s in elf.get_section_by_name(".symtab").iter_symbols()}
        for segment in elf.iter_segments():
            if segment["p_type"] == "PT_LOAD" and segment["p_filesz"]:
                cpu.mem_write(segment["p_vaddr"], segment.data())

    chip, spi, dest = 0x2001d000, 0x2001d100, 0x2001d200
    cpu.mem_write(chip, pack("<I", spi))
    cpu.mem_write(spi, pack("<II", symbols["qplatform_uwb_spi_read"]["st_value"],
                            symbols["qplatform_uwb_spi_write"]["st_value"]))
    samples = Random(123).randbytes(6 * 1016)

    def transfer(cpu, address, size, context):
        tx, rx, n, m = unpack("<IIII", cpu.mem_read(cpu.reg_read(UC_ARM_REG_R1), 16))
        assert n == m and n <= min(symbols[key]["st_size"] for key in ("temp_tx_buf", "temp_rx_buf"))
        data = bytes(cpu.mem_read(tx, n))
        if data[0] & 0x80:
            writes.append(data)
        else:
            assert data[0] == 0x3a and writes[-1][:2] == b"\xfe\x20"
            offset = int.from_bytes(writes[-1][-4:], "little")
            assert offset == start + sum(reads)
            length = n - 2
            assert length % 6 == 0
            reads.append(length // 6)
            cpu.mem_write(rx, b"\xaa\xbb" + samples[offset * 6:offset * 6 + length])
        cpu.reg_write(UC_ARM_REG_R0, 0)
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

    addr = symbols["qspi_transceive"]["st_value"] & ~1
    cpu.hook_add(UC_HOOK_CODE, transfer, None, addr, addr)
    for count in (1, 31, 32, 33, 96, 159, 160, 161, 256, 975, 992, 1016):
        start = min(700, 1016 - count)
        reads, writes = [], []
        cpu.mem_write(dest - 1, b"\xa5" * (6 * count + 2))
        cpu.mem_write(0x2001fff8, pack("<II", count, 0))
        cpu.reg_write(UC_ARM_REG_SP, 0x2001fff8)
        cpu.reg_write(UC_ARM_REG_LR, 0x7fff1)
        cpu.reg_write(UC_ARM_REG_R0, chip)
        cpu.reg_write(UC_ARM_REG_R1, dest)
        cpu.reg_write(UC_ARM_REG_R2, 0)
        cpu.reg_write(UC_ARM_REG_R3, start)
        cpu.emu_start(symbols["ull_readcir"]["st_value"], 0x7fff0, count=500000)
        assert cpu.reg_read(UC_ARM_REG_PC) == 0x7fff0 and cpu.reg_read(UC_ARM_REG_R0) == 0
        assert reads == [min(chunk, count - i) for i in range(0, count, chunk)]
        assert len(writes) == 2 + 2 * len(reads)
        expected = samples[start * 6:(start + count) * 6]
        assert cpu.mem_read(dest - 1, 6 * count + 2) == b"\xa5" + expected + b"\xa5"
    print(f"CIR verified: 12 windows, {chunk} samples per chunk")


if __name__ == "__main__":
    verify(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 160)
