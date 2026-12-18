"""Run RX1's compiled ListenerTask against a DW3000 SYS_TIME latch.

python -m pip install unicorn pyelftools
python tests/firmware/check_sync_clock.py path/to/DWM3001CDK-CLI-FreeRTOS.elf
Use the unstripped DWM3001CDK build with its default 20 ms schedule.
"""

import sys
from pathlib import Path

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import (
    UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_LR, UC_ARM_REG_R0, UC_ARM_REG_R2, UC_CPU_ARM_CORTEX_M4,
)

MS = 249600
MASK = 0xffffffff
TXFRS = 0x80


def simulate(path, *, drop_first=False, master=True):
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
    cpu.reg_write(UC_ARM_REG_SP, 0x20020000)
    cpu.mem_write(symbols["g_sync_master"], bytes([master]))

    # Cross the 32-bit wrap during the first two Sync periods.
    now = (1 << 32) - 10 * MS
    # Observe after startup as in the scanner, so the first TX alone cannot pass.
    start = now + 100 * MS
    end = start + 5000 * MS
    latched = None
    targets = []
    reports = 0
    observed = 0
    target = None

    def call(cpu, address, size, name):
        nonlocal now, latched, reports, observed, target
        result = 0
        if name == "getListenerInfoPtr":
            result = 0x2001c000  # Empty RX ring.
        elif name == "qsignal_wait":
            now += cpu.reg_read(UC_ARM_REG_R2) * MS
            if now >= end:
                cpu.emu_stop()
            result = 1  # No RX notification.
        elif name == "dwt_readsystimestamphi32":
            if latched is None:
                latched = now & MASK
            result = latched
        elif name == "dwt_readsysstatuslo":
            now += MS // 20
            if not (drop_first and len(targets) == 1) and ((now - target) & MASK) < (1 << 31):
                result = TXFRS
        elif name == "dwt_setdelayedtrxtime":
            target = cpu.reg_read(UC_ARM_REG_R0)
            latched = None
        elif name == "dwt_starttx":
            targets.append(target)
            if now >= start:
                observed += 1
            latched = None
        elif name == "queue_wire":
            reports += 1
            result = 1
        elif name.startswith("dwt_") and name != "dwt_readtxtimestamp":
            latched = None  # SPI write, including SYS_STATUS with a zero mask.
        cpu.reg_write(UC_ARM_REG_R0, result)
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

    for name in (
        "getListenerInfoPtr", "qirq_lock", "qirq_unlock", "qsignal_wait", "queue_wire",
        "qplatform_uwb_interrupt_disable", "qplatform_uwb_interrupt_enable",
        "dwt_readsystimestamphi32", "dwt_readsysstatuslo", "dwt_writesysstatuslo",
        "dwt_setdelayedtrxtime", "dwt_starttx", "dwt_forcetrxoff", "dwt_rxenable",
        "dwt_writetxdata", "dwt_writetxfctrl", "dwt_readtxtimestamp",
    ):
        pc = symbols[name] & ~1
        cpu.hook_add(UC_HOOK_CODE, call, name, pc, pc)
    cpu.emu_start(symbols["ListenerTask"] | 1, 0, count=1500000)
    print(f"master={master} drop_first={drop_first} attempts_5s={observed} "
          f"total_attempts={len(targets)} total_reports={reports}")
    assert now >= end, "ListenerTask stalled"
    assert observed == (250 if master else 0)
    assert len(targets) == (255 if master else 0)
    assert reports == len(targets) - int(drop_first)
    assert all(((b - a) & MASK) == 20 * MS for a, b in zip(targets, targets[1:]))


if __name__ == "__main__":
    simulate(sys.argv[1])
    simulate(sys.argv[1], drop_first=True)
    simulate(sys.argv[1], master=False)
