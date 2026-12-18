"""Check the actual Cortex-M4 UW1 encoder, including wrap and queue rejection.

Run with the same dependencies as check_sync_clock.py and an unstripped ELF.
"""

from binascii import crc_hqx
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

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from host.common import telemetry as wire


def verify(path):
    """Exercise queue_wire in the DWM3001CDK image with a simulated open USB port."""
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

    # Older images have just the single-byte table. Keep them usable as baselines.
    if "crc16_slice" in symbols:
        table = symbols["crc16_slice"]
        expected = b"".join(pack("<H", crc_hqx(bytes([byte]) + bytes(n), 0))
                            for n in range(4) for byte in range(256))
        assert cpu.mem_read(table["st_value"], table["st_size"]) == expected
        print("CRC-16 verified: 1024 entries")

    def stub(cpu, address, size, result):
        cpu.reg_write(UC_ARM_REG_R0, result)
        cpu.reg_write(UC_ARM_REG_PC, cpu.reg_read(UC_ARM_REG_LR))

    for name in ("usb_report_session", "qmutex_lock", "qmutex_unlock", "NotifyFlushTask"):
        addr = symbols[name]["st_value"] & ~1
        cpu.hook_add(UC_HOOK_CODE, stub, int(name == "usb_report_session"), addr, addr)

    size = 16384
    ring = symbols["txHandle"]["st_value"] + symbols["txHandle"]["st_size"] - size
    random = Random(42)
    checks = 0
    cases = [(wire.RX, random.randbytes(n)) for n in range(22, 139)]
    cases += [(wire.TX, bytes(range(9))), (wire.ACCEL, b'\n}' * 101),
              (wire.CIR, b'\n}' * 3056), (wire.CIR, random.randbytes(6112)),
              (wire.CIR, bytes(976))]
    cases += [(wire.CIR, random.randbytes(16 + 6 * count))
              for count in (1, 31, 32, 33, 96, 159, 160, 161, 256, 1015)]
    cases += [(wire.ACCEL, random.randbytes(10 + 12 * count)) for count in range(1, 17)]
    # Put each escape in every lane, including groups that straddle the ring end.
    for byte in (b'\n', b'}'):
        for lane in range(8):
            group = b'\x00' * lane + byte + b'\xff' * (7 - lane)
            cases.append((wire.RX, group * 4 + group[:lane]))
    for i, (kind, payload) in enumerate(cases):
        header = wire.HEAD.pack(kind, len(payload))
        body = header + payload + pack("<H", crc_hqx(header + payload, 0xffff))
        quoted = body.replace(b'}', b'}]').replace(b'\n', b'}*')
        expected = b'\n' + wire.MAGIC + quoted + b'\n'
        # For an ordinary three-byte header, the payload starts eight bytes in.
        positions = [(size - 1 - (i % 37), depth) for depth in (0, 3800, size - 1)]
        if kind == wire.RX and 32 <= len(payload) < 40:
            positions += [(size - 8 - gap, 0) for gap in range(9)]
        for head, depth in positions:
            checks += 1
            tail = (head - depth) % size
            cpu.mem_write(ring - 4, pack("<HH", head, tail) + b'\xa5' * size)
            src = 0x2001d000 + i % 4
            cpu.mem_write(src, payload)
            for reg, value in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3),
                                  (kind, src, len(payload), 0)):
                cpu.reg_write(reg, value)
            cpu.reg_write(UC_ARM_REG_SP, 0x20020000)
            cpu.reg_write(UC_ARM_REG_LR, 0x7fff1)
            cpu.emu_start(symbols["queue_wire"]["st_value"], 0x7fff0, count=1000000)
            assert cpu.reg_read(UC_ARM_REG_PC) == 0x7fff0
            ok = depth == 0 or (depth == 3800 and kind in (wire.RX, wire.TX))
            assert cpu.reg_read(UC_ARM_REG_R0) == ok
            length = len(expected) if ok else 0
            assert unpack("<HH", cpu.mem_read(ring - 4, 4)) == ((head + length) % size, tail)
            data = bytes(cpu.mem_read(ring, size))
            rotated = data[head:] + data[:head]
            assert rotated[length:] == b'\xa5' * (size - length)
            if ok:
                assert rotated[:length] == expected
                assert wire.decode(rotated[1:length-1]) == bytes([kind]) + payload
    print(f"UW1 verified: {checks} cases")

    # Simulate a configured CDC port at the HAL boundary. Verify that a busy
    # endpoint leaves the tail untouched, then drain both sides of the wrap.
    for name, result in (("UsbGetState", 3), ("is_uart_allowed", 0)):
        addr = symbols[name]["st_value"] & ~1
        cpu.hook_add(UC_HOOK_CODE, stub, result, addr, addr)
    capacity = symbols["ubuf"]["st_size"]
    pending = symbols["tx_pending"]["st_value"]
    chunks = []

    def transmit(cpu, address, size, context):
        buf, n = cpu.reg_read(UC_ARM_REG_R1), cpu.reg_read(UC_ARM_REG_R2)
        assert buf == symbols["ubuf"]["st_value"] and 0 < n <= capacity
        chunks.append(bytes(cpu.mem_read(buf, n)))
        stub(cpu, address, size, status)

    addr = symbols["nrfx_usbd_ep_is_busy"]["st_value"] & ~1
    busy = False

    def endpoint(cpu, address, size, context):
        stub(cpu, address, size, int(busy))

    cpu.hook_add(UC_HOOK_CODE, endpoint, None, addr, addr)
    addr = symbols["app_usbd_cdc_acm_write"]["st_value"] & ~1
    status = 0
    cpu.hook_add(UC_HOOK_CODE, transmit, None, addr, addr)
    for length in (1, capacity - 1, capacity, capacity + 1, 1137, 3263, size - 1):
        payload = random.randbytes(length)
        tail = size - 7
        head = (tail + length) % size
        data = payload.ljust(size, b'\xa5')
        cpu.mem_write(ring - 4, pack("<HH", head, tail) + data[7:] + data[:7])
        chunks.clear()
        expected = [payload[i:i + capacity] for i in range(0, length, capacity)]
        for i in range(len(expected) + 2):
            cpu.mem_write(pending, bytes([i == 0]))
            cpu.reg_write(UC_ARM_REG_SP, 0x20020000)
            cpu.reg_write(UC_ARM_REG_LR, 0x7fff1)
            cpu.emu_start(symbols["flush_report_buf"]["st_value"], 0x7fff0, count=500000)
            assert cpu.reg_read(UC_ARM_REG_PC) == 0x7fff0
            assert chunks == expected[:i]
            consumed = min(i * capacity, length)
            assert unpack("<HH", cpu.mem_read(ring - 4, 4)) == (head, (tail + consumed) % size)
    print(f"USB flush verified: 7 lengths, {capacity} bytes per submission")

    # Exercise the real HAL. No completion arrives for a rejected submission.
    for failure in (8, 17):
        chunks.clear()
        payload = random.randbytes(1137)
        cpu.mem_write(ring - 4, pack("<HH", len(payload), 0) + payload)
        cpu.mem_write(pending, b'\x00')
        cpu.mem_write(symbols["ubuf"]["st_value"], b'X' * len(payload))
        for busy, status, calls, consumed in [(True, 0, 0, 0), (False, failure, 1, 0),
                                               (False, 0, 2, len(payload))]:
            cpu.reg_write(UC_ARM_REG_SP, 0x20020000)
            cpu.reg_write(UC_ARM_REG_LR, 0x7fff1)
            cpu.emu_start(symbols["flush_report_buf"]["st_value"], 0x7fff0, count=500000)
            assert cpu.reg_read(UC_ARM_REG_PC) == 0x7fff0
            assert chunks == [payload] * calls
            assert unpack("<HH", cpu.mem_read(ring - 4, 4)) == (len(payload), consumed)
            assert cpu.mem_read(pending, 1)[0] == int(consumed != 0)
            if busy:
                assert cpu.mem_read(symbols["ubuf"]["st_value"], len(payload)) == b'X' * len(payload)
    print("USB retry verified: busy endpoint, two rejection codes, intact payload")


if __name__ == "__main__":
    verify(sys.argv[1])
