"""J20에서 받은 USBTEST 프레임의 속도와 무결성을 측정한다."""

import argparse
from contextlib import closing
import os
from pathlib import Path
import secrets
from struct import Struct
import sys
from time import monotonic, process_time

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from host.common.serial import is_j20, open_serial_port


MAGIC = b"UBW1"
HEADER = Struct("<4sIIIII")
FRAME_SIZE = 512
PAYLOAD = b"\xa5" * (FRAME_SIZE - HEADER.size)
START, DATA, END = 1, 2, 3
DEFAULT_SECONDS = 10


class Capture:
    """CDC 청크에서 같은 세션의 프레임을 모으고 시퀀스를 검사한다."""

    def __init__(self, session, clock=monotonic):
        self.session = session
        self.clock = clock
        self.buffer = bytearray()
        self.settings = None
        self.started = self.finished = None
        self.next_sequence = self.received = 0
        self.corrupt = self.reordered = 0
        self.result = None

    def feed(self, chunk):
        self.buffer.extend(chunk)
        while self.result is None:
            start = self.buffer.find(MAGIC)
            if start < 0:
                # 다음 read에 이어질 수 있는 헤더 조각을 남긴다.
                del self.buffer[:max(0, len(self.buffer) - len(MAGIC) + 1)]
                return
            del self.buffer[:start]
            if len(self.buffer) < FRAME_SIZE:
                return

            _, session, kind, value, detail, busy = HEADER.unpack_from(self.buffer)
            if session != self.session or kind not in (START, DATA, END):
                del self.buffer[0]
                continue
            if self.buffer[HEADER.size:FRAME_SIZE] != PAYLOAD:
                self.corrupt += 1
                del self.buffer[0]
                continue

            del self.buffer[:FRAME_SIZE]
            if kind == START and self.started is None:
                self.settings = (value, detail)
                self.started = self.clock()
            elif self.started is not None and kind == DATA:
                if value < self.next_sequence:
                    self.reordered += 1
                else:
                    self.next_sequence = value + 1
                    self.received += 1
            elif self.started is not None and kind == END:
                self.result = (value, detail, busy)
                self.finished = self.clock()

    @property
    def missing(self):
        return self.result[0] - self.received

    @property
    def successful(self):
        sent, elapsed_ms, _ = self.result
        return (sent > 0 and elapsed_ms > 0 and self.next_sequence == sent
                and self.missing == self.corrupt == self.reordered == 0)


def select_port(ports, device, *, non_interactive=False):
    j20 = sorted((p for p in ports if is_j20(p)), key=lambda p: p.device)
    if device:
        key = os.path.normcase(os.path.realpath(device))
        for port in j20:
            if os.path.normcase(os.path.realpath(port.device)) == key:
                return port.device
        raise ValueError(f"J20 CDC 포트를 찾을 수 없습니다 ({device}).")
    if not j20:
        raise ValueError("연결된 J20 CDC 포트가 없습니다.")
    if len(j20) == 1:
        return j20[0].device
    if non_interactive or not sys.stdin.isatty():
        raise ValueError("J20이 여러 대입니다. --port로 측정할 포트를 지정하세요.")
    for i, port in enumerate(j20, 1):
        print(f"[{i}] {port.device} | S/N {port.serial_number or 'N/A'}")
    choice = input("측정할 포트 번호 (Enter로 취소) > ").strip()
    if not choice:
        return None
    if not choice.isascii() or not choice.isdigit() or not 1 <= int(choice) <= len(j20):
        raise ValueError("목록의 번호를 입력하세요.")
    return j20[int(choice) - 1].device


def measure(connection, seconds, rate):
    session = secrets.randbits(32)
    capture = Capture(session)
    connection.reset_input_buffer()
    command = f"USBTEST {seconds} {rate} {session}\r".encode("ascii")
    sent_at = monotonic()
    if connection.write(command) != len(command):
        raise OSError("USBTEST 명령을 모두 보내지 못했습니다.")

    cpu_start = process_time()
    waiting_for_start = True
    deadline = monotonic() + 4
    while monotonic() < deadline:
        capture.feed(connection.read(min(connection.in_waiting or 1, 65536)))
        if capture.started is not None and waiting_for_start:
            if capture.settings != (seconds, rate):
                raise ValueError("펌웨어가 반환한 측정 설정이 요청과 다릅니다.")
            waiting_for_start = False
            deadline = capture.started + seconds + 6
        if capture.result is not None:
            return capture, capture.finished - sent_at, process_time() - cpu_start

    if capture.started is None:
        raise TimeoutError("USBTEST 시작 응답이 없습니다. 지원 펌웨어와 J20 연결을 확인하고 보드를 STOP 상태로 두세요.")
    raise TimeoutError(f"펌웨어 종료 보고를 받지 못했습니다 (유효 블록 {capture.received:,}개 수신).")


def units(size, elapsed):
    if elapsed <= 0:
        return "측정 불가"
    return f"{size / elapsed / 1_000_000:.6f} MB/s ({size * 8 / elapsed / 1_000_000:.3f} Mbit/s)"


def print_result(capture, host_time, cpu_seconds, record_sizes):
    sent, elapsed_ms, busy = capture.result
    fw_time = elapsed_ms / 1000
    print(f"모듈   {sent:,}블록 · {sent * FRAME_SIZE:,} B · {fw_time:.3f}초")
    print(f"모듈 속도   {units(sent * FRAME_SIZE, fw_time)} · 큐 대기 {busy:,}회")
    print(f"호스트 {capture.received:,}유효 블록 · {host_time:.3f}초 · CPU {cpu_seconds:.3f}초")
    print(f"호스트 속도 {units(capture.received * FRAME_SIZE, host_time)}")
    loss = f"{capture.missing:,}" if capture.missing >= 0 and capture.next_sequence <= sent else "카운터 불일치"
    print(f"누락 {loss} · 손상 {capture.corrupt:,} · 중복/역순 {capture.reordered:,}")

    if not record_sizes:
        return
    if not capture.successful or host_time <= 0:
        print("레코드 수 추정 보류 · 유효한 무손실 측정이 필요합니다.")
        return

    bytes_per_second = capture.received * FRAME_SIZE / host_time
    print("Pi 수신 속도 기준 예상 수량 (J20 포트 1개)")
    for name, size in record_sizes.items():
        print(f"- {name} {size:,} B/개 · 단독 전송 시 {int(bytes_per_second / size):,}개/s")
    if len(record_sizes) > 1:
        combined_size = sum(record_sizes.values())
        print(f"- 각 종류 1개씩 같이 전송 · {combined_size:,} B/세트 · {int(bytes_per_second / combined_size):,}세트/s")


def main(argv=None):
    parser = argparse.ArgumentParser(description="DWM3001CDK J20 USB CDC 대역폭을 측정합니다.")
    parser.add_argument("--port", help="J20 시리얼 포트 (예 /dev/ttyACM1)")
    parser.add_argument("--seconds", type=int, default=DEFAULT_SECONDS, metavar="1..30",
                        help=f"송신 시간 (기본 {DEFAULT_SECONDS}초)")
    parser.add_argument("--rate", type=int, default=0, metavar="0..8192",
                        help="초당 블록 수 (512 B/블록, 0은 최대 속도)")
    parser.add_argument("--non-interactive", action="store_true", help="포트 선택을 묻지 않습니다.")
    parser.add_argument("--imu-bytes", type=int, metavar="B", help="전송 형식 기준 IMU 1개 크기")
    parser.add_argument("--cir-bytes", type=int, metavar="B", help="전송 형식 기준 CIR 1개 크기")
    parser.add_argument("--position-bytes", type=int, metavar="B", help="전송 형식 기준 위치 레코드 1개 크기")
    args = parser.parse_args(argv)
    if not 1 <= args.seconds <= 30 or not 0 <= args.rate <= 8192:
        parser.error("--seconds는 1~30, --rate는 0~8192 범위여야 합니다.")
    record_sizes = {name: size for name, size in (
        ("IMU", args.imu_bytes), ("CIR", args.cir_bytes), ("위치", args.position_bytes),
    ) if size is not None}
    if any(size <= 0 for size in record_sizes.values()):
        parser.error("레코드 크기는 양의 바이트 수여야 합니다.")

    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        print("J20 테스트에는 pyserial이 필요합니다.", file=sys.stderr)
        return 2

    try:
        port = select_port(list_ports.comports(), args.port, non_interactive=args.non_interactive)
        if port is None:
            return 2
        rate = f"{args.rate:,}블록/s" if args.rate else "최대"
        print(f"J20 {port} | {args.seconds}초 | {rate} | 블록 {FRAME_SIZE} B", flush=True)
        with closing(open_serial_port(serial, port, timeout=0.1, write_timeout=1)) as connection:
            capture, elapsed, cpu_seconds = measure(connection, args.seconds, args.rate)
        print_result(capture, elapsed, cpu_seconds, record_sizes)
        return 0 if capture.successful else 1
    except (OSError, ValueError, EOFError) as error:
        print(f"측정 실패 · {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\n측정을 중단했습니다.")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
