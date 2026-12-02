"""J20에서 받은 USBTEST 프레임의 속도와 무결성을 측정한다."""

import argparse
from concurrent.futures import ThreadPoolExecutor, wait
from contextlib import ExitStack, closing, contextmanager
from decimal import Decimal, InvalidOperation
import os
from pathlib import Path
import secrets
import signal
from struct import Struct
import sys
from threading import Event
from time import monotonic, sleep, thread_time

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from host.common.serial import SERIAL_MAP, is_j20, j20_serial_number, load_serial_map, open_serial_port
from scan_update_modules import (
    IDLE_APPS, ModeChangeError, SerialReader, apply_mode, format_module_codes, mode_label,
    prompt_choice, query_with_retry, registered_port_codes,
)


MAGIC = b"UBW1"
HEADER = Struct("<4sIIIII")
FRAME_SIZE = 512
KB_PER_BLOCK = Decimal(FRAME_SIZE) / 1000
MAX_BLOCKS_PER_SECOND = 8192
PAYLOAD = b"\xa5" * (FRAME_SIZE - HEADER.size)
START, DATA, END = 1, 2, 3
DEFAULT_SECONDS = 10
COMMAND_TIMEOUT = 2.0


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


def select_ports(ports, devices, *, non_interactive=False):
    j20 = sorted((port for port in ports if is_j20(port)), key=lambda port: port.device)
    if not j20:
        raise ValueError("연결된 J20 CDC 포트가 없습니다.")
    if devices:
        available = {os.path.normcase(os.path.realpath(port.device)): port.device for port in j20}
        selected = []
        for device in devices:
            actual = available.get(os.path.normcase(os.path.realpath(device)))
            if actual is None:
                raise ValueError(f"J20 CDC 포트를 찾을 수 없습니다 ({device}).")
            selected.append(actual)
        return list(dict.fromkeys(selected))

    if non_interactive or not sys.stdin.isatty():
        if len(j20) == 1:
            return [j20[0].device]
        raise ValueError("J20이 여러 대입니다. --port를 반복해 측정할 포트를 지정하세요.")
    choices = {str(i): port.device for i, port in enumerate(j20, 1)}
    serial_map, _ = load_serial_map(SERIAL_MAP, [])
    codes_by_serial = registered_port_codes(serial_map, 1)
    for number, port in zip(choices, j20):
        codes = format_module_codes(codes_by_serial.get(j20_serial_number(port.serial_number), ()), False)
        print(f"[{number}] {codes} | {port.device} | S/N {port.serial_number or 'N/A'}")
    choice = prompt_choice(
        "동시 측정할 번호 (예 1, 3 / all / Enter로 취소) > ", (*choices, "all"), multiple=True,
    )
    if choice == "all":
        return list(choices.values())
    return [choices[number] for number in choice.split(",")] if choice else []


def read_status(connection):
    reader = SerialReader(connection)
    connection.reset_input_buffer()
    if not query_with_retry(reader, b"STAT", "info", COMMAND_TIMEOUT):
        raise ModeChangeError("STAT 응답이 없습니다.")
    if "DWM3001CDK" not in reader.info["Device"].upper():
        raise ModeChangeError("DWM3001CDK 장치를 확인하지 못했습니다.")
    return reader


def saved_mode(reader):
    app = reader.app
    if app in IDLE_APPS:
        return "NONE", None
    if app == "SIMPLETX":
        return app, None
    if app != "LISTENER":
        raise ModeChangeError(f"자동 복원 대상 모드가 아닙니다 ({app}).")
    sync_master = reader.info.get("Sync Master")
    if not isinstance(sync_master, bool):
        if not query_with_retry(reader, b"SYNCM", "sync_master", COMMAND_TIMEOUT):
            raise ModeChangeError("동기 마스터 상태를 확인하지 못했습니다.")
        sync_master = reader.sync_master
    return app, sync_master


@contextmanager
def finish_without_interrupt():
    # USBTEST가 끝나고 보드 복원이 끝날 때까지 추가 Ctrl+C를 무시한다.
    previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        yield
    finally:
        signal.signal(signal.SIGINT, previous)


def restore_modes(prepared):
    failed = False
    for port, (connection, mode) in prepared.items():
        for _ in range(2):
            try:
                apply_mode(read_status(connection), mode, COMMAND_TIMEOUT)
            except (OSError, ModeChangeError) as error:
                problem = str(error)
            else:
                print(f"[{port}] 복원 확인 · {mode_label(*mode)}", flush=True)
                break
        else:
            print(f"[{port}] 복원 미확인 · 원래 모드 {mode_label(*mode)} · {problem}", file=sys.stderr)
            failed = True
    return failed


def measure(connection, seconds, rate):
    session = secrets.randbits(32)
    capture = Capture(session)
    connection.reset_input_buffer()
    command = f"USBTEST {seconds} {rate} {session}\r".encode("ascii")
    sent_at = monotonic()
    # Wait long enough for the blocking firmware command even if START is lost.
    deadline = sent_at + seconds + 8
    cpu_start = thread_time()
    try:
        if connection.write(command) != len(command):
            raise OSError("USBTEST 명령을 모두 보내지 못했습니다.")
        while monotonic() < deadline:
            capture.feed(connection.read(min(connection.in_waiting or 1, 65536)))
            if capture.result is not None:
                if capture.settings != (seconds, rate):
                    raise ValueError("펌웨어가 반환한 측정 설정이 요청과 다릅니다.")
                return capture, capture.finished - sent_at, thread_time() - cpu_start
    except OSError:
        # A write or read error can arrive after the device started USBTEST.
        sleep(max(0, deadline - monotonic()))
        raise

    if capture.started is None:
        raise TimeoutError("USBTEST 시작 응답이 없습니다. 지원 펌웨어와 J20 연결을 확인하세요.")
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


def measure_together(prepared, seconds, rate):
    started = Event()
    cancelled = Event()
    results, failures = {}, {}

    def worker(connection):
        started.wait()
        if not cancelled.is_set():
            return measure(connection, seconds, rate)

    with ThreadPoolExecutor(max_workers=len(prepared)) as pool:
        pending = {}
        try:
            for port, (connection, _) in prepared.items():
                pending[port] = pool.submit(worker, connection)
            started.set()
            for port, future in pending.items():
                try:
                    results[port] = future.result()
                except (OSError, ValueError) as error:
                    failures[port] = str(error)
        except KeyboardInterrupt:
            print("\n중단 요청 · 시작한 펌웨어 시험이 끝나면 원래 모드를 복원합니다.", flush=True)
            with finish_without_interrupt():
                if not started.is_set():
                    cancelled.set()
                    started.set()
                wait(pending.values())
            raise
        finally:
            cancelled.set()
            started.set()
    return results, failures


def benchmark(serial, ports, seconds, rate, record_sizes):
    with ExitStack() as stack:
        original = {}
        for port in ports:
            try:
                connection = stack.enter_context(closing(open_serial_port(
                    serial, port, timeout=0.05, write_timeout=1,
                )))
                reader = read_status(connection)
                mode = saved_mode(reader)
            except (OSError, ModeChangeError) as error:
                raise ModeChangeError(f"[{port}] 원래 모드를 확인할 수 없습니다. {error}") from error
            original[port] = reader, mode
            print(f"[{port}] 원래 모드 · {mode_label(*mode)}", flush=True)

        prepared = {}
        try:
            for port, (reader, mode) in original.items():
                # STOP이 실행됐어도 확인 응답을 놓칠 수 있으므로 먼저 복원 대상으로 남긴다.
                prepared[port] = reader.connection, mode
                try:
                    apply_mode(reader, ("NONE", None), COMMAND_TIMEOUT)
                except (OSError, ModeChangeError) as error:
                    raise ModeChangeError(f"[{port}] 테스트 모드 준비 실패. {error}") from error
            print(f"J20 {len(ports)}대 동시 측정 · {seconds}초 · "
                  + (f"포트당 {rate * KB_PER_BLOCK:.3f} KB/s 제한" if rate else "최대 속도"), flush=True)
            results, failures = measure_together(prepared, seconds, rate)
        finally:
            with finish_without_interrupt():
                restore_failed = restore_modes(prepared)

    for port in ports:
        if port in results:
            print(f"\n[{port}]")
            print_result(*results[port], record_sizes)
        else:
            print(f"[{port}] 측정 실패 · {failures[port]}", file=sys.stderr)
    successful = not restore_failed and not failures and all(
        capture.successful for capture, _, _ in results.values()
    )
    if len(ports) > 1 and successful:
        first_request = min(capture.finished - elapsed for capture, elapsed, _ in results.values())
        last_end = max(capture.finished for capture, _, _ in results.values())
        total = sum(capture.received * FRAME_SIZE for capture, _, _ in results.values())
        print(f"\n동시 합산 · {total:,} B · {units(total, last_end - first_request)}")
    print("\n전체 결과 · " + ("통과" if successful else "실패"))
    return 0 if successful else 1


def blocks_per_second(value):
    try:
        rate = Decimal(value)
    except InvalidOperation:
        raise argparse.ArgumentTypeError("KB/s를 숫자로 입력하세요.") from None
    if not rate.is_finite() or not 0 <= rate <= MAX_BLOCKS_PER_SECOND * KB_PER_BLOCK:
        raise argparse.ArgumentTypeError("송신 속도는 0~4194.304 KB/s 범위여야 합니다.")
    if 0 < rate < KB_PER_BLOCK:
        raise argparse.ArgumentTypeError("제한 속도는 0.512 KB/s 이상이어야 합니다.")
    # 펌웨어 단위인 블록/s로 내림해 요청한 속도를 넘지 않는다.
    return int(rate // KB_PER_BLOCK)


def main(argv=None):
    parser = argparse.ArgumentParser(description="DWM3001CDK J20 USB CDC 대역폭을 측정합니다.")
    parser.add_argument("--port", action="append", help="J20 시리얼 포트 (여러 대는 --port 반복)")
    parser.add_argument("--seconds", type=int, default=DEFAULT_SECONDS, metavar="1..30",
                        help=f"송신 시간 (기본 {DEFAULT_SECONDS}초)")
    parser.add_argument("--rate", type=blocks_per_second, default=0, metavar="KB/s",
                        help="포트당 송신 속도 제한 (1 KB = 1,000 B, 0은 최대 속도)")
    parser.add_argument("--non-interactive", action="store_true", help="포트 선택을 묻지 않습니다.")
    parser.add_argument("--imu-bytes", type=int, metavar="B", help="전송 형식 기준 IMU 1개 크기")
    parser.add_argument("--cir-bytes", type=int, metavar="B", help="전송 형식 기준 CIR 1개 크기")
    parser.add_argument("--position-bytes", type=int, metavar="B", help="전송 형식 기준 위치 레코드 1개 크기")
    args = parser.parse_args(argv)
    if not 1 <= args.seconds <= 30:
        parser.error("--seconds는 1~30 범위여야 합니다.")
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
        ports = select_ports(list_ports.comports(), args.port, non_interactive=args.non_interactive)
        if not ports:
            return 2
        return benchmark(serial, ports, args.seconds, args.rate, record_sizes)
    except (OSError, ValueError, ModeChangeError) as error:
        print(f"대역폭 시험 실패 · {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\n측정을 중단했습니다.")
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
