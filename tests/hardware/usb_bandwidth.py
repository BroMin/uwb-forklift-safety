"""J9 UART 또는 J20 USB CDC에서 받은 테스트 프레임의 속도와 무결성을 측정한다."""

import argparse
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor, wait
from contextlib import ExitStack, closing, contextmanager
import csv
from datetime import datetime, timezone
from decimal import Decimal, InvalidOperation
from math import isfinite
import os
from pathlib import Path
import secrets
import signal
from struct import Struct
import sys
from threading import Event
from time import monotonic, sleep, thread_time

ROOT = Path(__file__).resolve().parents[2]

if not __package__:
    sys.path.insert(0, str(ROOT))

from host.common.constants import BAUD
from host.common.serial import (
    SERIAL_MAP, is_j9, is_j20, j9_serial_number, j20_serial_number, load_serial_map, open_serial_port,
)
from host.scan_update_modules import (
    IDLE_APPS, ModeChangeError, SerialReader, apply_mode, format_module_codes, mode_label,
    prompt_choice, query_with_retry, registered_port_codes,
)


MAGIC = b"UBW1"
HEADER = Struct("<4sIIIII")
FRAME_SIZE = 512
KB_PER_BLOCK = Decimal(FRAME_SIZE) / 1000
WIRE_RATE_SIZE = 1 << 32
PAYLOAD = b"\xa5" * (FRAME_SIZE - HEADER.size)
START, DATA, END, BAUD_READY, BAUD_RESTORED = range(1, 6)
J9_BAUDRATES = (28800, 31250, 38400, 56000, 57600, 76800, 115200, BAUD, 250000, 460800, 921600, 1000000)
DEFAULT_SECONDS = 10
COMMAND_TIMEOUT = 2.0
COMMANDS = {"J9": "UARTTEST", "J20": "USBTEST"}
RESULT_DIR = ROOT / "data" / "usb_bandwidth"
SWEEP_COLUMNS = (
    "transport", "port", "requested_kb_s", "applied_kb_s", "seconds",
    "sent_blocks", "received_blocks", "lost_blocks", "lost_bytes", "loss_pct",
    "corrupt_blocks", "reordered_blocks", "tx_mb_s", "rx_mb_s", "queue_waits",
    "port_status", "trial_status", "error", "device_name", "aggregate_rx_mb_s", "baudrate",
)


class Capture:
    """CDC 청크에서 같은 세션의 프레임을 모으고 시퀀스를 검사한다."""

    def __init__(self, session, clock=monotonic, *, track_baudrate=False):
        """session (정수)에 맞는 프레임만 모은다. clock은 경과 시간 [s]을 제공하는 함수다."""
        self.session = session
        self.clock = clock
        self.buffer = bytearray()
        self.settings = None
        self.started = self.finished = None
        self.next_sequence = self.received = 0
        self.corrupt = self.reordered = 0
        self.result = None
        self.track_baudrate = track_baudrate
        self.ready_baudrate = self.restored_baudrate = None

    def feed(self, chunk):
        """chunk (bytes)에서 이번 시험의 프레임을 찾아 누락·손상·순서 상태를 갱신한다."""
        self.buffer.extend(chunk)
        kinds = (START, DATA, END, BAUD_READY, BAUD_RESTORED) if self.track_baudrate else (START, DATA, END)
        while self.result is None or (self.track_baudrate and self.restored_baudrate is None):
            start = self.buffer.find(MAGIC)
            if start < 0:
                #[1]: 다음 read에 이어질 수 있는 헤더 조각을 남긴다.
                del self.buffer[:max(0, len(self.buffer) - len(MAGIC) + 1)]
                return
            del self.buffer[:start]
            if len(self.buffer) < FRAME_SIZE:
                return

            _, session, kind, value, detail, busy = HEADER.unpack_from(self.buffer)
            if session != self.session or kind not in kinds:
                del self.buffer[0]
                continue
            if self.buffer[HEADER.size:FRAME_SIZE] != PAYLOAD:
                self.corrupt += 1
                del self.buffer[0]
                continue

            del self.buffer[:FRAME_SIZE]
            if kind == BAUD_READY and self.started is None:
                self.ready_baudrate = value
            elif kind == BAUD_RESTORED and self.result is not None:
                self.restored_baudrate = value
            elif kind == START and self.started is None and (not self.track_baudrate or self.ready_baudrate is not None):
                self.settings = (value, detail)
                self.started = self.clock()
            elif self.started is not None and self.result is None and kind == DATA:
                if value < self.next_sequence:
                    self.reordered += 1
                else:
                    self.next_sequence = value + 1
                    self.received += 1
            elif self.started is not None and self.result is None and kind == END:
                self.result = (value, detail, busy)
                self.finished = self.clock()

    @property
    def missing(self):
        """펌웨어가 보냈다고 보고한 블록 수에서 정상 수신 개수를 뺀다."""
        return self.result[0] - self.received

    @property
    def valid_counts(self):
        """수신 블록 수와 마지막 번호가 펌웨어 종료 보고 범위에 있는지 확인한다."""
        return self.missing >= 0 and self.next_sequence <= self.result[0]

    @property
    def loss_pct(self):
        """누락 블록 비율 [%]을 구한다. 유효한 종료 보고를 얻은 뒤 호출한다."""
        sent = self.result[0]
        return self.missing * 100 / sent if self.valid_counts and sent > 0 else None

    @property
    def successful(self):
        """손실·손상·순서 오류 없이 측정을 완료했는지 확인한다."""
        sent, elapsed_ms, _ = self.result
        return (sent > 0 and elapsed_ms > 0 and self.next_sequence == sent
                and self.missing == self.corrupt == self.reordered == 0)


def registered_device_names(ports, transport, serial_map=None):
    """ports (시리얼 포트 목록)를 transport (J9 또는 J20)의 등록 코드로 표시한다."""
    matches, normalize, index = (is_j9, j9_serial_number, 0) if transport == "J9" else (is_j20, j20_serial_number, 1)
    if serial_map is None:
        serial_map, _ = load_serial_map(SERIAL_MAP, [])
    codes_by_serial = registered_port_codes(serial_map, index)
    return {port.device: format_module_codes(codes, False) for port in ports
            if matches(port) and (codes := codes_by_serial.get(normalize(port.serial_number)))}


def registered_j20_ports(ports, serial_map):
    """등록표에서 양쪽 일련번호가 서로 유일하게 대응하는 포트만 찾는다."""
    j9_pairs = defaultdict(set)
    j20_pairs = defaultdict(set)
    for j9, j20 in serial_map.values():
        if j9 and j20:
            j9_pairs[j9].add(j20)
            j20_pairs[j20].add(j9)
    connected_j9, connected_j20 = defaultdict(list), defaultdict(list)
    for port in ports:
        if is_j9(port) and (number := j9_serial_number(port.serial_number)):
            connected_j9[number].append(port.device)
        elif is_j20(port) and (number := j20_serial_number(port.serial_number)):
            connected_j20[number].append(port.device)

    result = {}
    for j9, devices in connected_j9.items():
        candidates = j9_pairs.get(j9, ())
        if len(devices) == len(candidates) == 1:
            j20, = candidates
            if len(j20_pairs[j20]) == len(connected_j20[j20]) == 1:
                result[devices[0]] = connected_j20[j20][0]
    return result


def select_ports(ports, devices, *, transport="J20", non_interactive=False, device_names=None):
    """ports (포트 목록)에서 devices에 지정했거나 사용자가 선택한 측정 포트를 반환한다."""
    matches = is_j9 if transport == "J9" else is_j20
    available_ports = sorted((port for port in ports if matches(port)), key=lambda port: port.device)
    if not available_ports:
        raise ValueError(f"연결된 {transport} 시리얼 포트가 없습니다.")
    if devices:
        available = {os.path.normcase(os.path.realpath(port.device)): port.device for port in available_ports}
        selected = []
        for device in devices:
            actual = available.get(os.path.normcase(os.path.realpath(device)))
            if actual is None:
                raise ValueError(f"{transport} 시리얼 포트를 찾을 수 없습니다 ({device}).")
            selected.append(actual)
        return list(dict.fromkeys(selected))

    if non_interactive or not sys.stdin.isatty():
        if len(available_ports) == 1:
            return [available_ports[0].device]
        raise ValueError(f"{transport} 포트가 여러 개입니다. --port를 반복해 지정하세요.")
    choices = {str(i): port.device for i, port in enumerate(available_ports, 1)}
    if device_names is None:
        device_names = registered_device_names(available_ports, transport)
    for number, port in zip(choices, available_ports):
        print(f"[{number}] {device_names.get(port.device, 'N/A')} | {port.device} | S/N {port.serial_number or 'N/A'}")
    choice = prompt_choice(
        f"{transport} 동시 측정할 번호 (예 1, 3 / all / Enter로 취소) > ", (*choices, "all"), multiple=True,
    )
    if choice == "all":
        return list(choices.values())
    return [choices[number] for number in choice.split(",")] if choice else []


def read_status(connection, *, allow_no_response=False):
    """connection (열린 시리얼 연결)의 STAT 응답을 읽는다."""
    reader = SerialReader(connection)
    connection.reset_input_buffer()
    if not query_with_retry(reader, b"STAT", "info", COMMAND_TIMEOUT):
        if allow_no_response:
            return None
        raise ModeChangeError("STAT 응답이 없습니다.")
    if "DWM3001CDK" not in reader.info["Device"].upper():
        raise ModeChangeError("DWM3001CDK 장치를 확인하지 못했습니다.")
    return reader


def read_original_status(serial, stack, connection, j20_port, *, try_j20):
    """connection에서 원래 모드를 읽고 필요하면 j20_port (장치 경로)를 제어에 사용한다."""
    reader = read_status(connection, allow_no_response=try_j20)
    if reader is not None:
        return reader
    if not j20_port:
        raise ModeChangeError("STAT 응답이 없습니다. 일련번호표에 유일하게 대응하는 J20 포트가 연결돼 있지 않습니다.")
    try:
        j20 = stack.enter_context(closing(open_serial_port(serial, j20_port, timeout=0.05, write_timeout=1)))
        return read_status(j20)
    except (OSError, ModeChangeError) as error:
        raise ModeChangeError(f"등록된 J20 [{j20_port}] 확인 실패. {error}") from error


def saved_mode(reader):
    """reader (SerialReader)의 현재 앱과 동기 마스터 설정을 복원할 명령으로 바꾼다."""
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
    #[1]: 시험 송신과 보드 복원이 끝날 때까지 추가 Ctrl+C를 무시한다.
    """측정 종료와 모드 복원 중 추가 SIGINT 처리를 잠시 멈춘다."""
    previous = signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        yield
    finally:
        signal.signal(signal.SIGINT, previous)


def send_uart_route(connection, enabled):
    """connection (제어용 시리얼)에 enabled (bool)에 따른 UART 명령을 보낸다."""
    command = b"UART 1\r" if enabled else b"UART 0\r"
    if connection.write(command) != len(command):
        raise OSError("UART 전환 명령을 모두 보내지 못했습니다.")


def restore_modes(prepared, switched):
    """prepared (준비된 포트들)에서 switched로 표시된 모드를 되돌린다."""
    failed = False
    for port, (connection, mode) in prepared.items():
        for _ in range(2):
            try:
                if port in switched:
                    #[1]: J20은 출력이 J9으로 향할 때도 명령을 받는다.
                    connection = switched[port]
                    send_uart_route(connection, False)
                apply_mode(read_status(connection), mode, COMMAND_TIMEOUT)
            except (OSError, ModeChangeError) as error:
                problem = str(error)
            else:
                print(f"[{port}] 복원 확인 · {mode_label(*mode)}", flush=True)
                break
        else:
            route = "J20 출력 및 " if port in switched else ""
            print(f"[{port}] 복원 미확인 · {route}원래 모드 {mode_label(*mode)} · {problem}", file=sys.stderr)
            failed = True
    return failed


def measure(connection, seconds, rate, *, transport="J20", baudrate=None):
    """connection (테스트 포트)에서 seconds초 동안 rate (블록/s) 조건의 수신을 측정한다."""
    session = secrets.randbits(32)
    switch_baud = baudrate is not None and baudrate != BAUD
    capture = Capture(session, track_baudrate=switch_baud)
    connection.reset_input_buffer()
    name = COMMANDS[transport]
    baud_arg = f" {baudrate}" if switch_baud else ""
    command = f"{name} {seconds} {rate} {session}{baud_arg}\r".encode("ascii")
    sent_at = monotonic()
    #[1]: Allow for all firmware queue timeouts, including the temporary baud handshake.
    deadline = sent_at + seconds + (18 if switch_baud else 10 if transport == "J9" else 8)
    cpu_start = thread_time()
    cpu_elapsed = None
    rate_switched = False
    try:
        if connection.write(command) != len(command):
            raise OSError(f"{name} 명령을 모두 보내지 못했습니다.")
        while monotonic() < deadline:
            capture.feed(connection.read(min(connection.in_waiting or 1, 65536)))
            if switch_baud and not rate_switched and capture.ready_baudrate is not None:
                if capture.ready_baudrate != baudrate:
                    raise ValueError("펌웨어가 응답한 전환 baud rate가 요청과 다릅니다.")
                connection.baudrate = baudrate
                rate_switched = True
            if capture.result is None:
                continue
            if capture.settings != (seconds, rate):
                raise ValueError("펌웨어가 반환한 측정 설정이 요청과 다릅니다.")
            if cpu_elapsed is None:
                cpu_elapsed = thread_time() - cpu_start
                if switch_baud:
                    connection.baudrate = BAUD
            if not switch_baud or capture.restored_baudrate == BAUD:
                start_time = capture.started if baudrate is not None else sent_at
                return capture, capture.finished - start_time, cpu_elapsed
    except (OSError, ValueError) as error:
        #[1]: The device may still be transmitting before it restores the baseline baud.
        if switch_baud or isinstance(error, OSError):
            sleep(max(0, deadline - monotonic()))
        raise
    finally:
        if switch_baud and connection.baudrate != BAUD:
            connection.baudrate = BAUD

    if switch_baud and not rate_switched:
        raise TimeoutError(f"{baudrate} baud 전환 응답이 없습니다. baud 스윕 지원 펌웨어를 확인하세요.")
    if capture.started is None:
        raise TimeoutError(f"{name} 시작 응답이 없습니다. 지원 펌웨어와 {transport} 연결을 확인하세요.")
    if capture.result is not None:
        raise TimeoutError(f"장치가 기본 {BAUD} baud로 복원됐는지 확인하지 못했습니다.")
    raise TimeoutError(f"펌웨어 종료 보고를 받지 못했습니다 (유효 블록 {capture.received:,}개 수신).")


def units(size, elapsed):
    """size (바이트)와 elapsed (초)를 받아 MB/s와 Mbit/s를 계산한다."""
    if elapsed <= 0:
        return "측정 불가"
    return f"{size / elapsed / 1_000_000:.6f} MB/s ({size * 8 / elapsed / 1_000_000:.3f} Mbit/s)"


def print_result(capture, host_time, cpu_seconds, record_sizes, *, transport="J20"):
    """capture (측정 결과), 경과 시간 [s], CPU 시간 [s]과 데이터 크기 [B]를 출력한다."""
    sent, elapsed_ms, busy = capture.result
    fw_time = elapsed_ms / 1000
    loss_pct = capture.loss_pct
    loss_rate = f"{loss_pct:.6f}%" if loss_pct is not None else "계산 불가"
    print(f"실측 송신 {units(sent * FRAME_SIZE, fw_time)} · "
          f"실측 수신 {units(capture.received * FRAME_SIZE, host_time)} · 유실률 {loss_rate}")
    print(f"모듈   {sent:,}블록 · {sent * FRAME_SIZE:,} B · {fw_time:.3f}초 · 큐 대기 {busy:,}회")
    print(f"호스트 {capture.received:,}유효 블록 · {host_time:.3f}초 · CPU {cpu_seconds:.3f}초")
    loss = f"{capture.missing:,}" if capture.valid_counts else "카운터 불일치"
    print(f"누락 {loss} · 손상 {capture.corrupt:,} · 중복/역순 {capture.reordered:,}")

    if not record_sizes:
        return
    if not capture.successful or host_time <= 0:
        print("레코드 수 추정 보류 · 유효한 무손실 측정이 필요합니다.")
        return

    bytes_per_second = capture.received * FRAME_SIZE / host_time
    print(f"Pi 수신 속도 기준 예상 수량 ({transport} 포트 1개)")
    for name, size in record_sizes.items():
        print(f"- {name} {size:,} B/개 · 단독 전송 시 {int(bytes_per_second / size):,}개/s")
    if len(record_sizes) > 1:
        combined_size = sum(record_sizes.values())
        print(f"- 각 종류 1개씩 같이 전송 · {combined_size:,} B/세트 · {int(bytes_per_second / combined_size):,}세트/s")


def measure_together(prepared, seconds, rate, *, transport="J20", baudrate=None):
    """prepared (테스트 준비가 끝난 포트들)에서 같은 전송 조건으로 동시에 측정한다."""
    started = Event()
    cancelled = Event()
    results, failures = {}, {}
    baud_option = {} if baudrate is None else {"baudrate": baudrate}

    def worker(connection):
        """connection (시리얼 포트)이 동시 시작 지점에 도착하면 측정을 시작한다."""
        started.wait()
        if not cancelled.is_set():
            return measure(connection, seconds, rate, transport=transport, **baud_option)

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


def combined_receive(results, successful):
    """results (포트별 측정 결과)에서 전체 수신 속도 [MB/s]를 구한다."""
    if not successful or len(results) < 2:
        return None
    first_request = min(capture.finished - elapsed for capture, elapsed, _ in results.values())
    last_end = max(capture.finished for capture, _, _ in results.values())
    total = sum(capture.received for capture, _, _ in results.values()) * FRAME_SIZE
    return total, last_end - first_request


def report_trial(ports, results, failures, record_sizes, transport, *, aggregate):
    """ports의 결과와 실패 사유를 출력하고, 선택 시 합산 결과를 표시한다."""
    for port in ports:
        if port in results:
            print(f"\n[{port}]")
            print_result(*results[port], record_sizes, transport=transport)
        else:
            print(f"[{port}] 측정 실패 · {failures[port]}", file=sys.stderr)
    if aggregate is not None:
        size, elapsed = aggregate
        print(f"\n동시 합산 · {size:,} B · {units(size, elapsed)}")


def write_trial(writer, ports, results, failures, transport, seconds, requested, rate, successful,
                *, device_names, aggregate, baudrate=None):
    """writer (CSV 기록기)에 각 포트의 요청값·실측값·실패 사유를 쓴다."""
    for index, port in enumerate(ports):
        row = {
            "transport": transport, "port": port, "requested_kb_s": "" if requested is None else f"{requested:f}",
            "baudrate": "" if baudrate is None else baudrate,
            "applied_kb_s": f"{rate * KB_PER_BLOCK:.3f}", "seconds": seconds,
            "trial_status": "passed" if successful else "failed",
            "device_name": device_names.get(port, ""),
        }
        if index == 0 and aggregate is not None:
            size, elapsed = aggregate
            if elapsed > 0:
                row["aggregate_rx_mb_s"] = f"{size / elapsed / 1_000_000:.6f}"
        if port in results:
            capture, host_time, _ = results[port]
            sent, elapsed_ms, busy = capture.result
            loss_pct = capture.loss_pct
            row.update(
                sent_blocks=sent, received_blocks=capture.received,
                lost_blocks=capture.missing if capture.valid_counts else "",
                lost_bytes=capture.missing * FRAME_SIZE if capture.valid_counts else "",
                loss_pct=f"{loss_pct:.6f}" if loss_pct is not None else "",
                corrupt_blocks=capture.corrupt, reordered_blocks=capture.reordered, queue_waits=busy,
                tx_mb_s=f"{sent * FRAME_SIZE / elapsed_ms / 1000:.6f}" if elapsed_ms > 0 else "",
                rx_mb_s=f"{capture.received * FRAME_SIZE / host_time / 1_000_000:.6f}" if host_time > 0 else "",
                port_status="passed" if capture.successful else "failed",
                error="" if capture.valid_counts else "invalid frame counts",
            )
        else:
            row.update(port_status="error", error=failures[port])
        writer.writerow(row)


def save_sweep_plot(path):
    """Plot per-port and combined throughput from a sweep CSV."""
    if path.suffix.lower() != ".csv":
        raise ValueError("CSV 파일을 지정하세요.")

    tx_loss, rx_loss, requested_tx = {}, {}, {}
    labels, trials = {}, {}
    baud_plot = False
    with path.open(encoding="utf-8-sig", newline="") as source:
        rows = csv.DictReader(source)
        if not {"port", "tx_mb_s", "rx_mb_s", "loss_pct"}.issubset(rows.fieldnames or ()):
            raise ValueError("그래프에 필요한 포트·송수신 속도·유실률 열이 없습니다.")
        for row in rows:
            port = row["port"]
            if not port:
                continue
            labels[port] = row.get("device_name") or labels.get(port, port)
            try:
                tx = float(row["tx_mb_s"])
            except (TypeError, ValueError):
                continue
            if not isfinite(tx) or tx < 0:
                continue

            baudrate = row.get("baudrate")
            try:
                setting = float(baudrate or row.get("requested_kb_s") or 0)
            except ValueError:
                setting = 0
            if isfinite(setting) and setting > 0:
                baud_plot |= bool(baudrate)
                requested_tx.setdefault(port, []).append((setting, tx * 1000))
                try:
                    sent = int(row.get("sent_blocks") or "")
                    lost = int(row.get("lost_blocks") or "")
                except ValueError:
                    pass
                else:
                    if 0 <= lost <= sent:
                        trials.setdefault(setting, {})[port] = (tx, sent, lost)

            try:
                rx, loss = float(row["rx_mb_s"]), float(row["loss_pct"])
            except (TypeError, ValueError):
                continue
            if isfinite(rx) and rx >= 0 and 0 <= loss <= 100:
                tx_loss.setdefault(port, []).append((tx, loss))
                rx_loss.setdefault(port, []).append((rx, loss))

    combined_loss = []
    if len(labels) > 1:
        for trial in trials.values():
            if trial.keys() != labels.keys():
                continue
            sent = sum(sample[1] for sample in trial.values())
            if sent:
                tx = sum(sample[0] for sample in trial.values())
                lost = sum(sample[2] for sample in trial.values())
                combined_loss.append((tx, 100 * lost / sent))
    if not (tx_loss or requested_tx or combined_loss):
        raise ValueError("그래프로 그릴 유효한 측정 행이 없습니다.")

    #[1]: FigureCanvasAgg renders to a file on a Pi without a desktop session.
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from matplotlib.lines import Line2D
    from matplotlib.ticker import StrMethodFormatter

    fig = Figure(figsize=(11, 8), dpi=150, constrained_layout=True)
    FigureCanvasAgg(fig)
    fig.suptitle("J9 UART baud rate sweep" if baud_plot else "Serial bandwidth sweep")
    (tx_axis, rx_axis), (combined_axis, requested_axis) = fig.subplots(2, 2)
    rx_axis.sharey(tx_axis)
    panels = (
        (tx_axis, tx_loss, "Measured TX vs. block loss", "Measured TX (MB/s)", "Missing blocks (%)"),
        (rx_axis, rx_loss, "Measured RX vs. block loss", "Measured RX (MB/s)", "Missing blocks (%)"),
        (combined_axis, {None: combined_loss}, "Combined TX vs. block loss",
         "Combined measured TX (MB/s)", "Missing blocks (%)"),
        (requested_axis, requested_tx, "Baud rate vs. measured TX" if baud_plot else "Requested vs. measured TX",
         "UART baud rate" if baud_plot else "Requested TX (KB/s)", "Measured TX (KB/s)"),
    )

    colors = {port: f"C{index % 10}" for index, port in enumerate(labels)}
    device_handles = [Line2D([], [], color=colors[port], marker="o", markersize=4, label=label)
                      for port, label in labels.items()]
    for axis, points, title, xlabel, ylabel in panels:
        plotted = False
        for port, series in points.items():
            if series:
                x, y = zip(*sorted(series))
                axis.plot(x, y, marker="o", markersize=4, linewidth=1.2, alpha=0.85,
                          color=colors.get(port, "0.25"), clip_on=False)
                plotted = True
        axis.set(title=title, xlabel=xlabel, ylabel=ylabel, xlim=(0, None))
        axis.ticklabel_format(axis="x", style="plain", useOffset=False)
        axis.grid(alpha=0.28)
        if not plotted:
            message = "Requires a complete multi-port sweep" if axis is combined_axis else "No measurement data"
            axis.text(0.5, 0.5, message, transform=axis.transAxes, ha="center", va="center", color="0.35")

    for axis in (tx_axis, combined_axis):
        axis.set_ylim(0, min(105, max(1, axis.get_ylim()[1])))
    for axis in (tx_axis, rx_axis):
        axis.legend(handles=device_handles, title="Port", loc="best", fontsize="small")
    #[2]: The combined curve uses all listed devices together.
    participants = [Line2D([], [], linestyle="none", label=label) for label in labels.values()]
    combined_axis.legend(handles=participants, title="Port", loc="best", fontsize="small",
                         handlelength=0, handletextpad=0)

    if baud_plot:
        requested_axis.xaxis.set_major_formatter(StrMethodFormatter("{x:,.0f}"))
    if requested_tx:
        x_limit = requested_axis.get_xlim()[1]
        y_limit = requested_axis.get_ylim()[1]
        if baud_plot:
            ideal_tx = x_limit / 10_000  # 8N1 uses ten wire bits per byte.
            label = "Nominal 8N1 limit"
        else:
            x_limit = ideal_tx = max(x_limit, y_limit)
            label = "Ideal (y = x)"
        ideal, = requested_axis.plot([0, x_limit], [0, ideal_tx], "--", color="0.35", linewidth=1,
                                     label=label, zorder=1)
        requested_axis.set(xlim=(0, x_limit), ylim=(0, max(y_limit, ideal_tx)))
        requested_axis.ticklabel_format(axis="y", style="plain", useOffset=False)
        device_handles.append(ideal)
    requested_axis.legend(handles=device_handles, title="Port", loc="best", fontsize="small")

    image = path.with_suffix(".png")
    fig.savefig(image)
    return image


def benchmark(serial, ports, seconds, rate, record_sizes, *, transport="J20", sweep=(), baud_sweep=(),
              device_names=None, j20_ports=None):
    """serial 모듈과 ports를 사용해 측정 조건별 시험을 실행하고 장치 모드를 복원한다."""
    device_names = device_names or {}
    j20_ports = j20_ports or {}
    is_sweep = bool(sweep or baud_sweep)
    with ExitStack() as stack:
        original = {}
        for port in ports:
            try:
                connection = stack.enter_context(closing(open_serial_port(
                    serial, port, timeout=0.05, write_timeout=1,
                )))
                reader = read_original_status(serial, stack, connection, j20_ports.get(port),
                                              try_j20=transport == "J9")
                mode = saved_mode(reader)
            except (OSError, ModeChangeError) as error:
                raise ModeChangeError(f"[{port}] 원래 모드를 확인할 수 없습니다. {error}") from error
            original[port] = connection, reader, mode
            print(f"[{port}] 원래 모드 · {mode_label(*mode)}", flush=True)

        if is_sweep:
            RESULT_DIR.mkdir(parents=True, exist_ok=True)
            stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S_%fZ")
            path = RESULT_DIR / f"{transport.lower()}_{stamp}.csv"
            log = stack.enter_context(path.open("x", newline="", encoding="utf-8"))
            writer = csv.DictWriter(log, fieldnames=SWEEP_COLUMNS)
            writer.writeheader()
            log.flush()
            print(f"CSV 기록 · {path}", flush=True)

        all_trials_ok = True
        best = {}
        prepared = {}
        switched = {}
        try:
            for port, (connection, reader, mode) in original.items():
                #[1]: STOP이 실행됐어도 확인 응답을 놓칠 수 있으므로 먼저 복원 대상으로 남긴다.
                prepared[port] = reader.connection, mode
                try:
                    apply_mode(reader, ("NONE", None), COMMAND_TIMEOUT)
                    if reader.connection is not connection:
                        switched[port] = reader.connection
                        send_uart_route(reader.connection, True)
                        read_status(connection)
                        prepared[port] = connection, mode
                        print(f"[{port}] J20 → J9 출력 전환 확인", flush=True)
                except (OSError, ModeChangeError) as error:
                    detail = "J20 → J9 출력 전환 실패" if port in switched else "테스트 모드 준비 실패"
                    raise ModeChangeError(f"[{port}] {detail}. {error}") from error
            if baud_sweep:
                total = len(baud_sweep)
                trials = ((None, 0, baudrate) for baudrate in baud_sweep)
            elif sweep:
                total = sweep[2]
                trials = ((requested, trial_rate, None) for requested, trial_rate in sweep_trials(sweep))
            else:
                total = 1
                trials = ((None, rate, None),)
            for i, (requested, trial_rate, baudrate) in enumerate(trials, 1):
                if is_sweep:
                    setting = f"{baudrate:,} baud" if baudrate is not None else f"{requested:f} KB/s"
                    print(f"\n[{i}/{total}] 요청 {setting}", flush=True)
                limit = f"포트당 {trial_rate * KB_PER_BLOCK:.3f} KB/s 제한" if trial_rate else "최대 속도"
                print(f"{transport} {len(ports)}대 동시 측정 · {seconds}초 · {limit}", flush=True)
                baud_option = {} if baudrate is None else {"baudrate": baudrate}
                results, failures = measure_together(prepared, seconds, trial_rate,
                                                    transport=transport, **baud_option)
                trial_ok = not failures and all(capture.successful for capture, _, _ in results.values())
                all_trials_ok &= trial_ok
                if is_sweep:
                    aggregate = combined_receive(results, trial_ok)
                    write_trial(writer, ports, results, failures, transport, seconds, requested, trial_rate, trial_ok,
                                device_names=device_names, aggregate=aggregate, baudrate=baudrate)
                    log.flush()
                    report_trial(ports, results, failures, record_sizes, transport, aggregate=aggregate)
                    print("속도별 결과 · " + ("통과" if trial_ok else "실패"))
                    if trial_ok and all(host_time > 0 for _, host_time, _ in results.values()):
                        for port, (capture, host_time, _) in results.items():
                            sent, elapsed_ms, _ = capture.result
                            tx_bps = sent * FRAME_SIZE * 1000 / elapsed_ms
                            if port not in best or tx_bps > best[port][0]:
                                best[port] = tx_bps, capture.received * FRAME_SIZE / host_time, setting
                if failures:
                    if is_sweep and i < total:
                        print("포트 응답 실패 · 남은 속도 시험을 중단합니다.", file=sys.stderr)
                    break
        finally:
            with finish_without_interrupt():
                restore_failed = restore_modes(prepared, switched)

    successful = all_trials_ok and not restore_failed
    if is_sweep:
        try:
            image = save_sweep_plot(path)
            print(f"그래프 저장 · {image}")
        except ImportError:
            print("그래프 생략 · matplotlib을 설치한 뒤 --plot-csv로 다시 그릴 수 있습니다.", file=sys.stderr)
        except (OSError, ValueError) as error:
            print(f"그래프 생략 · {error}", file=sys.stderr)
    if not is_sweep:
        report_trial(ports, results, failures, record_sizes, transport,
                     aggregate=combined_receive(results, successful))
    elif best:
        print("\n무손실 최고 실측값 · 선택한 포트가 모두 통과한 시험 기준")
        for port, (tx_bps, rx_bps, setting) in best.items():
            print(f"[{port}] 송신 {tx_bps / 1_000_000:.6f} MB/s · 수신 {rx_bps / 1_000_000:.6f} MB/s"
                  f" · 요청 {setting}")
    else:
        print("\n모든 선택 포트의 무손실 최고 실측값을 확인하지 못했습니다.")
    print("\n전체 결과 · " + ("통과" if successful else "실패"))
    return 0 if successful else 1


def parse_rate(value):
    """value (str)를 펌웨어가 표현할 수 있는 속도 [KB/s]로 읽는다."""
    try:
        rate = Decimal(value)
    except InvalidOperation:
        raise argparse.ArgumentTypeError("KB/s를 숫자로 입력하세요.") from None
    if not rate.is_finite() or rate < 0:
        raise argparse.ArgumentTypeError("송신 속도는 0 이상의 유한한 값이어야 합니다.")
    if rate >= WIRE_RATE_SIZE * KB_PER_BLOCK:
        raise argparse.ArgumentTypeError("송신 속도가 펌웨어 명령의 32비트 블록/s 표현 범위를 넘습니다.")
    if 0 < rate < KB_PER_BLOCK:
        raise argparse.ArgumentTypeError("제한 속도는 0.512 KB/s 이상이어야 합니다.")
    return rate


def blocks_per_second(value):
    #[1]: 펌웨어 단위인 블록/s로 내림해 요청한 속도를 넘지 않는다.
    """value (str)에 입력한 KB/s를 넘지 않는 정수 블록/s를 반환한다."""
    return int(parse_rate(value) // KB_PER_BLOCK)


def sweep_rates(start, end, step):
    """start·end·step (Decimal, 단위 KB/s)을 검사해 첫 속도, 간격과 횟수를 반환한다."""
    if not 0 < start <= end:
        raise ValueError("속도 범위는 0 < 시작 <= 끝이어야 합니다.")
    if step < KB_PER_BLOCK:
        raise ValueError("속도 간격은 0.512 KB/s 이상이어야 합니다.")
    return start, step, int((end - start) // step) + 1


def sweep_trials(sweep):
    """sweep (시작 속도, 간격, 횟수)을 요청 KB/s와 실제 블록/s 쌍으로 순회한다."""
    start, step, count = sweep
    for index in range(count):
        requested = start + index * step
        yield requested, int(requested // KB_PER_BLOCK)


def build_parser() -> argparse.ArgumentParser:
    """전송 포트, 측정 속도와 결과 그래프에 필요한 명령줄 옵션을 정의한다."""
    parser = argparse.ArgumentParser(description="DWM3001CDK J9 UART 또는 J20 USB CDC 대역폭을 측정합니다.")
    parser.add_argument("--transport", choices=tuple(COMMANDS), default="J20", help="측정 경로 (기본 J20)")
    parser.add_argument("--port", action="append", help="시리얼 포트 (여러 대는 --port 반복)")
    parser.add_argument("--seconds", type=int, default=DEFAULT_SECONDS, metavar="1..30",
                        help=f"송신 시간 (기본 {DEFAULT_SECONDS}초)")
    rates = parser.add_mutually_exclusive_group()
    rates.add_argument("--rate", type=blocks_per_second, default=0, metavar="KB/s",
                       help="포트당 송신 속도 제한 (1 KB = 1,000 B, 0은 최대 속도)")
    rates.add_argument("--rate-sweep", nargs=3, type=parse_rate, metavar=("시작", "끝", "간격"),
                       help="포트당 KB/s 범위 자동 측정 및 CSV/PNG 저장 (예 10 100 10)")
    rates.add_argument("--baud-sweep", nargs="+", type=int, choices=J9_BAUDRATES, metavar="BAUD",
                       help="J9 UART baud rate별 최대 송신 속도 측정")
    rates.add_argument("--plot-csv", type=Path, metavar="CSV", help="기존 측정 CSV를 PNG로 변환")
    parser.add_argument("--non-interactive", action="store_true", help="포트 선택을 묻지 않습니다.")
    parser.add_argument("--imu-bytes", type=int, metavar="B", help="전송 형식 기준 IMU 1개 크기")
    parser.add_argument("--cir-bytes", type=int, metavar="B", help="전송 형식 기준 CIR 1개 크기")
    parser.add_argument("--position-bytes", type=int, metavar="B", help="전송 형식 기준 위치 레코드 1개 크기")
    return parser


def plot_saved_sweep(path: Path) -> int:
    """path에서 측정 CSV를 읽어 PNG로 저장하고 종료 코드를 반환한다."""
    try:
        image = save_sweep_plot(path)
    except ImportError:
        print("그래프 생성에는 matplotlib이 필요합니다.", file=sys.stderr)
        return 1
    except (OSError, ValueError) as error:
        print(f"그래프 생성 실패 · {error}", file=sys.stderr)
        return 1
    print(f"그래프 저장 · {image}")
    return 0


def measurement_settings(args: argparse.Namespace, parser: argparse.ArgumentParser):
    """args의 시험 시간 [s], 속도 범위 [KB/s]와 레코드 크기 [B]를 검증한다."""
    if args.baud_sweep and args.transport != "J9":
        parser.error("--baud-sweep은 --transport J9에서만 사용할 수 있습니다.")
    if not 1 <= args.seconds <= 30:
        parser.error("--seconds는 1~30 범위여야 합니다.")
    try:
        sweep = sweep_rates(*args.rate_sweep) if args.rate_sweep else ()
    except ValueError as error:
        parser.error(str(error))
    record_sizes = {name: size for name, size in (
        ("IMU", args.imu_bytes), ("CIR", args.cir_bytes), ("위치", args.position_bytes),
    ) if size is not None}
    if any(size <= 0 for size in record_sizes.values()):
        parser.error("레코드 크기는 양의 바이트 수여야 합니다.")
    return sweep, record_sizes


def measure_selected_ports(args: argparse.Namespace, sweep: tuple, record_sizes: dict[str, int]) -> int:
    """args로 지정한 포트를 찾아 sweep 속도로 측정하고 결과에 따라 종료 코드를 반환한다."""
    #[1]: 시리얼 환경 확인
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        print("시리얼 대역폭 테스트에는 pyserial이 필요합니다.", file=sys.stderr)
        return 2

    #[2]: 선택한 포트의 대역폭 측정
    try:
        detected = list_ports.comports()
        serial_map, _ = load_serial_map(SERIAL_MAP, [])
        device_names = registered_device_names(detected, args.transport, serial_map)
        j20_ports = registered_j20_ports(detected, serial_map) if args.transport == "J9" else {}
        ports = select_ports(detected, args.port, transport=args.transport,
                             non_interactive=args.non_interactive, device_names=device_names)
        if not ports:
            return 2
        return benchmark(serial, ports, args.seconds, args.rate, record_sizes,
                         transport=args.transport, sweep=sweep,
                         baud_sweep=tuple(dict.fromkeys(args.baud_sweep or ())),
                         device_names=device_names, j20_ports=j20_ports)
    except (OSError, ValueError, ModeChangeError) as error:
        print(f"대역폭 시험 실패 · {error}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        print("\n측정을 중단했습니다.")
        return 130


def main(argv: list[str] | None = None) -> int:
    """argv로 시험 옵션을 받고 저장 결과를 그리거나 새 측정을 시작한다."""
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.plot_csv:
        return plot_saved_sweep(args.plot_csv)
    sweep, record_sizes = measurement_settings(args, parser)
    return measure_selected_ports(args, sweep, record_sizes)


if __name__ == "__main__":
    raise SystemExit(main())
