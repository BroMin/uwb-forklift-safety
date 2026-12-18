"""DWM3001CDK의 연결 포트와 수신 상태를 확인하고 실행 모드를 설정한다."""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, contextmanager
from dataclasses import dataclass, field, replace
import json
import math
import os
from pathlib import Path
import re
import secrets
import sys
from time import monotonic, sleep
from unicodedata import category, east_asian_width

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from host.common import telemetry as wire
from host.common.config import load_run_config
from host.common.constants import BAUD, TAG_MAC
from host.common.protocol import frame_sync_id
from host.common.schedule import schedule_command
from host.common.serial import (
    SERIAL_MAP, is_j9, is_j20, j9_serial_number, j20_serial_number, load_serial_map, open_serial_port,
)

#[1]: 장치 모드와 시리얼 응답 형식
IDLE_APPS = ("NONE", "IDLE")
MODE_CHOICES = {
    "1": ("LISTENER", False),
    "2": ("LISTENER", True),
    "3": ("SIMPLETX", None),
    "4": ("NONE", None),
}
REGISTERED_MODES = {
    "LISTENER": MODE_CHOICES["1"],
    "SYNC_MASTER": MODE_CHOICES["2"],
    "SIMPLETX": MODE_CHOICES["3"],
    "NONE": MODE_CHOICES["4"],
}
STATUS = re.compile(rb'JS([0-9a-fA-F]{4})(?=\{"(?:Info|RX Events)":\{)')
SYNCM = re.compile(rb'(?:^|\r)SYNCM:\s*([01])\r?$')
TAGID = re.compile(rb'(?:^|\r)TAGID:\s*([0-9]{1,5})\r?$')
IMURATE = re.compile(rb'(?:^|\r)IMURATE:\s*([0-9]{1,3})\r?$')
SCHED = re.compile(rb'(?:^|\r)SCHED:\s*([0-9]{1,5})\r?$')
TXTS = re.compile(rb'(?:^|\r)TXTS:\s*(?:[0-9a-fA-F]{2} 0x[0-9a-fA-F]{10}(?: ID=[0-9a-fA-F]{8})?|(TIMEOUT))\r?$')
LSTN = re.compile(
    rb'JS(?P<length>[0-9a-fA-F]{4})(?P<payload>\{"LSTN":\['
    rb'(?P<frame>[0-9a-fA-F]{2}(?:,[0-9a-fA-F]{2})*)(?:,\+)?\],'
    rb'"TS40":"0x[0-9a-fA-F]{10}","O":-?\d+,"rsl":-?\d+\.\d+,"fsl":-?\d+\.\d+\})'
    rb'\r?$'
)


@dataclass
class Traffic:
    """한 포트에서 관측한 송수신 건수와 태그 Blink 번호를 모은다."""

    rx: Counter = field(default_factory=Counter)
    tx: int = 0
    tx_timeouts: int = 0
    malformed: int = 0
    imu_samples: int = 0
    tag_sequences: set[tuple[int, int]] = field(default_factory=set)
    blinks: Counter = field(default_factory=Counter)

    @property
    def tag_observed(self):
        return any(mac is not None and TAG_MAC <= mac < 65535 and count for mac, count in self.rx.items())

    def receive(self, frame):
        source = None
        if len(frame) >= 9 and frame[:2] == bytes((0x41, 0x88)) and frame[3:7] == bytes((0x26, 0, 255, 255)):
            source = int.from_bytes(frame[7:9], "little")
        self.rx[source] += 1
        if source is not None and TAG_MAC <= source < 65535 and len(frame) >= 21:
            self.tag_sequences.add((source, frame[2]))
            if frame_sync_id(frame) is not None:
                self.blinks[source] += 1


class SerialReader:
    """시리얼 응답을 줄 단위로 해석해 모드와 수신 통계를 갱신한다."""

    def __init__(self, connection):
        """connection (Serial)에 대한 응답 버퍼와 수신 통계를 초기화한다."""
        self.connection = connection
        self.pending = b""
        self.status_payload = b""
        self.status_length = 0
        self.info = None
        self.lstat = None
        self.sync_master = None
        self.tag_mac = None
        self.imu_hz = None
        self.schedule_revision = None
        self.traffic = Traffic()

    @property
    def app(self):
        """마지막 STAT 응답에 포함된 현재 앱을 반환한다."""
        return self.info["Current App"].strip().upper() if self.info else ""

    def read(self):
        """시리얼 청크에서 완성된 줄을 해석하고 나머지 바이트를 보존한다."""
        chunk = self.connection.read(min(self.connection.in_waiting or 1, 4096))
        lines = (self.pending + chunk).split(b"\n")
        self.pending = lines.pop()
        for line in lines:
            self.process_line(line)
        if len(self.pending) > (12400 if self.pending.startswith(wire.MAGIC) else 4096):
            self.pending = b""
            self.traffic.malformed += 1

    def process_line(self, line: bytes):
        """line (LF를 뺀 원시 응답 한 줄)에서 상태, 송수신 보고 또는 동기 설정을 읽는다."""
        if line.startswith(wire.MAGIC):
            try:
                packet = wire.decode(line)
            except ValueError:
                self.traffic.malformed += 1
                return
            if packet[0] == wire.TX:
                self.traffic.tx += 1
            elif packet[0] == wire.RX:
                self.traffic.receive(packet[1 + wire.RX_HEADER.size:])
            elif packet[0] == wire.ACCEL:
                self.traffic.imu_samples += (len(packet) - 1 - wire.ACCEL_HEADER.size) // wire.SAMPLE.size
            return
        #[1]: 중간부터 받은 보고를 건너뛰고 STAT 헤더 시작점 확인
        if match := STATUS.search(line):
            self.status_length = int(match[1], 16)
            self.status_payload = b""
            self.process_status_payload(line[match.end():])
            return
        #[2]: 끝의 CRLF까지 포함한 길이를 확인하고 송신 장치별 수신 건수 집계
        if match := LSTN.search(line):
            payload_length = len(line) - match.start("payload") + 1
            if int(match["length"], 16) == payload_length:
                frame = bytes.fromhex(match["frame"].replace(b",", b"").decode("ascii"))
                self.traffic.receive(frame)
            else:
                self.traffic.malformed += 1
            return
        #[3]: TXTS 성공·타임아웃과 동기 마스터 상태
        if match := TXTS.search(line):
            if match[1]:
                self.traffic.tx_timeouts += 1
            else:
                self.traffic.tx += 1
            return
        if match := SYNCM.search(line):
            self.sync_master = match[1] == b"1"
            return
        if match := IMURATE.search(line):
            self.imu_hz = int(match[1])
            return
        if match := SCHED.search(line):
            self.schedule_revision = int(match[1])
            return
        if match := TAGID.search(line):
            mac = int(match[1])
            if TAG_MAC <= mac < 65535:
                self.tag_mac = mac
            return
        if b'"LSTN":' in line or b'"TS40":' in line or b"TXTS:" in line:
            self.traffic.malformed += 1
            return

        self.process_status_payload(line)

    def process_status_payload(self, line: bytes):
        """line을 모아 STAT 또는 LSTAT 헤더에 지정된 길이만큼 JSON을 읽는다."""
        if not self.status_length:
            return

        #[1]: 끝의 CRLF를 제외한 길이로 여러 줄의 JSON 응답 조립
        self.status_payload += line + b"\n"
        if len(self.status_payload) < self.status_length:
            return
        try:
            payload = json.loads(self.status_payload[:self.status_length])
            info = payload.get("Info")
            events = payload.get("RX Events")
        except (AttributeError, ValueError):
            info = events = None
        if isinstance(events, dict):
            self.lstat = events
        if isinstance(info, dict) and all(
            isinstance(info.get(key), str) and info[key].strip() for key in ("Device", "Current App")
        ):
            self.info = info
        self.status_length = 0
        self.status_payload = b""

    def query(self, command: bytes, response: str, timeout: float):
        """command를 보내고 timeout초 안에 response 필드가 갱신되는지 확인한다."""
        setattr(self, response, None)
        started = monotonic()
        self.send(command)
        while monotonic() - started < timeout and getattr(self, response) is None:
            self.read()
        return getattr(self, response) is not None

    def send(self, command: bytes):
        """시리얼 명령 command에 CR을 붙여 보낸다."""
        self.connection.write(command + b"\r")


@contextmanager
def open_reader(serial, port, args):
    """serial 모듈과 args의 baud로 port를 열고 사용 후 닫는다."""
    with closing(open_serial_port(serial, port, baudrate=args.baud, timeout=0.05, write_timeout=args.timeout)) as connection:
        yield SerialReader(connection)


@dataclass
class Result:
    """포트 하나의 장치·모드·교신 상태와 발견한 오류를 담는다."""

    port: str
    serial_number: str = ""
    app: str = ""
    device: str = ""
    sync_master: bool | None = None
    traffic: Traffic = field(default_factory=Traffic)
    problem: str = ""
    lstat_start: dict | None = None
    lstat_end: dict | None = None
    tag_mac: int | None = None
    registered_mac: int | None = None
    mac_problem: str = ""


def query_with_retry(reader, command, response, timeout):
    """reader에 명령 command를 보내고 timeout초 내에 응답 필드 response를 확인한다."""
    deadline = monotonic() + timeout
    if reader.query(command, response, timeout / 2):
        return True
    remaining = deadline - monotonic()
    return remaining > 0 and reader.query(command, response, remaining)


def probe(serial, result, args):
    try:
        with open_reader(serial, result.port, args) as reader:
            received = query_with_retry(reader, b"STAT", "info", args.timeout)
            reader.traffic = result.traffic
            observation_end = monotonic() + args.seconds
            if not received and args.seconds > 0:
                # Continue accepting STAT while the device drains its UWB output.
                reader.send(b"STAT")
                while reader.info is None and monotonic() < observation_end:
                    reader.read()

            if reader.info is None:
                result.problem = "유효한 STAT 응답 없음"
            else:
                result.device = reader.info["Device"]
                if "DWM3001CDK" not in result.device.upper():
                    result.problem = f"다른 장치의 STAT 응답 ({result.device})"
                    return result
                result.app = reader.app
                if result.app == "SIMPLETX":
                    query_with_retry(reader, b"TAGID", "tag_mac", args.timeout)
                if result.app == "LISTENER":
                    state = reader.info.get("Sync Master")
                    if isinstance(state, bool):
                        result.sync_master = state
                    elif not query_with_retry(reader, b"SYNCM", "sync_master", args.timeout):
                        if monotonic() < observation_end:
                            reader.send(b"SYNCM")

            if result.app == "LISTENER" and args.seconds > 0:
                if reader.query(b"LSTAT", "lstat", min(args.timeout, 0.5)):
                    result.lstat_start = reader.lstat
                    observation_end = monotonic() + args.seconds

            while monotonic() < observation_end:
                reader.read()
            if result.app == "SIMPLETX":
                result.tag_mac = reader.tag_mac
            if result.lstat_start is not None and reader.query(b"LSTAT", "lstat", min(args.timeout, 0.5)):
                result.lstat_end = reader.lstat
            if result.app == "LISTENER" and result.sync_master is None:
                result.sync_master = reader.sync_master
    except (serial.SerialException, OSError) as error:
        result.problem = f"시리얼 연결/입출력 오류 ({error})"
    return result


def mode_label(app, sync_master=None):
    if app == "LISTENER":
        role = {False: "앵커, 동기 마스터 꺼짐", True: "앵커, 동기 마스터 켜짐", None: "앵커, 동기 마스터 미확인"}
        return f"LISTENER ({role[sync_master]})"
    if app == "SIMPLETX":
        return "SIMPLETX (태그)"
    if app in IDLE_APPS:
        return f"{app} (대기)"
    return app


def is_operating(result, tag_observed):
    traffic = result.traffic
    if result.problem or traffic.tx_timeouts or traffic.malformed:
        return False
    if result.app == "LISTENER":
        if result.sync_master is True:
            return traffic.tx > 0
        return result.sync_master is False and bool(traffic.rx[1] or traffic.tag_observed)
    return result.app == "SIMPLETX" and tag_observed


def result_fields(index, result, tag_observed, use_color, *, codes=(), mac_label="", warning=""):
    mode = mode_label(result.app, result.sync_master) if result.app else "모드 미확인"
    if mac_label:
        mode += " " + mac_label
    if not result.app or result.problem:
        status, color = "통신 미확인", 31
    elif result.app in IDLE_APPS:
        status, color = "통신 정상", 32
    elif warning:
        status, color = warning, 33
    elif is_operating(result, tag_observed):
        status, color = "정상 작동 중", 32
    else:
        status, color = "통신 정상 · UWB 미확인", 33
    status = color_text(status, color, use_color)
    number = j20_serial_number(result.serial_number) or result.serial_number or "N/A"
    fields = [f"[{index}]:", format_module_codes(codes, use_color),
              f"S/N: {number}", result.port or "N/A", mode, status]
    if not result.port and result.problem:
        fields.append(result.problem)
    return fields


def format_module_codes(codes, use_color):
    return ", ".join(f"{color_text(group, 94, use_color)}-{role}" for group, role in codes) or "N/A"


def color_text(value, color, enabled):
    return f"\x1b[{color}m{value}\x1b[0m" if enabled else value


def terminal_width(value):
    plain = re.sub(r"\x1b\[[0-9;]*m", "", value)
    return sum(2 if east_asian_width(char) in ("F", "W") else 1
               for char in plain if category(char) not in ("Mn", "Me", "Cf"))


class ModeChangeError(Exception):
    pass


class SimpleTxStatusTimeout(ModeChangeError):
    pass


def switch_app(reader, command, expected_apps, timeout):
    reader.send(command)
    deadline = monotonic() + max(3.0, timeout)
    last_app = ""
    # STOP and app start queue an asynchronous firmware event.
    while (remaining := deadline - monotonic()) > 0.1:
        sleep(0.1)
        if reader.query(b"STAT", "info", min(timeout, remaining - 0.1)):
            last_app = reader.app
            if last_app in expected_apps:
                return
    detail = f"마지막 모드 {mode_label(last_app)}" if last_app else "STAT 응답 없음"
    error_type = SimpleTxStatusTimeout if command == b"SIMPLETX" and not last_app else ModeChangeError
    raise error_type(f"{command.decode('ascii')} 후 전환 확인 실패 ({detail})")


def apply_mode(reader, mode, timeout):
    """Apply a runtime mode using a reader with a fresh STAT response."""
    app, sync_master = mode
    expected = IDLE_APPS if app == "NONE" else (app,)

    apps = reader.info.get("Apps")
    if reader.app not in expected:
        if app != "NONE" and isinstance(apps, list) and app not in apps:
            raise ModeChangeError(f"이 펌웨어는 {app} 실행을 지원하지 않습니다.")
        if reader.app not in IDLE_APPS:
            switch_app(reader, b"STOP", IDLE_APPS, timeout)
        if app != "NONE":
            switch_app(reader, app.encode("ascii"), expected, timeout)

    if sync_master is not None:
        reader.query(b"SYNCM", "sync_master", timeout)
        if reader.sync_master is not sync_master:
            command = b"SYNCM 1" if sync_master else b"SYNCM 0"
            reader.query(command, "sync_master", timeout)
            if reader.sync_master is sync_master:
                reader.query(b"SYNCM", "sync_master", timeout)
            if reader.sync_master is not sync_master:
                raise ModeChangeError("LISTENER 확인, 동기 마스터 설정 확인 실패")


def apply_anchor_settings(reader, config, master, timeout):
    """앵커 IMU 주파수(Hz)와 마스터의 Sync 주기(ms)·태그 지연(µs)을 설정하고 응답을 확인한다."""
    hz = config.imu_sample_rate_hz
    command = f"IMURATE {hz}".encode("ascii")
    if not query_with_retry(reader, command, "imu_hz", timeout) or reader.imu_hz != hz:
        raise ModeChangeError(f"IMU {hz} Hz 설정 응답 미확인")
    if not master:
        return

    # SCHED 자체가 마스터를 활성화한다. SerialReader.send가 CR을 붙인다.
    revision = secrets.randbelow(65535) + 1
    command = schedule_command(revision, config.sync_period_ms, hz, config.tag_delays_us)
    if (not query_with_retry(reader, command.removesuffix(b"\r"), "schedule_revision", timeout)
            or reader.schedule_revision != revision):
        raise ModeChangeError(f"Sync 시간표 응답 미확인 (요청 버전 {revision}, 응답 {reader.schedule_revision})")
    if not query_with_retry(reader, b"SYNCM", "sync_master", timeout) or not reader.sync_master:
        raise ModeChangeError("시간표 수락 후 동기 마스터 활성화 미확인")


def set_mode(serial, module, mode, args, *, config=None):
    """선택한 모드를 적용하고 앵커 설정 또는 태그의 휘발성 MAC을 확인한다."""
    if mode[0] == "SIMPLETX" and module.mac_problem:
        raise ModeChangeError(module.mac_problem)
    with open_reader(serial, module.port, args) as reader:
        for _ in range(3):
            if reader.query(b"STAT", "info", args.timeout):
                break
        if not reader.info:
            raise ModeChangeError("전환 전 STAT 응답 없음 (3회 재조회)")
        device = reader.info["Device"]
        if "DWM3001CDK" not in device.upper() or (module.device and device != module.device):
            raise ModeChangeError("전환 전 장치 확인 실패")

        if mode[0] == "LISTENER" and config is not None:
            # 기존 시간표로 송신을 시작하지 않도록 마스터는 SCHED로 켠다.
            apply_mode(reader, ("LISTENER", None) if mode[1] else mode, args.timeout)
            apply_anchor_settings(reader, config, mode[1], args.timeout)
            return
        apply_mode(reader, mode, args.timeout)
        if mode[0] == "SIMPLETX" and module.registered_mac is not None:
            mac = module.registered_mac
            reader.query(f"TAGID {mac}".encode("ascii"), "tag_mac", args.timeout)
            if not query_with_retry(reader, b"TAGID", "tag_mac", args.timeout):
                raise ModeChangeError(f"SIMPLETX 확인, MAC {mac} 적용 후 TAGID 응답 없음")
            if reader.tag_mac != mac:
                raise ModeChangeError(f"SIMPLETX 확인, 등록 MAC {mac} 적용 실패 (실제 {reader.tag_mac})")


def prompt_choice(prompt, choices, *, multiple=False, invalid_message="목록에 있는 번호를 입력하세요."):
    while True:
        try:
            answer = input(prompt).strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            return ""
        if answer in ("", "q"):
            return ""
        if answer in choices:
            return answer
        if multiple:
            numbers = dict.fromkeys(value.strip() for value in answer.split(","))
            if all(number.isdecimal() and number in choices for number in numbers):
                return ",".join(numbers)
        print(invalid_message)


def observe_tag_blinks(serial, list_ports, results, args, target_port):
    current_serials = {port.device: port.serial_number or "" for port in list_ports.comports() if is_j20(port)}
    observed = False
    for anchor in results:
        if anchor.port == target_port or anchor.app != "LISTENER" or anchor.problem:
            continue
        if current_serials.get(anchor.port) != anchor.serial_number:
            continue
        try:
            with open_reader(serial, anchor.port, args) as reader:
                reader.connection.reset_input_buffer()
                deadline = monotonic() + args.seconds
                while monotonic() < deadline:
                    reader.read()
                    if len({mac for mac, _ in reader.traffic.tag_sequences}) == 1 and len(reader.traffic.tag_sequences) >= 2:
                        return anchor.port, True
                observed = True
        except (serial.SerialException, OSError):
            continue
    return None, observed


def configure_modules(serial, list_ports, results, args, *, registered_modes=None, redraw=None, report=print):
    modules = {str(i): result for i, result in enumerate(results, 1)}
    if not modules:
        report("<J20> 목록에 선택할 포트가 없습니다.")
        return 1
    target = prompt_choice(
        "\n<J20> 목록 번호 또는 all (예시 1, 2, 3 / Enter로 돌아가기) > ",
        [*modules, "all"], multiple=True,
        invalid_message="<J20> 목록 번호를 쉼표로 구분해 입력하거나 all을 입력하세요.",
    )
    if not target:
        return None
    failed = False
    if target == "all":
        selected = [(index, result) for index, result in modules.items() if result.app and not result.problem]
        if not selected:
            report("all로 전환할 응답 장치가 없습니다. 개별 번호를 선택하면 응답을 다시 확인합니다.")
            return 1
    else:
        selected = []
        for index in target.split(","):
            module = modules[index]
            if module.port:
                selected.append((index, module))
            else:
                report(f"[{index}] 제어할 시리얼 포트가 없습니다.")
                failed = True
        if not selected:
            return 1

    if redraw is not None:
        redraw()
        selection = "응답 장치 전체" if target == "all" else ", ".join(
            f"[{index}] {module.port}" for index, module in selected
        )
        print(f"\n전환 대상 {selection}")
    for index, mode in MODE_CHOICES.items():
        print(f"  {index}. {mode_label(*mode)}")
    print("  5. 일련번호표에 등록된 모드 적용")
    choice = prompt_choice("모드 번호 [1~5] (Enter로 돌아가기) > ", (*MODE_CHOICES, "5"))
    if not choice:
        return None

    use_registered = choice == "5"
    if use_registered:
        modes = registered_modes or {}
        plans = []
        for index, module in selected:
            mode = modes.get(j20_serial_number(module.serial_number))
            if mode is None:
                report(f"[{index}] {module.port} | 적용 가능한 등록 MODE 없음")
            else:
                plans.append((index, module, mode))
        if not plans:
            return 1
        progress = "일련번호표에 등록된 모드 적용 중..."
    else:
        mode = MODE_CHOICES[choice]
        plans = [(index, module, mode) for index, module in selected]
        progress = f"{mode_label(*mode)}로 변경 중..."

    # 일괄 전환 도중 설정 오류로 일부 보드만 바뀌지 않도록 먼저 한 번 검증한다.
    config = None
    if any(mode[0] == "LISTENER" for _, _, mode in plans):
        try:
            config = load_run_config()
        except (OSError, ValueError) as error:
            report(f"run.config 확인 실패 ({error}) · 모드 변경 취소")
            return 1

    if redraw is not None:
        redraw()
        print(f"\n{progress}", flush=True)
    # A MAC alone cannot identify a USB serial number. Only use new Blink reports as
    # a fallback after starting one board when the initial scan saw no other tag.
    can_check_blinks = len(plans) == 1 and not any(
        result.app == "SIMPLETX" or result.traffic.tag_observed for result in results
    )
    # 같은 기본 MAC으로 부팅한 태그 여러 대를 서로 다른 주소로 한꺼번에 전환할 수 있다.
    planned = {module.port: mode[0] for _, module, mode in plans}
    final_macs = Counter(
        row.registered_mac if row.port in planned and row.registered_mac is not None else row.tag_mac
        for row in results if planned.get(row.port, row.app) == "SIMPLETX"
    )
    for index, module, mode in plans:
        label = f"[{index}] {module.port}"
        mac = module.registered_mac if mode[0] == "SIMPLETX" else None
        try:
            current_ports = [port for port in list_ports.comports() if is_j20(port)]
            if not any(
                port.device == module.port and (port.serial_number or "") == module.serial_number
                for port in current_ports
            ):
                raise ModeChangeError("J20 포트나 USB 일련번호가 변경됐습니다. 다시 스캔하세요.")
            if use_registered or mac is not None:
                number = j20_serial_number(module.serial_number)
                if sum(j20_serial_number(port.serial_number) == number for port in current_ports) != 1:
                    raise ModeChangeError("같은 J20 일련번호의 포트가 여러 개 감지됐습니다.")
            if mac is not None and final_macs[mac] > 1:
                raise ModeChangeError(f"전환 후 태그 MAC {mac} 중복")
            if mode[0] == "LISTENER":
                set_mode(serial, module, mode, args, config=config)
                summary = f"IMU {config.imu_sample_rate_hz} Hz"
                if mode[1]:
                    slots = " ".join(f"{key}:{delay}" for key, delay in config.tag_delays_us.items())
                    summary += f" · Sync {config.sync_period_ms} ms · MAC별 지연(µs) {slots}"
                    for address in final_macs:
                        if address is not None and str(address) not in config.tag_delays_us:
                            report(f"{label} | MAC {address} 송신 슬롯 없음 · run.config의 tag_delays_us 확인")
                report(f"{label} | {summary} 설정 응답 확인")
                continue
            set_mode(serial, module, mode, args)
            if mac is not None:
                report(f"{label} | 태그 MAC {mac} 적용 확인")
            elif mode[0] == "SIMPLETX":
                report(f"{label} | 등록 MAC 없음 · 모드만 적용")
        except SimpleTxStatusTimeout as error:
            if mac is not None:
                rf_status = f"등록 MAC {mac} 미적용"
            elif can_check_blinks:
                anchor, observed = observe_tag_blinks(serial, list_ports, results, args, module.port)
                if anchor:
                    report(f"{label} | 태그 Blink 수신 확인 (앵커 {anchor}) · STAT 미확인")
                    continue
                rf_status = "앵커에서 새 태그 Blink 2건 미확인" if observed else "관측 가능한 앵커 포트 없음"
            elif len(plans) != 1:
                rf_status = "여러 모듈 전환으로 태그 송신원 구분 불가"
            else:
                rf_status = "초기 스캔에 태그 신호 또는 SIMPLETX 장치가 있어 송신원 구분 불가"
            report(f"{label} | 전환 실패: {error} · {rf_status}")
            failed = True
        except (ModeChangeError, serial.SerialException, OSError) as error:
            report(f"{label} | 전환 실패: {error}")
            failed = True
    return int(failed)


def positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("0보다 큰 유한한 초를 입력하세요.")
    return seconds


@dataclass
class Scan:
    results: list[Result] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    j9_ports: dict[str, str] = field(default_factory=dict)
    confirmed: dict[tuple[str, str], list[tuple[str, str]]] = field(default_factory=dict)
    serial_map: dict[tuple[str, str], tuple[str, str]] = field(default_factory=dict)
    registered_modes: dict[str, tuple[str, bool | None]] = field(default_factory=dict)


def registered_port_codes(serial_map, port_index):
    matches = defaultdict(lambda: defaultdict(list))
    for (group, role), numbers in serial_map.items():
        if number := numbers[port_index]:
            matches[number][group].append(role)
    return {number: [(group, roles[0] if len(roles) == 1 else "N/A") for group, roles in groups.items()]
            for number, groups in matches.items()}


def resolve_registered_modes(serial_map, mode_values, warnings):
    groups_by_number = defaultdict(list)
    modes_by_number = defaultdict(set)
    invalid_numbers = set()
    for (group, role), (_, number) in serial_map.items():
        if not number:
            continue
        groups_by_number[number].append(group)
        if (group, role) not in mode_values:
            continue
        value = mode_values[group, role]
        name = value.strip().upper() if isinstance(value, str) else ""
        if name in REGISTERED_MODES:
            modes_by_number[number].add(name)
        else:
            warnings.append(f"{group}-{role}의 MODE 값이 잘못됐습니다 ({value!r}).")
            invalid_numbers.add(number)

    resolved = {}
    for number, names in modes_by_number.items():
        if len(names) > 1:
            warnings.append(f"J20 {number}에 서로 다른 MODE가 등록됐습니다 ({', '.join(sorted(names))}).")
            continue
        groups = groups_by_number[number]
        if number not in invalid_numbers and len(groups) == len(set(groups)):
            resolved[number] = REGISTERED_MODES[next(iter(names))]
    return resolved


def unique_connected_serials(port_serials, normalize, label, warnings):
    ports_by_number = defaultdict(list)
    for port, serial in port_serials.items():
        if number := normalize(serial):
            ports_by_number[number].append(port)

    unique = {}
    for number, ports in ports_by_number.items():
        if len(ports) == 1:
            unique[number] = port_serials[ports[0]]
        else:
            warnings.append(f"{label} {number}가 여러 포트에서 감지됐습니다 ({', '.join(ports)}).")
    return unique


def confirmed_modules(serial_map, j9_ports, j20_ports, warnings):
    connected_j9 = unique_connected_serials(j9_ports, j9_serial_number, "J9", warnings)
    connected_j20 = unique_connected_serials(j20_ports, j20_serial_number, "J20", warnings)
    j9_counts = Counter((group, j9) for (group, _), (j9, _) in serial_map.items() if j9)
    j20_counts = Counter((group, j20) for (group, _), (_, j20) in serial_map.items() if j20)
    pairs = defaultdict(list)
    for (group, role), (j9, j20) in serial_map.items():
        if (j9 in connected_j9 and j20 in connected_j20
                and j9_counts[group, j9] == 1 and j20_counts[group, j20] == 1):
            pairs[connected_j9[j9], j20].append((group, role))

    # Identical pairs can have aliases across groups. A port cannot identify two different modules.
    paired_j9s = Counter(j9 for j9, _ in pairs)
    paired_j20s = Counter(j20 for _, j20 in pairs)
    return {(j9, j20): codes for (j9, j20), codes in pairs.items()
            if paired_j9s[j9] == 1 and paired_j20s[j20] == 1}


def probe_rows(serial, rows, args):
    connected_count = sum(bool(row.port) for row in rows)
    if not connected_count:
        return rows

    def inspect(row):
        return probe(serial, row, args) if row.port else row

    with ThreadPoolExecutor(max_workers=connected_count) as executor:
        return list(executor.map(inspect, rows))


def match_tag_macs(rows, serial_map, tag_macs):
    """J20 일련번호로 등록 MAC을 찾고 진단과 모드 변경에 같은 충돌 검사를 사용한다."""
    by_serial = defaultdict(list)
    for key, (_, number) in serial_map.items():
        if number:
            by_serial[number].append(key)
    registered = Counter((group, mac) for (group, _), mac in tag_macs.items() if mac is not None)
    for row in rows:
        entries = by_serial[j20_serial_number(row.serial_number)]
        values = {tag_macs[key] for key in entries if key in tag_macs}
        row.registered_mac = None
        row.mac_problem = ""
        if not values:
            continue
        if None in values:
            row.mac_problem = "등록 MAC 오류"
        elif len(values) > 1:
            row.mac_problem = "J20 등록 MAC 충돌"
        elif len({group for group, _ in entries}) != len(entries):
            row.mac_problem = "같은 그룹에 J20 중복 등록"
        else:
            row.registered_mac = values.pop()
            if any(registered[group, row.registered_mac] > 1 for group, role in entries
                   if (group, role) in tag_macs):
                row.mac_problem = "등록 MAC 중복"


def scan_ports(serial, j9_ports, rows, args):
    warnings = []
    tag_macs = {}
    serial_map, mode_values = load_serial_map(SERIAL_MAP, warnings, tag_macs=tag_macs)
    j20_ports = {row.port: row.serial_number for row in rows if row.port}
    matches = confirmed_modules(serial_map, j9_ports, j20_ports, warnings)
    registered_modes = resolve_registered_modes(serial_map, mode_values, warnings)
    results = probe_rows(serial, rows, args)
    match_tag_macs(results, serial_map, tag_macs)
    return Scan(results=results, warnings=warnings, j9_ports=j9_ports,
                confirmed=matches, serial_map=serial_map, registered_modes=registered_modes)


def detect_ports(list_ports, selected=None):
    available = {port.device: port for port in sorted(list_ports.comports())}
    ports = (available[name] for name in dict.fromkeys(selected) if name in available) if selected else available.values()
    j9_ports = {}
    j20_ports = {}
    for port in ports:
        if is_j20(port):
            j20_ports[port.device] = port.serial_number or ""
        elif is_j9(port):
            j9_ports[port.device] = port.serial_number or ""
    return j9_ports, j20_ports


def scan_modules(serial, list_ports, args):
    j9_ports, j20_ports = detect_ports(list_ports, args.port)
    rows = [Result(port, serial_number) for port, serial_number in j20_ports.items()]
    return scan_ports(serial, j9_ports, rows, args)


def refresh_serial_status(serial, list_ports, scan, args):
    j9_ports, j20_ports = detect_ports(list_ports)
    if args.port:
        j9_ports = {port: j9_ports[port] for port in args.port if port in j9_ports}

    j20_by_serial = defaultdict(list)
    for port, number in j20_ports.items():
        if number:
            j20_by_serial[number].append(port)

    rows = []
    for previous in scan.results:
        row = replace(previous, app="", device="", sync_master=None, traffic=Traffic(), problem="",
                      lstat_start=None, lstat_end=None, tag_mac=None)
        if row.serial_number:
            candidates = j20_by_serial[row.serial_number]
        else:
            candidates = [row.port] if j20_ports.get(row.port) == "" else []
        if len(candidates) == 1:
            row.port = candidates[0]
        else:
            row.port = ""
            row.problem = "이전 J20 포트를 확인하지 못함 · 다시 스캔 필요"
        rows.append(row)

    port_counts = Counter(row.port for row in rows if row.port)
    for row in rows:
        if port_counts[row.port] > 1:
            row.port = ""
            row.problem = "J20 포트가 여러 행과 일치함 · 다시 스캔 필요"
    return scan_ports(serial, j9_ports, rows, args)


def print_rows(rows):
    if not rows:
        print("없음")
        return
    widths = [max(map(terminal_width, column)) for column in zip(*rows)]
    for row in rows:
        aligned = [value + " " * (width - terminal_width(value)) for value, width in zip(row[:-1], widths)]
        aligned.extend(row[len(aligned):])
        print(f"{aligned[0]} {' | '.join(aligned[1:])}")


def diagnostic_lines(result):
    """한 LISTENER의 호스트 관측 건수와 두 LSTAT 응답 사이의 변화량을 표시한다."""
    traffic = result.traffic
    lines = [f"  {result.port}  호스트 TX/RX/IMU 샘플={traffic.tx}/{sum(traffic.rx.values())}/{traffic.imu_samples}"
             f"  보고 오류={traffic.malformed}  TX 시간초과={traffic.tx_timeouts}"]
    start, end = result.lstat_start, result.lstat_end
    if start is None or end is None:
        return lines + ["    LSTAT 응답 부족 · 변화량 미확인"]

    def delta(before, after, key, bits=32):
        first, last = before.get(key), after.get(key)
        if type(first) is not int or type(last) is not int or not (0 <= first < 1 << bits and 0 <= last < 1 << bits):
            return "?"
        return (last - first) % (1 << bits)

    first, last = start.get("Diag"), end.get("Diag")
    extended = isinstance(first, dict) and isinstance(last, dict)
    if extended:
        elapsed = delta(first, last, "ticks")
        if elapsed == "?" or elapsed == 0 or elapsed >= 1 << 31:
            return lines + ["    LSTAT 가동 시간 불일치 · 재시작 또는 중복 응답 확인"]

    lines[0] += f"  DW3110 TXF/CRCG={delta(start, end, 'TXF', 12)}/{delta(start, end, 'CRCG', 12)}"
    if not extended:
        return lines + ["    확장 진단 미지원 · 기존 LSTAT 응답"]

    def counts(*keys):
        return "/".join(str(delta(first, last, key)) for key in keys)

    imu = "꺼짐" if last.get("imu_request") == 0 else {1: "준비", 0: "미준비"}.get(last.get("imu_ready"), "?")
    usb = {1: "열림", 0: "닫힘"}.get(last.get("usb_open"), "?")
    lines.append(f"    Listener/Report={counts('listener', 'reports')}  "
                 f"Sync 시도/성공/실패={counts('sync_try', 'sync_ok', 'sync_fail')}  "
                 f"거부/시간초과={counts('reject', 'timeout')}  시각 놓침/보류={counts('late', 'defer')}")
    lines.append(f"    IMU {imu} (요청/적용={last.get('imu_request', '?')}/{last.get('imu_hz', '?')} Hz)  "
                 f"초기화 실패/샘플/손실/I2C 오류={counts('imu_fail', 'samples', 'lost', 'i2c_err')}")
    lines.append(f"    USB {usb}  큐 성공/실패={counts('queued', 'queue_fail')}  "
                 f"세션 없음/공간 부족/잠금 실패={counts('closed', 'full', 'busy')}  전송 요청 실패={counts('submit_fail')}")
    return lines


def tag_diagnosis(result, connected):
    """태그의 J20 조회값과 등록값을 비교하고 주소만으로 구분할 수 없는 이유를 표시한다."""
    mac = result.tag_mac
    expected = result.registered_mac
    label = f"MAC {mac or '?'} (등록 {expected or ('오류' if result.mac_problem else '없음')})"

    warnings = []
    if mac is None:
        warnings.append("TAGID 조회 실패 · UWB 미확인")
    elif connected[mac] > 1:
        warnings.append("실제 MAC 중복 · 송신원 구분 불가")
    if result.mac_problem:
        warnings.append(result.mac_problem)
    if mac is not None and expected is not None and mac != expected:
        warnings.append("등록 MAC 불일치")
    return label, " · ".join(warnings)


def print_scan(scan):
    use_color = sys.stdout.isatty()
    j9_codes = registered_port_codes(scan.serial_map, 0)
    j20_codes = registered_port_codes(scan.serial_map, 1)

    print("<J9>")
    print_rows([[f"[{index}]:", format_module_codes(j9_codes.get(j9_serial_number(serial), ()), use_color),
                 f"S/N: {serial or 'N/A'}", port]
                for index, (port, serial) in enumerate(scan.j9_ports.items(), 1)])

    results = scan.results
    listeners = [row for row in results if row.app == "LISTENER" and not row.problem]
    connected = Counter(row.tag_mac for row in results if row.app == "SIMPLETX" and row.tag_mac is not None)
    observed = {mac for row in listeners for mac in row.traffic.blinks}
    print("\n<J20>")
    rows = []
    for index, result in enumerate(results, 1):
        codes = j20_codes.get(j20_serial_number(result.serial_number), ())
        label = warning = ""
        if result.app == "SIMPLETX":
            label, warning = tag_diagnosis(result, connected)
        rows.append(result_fields(index, result, result.tag_mac in observed, use_color,
                                  codes=codes, mac_label=label, warning=warning))
    print_rows(rows)

    if listeners and (connected or observed):
        print("\n<MAC별 Blink 수신 · 앵커별 관측 건수>")
        for mac in sorted(connected.keys() | observed):
            counts = []
            for row in listeners:
                codes = j20_codes.get(j20_serial_number(row.serial_number))
                name = format_module_codes(codes, use_color) if codes else row.port
                counts.append(f"{name} {row.traffic.blinks[mac]}건")
            print(f"  MAC {mac}  " + "  ".join(counts))

    if listeners:
        print("\n<앵커 진단 · 관측 구간 증가량 · 상태는 종료 시점 · ?는 미확인>")
        for row in listeners:
            print("\n".join(diagnostic_lines(row)))

    print("\n<확인된 모듈>")
    rows = []
    for index, ((j9, j20), codes) in enumerate(scan.confirmed.items(), 1):
        names = format_module_codes(codes, use_color)
        rows.append([f"[{index}]:", names, f"J9-S/N: {j9}", f"J20-S/N: {j20}"])
    print_rows(rows)
    print("\n이 목록은 data/id/usb_serial_numbers.json의 등록 정보를 기준으로 표시하며, 실제 보드의 J9·J20 조합과 다를 수 있습니다.")

    if scan.warnings:
        print()
        print(color_text("<S/N 충돌 경고>", 31, use_color))
        for warning in dict.fromkeys(scan.warnings):
            print(f"  - {warning}")


def scan_failed(results):
    return not results or any(not result.app or result.problem for result in results)


@contextmanager
def terminal_screen():
    term = os.environ.get("TERM")
    supports_ansi = term != "dumb" and (os.name != "nt" or bool(term or os.environ.get("WT_SESSION")))
    redraw = sys.stdin.isatty() and sys.stdout.isatty() and supports_ansi
    if redraw:
        print("\x1b[?1049h", end="", flush=True)
    try:
        yield redraw
    finally:
        if redraw:
            print("\x1b[?1049l", end="", flush=True)


def interactive_menu(serial, list_ports, args):
    with terminal_screen() as can_redraw:
        def show_results():
            if can_redraw:
                print("\x1b[2J\x1b[H", end="")
            print("장치 목록")
            print_scan(scan)

        def rescan():
            print("\n모듈 스캔 중...", flush=True)
            return scan_modules(serial, list_ports, args)

        scan = rescan()
        change_failed = 0
        change_messages = []
        while True:
            show_results()
            if change_messages:
                print("\n" + "\n".join(change_messages))
            print("\n작업 메뉴 · 무엇을 하시겠어요?")
            print("  1. 모드 변경 (J20 목록에서 선택)")
            print("  2. 다시 스캔")
            action = prompt_choice(
                "작업 번호 [1/2] (Enter 또는 q로 종료) > ", ("1", "2"),
                invalid_message="작업 번호 1 또는 2를 입력하세요. J20 목록 번호는 모드 변경에서 선택합니다.",
            )
            if not action:
                return int(change_failed or scan_failed(scan.results) or bool(scan.warnings))

            if action == "1":
                messages = []
                outcome = configure_modules(
                    serial, list_ports, scan.results, args, registered_modes=scan.registered_modes,
                    redraw=show_results if can_redraw else None,
                    report=messages.append,
                )
                if outcome is None:
                    continue
                change_failed = outcome
                change_messages = messages
                print("\n시리얼 상태 확인 중...", flush=True)
                scan = refresh_serial_status(serial, list_ports, scan, args)
            else:
                change_failed = 0
                change_messages = []
                scan = rescan()


def build_parser() -> argparse.ArgumentParser:
    """검색할 장치, UART 속도와 응답 시간에 필요한 옵션을 정의한다."""
    parser = argparse.ArgumentParser(description="연결된 DWM3001CDK를 진단하고 실행 모드를 전환합니다.")
    parser.add_argument("--port", action="append", help="표시할 J9/J20 포트만 지정. 여러 번 지정 가능")
    parser.add_argument("--baud", type=int, default=BAUD, help=f"UART 속도 (기본 {BAUD})")
    parser.add_argument("--seconds", type=positive_seconds, default=3.0, help="UWB 관측 시간 (기본 3초)")
    parser.add_argument("--timeout", type=positive_seconds, default=1.0, help="명령당 응답 대기 시간 (기본 1초)")
    parser.add_argument("--scan-only", action="store_true", help="상태만 표시하고 종료")
    return parser


def main():
    """장치를 한 번 검색하거나 스캔과 모드 설정 메뉴를 시작한다."""
    parser = build_parser()
    args = parser.parse_args()
    if args.baud <= 0:
        parser.error("--baud에는 양의 정수를 지정하세요.")

    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        parser.exit(2, "pyserial이 필요합니다. python -m pip install pyserial\n")

    if args.scan_only:
        scan = scan_modules(serial, list_ports, args)
        print_scan(scan)
        return int(scan_failed(scan.results) or bool(scan.warnings))
    try:
        return interactive_menu(serial, list_ports, args)
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
