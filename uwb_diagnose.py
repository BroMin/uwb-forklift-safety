"""Scan DWM3001CDK serial ports, report traffic, and switch running apps."""

from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing, contextmanager
from dataclasses import dataclass, field
import json
import math
import os
import re
from time import monotonic, sleep


BAUD = 230400
IDLE_APPS = ("NONE", "IDLE")
MODE_CHOICES = {
    "1": ("LISTENER", False),
    "2": ("LISTENER", True),
    "3": ("SIMPLETX", None),
    "4": ("NONE", None),
}
STATUS = re.compile(rb'JS([0-9a-fA-F]{4})(?=\{"Info":\{)')
SYNCM = re.compile(rb'(?:^|\r)SYNCM:\s*([01])\r?$')
TXTS = re.compile(rb'(?:^|\r)TXTS:\s*(?:[0-9a-fA-F]{2} 0x[0-9a-fA-F]{10}|(TIMEOUT))\r?$')
LSTN = re.compile(
    rb'JS(?P<length>[0-9a-fA-F]{4})(?P<payload>\{"LSTN":\['
    rb'(?P<frame>[0-9a-fA-F]{2}(?:,[0-9a-fA-F]{2})*)(?:,\+)?\],'
    rb'"TS40":"0x[0-9a-fA-F]{10}","O":-?\d+,"rsl":-?\d+\.\d+,"fsl":-?\d+\.\d+\})'
    rb'\r?$'
)


@dataclass
class Traffic:
    rx: Counter = field(default_factory=Counter)
    tx: int = 0
    tx_timeouts: int = 0
    malformed: int = 0


class SerialReader:
    def __init__(self, connection):
        self.connection = connection
        self.pending = b""
        self.status_payload = b""
        self.status_length = 0
        self.info = None
        self.sync_master = None
        self.traffic = Traffic()

    @property
    def app(self):
        return self.info["Current App"].strip().upper() if self.info else ""

    def read(self):
        chunk = self.connection.read(min(self.connection.in_waiting or 1, 4096))
        lines = (self.pending + chunk).split(b"\n")
        self.pending = lines.pop()
        for line in lines:
            self.process_line(line)
        if len(self.pending) > 4096:
            self.pending = b""
            self.traffic.malformed += 1

    def process_line(self, line):
        if match := LSTN.search(line):
            # The listener includes the final CRLF in its advertised length.
            payload_length = len(line) - match.start("payload") + 1
            if int(match["length"], 16) == payload_length:
                frame = bytes.fromhex(match["frame"].replace(b",", b"").decode("ascii"))
                source = None
                if (len(frame) >= 9 and frame[:2] == b"\x41\x88"
                        and frame[3:7] == b"\x26\x00\xff\xff"):
                    source = int.from_bytes(frame[7:9], "little")
                self.traffic.rx[source] += 1
            else:
                self.traffic.malformed += 1
            return
        if match := TXTS.search(line):
            if match[1]:
                self.traffic.tx_timeouts += 1
            else:
                self.traffic.tx += 1
            return
        if match := SYNCM.search(line):
            self.sync_master = match[1] == b"1"
            return
        if b'"LSTN":' in line or b'"TS40":' in line or b"TXTS:" in line:
            self.traffic.malformed += 1
            return

        if match := STATUS.search(line):
            self.status_length = int(match[1], 16)
            self.status_payload = b""
            line = line[match.end():]
        if not self.status_length:
            return

        # STAT spans multiple lines and advertises the JSON length without its trailing CRLF.
        self.status_payload += line + b"\n"
        if len(self.status_payload) < self.status_length:
            return
        try:
            info = json.loads(self.status_payload[:self.status_length]).get("Info")
        except (AttributeError, ValueError):
            info = None
        if isinstance(info, dict) and all(
            isinstance(info.get(key), str) and info[key].strip() for key in ("Device", "Current App")
        ):
            self.info = info
        self.status_length = 0
        self.status_payload = b""

    def query(self, command, response, timeout):
        setattr(self, response, None)
        started = monotonic()
        self.send(command)
        while monotonic() - started < timeout and getattr(self, response) is None:
            self.read()
        return (monotonic() - started) * 1000 if getattr(self, response) is not None else None

    def send(self, command):
        self.connection.write(command + b"\r")


@contextmanager
def open_reader(serial, port, args):
    with closing(serial.Serial(
        baudrate=args.baud, timeout=0.05, write_timeout=args.timeout,
        exclusive=True if os.name == "posix" else None,
    )) as connection:
        connection.dtr = False
        connection.rts = False
        connection.port = port
        connection.open()
        yield SerialReader(connection)


@dataclass
class Result:
    port: str
    serial_number: str = ""
    app: str = ""
    device: str = ""
    version: str = ""
    response_ms: float = 0
    sync_master: bool | None = None
    seconds: float = 0
    traffic: Traffic = field(default_factory=Traffic)
    problem: str = ""


def probe(serial, port, serial_number, args):
    result = Result(port, serial_number)
    try:
        with open_reader(serial, port, args) as reader:
            response_ms = reader.query(b"STAT", "info", args.timeout)
            if response_ms is None:
                result.problem = "유효한 STAT 응답 없음"
            else:
                result.device = reader.info["Device"]
                if "DWM3001CDK" not in result.device.upper():
                    result.problem = f"다른 장치의 STAT 응답 ({result.device})"
                    return result
                result.response_ms = response_ms
                result.app = reader.app
                result.version = reader.info.get("Version", "")
                if result.app == "LISTENER":
                    reader.query(b"SYNCM", "sync_master", args.timeout)
                    result.sync_master = reader.sync_master

            reader.traffic = result.traffic
            started = monotonic()
            try:
                while monotonic() - started < args.seconds:
                    reader.read()
            finally:
                result.seconds = monotonic() - started
    except (serial.SerialException, OSError) as error:
        result.problem = f"시리얼 연결/입출력 오류 ({error})"
    return result


def is_candidate(port):
    description = f"{port.manufacturer} {port.product} {port.description}".lower()
    # SEGGER J-Link VCOM and clearly named DWM3001 serial interfaces.
    return port.vid == 0x1366 or any(name in description for name in ("j-link", "dwm3001"))


def mode_label(app, sync_master=None):
    if app == "LISTENER":
        role = {False: "앵커, 동기 마스터 꺼짐", True: "앵커, 동기 마스터 켜짐", None: "앵커, 동기 마스터 미확인"}
        return f"LISTENER ({role[sync_master]})"
    if app == "SIMPLETX":
        return "SIMPLETX (태그)"
    if app in IDLE_APPS:
        return f"{app} (대기)"
    return app


def print_result(index, result):
    serial_number = f" (USB S/N {result.serial_number})" if result.serial_number else ""
    fields = [f"[{index}] {result.port}{serial_number}"]
    if result.app:
        fields.extend([
            mode_label(result.app, result.sync_master),
            f"펌웨어 {result.version or '미확인'}",
            f"UART 응답 {result.response_ms:.0f} ms",
        ])
    if result.problem:
        fields.append(result.problem)

    traffic = result.traffic
    listener_reports = traffic.rx or traffic.tx or traffic.tx_timeouts or traffic.malformed
    if result.seconds and (result.app == "LISTENER" or listener_reports):
        total_rx = sum(traffic.rx.values())
        other_rx = total_rx - traffic.rx[1] - traffic.rx[2]
        fields.append(f"UWB {result.seconds:.2f}초 RX {total_rx} ({total_rx / result.seconds:.1f}건/s, "
                      f"동기 {traffic.rx[1]}, 태그 {traffic.rx[2]}, 기타 {other_rx})")
        fields.append(f"동기 TX {traffic.tx}, TX 시간 초과 {traffic.tx_timeouts}, 형식 오류 {traffic.malformed}")
    elif result.app == "SIMPLETX":
        fields.append("무선 송신은 앵커의 태그 수신으로 확인")
    print(" | ".join(fields))


class ModeChangeError(Exception):
    pass


def switch_app(reader, command, expected_apps, timeout):
    reader.send(command)
    deadline = monotonic() + max(3.0, timeout)
    last_app = ""
    # STOP and app start queue an asynchronous firmware event.
    while (remaining := deadline - monotonic()) > 0.1:
        sleep(0.1)
        if reader.query(b"STAT", "info", min(timeout, remaining - 0.1)) is not None:
            last_app = reader.app
            if last_app in expected_apps:
                return
    detail = f"마지막 모드 {mode_label(last_app)}" if last_app else "STAT 응답 없음"
    raise ModeChangeError(f"{command.decode('ascii')} 후 전환 확인 실패 ({detail})")


def set_mode(serial, module, mode, args):
    app, sync_master = mode
    expected = IDLE_APPS if app == "NONE" else (app,)
    with open_reader(serial, module.port, args) as reader:
        reader.query(b"STAT", "info", args.timeout)
        if not reader.info or reader.info["Device"] != module.device:
            raise ModeChangeError("전환 전 장치 확인 실패")

        apps = reader.info.get("Apps")
        if reader.app not in expected:
            if app != "NONE" and isinstance(apps, list) and app not in apps:
                raise ModeChangeError(f"이 펌웨어는 {app} 실행을 지원하지 않습니다.")
            if reader.app not in IDLE_APPS:
                switch_app(reader, b"STOP", IDLE_APPS, args.timeout)
            if app != "NONE":
                switch_app(reader, app.encode("ascii"), expected, args.timeout)

        if sync_master is not None:
            reader.query(b"SYNCM", "sync_master", args.timeout)
            if reader.sync_master is not sync_master:
                command = b"SYNCM 1" if sync_master else b"SYNCM 0"
                reader.query(command, "sync_master", args.timeout)
                if reader.sync_master is sync_master:
                    reader.query(b"SYNCM", "sync_master", args.timeout)
                if reader.sync_master is not sync_master:
                    raise ModeChangeError("LISTENER 확인, 동기 마스터 설정 확인 실패")


def prompt_choice(prompt, choices):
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
        print("목록에 있는 번호를 입력하세요.")


def configure_modules(serial, list_ports, results, args):
    modules = {str(i): result for i, result in enumerate(results, 1) if result.app and not result.problem}
    if not modules:
        print("모드를 전환할 수 있는 응답 장치가 없습니다.")
        return 1
    target = prompt_choice("\n전환할 모듈 번호 또는 all (응답 장치 전체, Enter로 종료) > ", [*modules, "all"])
    if not target:
        return 0

    for index, mode in MODE_CHOICES.items():
        print(f"  {index}. {mode_label(*mode)}")
    choice = prompt_choice("전환할 모드 번호 (Enter로 종료) > ", MODE_CHOICES)
    if not choice:
        return 0

    mode = MODE_CHOICES[choice]
    selected = modules.items() if target == "all" else [(target, modules[target])]
    failed = False
    for index, module in selected:
        label = f"[{index}] {module.port}"
        try:
            if module.serial_number and not any(
                port.device == module.port and port.serial_number == module.serial_number
                for port in list_ports.comports()
            ):
                raise ModeChangeError("USB 일련번호가 변경됐거나 장치가 분리됐습니다.")
            set_mode(serial, module, mode, args)
        except (ModeChangeError, serial.SerialException, OSError) as error:
            print(f"{label} | 전환 실패: {error}")
            failed = True
        else:
            print(f"{label} | 확인: {mode_label(*mode)}")
    return int(failed)


def positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("0보다 큰 유한한 초를 입력하세요.")
    return seconds


def main():
    parser = argparse.ArgumentParser(description="연결된 DWM3001CDK를 진단하고 실행 모드를 전환합니다.")
    parser.add_argument("--port", action="append", help="자동 검색 대신 검사할 포트. 여러 번 지정 가능")
    parser.add_argument("--baud", type=int, default=BAUD, help=f"UART 속도 (기본 {BAUD})")
    parser.add_argument("--seconds", type=positive_seconds, default=3.0, help="UWB 관측 시간 (기본 3초)")
    parser.add_argument("--timeout", type=positive_seconds, default=1.0, help="명령당 응답 대기 시간 (기본 1초)")
    parser.add_argument("--scan-only", action="store_true", help="상태만 표시하고 종료")
    args = parser.parse_args()
    if args.baud <= 0:
        parser.error("--baud에는 양의 정수를 지정하세요.")

    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        parser.exit(2, "pyserial이 필요합니다. python -m pip install pyserial\n")

    available = {port.device: port for port in sorted(list_ports.comports())}
    ports = list(dict.fromkeys(args.port)) if args.port else [name for name, port in available.items() if is_candidate(port)]
    if not ports:
        print("DWM3001CDK 후보 포트가 없습니다. 다른 USB-UART 어댑터는 --port로 지정하세요.")
        return 1

    print(f"{args.baud} baud | 검사 포트 {', '.join(ports)}", flush=True)
    with ThreadPoolExecutor(max_workers=len(ports)) as executor:
        jobs = [
            executor.submit(probe, serial, port, getattr(available.get(port), "serial_number", None), args)
            for port in ports
        ]
        results = [job.result() for job in jobs]
    for index, result in enumerate(results, 1):
        print_result(index, result)
    scan_failed = any(not result.app or result.problem for result in results)
    if args.scan_only:
        return int(scan_failed)
    change_failed = configure_modules(serial, list_ports, results, args)
    return int(scan_failed or change_failed)


if __name__ == "__main__":
    raise SystemExit(main())
