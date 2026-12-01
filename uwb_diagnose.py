"""Scan DWM3001CDK serial ports and report the running app and UWB traffic."""

from __future__ import annotations

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from contextlib import closing
from dataclasses import dataclass, field
import json
import math
import os
import re
from time import monotonic


BAUD = 230400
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
        self.connection.write(command + b"\r")
        while monotonic() - started < timeout and getattr(self, response) is None:
            self.read()
        return (monotonic() - started) * 1000 if getattr(self, response) is not None else None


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
        with closing(serial.Serial(
            baudrate=args.baud, timeout=0.05, write_timeout=args.timeout,
            exclusive=True if os.name == "posix" else None,
        )) as connection:
            connection.dtr = False
            connection.rts = False
            connection.port = port
            connection.open()
            reader = SerialReader(connection)
            response_ms = reader.query(b"STAT", "info", args.timeout)
            if response_ms is None:
                result.problem = "유효한 STAT 응답 없음"
            else:
                result.device = reader.info["Device"]
                if "DWM3001CDK" not in result.device.upper():
                    result.problem = f"다른 장치의 STAT 응답 ({result.device})"
                    return result
                result.response_ms = response_ms
                result.app = reader.info["Current App"].strip().upper()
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


def print_result(result):
    serial_number = f" (USB S/N {result.serial_number})" if result.serial_number else ""
    print(f"\n{result.port}{serial_number}")
    if result.app:
        role = {"LISTENER": "앵커", "SIMPLETX": "태그", "IDLE": "대기", "NONE": "대기"}.get(result.app)
        mode = f"{result.app} ({role})" if role else result.app
        print(f"  모드 {mode} | 펌웨어 {result.version or '미확인'}")
        print(f"  UART STAT 응답 확인 ({result.response_ms:.0f} ms)")
    if result.problem:
        print(f"  {result.problem}")
    if result.app == "LISTENER":
        sync = {True: "켜짐", False: "꺼짐", None: "응답 미확인"}[result.sync_master]
        print(f"  동기 마스터 {sync}")

    traffic = result.traffic
    listener_reports = traffic.rx or traffic.tx or traffic.tx_timeouts or traffic.malformed
    if result.seconds and (result.app == "LISTENER" or listener_reports):
        total_rx = sum(traffic.rx.values())
        seconds = result.seconds
        print(f"  UWB 관측 {seconds:.2f}초 | 수신 {total_rx}건, {total_rx / seconds:.1f}건/s "
              f"(동기 {traffic.rx[1]}, 태그 {traffic.rx[2]}, 기타 {total_rx - traffic.rx[1] - traffic.rx[2]})")
        print(f"  동기 송신 보고 {traffic.tx}건 | TX 타임아웃 {traffic.tx_timeouts}건 | 형식 오류 {traffic.malformed}건")
        if not total_rx and not traffic.tx:
            print("  이 구간에서 유효한 UWB 송수신 보고가 없었습니다.")
    if result.app == "SIMPLETX":
        print("  태그의 무선 송신은 앵커 결과의 태그 수신 건수로 확인하세요.")


def positive_seconds(value):
    seconds = float(value)
    if not math.isfinite(seconds) or seconds <= 0:
        raise argparse.ArgumentTypeError("0보다 큰 유한한 초를 입력하세요.")
    return seconds


def main():
    parser = argparse.ArgumentParser(description="연결된 DWM3001CDK의 현재 모드, UART 응답, UWB 트래픽을 확인합니다.")
    parser.add_argument("--port", action="append", help="자동 검색 대신 검사할 포트. 여러 번 지정 가능")
    parser.add_argument("--baud", type=int, default=BAUD, help=f"UART 속도 (기본 {BAUD})")
    parser.add_argument("--seconds", type=positive_seconds, default=3.0, help="UWB 관측 시간 (기본 3초)")
    parser.add_argument("--timeout", type=positive_seconds, default=1.0, help="명령당 응답 대기 시간 (기본 1초)")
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
    for result in results:
        print_result(result)
    return int(any(not result.app or result.problem for result in results))


if __name__ == "__main__":
    raise SystemExit(main())
