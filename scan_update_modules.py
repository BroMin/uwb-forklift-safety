"""Scan DWM3001CDK serial ports, report traffic, and switch running apps."""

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
from subprocess import TimeoutExpired
import sys
from time import monotonic, sleep
from unicodedata import category, east_asian_width

from firmware.update_firmware import UpdateError, find_tool, parse_boards, run_jlink


BAUD = 230400
JLINK_TIMEOUT_S = 3
J20_USB_ID = (0x1915, 0x520F)
SERIAL_MAP = Path(__file__).resolve().parent / "data" / "id" / "usb_serial_numbers.json"
TAG_MAC = 0x0002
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
    tag_sequences: set[int] = field(default_factory=set)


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
                if source == TAG_MAC and len(frame) >= 21:
                    self.traffic.tag_sequences.add(frame[2])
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
        return getattr(self, response) is not None

    def send(self, command):
        self.connection.write(command + b"\r")


@contextmanager
def open_reader(serial, port, args, *, native_usb=False):
    with closing(serial.Serial(
        baudrate=args.baud, timeout=0.05, write_timeout=args.timeout,
        exclusive=True if os.name == "posix" else None,
    )) as connection:
        connection.dtr = native_usb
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
    sync_master: bool | None = None
    traffic: Traffic = field(default_factory=Traffic)
    problem: str = ""
    j9_serial: str = ""
    j20_serial: str = ""
    native_usb: bool = False
    codes: tuple[tuple[str, str], ...] = ()
    pairing_problem: str = ""


def probe(serial, result, args):
    try:
        with open_reader(serial, result.port, args, native_usb=result.native_usb) as reader:
            deadline = monotonic() + args.timeout
            first_timeout = args.timeout / 2 if result.native_usb else args.timeout
            received = reader.query(b"STAT", "info", first_timeout)
            remaining = deadline - monotonic()
            if result.native_usb and not received and remaining > 0:
                received = reader.query(b"STAT", "info", remaining)
            if not received:
                result.problem = "유효한 STAT 응답 없음"
            else:
                result.device = reader.info["Device"]
                if "DWM3001CDK" not in result.device.upper():
                    result.problem = f"다른 장치의 STAT 응답 ({result.device})"
                    return result
                result.app = reader.app
                if result.app == "LISTENER":
                    reader.query(b"SYNCM", "sync_master", args.timeout)
                    result.sync_master = reader.sync_master

            reader.traffic = result.traffic
            started = monotonic()
            while monotonic() - started < args.seconds:
                reader.read()
    except (serial.SerialException, OSError) as error:
        result.problem = f"시리얼 연결/입출력 오류 ({error})"
    return result


def is_j20(port):
    return (port.vid, port.pid) == J20_USB_ID


def is_candidate(port):
    if is_j20(port) or port.vid == 0x1366:
        return True
    description = f"{port.manufacturer} {port.product} {port.description}".lower()
    return any(name in description for name in ("j-link", "dwm3001"))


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
        return result.sync_master is False and bool(traffic.rx[1] or traffic.rx[TAG_MAC])
    return result.app == "SIMPLETX" and tag_observed


def result_fields(index, result, tag_observed, use_color):
    mode = mode_label(result.app, result.sync_master) if result.app else "모드 미확인"
    if not result.app or result.problem:
        status, color = "통신 미확인", 31
    elif result.app in IDLE_APPS:
        status, color = "통신 정상", 32
    elif is_operating(result, tag_observed):
        status, color = "정상 작동 중", 32
    else:
        status, color = "통신 정상 · UWB 미확인", 33
    status = color_text(status, color, use_color)
    codes = [f"[{color_text(group, 94, use_color)}]-[{role}]" for group, role in result.codes]
    fields = [f"[{index}]:", ", ".join(codes) if codes else "N/A"]
    fields.extend((f"J9S/N: {result.j9_serial or 'N/A'}", f"J20S/N: {result.j20_serial or 'N/A'}",
                   result.port or "N/A", mode, status))
    if result.pairing_problem:
        label = "SWD 검증 실패" if result.j20_serial else "짝 확인 실패"
        fields.append(f"{label} ({result.pairing_problem})")
    if not result.port and result.problem:
        fields.append(result.problem)
    return fields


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


def set_mode(serial, module, mode, args):
    app, sync_master = mode
    expected = IDLE_APPS if app == "NONE" else (app,)
    with open_reader(serial, module.port, args, native_usb=module.native_usb) as reader:
        for _ in range(3):
            if reader.query(b"STAT", "info", args.timeout):
                break
        if not reader.info:
            raise ModeChangeError("전환 전 STAT 응답 없음 (3회 재조회)")
        device = reader.info["Device"]
        if "DWM3001CDK" not in device.upper() or (module.device and device != module.device):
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


def prompt_choice(prompt, choices, *, invalid_message="목록에 있는 번호를 입력하세요."):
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
        print(invalid_message)


def observe_tag_blinks(serial, list_ports, results, args, target_port):
    current_serials = {port.device: port.serial_number for port in list_ports.comports()}
    observed = False
    for anchor in results:
        if anchor.port == target_port or anchor.app != "LISTENER" or anchor.problem:
            continue
        if anchor.serial_number and current_serials.get(anchor.port) != anchor.serial_number:
            continue
        try:
            with open_reader(serial, anchor.port, args, native_usb=anchor.native_usb) as reader:
                reader.connection.reset_input_buffer()
                deadline = monotonic() + args.seconds
                while monotonic() < deadline:
                    reader.read()
                    if len(reader.traffic.tag_sequences) >= 2:
                        return anchor.port, True
                observed = True
        except (serial.SerialException, OSError):
            continue
    return None, observed


def configure_modules(serial, list_ports, results, args, *, redraw=None, report=print):
    modules = {str(i): result for i, result in enumerate(results, 1)}
    if not modules:
        report("선택할 모듈이 없습니다.")
        return 1
    target = prompt_choice("\n장치 번호 또는 all (응답 장치 전체, Enter로 돌아가기) > ", [*modules, "all"])
    if not target:
        return None
    if target == "all":
        selected = [(index, result) for index, result in modules.items() if result.app and not result.problem]
        if not selected:
            report("all로 전환할 응답 장치가 없습니다. 개별 번호를 선택하면 응답을 다시 확인합니다.")
            return 1
    else:
        if not modules[target].port:
            report(f"[{target}] 제어할 시리얼 포트가 없습니다.")
            return 1
        selected = [(target, modules[target])]

    if redraw is not None:
        redraw()
        selection = "응답 장치 전체" if target == "all" else f"[{target}] {modules[target].port}"
        print(f"\n전환 대상 {selection}")
    for index, mode in MODE_CHOICES.items():
        print(f"  {index}. {mode_label(*mode)}")
    choice = prompt_choice("모드 번호 [1~4] (Enter로 돌아가기) > ", MODE_CHOICES)
    if not choice:
        return None

    mode = MODE_CHOICES[choice]
    if redraw is not None:
        redraw()
        print(f"\n{mode_label(*mode)}로 변경 중...", flush=True)
    # The RF address is shared by all project tags. Only use new Blink reports as
    # a fallback after starting one board when the initial scan saw no other tag.
    can_check_blinks = len(selected) == 1 and not any(
        result.app == "SIMPLETX" or result.traffic.rx[TAG_MAC] for result in results
    )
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
        except SimpleTxStatusTimeout as error:
            if can_check_blinks:
                anchor, observed = observe_tag_blinks(serial, list_ports, results, args, module.port)
                if anchor:
                    report(f"{label} | 태그 Blink 수신 확인 (앵커 {anchor}) · STAT 미확인")
                    continue
                rf_status = "앵커에서 새 태그 Blink 2건 미확인" if observed else "관측 가능한 앵커 포트 없음"
            elif len(selected) != 1:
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


def j9_serial_number(value):
    if isinstance(value, str) and re.fullmatch(r"[0-9]{1,12}", value):
        return value.lstrip("0")
    return ""


def j20_serial_number(value):
    if isinstance(value, str) and re.fullmatch(r"[C-F][0-9A-F]{11}", value, re.IGNORECASE):
        return value.upper()
    return ""


def unique_json_keys(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"중복 JSON 키 {key!r}")
        result[key] = value
    return result


def load_serial_map(path, warnings):
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=unique_json_keys)
    except FileNotFoundError:
        return {}
    except (ValueError, OSError) as error:
        warnings.append(f"{path.name} 읽기 실패 ({error})")
        return {}
    if not isinstance(data, dict):
        warnings.append(f"{path.name}의 최상위 항목은 코드별 객체여야 합니다.")
        return {}

    serial_map = {}
    for group, modules in data.items():
        if not isinstance(modules, dict):
            warnings.append(f"{group} 항목은 보드 코드별 객체여야 합니다.")
            continue
        use_by_number = defaultdict(list)
        for role, entry in modules.items():
            if not isinstance(entry, dict):
                warnings.append(f"{group}-{role} 항목은 J9/J20 객체여야 합니다.")
                continue
            numbers = []
            for port, normalize in (("J9", j9_serial_number), ("J20", j20_serial_number)):
                value = entry.get(port)
                number = normalize(value)
                if not number and value not in (None, "", "-"):
                    warnings.append(f"{group}-{role}의 {port} 일련번호 형식이 잘못됐습니다 ({value!r}).")
                if number:
                    use_by_number[port, number].append(role)
                numbers.append(number)
            serial_map[group, role] = tuple(numbers)
        for (port, number), roles in use_by_number.items():
            if len(roles) > 1:
                codes = ", ".join(f"{group}-{role}" for role in roles)
                warnings.append(f"{port} {number}가 {codes}에 중복 등록됐습니다.")
    return serial_map


def matching_codes(serial_map, j9, j20, warnings, *, checked_by_swd=True):
    matches = defaultdict(list)
    for (group, role), (known_j9, known_j20) in serial_map.items():
        same_j9 = bool(j9 and j9 == known_j9)
        same_j20 = bool(j20 and j20 == known_j20)
        if not same_j9 and not same_j20:
            continue
        if checked_by_swd and same_j9 and known_j20 and j20 and j20 != known_j20:
            warnings.append(f"{group}-{role}의 J20 기록 {known_j20}와 SWD로 확인한 {j20}가 다릅니다 (J9 {j9}).")
        if checked_by_swd and same_j20 and known_j9 and j9 and j9 != known_j9:
            warnings.append(f"{group}-{role}의 J9 기록 {known_j9}와 SWD로 확인한 {j9}가 다릅니다 (J20 {j20}).")
        matches[group].append(role)
    codes = []
    for group, roles in matches.items():
        if len(roles) == 1:
            codes.append((group, roles[0]))
            continue
        if j9 and j20:
            entries = ", ".join(f"{group}-{role}" for role in roles)
            warnings.append(f"확인한 J9 {j9}와 J20 {j20}의 코드가 {entries}로 겹칩니다.")
        codes.append((group, "N/A"))
    return tuple(codes)


def registered_pairs(serial_map, j9_ports, j20_ports):
    j9_to_j20 = defaultdict(set)
    j20_to_j9 = defaultdict(set)
    for j9, j20 in serial_map.values():
        if j9 and j20:
            j9_to_j20[j9].add(j20)
            j20_to_j9[j20].add(j9)
    pairs = {}
    for j9 in j9_ports:
        candidates = j9_to_j20[j9]
        if len(candidates) == 1:
            j20 = next(iter(candidates))
            if len(j20_to_j9[j20]) == 1 and len(j20_ports.get(j20, ())) == 1:
                pairs[j9] = j20
    return pairs


def timeout_detail(error):
    output = error.stdout or ""
    if isinstance(output, bytes):
        output = output.decode("utf-8", errors="replace")
    lines = [line.strip() for line in output.splitlines() if line.strip() and line.strip() != "J-Link>"]
    detail = f" · 마지막 출력 {lines[-1][:140]}" if lines else " · 출력 없음"
    return f"{error.timeout:g}초 시간 초과{detail}"


def read_j20_serial(executable, j9):
    # Select the generic core to avoid device-specific reset or unlock on attach.
    output = run_jlink(executable, [
        "exec SetAllowStopMode = 0", "connect", "mem32 0x10000100 1", "mem32 0x100000A4 2", "exit",
    ], serial=j9, device="Cortex-M4", auto_connect=False, timeout=JLINK_TIMEOUT_S, quiet=True)
    part = re.search(r"(?im)^\s*(?:0x)?10000100\s*[:=]\s*(?:0x)?00052833\b", output)
    address = re.search(
        r"(?im)^\s*(?:0x)?100000a4\s*[:=]\s*(?:0x)?([0-9a-f]{8})[ \t]+(?:0x)?([0-9a-f]{8})\b", output,
    )
    if not part or not address:
        raise UpdateError("nRF52833 FICR 응답 없음")
    low, high = (int(word, 16) for word in address.groups())
    if (low, high) in ((0, 0), (0xFFFFFFFF, 0xFFFFFFFF)):
        raise UpdateError("유효한 nRF52833 주소를 읽지 못함")
    return f"{(high & 0xFFFF) | 0xC000:04X}{low:08X}"


@dataclass
class Scan:
    results: list[Result] = field(default_factory=list)
    warnings: list[str] = field(default_factory=list)
    notes: list[str] = field(default_factory=list)


def probe_rows(serial, rows, args):
    connected_count = sum(bool(row.port) for row in rows)
    if not connected_count:
        return rows

    def inspect(row):
        return probe(serial, row, args) if row.port else row

    with ThreadPoolExecutor(max_workers=connected_count) as executor:
        return list(executor.map(inspect, rows))


def refresh_serial_status(serial, list_ports, scan, args):
    ports_by_serial = defaultdict(list)
    for port in list_ports.comports():
        if port.serial_number:
            ports_by_serial[port.serial_number].append(port)

    rows = []
    for previous in scan.results:
        row = replace(previous, app="", device="", sync_master=None, traffic=Traffic(), problem="")
        if row.serial_number:
            candidates = ports_by_serial[row.serial_number]
            if row.native_usb:
                candidates = [port for port in candidates if is_j20(port)]
            elif row.j9_serial:
                candidates = [port for port in candidates if port.vid == 0x1366]
            if len(candidates) == 1:
                row.port = candidates[0].device
            else:
                row.port = ""
                row.problem = "이전 시리얼 포트를 확인하지 못함 · 다시 스캔 필요"
        rows.append(row)
    port_counts = Counter(row.port for row in rows if row.port)
    for row in rows:
        if port_counts[row.port] > 1:
            row.port = ""
            row.problem = "시리얼 포트가 여러 행과 일치함 · 다시 스캔 필요"
    return replace(scan, results=probe_rows(serial, rows, args))


def discover_j9_probes(j9_ports, include_all_probes, notes):
    detected_probes = set()
    executable = None
    if include_all_probes or j9_ports:
        try:
            executable = find_tool("JLink.exe", "JLinkExe")
            output = run_jlink(executable, ["ShowEmuList USB", "exit"], timeout=JLINK_TIMEOUT_S, quiet=True)
            detected_probes = {number for serial_number in parse_boards(output)
                               if (number := j9_serial_number(serial_number))}
        except TimeoutExpired as error:
            notes.append(f"J-Link 검색 미확인 ({timeout_detail(error)})")
        except (UpdateError, OSError) as error:
            notes.append(f"J-Link 검색 미확인 ({error})")
    if include_all_probes:
        for number in sorted(detected_probes):
            j9_ports.setdefault(number, "")

    return executable, detected_probes


def read_j9_addresses(executable, detected_probes, targets):
    addresses = {}
    errors = {}
    for j9 in targets:
        if j9 not in detected_probes:
            errors[j9] = "J-Link Commander에서 J9를 확인하지 못함"
            continue
        try:
            addresses[j9] = read_j20_serial(executable, j9)
        except TimeoutExpired as error:
            errors[j9] = timeout_detail(error)
        except (UpdateError, OSError) as error:
            errors[j9] = str(error)
    return addresses, errors


def scan_modules(serial, list_ports, args):
    scan = Scan()
    serial_map = load_serial_map(SERIAL_MAP, scan.warnings)
    available = {port.device: port for port in sorted(list_ports.comports())}
    selected = (dict.fromkeys(args.port) if args.port else
                {name: None for name, port in available.items() if is_candidate(port)})
    j9_ports = {}
    j20_ports = defaultdict(list)
    other_ports = []
    for name in selected:
        port = available.get(name)
        if port and is_j20(port):
            j20_ports[j20_serial_number(port.serial_number)].append(name)
        elif port and port.vid == 0x1366 and (number := j9_serial_number(port.serial_number)):
            j9_ports.setdefault(number, name)
        else:
            other_ports.append(name)

    executable, detected_probes = discover_j9_probes(j9_ports, not args.port, scan.notes)
    registered = registered_pairs(serial_map, j9_ports, j20_ports)
    unique_j20 = {number for number, ports in j20_ports.items() if number and len(ports) == 1}
    unmatched_j20 = unique_j20.difference(registered.values())
    targets = [j9 for j9 in j9_ports if args.verify_pairs or (unmatched_j20 and j9 not in registered)]
    addresses, pairing_errors = read_j9_addresses(executable, detected_probes, targets)
    read_serials = set(addresses.values())
    expected_j20 = addresses | {j9: j20 for j9, j20 in registered.items()
                               if j9 not in addresses and j20 not in read_serials}
    expected_counts = Counter(expected_j20.values())
    for number, count in expected_counts.items():
        if count > 1:
            scan.warnings.append(f"여러 J9에서 같은 J20 일련번호 {number}가 읽혔습니다.")
    for number, ports in j20_ports.items():
        if number and len(ports) > 1:
            scan.warnings.append(f"J20 {number}가 여러 포트에서 감지됐습니다 ({', '.join(ports)}).")

    rows = []
    paired_ports = set()
    for j9, j9_port in j9_ports.items():
        expected = expected_j20.get(j9, "")
        candidates = j20_ports.get(expected, []) if expected else []
        paired = expected_counts[expected] == 1 and len(candidates) == 1
        port = candidates[0] if paired else j9_port
        if paired:
            paired_ports.add(port)
        codes = matching_codes(serial_map, j9, expected, scan.warnings, checked_by_swd=j9 in addresses)
        rows.append(Result(port, j9_serial=j9.zfill(12), j20_serial=expected if paired else "",
                           native_usb=paired, codes=codes, pairing_problem=pairing_errors.get(j9, "")))
    for j20, ports in j20_ports.items():
        for port in ports:
            if port not in paired_ports:
                codes = matching_codes(serial_map, "", j20, scan.warnings)
                rows.append(Result(port, j20_serial=j20, native_usb=True, codes=codes))
    rows.extend(Result(port) for port in other_ports)

    for row in rows:
        row.serial_number = getattr(available.get(row.port), "serial_number", None) or ""
    scan.results = probe_rows(serial, rows, args)
    return scan


def print_scan(scan, baud):
    results = scan.results
    if results:
        ports = ", ".join(result.port for result in results if result.port)
        print(f"{baud} baud | 검사 포트 {ports or 'N/A'}")
    else:
        print("DWM3001CDK 후보 포트가 없습니다. 다른 USB-UART 어댑터는 --port로 지정하세요.")
    # Project tags use the same source address, so multiple tags cannot be identified by RF reports.
    tag_observed = sum(result.app == "SIMPLETX" for result in results) == 1 and any(
        result.app == "LISTENER" and not result.problem and result.traffic.rx[TAG_MAC] for result in results
    )
    use_color = sys.stdout.isatty()
    rows = [result_fields(index, result, tag_observed, use_color) for index, result in enumerate(results, 1)]
    widths = [max(map(terminal_width, column)) for column in zip(*rows)]
    for row in rows:
        aligned = [value + " " * (width - terminal_width(value)) for value, width in zip(row[:-1], widths)]
        aligned.extend(row[len(aligned):])
        print(f"{aligned[0]} {' | '.join(aligned[1:])}")
    for note in scan.notes:
        print(note)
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
            print_scan(scan, args.baud)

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
            print("  1. 모드 변경 (다음 화면에서 장치 번호 선택)")
            print("  2. 다시 스캔")
            action = prompt_choice(
                "작업 번호 [1/2] (Enter 또는 q로 종료) > ", ("1", "2"),
                invalid_message="작업 번호 1 또는 2를 입력하세요. 장치 번호는 모드 변경에서 선택합니다.",
            )
            if not action:
                return int(change_failed or scan_failed(scan.results) or bool(scan.warnings))

            if action == "1":
                messages = []
                outcome = configure_modules(
                    serial, list_ports, scan.results, args, redraw=show_results if can_redraw else None,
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


def main():
    parser = argparse.ArgumentParser(description="연결된 DWM3001CDK를 진단하고 실행 모드를 전환합니다.")
    parser.add_argument("--port", action="append", help="자동 검색 대신 검사할 포트. 여러 번 지정 가능")
    parser.add_argument("--baud", type=int, default=BAUD, help=f"UART 속도 (기본 {BAUD})")
    parser.add_argument("--seconds", type=positive_seconds, default=3.0, help="UWB 관측 시간 (기본 3초)")
    parser.add_argument("--timeout", type=positive_seconds, default=1.0, help="명령당 응답 대기 시간 (기본 1초)")
    parser.add_argument("--scan-only", action="store_true", help="상태만 표시하고 종료")
    parser.add_argument("--verify-pairs", action="store_true", help="등록된 짝도 SWD로 확인")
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
        print_scan(scan, args.baud)
        return int(scan_failed(scan.results) or bool(scan.warnings))
    try:
        return interactive_menu(serial, list_ports, args)
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
