"""DWM3001CDK 일련번호표를 읽고 연결된 USB 시리얼 포트를 찾는다."""

from collections import Counter, defaultdict
import json
import os
from pathlib import Path
import re

from .constants import BAUD, J9_USB_VID, J20_USB_ID


SERIAL_MAP = Path(__file__).resolve().parents[2] / "data" / "id" / "usb_serial_numbers.json"


# USB 식별자와 일련번호를 정규화한다.

def is_j9(port):
    return port.vid == J9_USB_VID


def is_j20(port):
    return (port.vid, port.pid) == J20_USB_ID


def j9_serial_number(value):
    if isinstance(value, str) and re.fullmatch(r"[0-9]{1,12}", value):
        return value.lstrip("0")
    return ""


def j20_serial_number(value):
    if isinstance(value, str) and re.fullmatch(r"[C-F][0-9A-F]{11}", value, re.IGNORECASE):
        return value.upper()
    return ""


def unique_json_keys(pairs):
    """같은 JSON 키를 두 번 선언하면 설정을 거부한다."""
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"중복 JSON 키 {key!r}")
        result[key] = value
    return result


def load_serial_map(path, warnings):
    """그룹·역할별 J9/J20 번호와 등록 MODE를 읽는다."""
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=unique_json_keys)
    except FileNotFoundError:
        return {}, {}
    except (ValueError, OSError) as error:
        warnings.append(f"{path.name} 읽기 실패 ({error})")
        return {}, {}
    if not isinstance(data, dict):
        warnings.append(f"{path.name}의 최상위 항목은 코드별 객체여야 합니다.")
        return {}, {}

    serial_map = {}
    mode_values = {}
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
            if entry.get("MODE") not in (None, "", "-"):
                mode_values[group, role] = entry["MODE"]
        for (port, number), roles in use_by_number.items():
            if len(roles) > 1:
                codes = ", ".join(f"{group}-{role}" for role in roles)
                warnings.append(f"{port} {number}가 {codes}에 중복 등록됐습니다.")
    return serial_map, mode_values


def find_uwb_ports(list_ports, group, roles, *, transport="J20", optional_roles=(), serial_map_path=SERIAL_MAP):
    """한 그룹에서 일련번호가 유일하게 일치하는 역할별 포트를 반환한다."""
    warnings = []
    serial_map, _ = load_serial_map(serial_map_path, warnings)
    port_index, normalize, is_connector = {
        "J9": (0, j9_serial_number, is_j9),
        "J20": (1, j20_serial_number, is_j20),
    }[transport]
    registered = {role: numbers[port_index] for (entry_group, role), numbers in serial_map.items()
                  if entry_group == group}
    if not registered:
        warnings.append(f"{serial_map_path.name}에 {group} 그룹이 없습니다.")
        return {}, registered, warnings

    counts = Counter(number for number in registered.values() if number)
    devices = defaultdict(list)
    for port in list_ports.comports():
        if is_connector(port) and (number := normalize(port.serial_number)):
            devices[number].append(port.device)

    selected = {}
    for role in (*roles, *optional_roles):
        number = registered.get(role)
        candidates = devices.get(number, [])
        # TAG처럼 연결이 선택인 역할은 포트가 없을 때 별도 경고를 내지 않는다.
        if role in optional_roles and not candidates:
            continue
        if not number:
            warnings.append(f"[{group}-{role}] {transport} 일련번호 미등록")
        elif counts[number] != 1:
            warnings.append(f"[{group}-{role}] {transport} 일련번호 중복 등록 (S/N {number})")
        elif not candidates:
            warnings.append(f"[{group}-{role}] {transport} 포트 없음 (S/N {number})")
        elif len(candidates) > 1:
            warnings.append(f"[{group}-{role}] {transport} 포트 중복 (S/N {number} · {', '.join(candidates)})")
        else:
            selected[role] = candidates[0]
    return selected, registered, warnings


def open_serial_port(serial, port, *, timeout, baudrate=BAUD, write_timeout=None):
    """시리얼 포트를 열기 전에 DTR을 설정해 J20 CDC 수신을 준비한다."""
    connection = serial.Serial(
        baudrate=baudrate, timeout=timeout, write_timeout=write_timeout,
        exclusive=True if os.name == "posix" else None,
    )
    connection.dtr = True
    connection.rts = False
    connection.port = port
    connection.open()
    return connection
