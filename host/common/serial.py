"""
DWM3001CDK의 등록 정보와 연결된 USB 포트를 대조해 시리얼 연결을 준비함
일련번호표 읽기 → 그룹·역할별 포트 찾기 → 시리얼 포트 열기
"""

from __future__ import annotations

from collections import Counter, defaultdict
from collections.abc import Collection, Iterable
import json
import os
from pathlib import Path
import re
from types import ModuleType
from typing import TYPE_CHECKING, Literal

from .constants import BAUD, J9_USB_VID, J20_USB_ID

if TYPE_CHECKING:
    from serial.tools.list_ports_common import ListPortInfo


SERIAL_MAP = Path(__file__).resolve().parents[2] / "data" / "id" / "usb_serial_numbers.json"


# USB 포트 식별과 일련번호 비교

def is_j9(port: ListPortInfo):
    """USB 열거 결과의 제조사 ID로 J9의 J-Link 포트를 판별함."""
    return port.vid == J9_USB_VID


def is_j20(port: ListPortInfo):
    """USB 열거 결과의 제조사 ID와 제품 ID로 J20 CDC 포트를 판별함."""
    return (port.vid, port.pid) == J20_USB_ID


def j9_serial_number(value: object):
    """1~12자리 숫자 문자열의 선행 0을 빼서 등록 번호와 비교함. 형식이 다르면 빈 문자열."""
    if isinstance(value, str) and re.fullmatch(r"[0-9]{1,12}", value):
        return value.lstrip("0")
    return ""


def j20_serial_number(value: object):
    """C~F로 시작하는 12자리 16진수 문자열을 대문자로 맞춤. 형식이 다르면 빈 문자열."""
    if isinstance(value, str) and re.fullmatch(r"[C-F][0-9A-F]{11}", value, re.IGNORECASE):
        return value.upper()
    return ""


# JSON 등록표 읽기

def unique_json_keys(pairs: list[tuple[str, object]]):
    """JSON 객체의 키·값 쌍을 딕셔너리로 변환하고, 키가 반복되면 오류를 냄."""
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"중복 JSON 키 {key!r}")
        result[key] = value
    return result


def is_tag_role(role: str) -> bool:
    """기존 TAG와 번호가 붙은 TAG1, TAG2 등의 J20 역할만 인정한다."""
    return isinstance(role, str) and re.fullmatch(r"TAG[0-9]*", role) is not None


def tag_address(value: object) -> int | None:
    """등록표의 10진수 MAC을 태그 주소 범위로 검증한다."""
    if isinstance(value, str) and re.fullmatch(r"[0-9]{1,5}", value):
        value = int(value)
    return value if type(value) is int and 2 <= value <= 65534 else None


def tag_display_names(group: str, path: Path = SERIAL_MAP) -> dict[int, str]:
    """지정한 장치 그룹에서 Blink MAC이 유일한 태그의 등록 ID를 읽는다."""
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=unique_json_keys)
    except (OSError, ValueError):
        return {}
    modules = data.get(group) if isinstance(data, dict) else None
    if not isinstance(modules, dict):
        return {}
    names = defaultdict(list)
    for role, entry in modules.items():
        if not isinstance(entry, dict) or not role.strip():
            continue
        if not role.upper().startswith("TAG") and entry.get("MODE") != "SIMPLETX":
            continue
        mac = tag_address(entry.get("MAC", 2 if role == "TAG" else None))
        if mac is not None:
            names[mac].append(role)
    return {mac: roles[0] for mac, roles in names.items() if len(roles) == 1}


def load_serial_map(path: Path, warnings: list[str], *, tag_macs: dict | None = None):
    """
    일련번호표에서 그룹·역할별 J9/J20 번호와 등록 MODE를 읽음
    path: 등록표 경로, warnings: 읽기·검증 경고를 추가할 목록
    tag_macs: 스캔 시 그룹·역할별로 명시된 MAC을 받을 선택적 사전
    반환: {(그룹, 역할): (J9 번호, J20 번호)}, {(그룹, 역할): MODE}
    """
    #[1]: 등록표를 열고 JSON 객체인지 확인함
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

    #[2]: 그룹과 역할을 순회하며 번호와 MODE를 모음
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
            #---[2-1]: J9/J20 번호를 비교용 형식으로 바꾸고, 미등록 값은 빈 문자열로 보관함
            numbers = []
            for port, normalize in (("J9", j9_serial_number), ("J20", j20_serial_number)):
                value = entry.get(port)
                number = normalize(value)
                if not number and value not in (None, "", "-"):
                    warnings.append(f"{group}-{role}의 {port} 일련번호 형식이 잘못됐습니다 ({value!r}).")
                if number:
                    use_by_number[port, number].append(role)
                numbers.append(number)
            #---[2-2]: 번호 쌍과 등록된 MODE를 각각 보관함
            serial_map[group, role] = tuple(numbers)
            if tag_macs is not None and "MAC" in entry:
                tag_macs[group, role] = tag_address(entry["MAC"])
            if entry.get("MODE") not in (None, "", "-"):
                mode_values[group, role] = entry["MODE"]
        # 같은 그룹 안에서 동일한 포트 종류와 번호를 둘 이상의 역할에 등록했는지 확인함
        for (port, number), roles in use_by_number.items():
            if len(roles) > 1:
                codes = ", ".join(f"{group}-{role}" for role in roles)
                warnings.append(f"{port} {number}가 {codes}에 중복 등록됐습니다.")
    return serial_map, mode_values


# 역할별 포트 검색과 연결

def find_uwb_ports(
    list_ports: ModuleType,
    group: str,
    roles: Iterable[str],
    *,
    transport: Literal["J9", "J20"] = "J20",
    optional_roles: Collection[str] = (),
    include_tags: bool = False,
    serial_map_path: Path = SERIAL_MAP,
):
    """
    지정한 그룹의 일련번호표와 현재 USB 목록을 대조해 역할별 포트를 찾음
    list_ports: comports()를 제공하는 pyserial 모듈, group: PI4 같은 그룹 코드
    roles: 확인할 역할, optional_roles: 미연결 경고를 생략할 역할
    transport: 조회할 커넥터, serial_map_path: 일련번호표 경로
    반환: {역할: 포트 경로}, {역할: 등록 번호}, 경고 목록
    """
    #[1]: 선택한 그룹에서 J9 또는 J20 번호만 꺼냄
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

    #[2]: 등록 번호의 중복 횟수를 세고, 연결된 포트를 같은 일련번호 형식으로 모음
    counts = Counter(number for number in registered.values() if number)
    devices = defaultdict(list)
    for port in list_ports.comports():
        if is_connector(port) and (number := normalize(port.serial_number)):
            devices[number].append(port.device)

    #[3]: 등록과 연결 양쪽에서 번호가 하나씩 일치하는 역할만 선택함
    selected = {}
    if include_tags:
        optional_roles = tuple(dict.fromkeys((*optional_roles, *filter(is_tag_role, registered))))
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


def packet_waiter(connection):
    """실시간 J20 포트에 데이터가 올 때까지 기다리는 함수를 만든다. 미지원 포트는 기존 읽기를 쓴다."""
    backend = type(connection).__module__
    if backend not in ('serial.serialwin32', 'serial.serialposix') or not connection.timeout:
        return None
    if backend == 'serial.serialposix':
        import select
        return lambda: bool(select.select([connection], [], [], connection.timeout)[0])

    from ctypes import byref, WinError
    from serial import win32

    handle = getattr(connection, '_port_handle', None)
    reader = getattr(connection, '_overlapped_read', None)
    if handle is None or reader is None or not win32.SetCommMask(handle, win32.EV_RXCHAR | win32.EV_ERR):
        return None

    # 포트당 수신 스레드 하나만 동작한다. 읽기와 대기는 같은 이벤트를 순서대로 쓴다.
    overlap = win32.OVERLAPPED()
    overlap.hEvent = reader.hEvent
    mask, count = win32.DWORD(), win32.DWORD()
    timeout_ms = max(1, int(connection.timeout * 1000))
    wait_timeout = 258  # WAIT_TIMEOUT
    mask_ptr, count_ptr, operation = byref(mask), byref(count), byref(overlap)

    def wait():
        if not win32.ResetEvent(overlap.hEvent):
            raise WinError()
        if win32.WaitCommEvent(handle, mask_ptr, operation):
            return True
        error = win32.GetLastError()
        if error != win32.ERROR_IO_PENDING:
            raise WinError(error)
        # 제한 시간이나 중단 시에도 비동기 작업을 회수한 후에만 이벤트를 재사용한다.
        result = None
        try:
            result = win32.WaitForSingleObject(overlap.hEvent, timeout_ms)
        finally:
            if result != 0:
                win32.CancelIoEx(handle, operation)
            ok = win32.GetOverlappedResult(handle, operation, count_ptr, True)
        if not ok:
            error = win32.GetLastError()
            if result == wait_timeout and error == win32.ERROR_OPERATION_ABORTED:
                return False
            raise WinError(error)
        return True

    return wait


def open_serial_port(
    serial: ModuleType, port: str, *, timeout: float | None, baudrate: int = BAUD, write_timeout: float | None = None,
):
    """
    지정한 경로의 시리얼 포트를 열어 연결 객체를 반환함
    serial: Serial을 제공하는 pyserial 모듈, port: 장치 경로
    timeout/write_timeout: 읽기·쓰기 대기 시간 [s], baudrate: 시리얼 설정값 [baud]
    """
    #[1]: 읽기·쓰기 조건을 설정함. POSIX에서는 다른 프로세스와 포트가 겹치지 않도록 단독으로 엶
    connection = serial.Serial(
        baudrate=baudrate, timeout=timeout, write_timeout=write_timeout,
        exclusive=True if os.name == "posix" else None,
    )
    #[2]: J20 CDC가 포트 열림을 인식하도록 연결을 열기 전에 DTR을 올림
    connection.dtr = True
    connection.rts = False
    connection.port = port
    connection.open()
    return connection
