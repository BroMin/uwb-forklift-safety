"""실행 중인 J20 장치에 센서와 송신 주기 설정을 적용한다."""

from contextlib import contextmanager
import re
import secrets
from threading import Condition, Lock

from ..common.constants import ANCHOR_ROLES


TAG_MIN_PERIOD_MS = 1
TAG_MAX_PERIOD_MS = 10_000
TAG_REPLY = re.compile(r"TAGCFG: ([01]) (\d{1,5})")


class PortControl:
    """수신 스레드가 읽은 장치 응답과 웹 요청의 명령을 연결한다."""

    def __init__(self, role: str, send):
        self.role = role
        self.write = send
        self.condition = Condition()
        self.write_lock = Lock()
        self.command_lock = Lock()
        self.closed = False
        self.state = {}
        self.revision = 0

    def send(self, command: bytes) -> bool:
        """command의 쓰기를 직렬화하고 닫힌 포트에서는 전송을 거절한다."""
        with self.write_lock:
            return not self.closed and self.write(command)

    def observe(self, line: str) -> None:
        """제어 명령의 응답 한 줄에서 확인된 설정을 갱신한다."""
        if self.role != 'TAG' and line in ('CIR: 0', 'CIR: 1'):
            state = {'cir': line.endswith('1')}
        elif self.role == 'TAG' and (match := TAG_REPLY.fullmatch(line)):
            imu, period = map(int, match.groups())
            if not TAG_MIN_PERIOD_MS <= period <= TAG_MAX_PERIOD_MS:
                return
            state = {'imu': bool(imu), 'period_ms': period}
        else:
            return
        with self.condition:
            self.state = state
            self.revision += 1
            self.condition.notify_all()

    def apply(self, command: bytes, expected: dict) -> dict:
        """command를 전송하고 이번 요청에 해당하는 확인 응답을 최대 2초 기다린다."""
        if not self.command_lock.acquire(blocking=False):
            raise RuntimeError('이 장치의 이전 설정을 확인 중입니다.')
        try:
            with self.condition:
                revision = self.revision
            if not self.send(command):
                raise OSError('J20 명령을 전송하지 못했습니다.')
            with self.condition:
                matched = self.condition.wait_for(
                    lambda: self.closed or (self.revision > revision and self.state == expected),
                    timeout=2,
                )
                if self.closed:
                    raise OSError('J20 연결이 끊겼습니다.')
                if not matched:
                    raise TimeoutError('장치의 설정 응답이 없습니다.')
                return self.state.copy()
        finally:
            self.command_lock.release()

    def close(self) -> None:
        """대기 중인 웹 요청을 깨우고 진행 중인 쓰기가 끝나게 한다."""
        with self.condition:
            self.closed = True
            self.condition.notify_all()
        with self.write_lock:
            pass


class DeviceControl:
    """현재 실행에서 열린 앵커·태그 포트의 설정을 관리한다."""

    def __init__(self):
        self.access_code = secrets.token_hex(8)
        self.lock = Lock()
        self.ports = {}

    @contextmanager
    def connect(self, role: str, send):
        """role의 수신 스레드가 열어 둔 포트를 제어 대상으로 등록한다."""
        port = PortControl(role, send)
        with self.lock:
            self.ports[role] = port
        try:
            yield port
        finally:
            port.close()
            with self.lock:
                if self.ports.get(role) is port:
                    del self.ports[role]

    def snapshot(self) -> dict:
        """연결된 장치와 장치 응답으로 확인한 설정을 반환한다."""
        with self.lock:
            ports = self.ports.copy()
        states = {}
        for role, port in ports.items():
            with port.condition:
                if not port.closed:
                    states[role] = port.state.copy()
        return states

    def set(self, request: dict) -> dict:
        """브라우저 입력에서 허용된 제어 명령 하나를 만들어 적용한다."""
        if not isinstance(request, dict):
            raise ValueError('장치 설정 형식이 잘못됐습니다.')
        role = request.get('role')
        if not isinstance(role, str):
            raise ValueError('제어 장치를 선택하세요.')
        desired = {name: value for name, value in request.items() if name != 'role'}
        if role in ANCHOR_ROLES and set(desired) == {'cir'} and type(desired['cir']) is bool:
            command = f"CIR {int(desired['cir'])}\r"
        elif (role == 'TAG' and set(desired) == {'imu', 'period_ms'} and type(desired['imu']) is bool
              and type(desired['period_ms']) is int and TAG_MIN_PERIOD_MS <= desired['period_ms'] <= TAG_MAX_PERIOD_MS):
            command = f"TAGCFG {int(desired['imu'])} {desired['period_ms']}\r"
        else:
            raise ValueError('CIR 상태 또는 태그 설정(1~10000 ms)을 확인하세요.')
        with self.lock:
            port = self.ports.get(role)
        if port is None:
            raise OSError('선택한 장치의 J20 포트가 연결되어 있지 않습니다.')
        return port.apply(command.encode('ascii'), desired)
