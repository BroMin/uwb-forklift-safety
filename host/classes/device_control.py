"""실행 중인 J20 장치에 센서와 송신 주기 설정을 적용한다."""

from contextlib import contextmanager
import re
import secrets
from threading import Condition, Lock

from ..common.constants import ANCHOR_ROLES
from ..common.schedule import schedule_command
from ..common.serial import is_tag_role
from ..common.sensors import CIR_MAX_SAMPLES


TAG_MIN_PERIOD_MS = 1
TAG_MAX_PERIOD_MS = 10_000
TAG_REPLY = re.compile(r"TAGCFG: ([01]) (\d{1,5})")
CIR_WINDOW_REPLY = re.compile(r"CIRWIN: (\d{1,4}) (\d{1,4})")


class PortControl:
    """수신 스레드가 읽은 장치 응답과 웹 요청의 명령을 연결한다."""

    def __init__(self, role: str, send, *, starting=False):
        self.role = role
        self.is_tag = is_tag_role(role)
        self.write = send
        self.condition = Condition()
        self.write_lock = Lock()
        self.command_lock = Lock()
        self.closed = False
        self.starting = starting
        # 사용자 의도는 늦게 도착한 장치 응답과 별개로 유지한다.
        self.cir_requested = role in ANCHOR_ROLES
        self.state = {}
        self.revision = 0
        self.observed_at = {}

    def send(self, command: bytes) -> bool:
        """command의 쓰기를 직렬화하고 닫힌 포트에서는 전송을 거절한다."""
        with self.write_lock:
            return not self.closed and self.write(command)

    def retry_cir(self) -> bool | None:
        """수동 명령과 겹치면 건너뛴다. 수신 스레드에서 응답 대기를 하지 않는다."""
        with self.write_lock:
            if self.closed or not self.cir_requested or self.command_lock.locked():
                return None
            return self.write(b'CIR 1\r')

    def observe(self, line: str) -> dict | None:
        """응답 한 줄에서 SDK가 앞에 붙인 명령 에코를 걷어내고 확인된 설정을 갱신한다."""
        line = line.strip().rsplit('\r', 1)[-1].strip()
        if not self.is_tag and (match := re.fullmatch(r'SCHED: ([0-9]{1,5})', line)):
            state = {'schedule_revision': int(match[1])}
        elif not self.is_tag and (match := re.fullmatch(r'IMURATE: ([0-9]{1,3})', line)):
            state = {'imu_hz': int(match[1])}
        elif self.is_tag and (match := re.fullmatch(r'TAGID: ([0-9]{1,5})', line)):
            state = {'mac': int(match[1])}
        elif not self.is_tag and line in ('SYNCM: 0', 'SYNCM: 1'):
            state = {'sync_master': line.endswith('1')}
        elif not self.is_tag and line in ('CIR: 0', 'CIR: 1'):
            state = {'cir': line.endswith('1')}
        elif not self.is_tag and (match := CIR_WINDOW_REPLY.fullmatch(line)):
            before, after = map(int, match.groups())
            if after < 1 or before + after > CIR_MAX_SAMPLES:
                return
            state = {'before': before, 'after': after}
        elif self.is_tag and (match := TAG_REPLY.fullmatch(line)):
            imu, period = map(int, match.groups())
            if not TAG_MIN_PERIOD_MS <= period <= TAG_MAX_PERIOD_MS:
                return
            state = {'imu': bool(imu), 'period_ms': period}
        else:
            return
        self.observe_state(state)
        return state

    def observe_state(self, values: dict, *, periodic: bool = False) -> None:
        """이번 응답으로 확인한 설정 항목의 값을 갱신한다."""
        with self.condition:
            if periodic and all(self.state.get(key) == value for key, value in values.items()):
                return
            self.revision += 1
            self.state.update(values)
            self.observed_at.update(dict.fromkeys(values, self.revision))
            self.condition.notify_all()

    def apply(self, command: bytes, expected: dict, *, timeout: float = 2, retry: bool = False) -> dict:
        """command를 보내고 새 응답을 timeout초까지 기다린다. retry로 같은 설정을 한 번 더 보낼 수 있다."""
        if self.starting:
            raise RuntimeError('장치 시작 설정을 확인 중입니다. 잠시 후 다시 시도하세요.')
        if not self.command_lock.acquire(blocking=False):
            raise RuntimeError('이 장치의 이전 설정을 확인 중입니다.')
        try:
            if 'cir' in expected:
                self.cir_requested = expected['cir']
            with self.condition:
                revision = self.revision
            attempts = 2 if retry else 1
            for _ in range(attempts):
                if not self.send(command):
                    raise OSError('J20 명령을 전송하지 못했습니다.')
                with self.condition:
                    matched = self.condition.wait_for(
                        lambda: self.closed or all(self.observed_at.get(key, 0) > revision and self.state.get(key) == value
                                                   for key, value in expected.items()),
                        timeout=timeout / attempts,
                    )
                    if self.closed:
                        raise OSError('J20 연결이 끊겼습니다.')
                    if matched:
                        return self.state.copy()
            raise TimeoutError('장치의 설정 응답이 없습니다.')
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

    def __init__(self, master: str = 'RX1', config=None):
        self.access_code = secrets.token_hex(8)
        self.master = master
        self.lock = Lock()
        self.window_lock = Lock()
        self.ports = {}
        self.schedule = None
        self.schedule_lock = Lock()
        self.confirmed = {}
        if config:
            self.schedule = dict(revision=secrets.randbelow(65535)+1, period_ms=config.sync_period_ms,
                                 hz=config.imu_sample_rate_hz, delays=config.tag_delays_us)

    def startup_commands(self, name):
        """포트별 시작 명령과 응답 필드, 기대값을 순서대로 반환한다. 조회는 값만 확인한다."""
        schedule = self.schedule
        if is_tag_role(name):
            yield (b'TAGID\r', 'mac', None) if schedule else (b'TAGCFG\r', 'imu', None)
            return
        yield b'CIR 1\r', 'cir', True
        yield b'CIRWIN\r', 'before', None
        if schedule:
            yield f"IMURATE {schedule['hz']}\r".encode(), 'imu_hz', schedule['hz']
            if name == self.master:
                yield schedule_command(**schedule), 'schedule_revision', schedule['revision']
            else:
                yield b'SYNCM 0\r', 'sync_master', False

    def observe_schedule(self, mac, version, hz):
        with self.lock:
            if self.schedule and self.schedule['revision'] == version and str(mac) in self.schedule['delays']:
                self.confirmed[str(mac)] = hz

    def set_schedule(self, desired):
        if set(desired) != {'period_ms', 'delays', 'hz'} or not self.schedule:
            raise ValueError('주기, MAC별 지연, IMU 주파수가 필요합니다.')
        with self.schedule_lock:
            with self.lock:
                ports = self.ports.copy()
                settings = dict(desired, revision=self.schedule['revision'] % 65535 + 1)
            command = schedule_command(**settings)
            if self.master not in ports:
                raise OSError('마스터 연결이 필요합니다.')
            ports[self.master].apply(command, dict(schedule_revision=settings['revision']), retry=True)
            with self.lock:
                self.schedule = settings
                self.confirmed = {}
            failed = []
            for name, port in ports.items():
                if name in ANCHOR_ROLES:
                    try:
                        port.apply(f"IMURATE {settings['hz']}\r".encode(), dict(imu_hz=settings['hz']), retry=True)
                    except (OSError, RuntimeError):
                        failed.append(name)
            if failed:
                raise OSError(f"시간표 적용 완료. 앵커 IMU 응답 미확인 {', '.join(failed)}")
            return self.snapshot()['SCHEDULE']

    @contextmanager
    def connect(self, role: str, send, *, starting=False):
        """role의 수신 스레드가 열어 둔 포트를 제어 대상으로 등록한다."""
        port = PortControl(role, send, starting=starting)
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
        if self.master in states:
            state = states[self.master]
            states['TAG_WIRELESS'] = dict(anchor=self.master, period_ms=state.pop('tag_period_ms', None))
            state.pop('tag_request_id', None)
            with self.lock:
                if self.schedule:
                    states['SCHEDULE'] = dict(self.schedule, confirmed=self.confirmed.copy(),
                                              accepted=state.get('schedule_revision') == self.schedule['revision'])
        return states

    def observe_tag_period(self, request_id: int, period_ms: int, mac: int = 2) -> None:
        """동기 마스터가 받은 Blink에서 태그가 적용한 주기와 요청 ID를 확인한다."""
        if TAG_MIN_PERIOD_MS <= period_ms <= TAG_MAX_PERIOD_MS:
            with self.lock:
                relay = self.ports.get(self.master)
                tags = [port for port in self.ports.values() if port.is_tag]
            if relay is not None:
                relay.observe_state(dict(tag_request_id=request_id, tag_period_ms=period_ms), periodic=True)
            for tag in tags:
                with tag.condition:
                    address = tag.state.get('mac', 2 if tag.role == 'TAG' else None)
                if address == mac:
                    tag.observe_state(dict(period_ms=period_ms), periodic=True)

    def apply_cir_window(self, before: int, after: int) -> dict:
        """연결된 모든 앵커에 공통 CIR 창을 적용하고 응답 실패를 모은다."""
        if not self.window_lock.acquire(blocking=False):
            raise RuntimeError('앞서 요청한 CIR 창을 적용 중입니다.')
        try:
            with self.lock:
                ports = {name: self.ports[name] for name in sorted(ANCHOR_ROLES) if name in self.ports}
            if not ports:
                raise OSError('연결된 앵커가 없습니다.')
            command = f'CIRWIN {before} {after}\r'.encode('ascii')
            expected = dict(before=before, after=after)
            failed = []
            for name, port in ports.items():
                try:
                    port.apply(command, expected, retry=True)
                except (OSError, RuntimeError):
                    failed.append(name)
            if failed:
                raise OSError(f"CIR 창 적용을 확인하지 못했습니다 ({', '.join(failed)}).")
            return expected
        finally:
            self.window_lock.release()

    def set(self, request: dict) -> dict:
        """브라우저 입력에서 허용된 제어 명령 하나를 만들어 적용한다."""
        if not isinstance(request, dict):
            raise ValueError('장치 설정 형식이 잘못됐습니다.')
        role = request.get('role')
        if not isinstance(role, str):
            raise ValueError('제어 장치를 선택하세요.')
        desired = {name: value for name, value in request.items() if name != 'role'}
        if role == 'SCHEDULE':
            return self.set_schedule(desired)
        if role == 'CIR_WINDOW':
            before, after = desired.get('before'), desired.get('after')
            if (set(desired) != {'before', 'after'} or type(before) is not int or type(after) is not int
                    or before < 0 or after < 1 or before + after > CIR_MAX_SAMPLES):
                raise ValueError(f'CIR 창은 앞 0개 이상, 뒤 1개 이상, 합계 {CIR_MAX_SAMPLES}개 이하여야 합니다.')
            return self.apply_cir_window(before, after)
        if role == 'TAG_WIRELESS':
            period_ms = desired.get('period_ms')
            if (set(desired) != {'period_ms'} or type(period_ms) is not int
                    or not TAG_MIN_PERIOD_MS <= period_ms <= TAG_MAX_PERIOD_MS):
                raise ValueError('태그 주기는 1~10000 ms 정수여야 합니다.')
            with self.lock:
                relay = self.ports.get(self.master)
            if relay is None:
                raise OSError(f'동기 마스터 {self.master}의 J20 포트가 연결되어 있지 않습니다.')
            request_id = secrets.randbits(32) or 1
            command = f'TAGPERIOD {request_id:08X} {period_ms}\r'.encode('ascii')
            try:
                relay.apply(command, dict(tag_request_id=request_id, tag_period_ms=period_ms), timeout=26)
            except TimeoutError as error:
                raise TimeoutError('태그가 주기 적용을 확인한 Blink를 받지 못했습니다.') from error
            return dict(anchor=self.master, period_ms=period_ms)
        if role in ANCHOR_ROLES and set(desired) == {'cir'} and type(desired['cir']) is bool:
            command = f"CIR {int(desired['cir'])}\r"
        elif (is_tag_role(role) and set(desired) == {'imu', 'period_ms'} and type(desired['imu']) is bool
              and type(desired['period_ms']) is int and TAG_MIN_PERIOD_MS <= desired['period_ms'] <= TAG_MAX_PERIOD_MS):
            command = f"TAGCFG {int(desired['imu'])} {desired['period_ms']}\r"
        else:
            raise ValueError('CIR 상태 또는 태그 설정(1~10000 ms)을 확인하세요.')
        with self.lock:
            port = self.ports.get(role)
        if port is None:
            raise OSError('선택한 장치의 J20 포트가 연결되어 있지 않습니다.')
        return port.apply(command.encode('ascii'), desired, retry=role in ANCHOR_ROLES)
