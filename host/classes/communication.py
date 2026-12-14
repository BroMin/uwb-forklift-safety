"""J20 포트별 바이트, 보고 빈도와 호스트 대기량을 집계한다."""

from collections import deque
import sys
from threading import Lock
import time


WINDOW_S = 5
WINDOW_NS = WINDOW_S * 1_000_000_000


def communication_record(data: dict | None) -> dict | None:
    """실시간이나 로그의 통신 집계에서 뷰어에 전달할 숫자만 고른다."""
    if not isinstance(data, dict):
        return None

    def series(row):
        if not isinstance(row, dict):
            return {}
        lengths = {'rx': 3, 'tx': 3, 'reports': 3, 'buffers': 4}
        return {name: values for name, size in lengths.items()
                if isinstance(values := row.get(name), (list, tuple)) and len(values) == size
                and all(type(value) in (int, float) and 0 <= value <= sys.float_info.max for value in values)}

    ports = data.get('ports')
    queues = data.get('queues')
    window_s = data.get('window_s')
    if type(window_s) not in (int, float) or not 0 < window_s <= sys.float_info.max:
        window_s = WINDOW_S
    return {'window_s': window_s, 'pi': series(data.get('pi')),
            'ports': {name: series(ports[name]) for name in ('RX1', 'RX2', 'RX3', 'RX4')
                      if isinstance(ports, dict) and name in ports},
            'queues': {name: queues[name] for name in ('blinks', 'fixes')
                       if isinstance(queues, dict) and type(queues.get(name)) is int
                       and 0 <= queues[name] <= sys.float_info.max}}


class PortMonitor:
    """수신 스레드가 계수하고 세션 스레드가 읽는 포트별 관측값."""

    def __init__(self):
        self._lock = Lock()
        self._rx = self._tx = 0
        self._cir = self._blink = self._imu = 0
        self._waiting = self._waiting_max = 0
        self._assembly = self._assembly_max = 0

    def received(self, size: int, waiting: int) -> None:
        """read()가 반환한 바이트 size와 읽기 직전 대기 바이트 waiting을 기록한다."""
        with self._lock:
            self._rx += size
            self._waiting = waiting
            self._waiting_max = max(self._waiting_max, waiting)

    def sent(self, size: int) -> None:
        """write()가 받아들인 바이트 size를 누적한다."""
        with self._lock:
            self._tx += size

    def assembled(self, size: int) -> None:
        """다음 읽기에서 이어 붙일 줄의 바이트 수 size를 기록한다."""
        with self._lock:
            self._assembly = size
            self._assembly_max = max(self._assembly_max, size)

    def cir_report(self) -> None:
        """해석을 마친 CIR 보고를 한 건 센다."""
        with self._lock:
            self._cir += 1

    def blink_report(self, has_imu: bool) -> None:
        """태그의 Blink와 그 안의 유효한 가속도 표본을 센다."""
        with self._lock:
            self._blink += 1
            self._imu += int(has_imu)

    def sample(self) -> tuple[tuple[int, ...], tuple[int, ...]]:
        """누적 수신·송신·CIR·Blink·IMU와 버퍼 최근·최대 값을 반환한다."""
        with self._lock:
            return ((self._rx, self._tx, self._cir, self._blink, self._imu),
                    (self._waiting, self._waiting_max, self._assembly, self._assembly_max))


class CommunicationMonitor:
    """각 포트와 Pi 합계의 최근 5초 처리량 및 그 최소·최대를 갱신한다."""

    def __init__(self, roles, *, started_ns: int | None = None):
        """roles (시퀀스)는 수신을 시작할 앵커 이름이다."""
        self.ports = {name: PortMonitor() for name in roles}
        self._history = deque([(time.monotonic_ns() if started_ns is None else started_ns,
                                dict.fromkeys(self.ports, (0, 0, 0, 0, 0)))])
        self._extrema = {}

    def _speeds(self, key, rx_bytes_per_s, tx_bytes_per_s) -> dict:
        """같은 시간 구간의 바이트율을 KB/s로 바꾸고 지금까지의 최솟값과 최댓값을 갱신한다."""
        rx, tx = rx_bytes_per_s / 1000, tx_bytes_per_s / 1000
        rx_low, rx_high, tx_low, tx_high = self._extrema.get(key, (rx, rx, tx, tx))
        rx_low, rx_high = min(rx_low, rx), max(rx_high, rx)
        tx_low, tx_high = min(tx_low, tx), max(tx_high, tx)
        self._extrema[key] = (rx_low, rx_high, tx_low, tx_high)
        return {'rx': (rx, rx_low, rx_high), 'tx': (tx, tx_low, tx_high)}

    def snapshot(self, *, now_ns: int | None = None) -> dict:
        """기존 주기적 스냅샷에서 5초 이동 평균, 보고 빈도와 버퍼 관측값을 만든다."""
        now = time.monotonic_ns() if now_ns is None else now_ns
        samples = {name: port.sample() for name, port in self.ports.items()}
        totals = {name: counters for name, (counters, _) in samples.items()}
        self._history.append((now, totals))

        #[1]: 5초 경계와 맞닿는 두 집계의 누적값으로 이동 평균 계산
        cutoff = now - WINDOW_NS
        while len(self._history) > 1 and self._history[1][0] <= cutoff:
            self._history.popleft()
        ports = {name: {'buffers': buffers} for name, (_, buffers) in samples.items()}
        data = {'window_s': WINDOW_S, 'ports': ports}
        if self._history[0][0] > cutoff or len(self._history) < 2:
            return data

        before_ns, before = self._history[0]
        after_ns, after = self._history[1]
        fraction = (cutoff - before_ns) / (after_ns - before_ns)
        #[2]: 앵커별 빈도와 같은 구간의 Pi 합산 속도
        rx_total = tx_total = 0.
        for name, values in totals.items():
            rx, tx, cir, blink, imu = (
                max(0., current - (low + fraction * (high - low))) / WINDOW_S
                for current, low, high in zip(values, before[name], after[name])
            )
            ports[name].update(self._speeds(name, rx, tx), reports=(cir, blink, imu))
            rx_total += rx
            tx_total += tx
        data['pi'] = self._speeds('pi', rx_total, tx_total)
        return data
