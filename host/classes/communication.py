"""J20 포트별 바이트, 보고 빈도와 호스트 대기량을 집계한다."""

from collections import deque
import csv
from math import isfinite
import sys
from threading import Lock
import time


WINDOW_S = 5
WINDOW_NS = WINDOW_S * 1_000_000_000
PORT_STAGES = ('read', 'interval', 'dispatch', 'lock_wait', 'lock_hold', 'position', 'cir', 'tag_imu', 'anchor_imu')
HOST_STAGES = ('synchronization.match', 'positioning.prepare', 'positioning.solve', 'positioning.chain',
               'blink.compute', 'blink.receive_to_output')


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
    result = {
        'window_s': window_s, 'pi': series(data.get('pi')),
        'ports': {name: series(ports[name]) for name in ('RX1', 'RX2', 'RX3', 'RX4')
                  if isinstance(ports, dict) and name in ports},
        'queues': {name: queues[name] for name in ('blinks', 'fixes', 'assembling', 'work', 'peak', 'writer',
                                                     'busy_ms', 'complete', 'unpaired', 'rejected')
                   if isinstance(queues, dict) and type(queues.get(name)) is int
                   and 0 <= queues[name] <= sys.float_info.max}
    }
    timing = data.get('timing')
    if (isinstance(timing, dict) and isinstance(timing.get('stages'), dict)
            and all(type(timing.get(k)) in (int, float) and 0 < timing[k] <= sys.float_info.max
                    for k in ('elapsed_s', 'span_s'))):
        stages = {}
        for role in (*result['ports'], 'host'):
            rows = timing['stages'].get(role)
            if isinstance(rows, dict):
                stages[role] = {k: v for k in (HOST_STAGES if role == 'host' else PORT_STAGES)
                                if isinstance(v := rows.get(k), (list, tuple)) and len(v) == 3
                                and type(v[0]) is int and v[0] > 0
                                and all(type(x) in (int, float) and 0 <= x <= sys.float_info.max
                                        for x in (v[1:] if role != 'host' else v[1:2]))
                                and (role != 'host' or v[2] is None)}
        result['timing'] = dict(elapsed_s=timing['elapsed_s'], span_s=timing['span_s'], stages=stages)
        buffers = timing.get('buffers')
        if isinstance(buffers, dict):
            result['timing']['buffers'] = {
                name: v for name in result['ports']
                if isinstance(v := buffers.get(name), (list, tuple)) and len(v) == 3
                and all(type(x) is int and x >= 0 for x in v[:2])
                and (v[2] is None or type(v[2]) in (int, float) and 0 <= v[2] <= sys.float_info.max)}
        for key in ('sync_pending', 'sync_peak'):
            if type(timing.get(key)) is int and 0 <= timing[key] <= sys.maxsize:
                result['timing'][key] = timing[key]
    return result


class PortMonitor:
    """수신 스레드가 계수하고 세션 스레드가 읽는 포트별 관측값."""

    def __init__(self):
        self._lock = Lock()
        self._rx = self._tx = 0
        self._cir = self._blink = self._imu = 0
        self._waiting = self._waiting_max = 0
        self._assembly = self._assembly_max = 0
        self._previous_read = None
        self._last_end = None
        self._backed_up = 0
        self._timing = {}

    def _add(self, key, ns):
        count, total, peak = self._timing.get(key, (0, 0, 0))
        self._timing[key] = count+1, total+ns, max(peak, ns)

    def observe(self, key, start, end):
        """한 작업의 단조 시각 [ns]을 건수·합계·최댓값으로만 보관한다."""
        with self._lock:
            self._add(key, end-start)

    def take_timing(self, now):
        """완료된 작업만 새 구간과 분리한다. 읽기 간격은 구간 경계를 넘어 이어진다."""
        with self._lock:
            values, self._timing = self._timing, {}
            stalled, self._backed_up = self._backed_up, 0
            age = None if self._last_end is None else round(max(0, now-self._last_end)/1e6, 2)
            waiting = self._waiting
        stages = {k: (n, round(total/n/1000, 2), round(peak/1000, 2))
                  for k, (n, total, peak) in values.items()}
        return stages, (waiting, stalled, age)

    def received(self, size: int, waiting: int, start=None, end=None) -> None:
        """read()가 반환한 바이트 size와 읽기 직전 대기 바이트 waiting을 기록한다."""
        with self._lock:
            if size and start is not None:
                self._add('read', end-start)
                if self._previous_read is not None:
                    self._add('interval', start-self._previous_read)
                self._previous_read = start
                self._last_end = end
                self._backed_up += int(waiting >= 4095)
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
        self._start = self._last = self._history[0][0]
        self._previous = {}
        self.timing = None

    def _update_timing(self, now, durations):
        """호스트 누적 계측은 직전 집계와의 차이로 구간별 건수와 처리 평균 [µs]을 계산한다."""
        if now-self._last < 1_000_000_000:
            return
        stages, buffers = {}, {}
        for name, port in self.ports.items():
            stages[name], buffers[name] = port.take_timing(now)
        stages['host'] = self.host_timing(durations)
        self.timing = dict(elapsed_s=(now-self._start)/1e9, span_s=(now-self._last)/1e9, stages=stages, buffers=buffers)
        self._last = now

    def host_timing(self, durations):
        """직전 구간 이후의 누적 호스트 계측 차이를 구한다."""
        host = {}
        for key in HOST_STAGES:
            row = durations.get(key)
            if not row:
                continue
            n, mean = row.get('count'), row.get('mean_ns')
            if type(n) is not int or type(mean) not in (int, float) or not isfinite(mean):
                continue
            old_n, old_total = self._previous.get(key, (0, 0))
            self._previous[key] = n, n*mean
            if n > old_n:
                host[key] = (n-old_n, round(max(0, n*mean-old_total)/(n-old_n)/1000, 2), None)
        return host

    def summary(self):
        """최근 집계에서 포트별 실제 읽기 횟수와 대기·처리 시간의 최댓값을 한 줄로 표시한다."""
        if not self.timing:
            return ''
        rows = []
        for name in self.ports:
            stages = self.timing['stages'][name]
            reads = stages.get('read', (0,))[0]
            peaks = [f'{stages[k][2]/1000:.2f}' if k in stages else '-'
                     for k in ('interval', 'lock_wait', 'dispatch')]
            rows.append(f"{name} {reads}회 " + '/'.join(peaks))
        sync = self.timing.get('sync_peak', '-')
        return (f"[J20] {self.timing['span_s']:.2f}초 · Sync 대기 최대 {sync}건 · 읽기/최대 간격·잠금 대기·청크 처리(ms)  "
                + '  '.join(rows))

    def write_timing(self, stream):
        """완료한 구간 하나를 CSV로 기록한다. 누적 지표의 구간 최댓값은 비워 둔다."""
        writer = csv.writer(stream)
        if stream.tell() == 0:
            writer.writerow(('elapsed_s', 'span_s', 'source', 'stage', 'count', 'mean_us', 'max_us',
                             'sync_pending', 'sync_peak', 'waiting_bytes', 'reads_ge_4095', 'last_read_age_ms'))
        t = self.timing
        for role, group in t['stages'].items():
            buffer = t['buffers'].get(role, (None, None, None))
            keys = HOST_STAGES if role == 'host' else PORT_STAGES
            for key in keys:
                if key in group or key == 'read':
                    writer.writerow((round(t['elapsed_s'], 6), round(t['span_s'], 6), role, key,
                                     *group.get(key, (0, None, None)), t.get('sync_pending'), t.get('sync_peak'), *buffer))
        stream.flush()

    def _speeds(self, key, rx_bytes_per_s, tx_bytes_per_s) -> dict:
        """같은 시간 구간의 바이트율을 KB/s로 바꾸고 지금까지의 최솟값과 최댓값을 갱신한다."""
        rx, tx = rx_bytes_per_s / 1000, tx_bytes_per_s / 1000
        rx_low, rx_high, tx_low, tx_high = self._extrema.get(key, (rx, rx, tx, tx))
        rx_low, rx_high = min(rx_low, rx), max(rx_high, rx)
        tx_low, tx_high = min(tx_low, tx), max(tx_high, tx)
        self._extrema[key] = (rx_low, rx_high, tx_low, tx_high)
        return {'rx': (rx, rx_low, rx_high), 'tx': (tx, tx_low, tx_high)}

    def snapshot(self, *, now_ns: int | None = None, durations=None) -> dict:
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
        self._update_timing(now, durations or {})
        if self.timing:
            data['timing'] = self.timing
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
