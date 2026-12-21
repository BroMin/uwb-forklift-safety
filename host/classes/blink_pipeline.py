"""USB 스레드가 조립한 관측을 동기화 완료 순서대로 계산한다."""

from collections import OrderedDict, deque
from dataclasses import dataclass, field
from math import lcm
from threading import Condition, Lock, Thread
from time import monotonic_ns, time
from typing import Callable

from .cpu_activity import mark_cpu
from .safety_manager import SafetyInput
from ..common.imu_motion import board_motion
from ..common.protocol import frame_sync_id
from ..common.constants import WRAP


@dataclass
class Blink:
    """태그의 송신 한 건과 이에 대응하는 모든 앵커의 관측."""
    mac: int
    seq: int
    started: int
    ticks: dict = field(default_factory=dict)
    cir: list = field(default_factory=list)
    events: list = field(default_factory=list)
    tag_samples: list | None = None
    solve: tuple | Callable | None = None
    wall: float = 0.
    ready_ns: int = 0


class BlinkSkip:
    """공통 버퍼의 추세로 비율을 정하고 태그별로 같은 비율을 적용한다."""

    TARGET = 1
    STEP_NS = 100_000_000
    RELAX_NS = 200_000_000
    RATES = ((0, 0), (1, 4), (1, 3), (1, 2), (2, 3), (3, 4),
             (4, 5), (5, 6), (7, 8), (15, 16), (31, 32), (63, 64))
    DRAIN_LEVELS = ((64, RATES.index((63, 64))), (16, RATES.index((31, 32))),
                    (8, RATES.index((7, 8))))
    SCALE = lcm(*(period for _, period in RATES[1:]))

    def __init__(self, enabled=True, tag_count=1):
        self.lock = Lock()
        self.enabled = enabled
        self.tag_count = max(1, tag_count)
        self.skipped = self.revision = 0
        self._reset()

    def _reset(self):
        self.level = self.steady = self.drain = 0
        self.high_since = self.low_since = None
        self.credit = {}

    def _state(self):
        count, period = self.RATES[self.level]
        return dict(enabled=self.enabled, skip_count=count, period=period,
                    skipped=self.skipped, revision=self.revision)

    def snapshot(self):
        with self.lock:
            return self._state()

    def configure(self, body):
        if not isinstance(body, dict) or body.keys() != {'enabled'} or type(body['enabled']) is not bool:
            raise ValueError('자동 스킵은 true 또는 false로 지정하세요.')
        with self.lock:
            if self.enabled != body['enabled']:
                self.enabled = body['enabled']
                self._reset()
                self.revision += 1
            return dict(blink_skip=self._state())

    def decide(self, mac, pending, now_ns):
        """동기화 완료 세트를 꺼낸 직후의 대기 건수와 단조 시각 [ns]을 사용한다."""
        with self.lock:
            if not self.enabled:
                return False
            if pending > self.TARGET:
                self.low_since = None
                # 적체를 비우는 임시 비율과 평소 처리량을 맞추는 비율을 분리한다.
                if self.high_since is None:
                    self.high_since, self.previous = now_ns, pending
                elif now_ns - self.high_since >= self.STEP_NS:
                    if not self.drain:
                        self.steady = min(self.steady + 1, len(self.RATES) - 1)
                    elif pending >= self.previous:
                        self.drain = min(self.drain + 1, len(self.RATES) - 1)
                    self.high_since, self.previous = now_ns, pending
                for threshold, level in self.DRAIN_LEVELS:
                    if pending >= threshold:
                        if not self.drain and self.steady < level:
                            self.steady += 1
                        self.drain = max(self.drain, level)
                        break
            else:
                self.drain = 0
                self.high_since = None
                if self.low_since is None:
                    self.low_since = now_ns
                if self.steady and now_ns - self.low_since >= self.RELAX_NS:
                    self.steady -= 1
                    self.low_since = now_ns

            level = max(self.steady, self.drain)
            if level != self.level:
                self.level = level
                self.revision += 1
            if not level:
                return False
            # 주기가 달라져도 태그별 누적 비율을 유지한다.
            count, period = self.RATES[level]
            # 태그들이 한꺼번에 무거운 계산을 시작하지 않도록 첫 주기의 위상을 나눈다.
            if mac not in self.credit:
                self.credit[mac] = (len(self.credit) % self.tag_count) * self.SCALE // self.tag_count
            total = self.credit[mac] + self.SCALE * count // period
            self.credit[mac] = total % self.SCALE
            if total < self.SCALE:
                return False
            self.skipped += 1
            self.revision += 1
            return True


class BlinkPipeline:
    """USB 수신과 계산 사이의 공통 FIFO. 같은 번호의 다른 태그·Sync를 구분한다."""

    def __init__(self, session, capacity=1024):
        self.session, self.viewer = session, session.viewer
        self.groups = OrderedDict()
        self.current = None
        self.by_rx = {}
        self.capacity = capacity
        self.ready = Condition()
        self.work = deque()
        self.outbox = []
        self.pending = self.peak = 0
        self.skip = BlinkSkip(enabled=session.config.dynamic_delay_control,
                              tag_count=len(session.config.tag_delays_us))
        self.closed = False
        self.error = None
        self.completed = self.unpaired = self.rejected = 0
        self.last_reason = ''
        self.busy_since = 0
        self.last_rx = {}
        self.outstanding = {}
        self.last_delay_ms = None
        self.usb_blocked = False
        self.compute = Thread(target=self._compute, name='UWB-Blink', daemon=True)

    def bind(self):
        sensors = self.session.sensors
        sensors.on_blink = self.begin
        sensors.on_sensor = self.sensor
        sensors.on_tag_batch = self.tag_imu
        sensors.on_anchor_batch = self.anchor_imu
        sensors.on_binary_cir = self.wave
        for tag in self.session.tracker.by_mac.values():
            tag.defer = self.prepared
        self.viewer.blink_status = self.status
        self.viewer.set_blink_skip = self.skip.configure

    def start(self):
        self.bind()
        self.compute.start()

    def buffer(self):
        with self.ready:
            return self.pending, self.capacity

    def status(self):
        """마지막 수신 이후 시간과 동기화 후 미완료된 가장 오래된 세트의 경과 시간 [ms]."""
        with self.ready:
            now = monotonic_ns()
            tags = {}
            for mac, stamp in self.last_rx.items():
                work = self.outstanding.get(mac)
                tags[mac] = dict(rx_age_ms=(now-stamp)//1_000_000,
                                 pending_ms=(now-work[0])//1_000_000 if work else None)
            return dict(blink_buffer=self.buffer(), blink_skip=self.skip.snapshot(),
                        blink_timing=dict(last_ms=self.last_delay_ms, usb_blocked=self.usb_blocked, tags=tags))

    def counters(self):
        stamp = self.busy_since
        logger = self.session.logger
        return dict(assembling=len(self.groups), work=self.pending, peak=self.peak,
                    writer=logger.writes.qsize() if getattr(logger, 'writer', None) else 0,
                    busy_ms=max(0, (monotonic_ns()-stamp)//1_000_000) if stamp else 0,
                    complete=self.completed, unpaired=self.unpaired, rejected=self.rejected,
                    skipped=self.skip.snapshot()['skipped'])

    def check(self):
        if self.error is not None:
            raise RuntimeError('Blink 계산 중단') from self.error

    def close(self):
        """USB 종료 후 남은 표본을 처리하고 기록을 닫기 전에 계산을 끝낸다."""
        self.expire(flush=True)
        self.dispatch()
        with self.ready:
            self.closed = True
            self.ready.notify_all()
        self.compute.join()
        self.check()

    def dispatch(self):
        """수신·로그 잠금을 풀고 나서만 가득 찬 FIFO의 빈자리를 기다린다."""
        for item in self.outbox:
            self._put(item)
        self.outbox.clear()

    def _put(self, item):
        # 독립 센서 보고도 이 순서로 처리하지만 동기화 완료 세트 수에는 넣지 않는다.
        complete = isinstance(item, Blink) and item.solve is not None
        with self.ready:
            while not self.error and (self.pending if complete else len(self.work)-self.pending) >= self.capacity:
                self.usb_blocked = True
                self.ready.wait()
            self.usb_blocked = False
            self.check()
            self.work.append(item)
            if complete:
                self.pending += 1
                self.peak = max(self.peak, self.pending)
            self.ready.notify_all()

    def begin(self, mac, anchor, tick, frame):
        with self.ready:
            self.last_rx[mac] = monotonic_ns()
        key = mac, frame_sync_id(frame), frame[2]
        group = self.groups.get(key)
        if group is None:
            group = Blink(mac, frame[2], monotonic_ns())
            self.groups[key] = group
        self.current = group
        if group.tag_samples is None and key[1] is not None:
            group.tag_samples = []
        if anchor not in group.ticks:
            group.ticks[anchor] = tick
            self.by_rx[mac, anchor, group.seq, tick] = key

    def prepared(self, mac, seq, timing, solve):
        """후속 Blink로 직전 TX 시각이 확정되면 그 시점의 시계 보정을 보존한다."""
        key = self.by_rx.get((mac, self.session.tracker.master, seq, timing.rx[0] % WRAP))
        if key is None:
            self._stage(Blink(mac, seq, monotonic_ns(), solve=solve))
            return
        self.groups[key].solve = solve
        self._release(key)

    def wave(self, mac, anchor, row):
        key = self.by_rx.get((mac, anchor, row['blink_seq'], row['rx_ts40']))
        if key is None:
            self.outbox.append(Blink(mac, row['blink_seq'], monotonic_ns(), cir=[(anchor, row)]))
            return
        self.groups[key].cir.append((anchor, row))
        self._release(key)

    def sensor(self, row):
        if row['kind'] == 'cir':
            self.wave(row.get('tag_mac', 2), row['anchor'], row)
        elif row['kind'] == 'anchor_imu':
            self.outbox.append((self.viewer.publish_sensor, (row,)))
        else:
            self.current.events.append((self.viewer.publish_sensor, (row,)))

    def tag_imu(self, mac, anchor, samples):
        self.current.tag_samples = samples
        self.current.events.append((self.viewer.publish_tag_batch, (mac, anchor, samples)))

    def anchor_imu(self, anchor, samples):
        self.outbox.append((self.viewer.publish_anchor_batch, (anchor, samples)))

    def _release(self, key, *, expired=False):
        group = self.groups[key]
        if not expired and (not group.solve or len({k for k, _ in group.cir}) < len(self.session.tracker.roles)):
            return
        del self.groups[key]
        for anchor, tick in group.ticks.items():
            self.by_rx.pop((group.mac, anchor, group.seq, tick), None)
        self._stage(group)

    def _stage(self, group):
        group.wall = time()
        if group.solve is not None:
            with self.ready:
                group.ready_ns = monotonic_ns()
                if group.mac not in self.outstanding:
                    self.outstanding[group.mac] = deque()
                self.outstanding[group.mac].append(group.ready_ns)
        self.outbox.append(group)

    def expire(self, *, flush=False):
        """미수신 원본에만 두 Sync 주기와 USB 여유 100 ms를 허용한다. 계산에는 기한이 없다."""
        period = (self.session.controls.schedule or {}).get('period_ms', self.session.config.sync_period_ms)
        cutoff = monotonic_ns() - (2*period+100)*1_000_000
        while self.groups:
            key = next(iter(self.groups))
            if not flush and self.groups[key].started > cutoff:
                break
            self._release(key, expired=True)

    def _compute(self):
        try:
            while True:
                with self.ready:
                    self.ready.wait_for(lambda: self.work or self.closed)
                    if not self.work:
                        return
                    item = self.work.popleft()
                    if isinstance(item, Blink) and item.solve:
                        self.pending -= 1
                    self.ready.notify_all()
                mark_cpu()
                with self.viewer.blink_lock:
                    if isinstance(item, Blink):
                        self._run_blink(item)
                    else:
                        callback, args = item
                        callback(*args)
        except Exception as error:
            with self.ready:
                self.error = error
                self.ready.notify_all()
            self.session.stop.set()

    def _run_blink(self, group, pending=None):
        """한 계산 스레드에서 모든 모델·센서·좌표·후처리를 끝낸다."""
        self.busy_since = group.started
        started = monotonic_ns()
        depth = self.pending if pending is None else pending
        skip = group.solve is not None and self.skip.decide(group.mac, depth, started)
        for anchor, row in group.cir:
            if skip:
                self.viewer.publish_binary_cir(group.mac, anchor, row, infer=False)
            else:
                self.viewer.publish_binary_cir(group.mac, anchor, row)
        tag_speed = None
        for callback, args in group.events:
            rows = callback(*args)
            # tag_imu가 이 Blink에 등록한 표본의 처리 결과만 사용한다.
            if group.tag_samples and args[-1] is group.tag_samples and rows:
                tag_speed = rows[-1].get('speed_mps')
        if skip:
            # 원본 수신·기록과 IMU 갱신은 완료했다. 좌표 누락이나 필터 오류로 집계하지 않는다.
            with self.ready:
                self.outstanding[group.mac].popleft()
            self.busy_since = 0
            return
        if isinstance(group.solve, tuple):
            tag = self.session.tracker.for_mac(group.mac)
            result = tag.solve_blink(group.wall, *group.solve)
        else:
            result = group.solve(group.wall) if group.solve else None
        position = None
        if result:
            fix, comparison = result
            filtered = self.session.publish_one(group.mac, fix, comparison, not self.session.quiet,
                                                blink_imu=group.tag_samples)
            point = filtered['result'] if filtered is not None else fix[2:4]
            if point is not None:
                position = tuple(point[:2])
            if filtered and filtered.get('rejected'):
                self.rejected += 1
                self.last_reason = f'TAG {group.mac} · Blink {group.seq:02X} · ' + filtered['rejected']
        if group.solve is not None and getattr(self.session, 'safety', None) is not None:
            viewer = self.session.viewer
            speed, valid_until = board_motion(viewer._anchor_imu, group.wall)
            inference = viewer.networks.match(group.mac, dict(group.cir)) if viewer.networks.runners else {}
            frame = SafetyInput(group.mac, group.seq, group.wall, position, inference, tag_speed, speed, valid_until)
            self.viewer.publish_detection(self.session.safety.locate(frame))
        if result:
            self.completed += 1
            finished = monotonic_ns()
            if self.session.performance is not None:
                self.session.performance.observe('blink.compute', started, finished)
                if not getattr(self.session, 'on_result', None):
                    self.session.performance.observe('blink.receive_to_output', group.started, finished)
        else:
            self.unpaired += 1
        if group.solve is not None:
            with self.ready:
                self.outstanding[group.mac].popleft()
                if result:
                    self.last_delay_ms = (finished-group.ready_ns)//1_000_000
        self.busy_since = 0
