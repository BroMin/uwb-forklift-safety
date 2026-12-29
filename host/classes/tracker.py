"""앵커와 태그의 시계를 동기화하고 Blink 수신 기록으로 태그 좌표를 계산한다."""

import threading
import time
from collections import defaultdict, deque

import numpy as np

from ..common.constants import (
    CNT_M, I_MAC, I_PSEQ, I_SEQ, I_SSEQ, I_T1, I_T4, SEQ_WRAP, SYNC_MAC, TAG_MAC, U,
)
from ..common.schedule import MAX_SLOTS
from ..common.positioning import BlinkTiming, latest_sync_offset, tof_cnt
from ..common.protocol import frame_sync_id, read_timestamp, sync_key, timestamp_near, unwrapper
from ..stages.defaults import WindowSynchronizer


#[1]: 실시간 추적 설정
BUFLEN        = 1500 # 앵커별 태그 버퍼
ALIGN_VOTE    = 5    # 바퀴 보정 확정에 필요한 동일 후보 수
REALIGN_AFTER = 300  # 연속 조회 실패 시 재정렬


class Tracker:
    """앵커 네 대의 수신 보고와 태그의 송신 시각으로 같은 Blink의 좌표를 계산한다.

    수신 스레드나 로그 재계산기가 TXTS와 LSTN을 전달하고 drain()으로 완성된 좌표를 가져간다.
    """
    CYCLE = SEQ_WRAP * 10.19e-3 / U

    def __init__(self, tag_k, delta, config, estimate_xy, *, synchronizer=None, performance=None,
                 compare_prediction: bool = False):
        """
        앵커 배치와 보정값을 설정하고 시계 모델과 Blink 수신 버퍼를 준비한다.

        입력
            tag_k (float)          — 마스터와 태그 사이의 왕복 측정량 보정값 [m]
            delta (float)          — 슬레이브 거리차에 더할 보정값 [m]
            config (RunConfig)     — 마스터, 슬레이브 순서, 앵커 좌표 [m]
            estimate_xy (callable) — 마스터·슬레이브 순서의 거리 배열 [m]을 (x, y[, z]) [m]로 변환하는 함수
            synchronizer (Synchronizer | None) — 시계 보정 구현
            performance (Performance | None) — 시간 체크포인트 수집기
            compare_prediction (bool) — 직전 Sync 오프셋으로 비교용 거리도 계산할지 여부
        """
        #[1]: 앵커 배치와 거리 보정값
        self.config = config
        self.by_mac = {TAG_MAC: self}
        self.mac = TAG_MAC
        self.defer = None
        self.master = config.master
        self.slaves = config.slaves
        self.roles  = (self.master, *self.slaves)
        master_xy   = np.asarray(config.anchor_positions_m[self.master], dtype=np.float64)
        self.tau    = {name: tof_cnt(master_xy, np.asarray(config.anchor_positions_m[name], dtype=np.float64))
                       for name in self.roles}  # 마스터에서 각 앵커까지의 전파 시간 [count]
        self.estimate_xy = estimate_xy
        self.synchronizer = synchronizer if synchronizer is not None else WindowSynchronizer()
        self.performance = performance
        self.metrics = None
        self.compare_prediction = compare_prediction
        self.arrivals = {name: {} for name in self.roles} if performance is not None else None
        self.tag_k = tag_k
        self.delta = delta
        self.lock  = threading.Lock()

        #[2]: 마스터 TXTS와 슬레이브·태그의 Sync 시계 모델
        self.tx     = deque(maxlen=512)                            # (마스터 송신 시각, Sync 키)
        self.uw     = defaultdict(unwrapper)
        self.model  = {name: [] for name in self.slaves}           # (수신 시각, 수신 시각 - 송신 시각)
        self.psync  = {name: deque(maxlen=400) for name in self.slaves}
        self.tag_clock = None                    # (t4 원시값, 마스터의 Blink 수신 시각, 연속 t4)
        self.tmodel = []
        self.tsync  = deque(maxlen=400)
        self.sync_peak = 0

        #[3]: 태그별 Blink 결합 상태와 측위 결과
        self._init_blinks(scheduled=False)
        self.fixes = []
        self.stat = defaultdict(int)

    def _init_blinks(self, scheduled):
        """시간표 형식(bool)이 바뀌면 해당 태그의 Blink 대기열만 새로 만든다."""
        self.scheduled = scheduled
        self.tag   = {name: {} for name in self.roles}             # 확장 번호 → (수신 시각, 신호 세기)
        self.order = {name: deque(maxlen=BUFLEN) for name in self.roles}
        self.gc    = {name: 0 for name in self.roles}              # 번호가 순환할 때마다 256씩 조정
        self.pseq  = {name: None for name in self.roles}

        # 시간표가 없는 구형 로그만 앵커별 번호 순환을 추정한다.
        self.shift = dict.fromkeys(self.slaves, 0 if scheduled else None)
        self.vote  = {name: defaultdict(int) for name in self.slaves}
        self.miss  = {name: 0 for name in self.slaves}
        #---[4-1]: 기존 태그 정렬 상태
        self.tshift = None
        self.tvote  = defaultdict(int)
        self.tgc    = 0
        self.tps    = None

        #[5]: 같은 Blink의 앵커 수신, 지연 보고, 측위 결과
        self.ready = defaultdict(set)  # 마스터 기준 Blink 번호 → 수신한 앵커 집합
        self.rep   = {}                # 마스터 기준 Blink 번호 → 태그 송신 시각 t1
        if self.arrivals is not None:
            for stamps in self.arrivals.values():
                stamps.clear()

    def on_txts(self, seq, raw):
        """
        마스터 TXTS를 저장하고, 먼저 도착한 슬레이브의 Sync 수신 보고를 다시 확인한다.

        입력
            seq (int) — 레거시 번호 또는 전체 ID를 구분한 Sync 키
            raw (int) — 마스터의 40비트 송신 시각 [count]
        """
        with self.lock:
            self.tx.append((self.uw[self.master](raw), seq))
            self.stat['txts'] += 1

            for name in self.slaves:
                if self.psync[name]:
                    self.psync[name] = self._update_sync_model(self.psync[name], self.model[name])
            for tag in self.by_mac.values():
                if tag.tsync:
                    tag.tsync = tag._update_sync_model(tag.tsync, tag.tmodel)

    def _update_sync_model(self, pending, model):
        """TXTS와 수신 보고를 설정된 동기화 모듈에 전달한다."""
        if self.performance is None:
            return self.synchronizer.match(self.tx, pending, model)
        started = time.monotonic_ns()
        unmatched = self.synchronizer.match(self.tx, pending, model)
        self.performance.observe('synchronization.match', started, time.monotonic_ns())
        self.sync_peak = max(self.sync_peak, len(unmatched))
        return unmatched

    def on_lstn(self, name, raw, lstn, rsl, *, fsl=None, received_ns=None):
        """
        앵커의 Sync 수신 시각을 모델에 반영하거나, 태그 Blink를 수신 기록에 추가한다.

        입력
            name (str)       — 수신 앵커 이름
            raw (int)        — 앵커의 40비트 수신 시각 [count]
            lstn (list[int]) — 수신 프레임의 바이트 목록
            rsl (float)      — 수신 신호 세기 [dBm]
            fsl (float | None) — 첫 경로 신호 세기 [dBm]
            received_ns (int | None) — 호스트에서 보고를 읽은 단조 시각 [ns]
        """
        with self.lock:
            #[1]: Sync 수신 보고
            rx_time = self.uw[name](raw)
            mac     = lstn[I_MAC] | (lstn[I_MAC + 1] << 8)
            seq     = lstn[I_SEQ]
            if mac == SYNC_MAC:
                if name == self.master:
                    return
                self.stat['sync'] += 1
                self.psync[name].append((rx_time, sync_key(seq, frame_sync_id(lstn))))
                self.psync[name] = self._update_sync_model(self.psync[name], self.model[name])
                return

            # 구형 로그에는 FCS를 생략한 21바이트 Blink도 있다.
            if len(lstn) < I_T4 + 5 or not TAG_MAC <= mac < 65535:
                return
            sync_id = None
            if len(lstn) >= 43 and lstn[27] == 0xa8:
                # frame_sync_id는 배치 헤더와 Sync 번호 하위 8비트까지 검사한다.
                sync_id = frame_sync_id(lstn)
                if (len(lstn) - 43) % 6 or sync_id is None:
                    return
            elif mac != TAG_MAC:
                return
            tag = self.for_mac(mac)
            if tag is not None:
                tag._on_blink(name, rx_time, seq, lstn, rsl, received_ns, sync_id, fsl)

    def for_mac(self, mac):
        """태그별 시계와 측위 통계를 분리하고 앵커 모델만 공유한다."""
        if mac not in self.by_mac:
            if len(self.by_mac) >= MAX_SLOTS + 1:
                return
            tag = Tracker(self.tag_k, self.delta, self.config, self.estimate_xy,
                          synchronizer=self.synchronizer, performance=self.performance,
                          compare_prediction=self.compare_prediction)
            tag.tx, tag.model = self.tx, self.model
            tag.metrics = self.metrics
            tag.mac, tag.defer = mac, self.defer
            self.by_mac[mac] = tag
        return self.by_mac[mac]

    def _on_blink(self, name, rx_time, seq, lstn, rsl, received_ns, sync_id, fsl=None):
        """앵커 시계는 공유하고 태그별로 번호 순환, t1과 t4, 측위 대기를 관리한다."""
        #[2]: 앵커별 Blink 번호 확장과 수신 시각 저장
        self.stat['tag'] += 1
        if self.scheduled != (sync_id is not None):
            self._init_blinks(sync_id is not None)
        if self.scheduled:
            # 한 Sync에 태그별 최대 한 번 송신한다. 하위 8비트는 표시용 Blink 번호다.
            blink = (sync_id << 8) | seq
            if blink in self.tag[name]:
                return
        else:
            prev_seq = self.pseq[name]
            if prev_seq is not None:
                if seq < prev_seq - SEQ_WRAP // 2:
                    self.gc[name] += SEQ_WRAP
                elif seq > prev_seq + SEQ_WRAP // 2:
                    self.gc[name] -= SEQ_WRAP
            self.pseq[name] = seq
            blink = self.gc[name] + seq

        if len(self.order[name]) == self.order[name].maxlen:
            oldest = self.order[name][0]
            self.tag[name].pop(oldest, None)
            if self.scheduled:
                self.ready.pop(oldest, None)
                self.rep.pop(oldest, None)
            if self.arrivals is not None:
                self.arrivals[name].pop(oldest, None)
        self.tag[name][blink] = (rx_time, rsl, fsl)
        self.order[name].append(blink)
        if self.arrivals is not None and received_ns is not None:
            self.arrivals[name].setdefault(blink, received_ns)

        #[3]: 마스터 기준 Blink 번호 정렬
        if name == self.master:
            master_blink = blink
            self._on_report(blink, lstn)
        else:
            if self.metrics is not None:
                match_started = time.monotonic_ns()
            if self.shift[name] is None and not self._align(name, blink):
                return
            master_blink = blink - self.shift[name]

        #[4]: 같은 Blink를 받은 앵커 기록과 좌표 계산
        self.ready[master_blink].add(name)
        if self.metrics is not None and name != self.master:
            self.metrics.elapsed('match_us', match_started, name, seq)
        self._maybe_fix(master_blink)
        if len(self.ready) > 6000:
            for old_blink in list(self.ready)[:3000]:
                self.ready.pop(old_blink, None)

    def _maybe_fix(self, g):
        """
        모든 앵커의 수신 기록과 태그 송신 시각이 모이면 좌표 계산을 시도한다.

        입력
            g (int) — 마스터 기준 Blink 확장 번호
        """
        if len(self.ready.get(g, ())) != len(self.roles) or g not in self.rep:
            return
        self._fix_one(g)
        self.ready.pop(g, None)
        self.rep.pop(g, None)

    def _on_report(self, gb, lstn):
        """
        태그가 후속 Blink에 실어 보낸 직전 Blink 송신 시각(t1)과 Sync 수신 시각(t4)을 처리한다.

        입력
            gb (int)         — 현재 Blink의 마스터 기준 확장 번호
            lstn (list[int]) — 태그 보고가 포함된 수신 프레임 바이트
        """
        #[1]: 같은 태그 카운터를 사용하는 t1, t4 복원
        t1 = read_timestamp(lstn[I_T1:I_T1 + 5])
        t4 = read_timestamp(lstn[I_T4:I_T4 + 5])
        if t1 == 0 or t4 == 0:
            self.stat['tag_nodata'] += 1
            return
        master_rx = self.tag[self.master][gb][0]
        # 시간표의 최대 Sync 주기(1초)를 두 번 넘기면 이 태그의 시계만 다시 맞춘다.
        if self.scheduled and self.tag_clock is not None and (master_rx - self.tag_clock[1]) * U > 2:
            self.tag_clock = None
            self.tsync.clear()
            self.tmodel.clear()
            self.stat['tag_reacquire'] += 1
        expected_t4 = t4
        if self.tag_clock is not None:
            _, previous_rx, previous_t4 = self.tag_clock
            expected_t4 = previous_t4 + (master_rx - previous_rx)

        #[2]: 마스터가 받은 직전 Blink 시각으로 태그의 40비트 순환을 해제한다.
        if self.scheduled:
            # t1에는 직전 송신의 8비트 번호만 있다. 256개 이상 Sync가 지나면
            # 같은 번호가 재사용됐을 수 있어 첫 보고의 t1만 버리고 t4는 반영한다.
            order = self.order[self.master]
            prev_blink = order[-2] if len(order) > 1 else None
            if prev_blink is not None:
                gap = ((gb >> 8) - (prev_blink >> 8)) & 0xffffffff
                if not 0 < gap < SEQ_WRAP or (prev_blink & 255) != lstn[I_PSEQ] or self.tag_clock is None:
                    prev_blink = None
        else:
            prev_blink = gb - ((gb - lstn[I_PSEQ]) % SEQ_WRAP)
        previous = self.tag[self.master].get(prev_blink)
        if previous is not None:
            expected_t1 = expected_t4 - (master_rx - previous[0])
            self.rep[prev_blink] = timestamp_near(t1, expected_t1)
            self._maybe_fix(prev_blink)
            if len(self.rep) > 800:
                for old_blink in list(self.rep)[:400]:
                    self.rep.pop(old_blink, None)

        #[3]: 새 Sync 표본의 시각차를 반영한다.
        if self.tag_clock is None or t4 != self.tag_clock[0]:
            continuous_t4 = timestamp_near(t4, expected_t4)
            self.tag_clock = (t4, master_rx, continuous_t4)
            sync_id = gb >> 8 if self.scheduled else frame_sync_id(lstn)
            self.tsync.append((continuous_t4, sync_key(lstn[I_SSEQ], sync_id)))
            self.tsync = self._update_sync_model(self.tsync, self.tmodel)

    def _tpredict(self, r):
        """
        태그의 Sync 시각차(t4 - T)를 예측한다 [count].

        입력
            r (int) — 순환을 해제한 태그 시각 [count]
        """
        return self.synchronizer.predict(self.tmodel, r)

    def _predict(self, name, r):
        """
        슬레이브와 마스터의 Sync 시각차를 예측한다 [count].

        입력
            name (str) — 슬레이브 이름
            r (int)    — 순환을 해제한 슬레이브 시각 [count]
        """
        return self.synchronizer.predict(self.model[name], r)


    def _align(self, n, g):
        """
        수신 시각이 가장 가까운 마스터 Blink를 찾아 번호 차이를 확정하면 True를 반환한다.

        입력
            n (str) — 슬레이브 이름
            g (int) — 해당 슬레이브의 Blink 확장 번호
        """
        #[1]: 슬레이브 수신 시각 보정
        rx_time = self.tag[n][g][0]
        offset = self._predict(n, rx_time)
        if not np.isfinite(offset):
            return False

        #[2]: 앞뒤 8바퀴에서 같은 8비트 번호의 마스터 Blink 검색
        best = None
        for cycle in range(-8, 9):
            hit = self.tag[self.master].get(g + cycle * SEQ_WRAP)
            if hit is None:
                continue
            dt = (rx_time - offset) - hit[0] + self.tau[n]
            if best is None or abs(dt) < abs(best[1]):
                best = (cycle, dt)
        if best is None:
            return False

        #[3]: 같은 번호 차이를 반복 관측하면 정렬 확정
        shift = -best[0] * SEQ_WRAP
        self.vote[n][shift] += 1
        if self.vote[n][shift] < ALIGN_VOTE:
            return False
        self.shift[n] = shift
        self.stat['align_' + n] = shift
        return True

    def _fix_one(self, gm):
        """
        같은 Blink의 마스터 기준거리와 슬레이브 시각차로 태그 좌표를 계산해 저장한다.

        입력
            gm (int) — 마스터 기준 Blink 확장 번호
        """
        prepare_started = time.monotonic_ns() if self.performance is not None or self.metrics is not None else None
        #[1]: 마스터 수신 시각과 태그 송신 시각
        hit = self.tag[self.master].get(gm)
        if hit is None:
            return
        master_rx, master_rsl = hit[:2]
        fsls = [hit[2] if len(hit) > 2 else None]
        t1 = self.rep.get(gm)
        if t1 is None:
            self.stat['no_t1'] += 1
            return
        tag_offset = self._tpredict(t1)
        if not np.isfinite(tag_offset):
            self.stat['no_tmodel'] += 1
            return

        #[2]: 현재 시계 모델에서 각 앵커의 시각 보정값을 확정한다.
        rsls = [master_rsl]
        rx_times, offsets = [master_rx], [tag_offset]
        for name in self.slaves:
            hit = self.tag[name].get(gm + self.shift[name])
            if hit is None:
                self.stat['no_pair'] += 1
                self.miss[name] += 1
                #[3-1]: 연속 조회 실패 시 해당 슬레이브 재정렬
                if self.miss[name] > REALIGN_AFTER:
                    self.shift[name] = None
                    self.vote[name].clear()
                    self.miss[name] = 0
                    self.stat['realign'] += 1
                return
            slave_rx, slave_rsl = hit[:2]
            fsls.append(hit[2] if len(hit) > 2 else None)
            slave_offset = self._predict(name, slave_rx)
            if not np.isfinite(slave_offset):
                self.stat['no_model'] += 1
                return
            self.miss[name] = 0
            rsls.append(slave_rsl)
            rx_times.append(slave_rx)
            offsets.append(slave_offset)

        #[3]: 시계 모델이 바뀌기 전에 관측을 확정하고 실시간 좌표 계산은 수신 잠금 밖으로 넘긴다.
        timing = BlinkTiming(t1, tuple(rx_times), tuple(offsets), gm >> 8 if self.scheduled else None, tuple(fsls))
        previous = None
        if self.compare_prediction:
            previous = (latest_sync_offset(self.tmodel, t1),
                        *(latest_sync_offset(self.model[k], rx) for k, rx in zip(self.slaves, rx_times[1:])))
        arrivals = ()
        if self.performance is not None:
            arrivals = tuple(self.arrivals[name].get(gm + (self.shift[name] if name != self.master else 0))
                             for name in self.roles)
        if self.performance is not None:
            self.performance.observe('synchronization.clocks', prepare_started, time.monotonic_ns())

        inputs = gm, timing, rsls, previous, arrivals
        if self.defer is None:
            if result := self.solve_blink(time.time(), *inputs):
                self.fixes.append(result)
        else:
            self.defer(self.mac, gm & 255, timing, inputs)

    def solve_blink(self, wall, gm, timing, rsls, previous, arrivals):
        """완성 시점의 시각·보정값으로만 측위한다. 이후 수신된 시계 모델은 사용하지 않는다."""
        start = time.monotonic_ns() if self.performance is not None or self.metrics is not None else None
        t1, rx_times, offsets = timing.tx, timing.rx, timing.offsets
        master_rx, tag_offset = rx_times[0], offsets[0]
        d1 = ((master_rx - (t1 - tag_offset)) * CNT_M - self.tag_k) / 2.0
        if not 0.05 < d1 < 60.0:
            self.stat['bad_d1'] += 1
            return None
        if self.metrics is not None:
            mid = time.monotonic_ns()
        dts = [(rx - offset) - master_rx + self.tau[name]
               for name, rx, offset in zip(self.slaves, rx_times[1:], offsets[1:])]
        ranges = np.array([d1] + [d1 + dt * CNT_M + self.delta for dt in dts])
        started = time.monotonic_ns() if start is not None else None
        x, y, *height = self.estimate_xy(ranges)
        if started is not None:
            finished = time.monotonic_ns()
            if self.performance is not None:
                self.measure_fix(gm, start, started, finished, arrivals=arrivals)
            if self.metrics is not None:
                self.metrics.value('twr_us', (mid - start) / 1000, seq=gm & 255)
                self.metrics.value('tdoa_us', (started - mid) / 1000, seq=gm & 255)
                self.metrics.value('solve_us', (finished - started) / 1000, seq=gm & 255)
        comparison = self._comparison_ranges(timing, previous) if previous else None
        self.stat['fix'] += 1
        return (wall, gm & 255, x, y, d1, dts, rsls, timing, *height), comparison

    def _comparison_ranges(self, timing, previous):
        """같은 Blink의 수신 시각과 동기화할 때 보관한 직전 오프셋으로 비교 거리 [m]를 구한다."""
        if None in previous:
            return None
        master_rx = timing.rx[0]
        d1 = ((master_rx - (timing.tx - previous[0])) * CNT_M - self.tag_k) / 2.0
        if not 0.05 < d1 < 60.0:
            return None
        ranges = [d1]
        for name, rx, offset in zip(self.slaves, timing.rx[1:], previous[1:]):
            dt = (rx - offset) - master_rx + self.tau[name]
            ranges.append(d1 + dt * CNT_M + self.delta)
        return np.asarray(ranges)

    def measure_fix(self, blink, prepare_started, solve_started, finished, *, arrivals=None):
        """분리된 수신·계산 스레드 사이의 대기를 거리 계산 시간과 구분한다. 단위는 ns다."""
        self.performance.checkpoint('first_fix', finished)
        self.performance.observe('positioning.prepare', prepare_started, solve_started)
        self.performance.observe('positioning.solve', solve_started, finished)
        if arrivals is None:
            arrivals = [self.arrivals[name].get(blink + (self.shift[name] if name != self.master else 0))
                        for name in self.roles]
        if all(arrivals):
            self.performance.observe('blink.first_receive_to_fix', min(arrivals), finished)

    def drain(self, *, with_comparison: bool = False):
        """
        완료된 측위 결과를 모두 꺼낸다.

        각 결과는 (호스트 시각 [s], 8비트 Blink 번호, x [m], y [m], 기준거리 [m],
        슬레이브 시각차 [count], 앵커별 신호 세기 [dBm]) 순서다.
        with_comparison이 참이면 각 결과와 직전 Sync 기준 거리 배열을 쌍으로 반환한다.
        """
        with self.lock:
            out, self.fixes = self.fixes, []
        return [(fix[:7], comparison) for fix, comparison in out] if with_comparison else [fix[:7] for fix, _ in out]

    def drain_tagged(self, *, include_timing=False):
        """모든 태그의 결과를 (MAC, fix, 비교 거리) 형태로 발생 시각 순서에 맞춰 꺼낸다."""
        with self.lock:
            out = []
            for mac, tag in self.by_mac.items():
                out.extend((mac, fix if include_timing else fix[:7], comparison) for fix, comparison in tag.fixes)
                tag.fixes = []
        return sorted(out, key=lambda row: row[1][0])
