"""현재 실시간 동작을 제공하는 기본 실행 단계."""

from bisect import bisect_right, insort_right
from collections import deque
from contextlib import closing
from operator import itemgetter
from threading import Lock
import time

import numpy as np

from .base import AnchorLayout, ModeCheck, ModeSetup, Performance, PostProcessor, Recording, Solver, Synchronizer
from ..classes.logger import Logger
from ..common.constants import CLOCK_HISTORY, CLOCK_MAX_AGE_S, CLOCK_WINDOW, SEQ_WRAP, SYNC_MATCH_MARGIN_S, U
from ..common.positioning import fit_predict, make_spatial_solver, make_xy_solver, solve_xy
from ..common.serial import open_serial_port


class SkipModeSetup(ModeSetup):
    """현재 저장된 장치 모드를 사용한다."""

    def configure(self, serial, config, devices):
        """별도 모드 설정 없이 다음 단계로 진행한다."""


class StatModeCheck(ModeCheck):
    """J20의 STAT으로 현재 앱과 동기 마스터 상태를 확인한다."""

    def verify(self, serial, config, devices):
        """선택된 J20의 응답과 실행 설정의 기대 모드를 비교한다."""
        from host.scan_update_modules import SerialReader

        results = {}
        ports = {**devices.anchors, **devices.tags}
        for role, port in ports.items():
            expected = 'SIMPLETX' if role not in devices.anchors else 'LISTENER'
            expected_master = None if role not in devices.anchors else role == config.master
            info = None
            if port:
                try:
                    with closing(open_serial_port(serial, port, timeout=0.05, write_timeout=0.3)) as connection:
                        reader = SerialReader(connection)
                        if reader.query(b'STAT', 'info', 0.5):
                            info = reader.info
                except (OSError, serial.SerialException):
                    pass
            actual = info.get('Current App') if info else None
            actual_master = info.get('Sync Master') if info else None
            if actual is None or (actual == expected and expected_master is not None and actual_master is None):
                status = 'unverified'
            elif actual != expected or (expected_master is not None and actual_master != expected_master):
                status = 'mismatch'
            else:
                status = 'verified'
            results[role] = dict(status=status, expected_app=expected, expected_sync_master=expected_master,
                                 actual_app=actual, actual_sync_master=actual_master, info=info)
        return results


class FixedAnchorLayout(AnchorLayout):
    """run.config의 앵커 좌표를 사용한다."""

    def resolve(self, config, devices, modes):
        """사용자가 저장한 앵커 배치를 반환한다."""
        return config.anchor_positions_m


class WindowSynchronizer(Synchronizer):
    """Sync ID와 기존 시계 오프셋으로 보고를 맞추고 국소 선형 회귀로 보정한다."""

    def match(self, tx, pending, model):
        """번호와 시각이 맞는 TXTS가 들어올 때까지 수신 보고를 보류한다."""
        unmatched = deque(maxlen=400)
        latest_tx = tx[-1][0] if tx else None
        for rx_time, key in pending:
            legacy = key < SEQ_WRAP
            expected_tx = rx_time - model[-1][1] if model else None
            for tx_time, tx_key in reversed(tx):
                if (tx_key % SEQ_WRAP if legacy else tx_key) != key:
                    continue
                if expected_tx is not None:
                    if abs(tx_time - expected_tx) * U > SYNC_MATCH_MARGIN_S:
                        continue
                elif legacy and (latest_tx - tx_time) * U > CLOCK_MAX_AGE_S:
                    continue
                sample = (rx_time, rx_time - tx_time)
                if not model or rx_time >= model[-1][0]:
                    model.append(sample)
                else:
                    insort_right(model, sample, key=itemgetter(0))
                if len(model) > CLOCK_HISTORY:
                    del model[:128]
                break
            else:
                if expected_tx is None or latest_tx is None or (latest_tx - expected_tx) * U <= CLOCK_MAX_AGE_S:
                    unmatched.append((rx_time, key))
        return unmatched

    def predict(self, samples, timestamp):
        """대상 시각 직전의 Sync 표본에서 오프셋 [count]을 구한다."""
        end = bisect_right(samples, timestamp, key=itemgetter(0))
        start = max(0, end - CLOCK_WINDOW)
        if end - start < 3 or (timestamp - samples[end - 1][0]) * U > CLOCK_MAX_AGE_S:
            return np.nan
        times, offsets = zip(*samples[start:end])
        return fit_predict(times, offsets, timestamp)


class LeastSquaresSolver(Solver):
    """기존 선형 초기해와 거리 잔차 보정을 사용한다."""

    def build(self, config):
        """마스터·슬레이브 순서의 거리에서 좌표를 구하는 함수를 만든다."""
        roles = (config.master, *config.slaves)
        anchors = [config.anchor_positions_m[name] for name in roles]
        if config.positioning_mode != "2D":
            return make_spatial_solver(anchors, config)
        return make_xy_solver(anchors)


class LinearSolver(Solver):
    """반복 보정 전의 선형 위치 계산을 비교 기준으로 제공한다."""

    def build(self, config):
        """런타임 앵커 순서에서 선형 최소제곱 함수를 준비한다."""
        anchors = np.asarray([config.anchor_positions_m[name] for name in (config.master, *config.slaves)])
        if config.positioning_mode != "2D":
            return make_spatial_solver(anchors, config, iterations=0)
        return lambda ranges: solve_xy(anchors, ranges)


# 기존 외부 모듈에서 가져오던 이름도 지원한다.
LeastSquaresPositioner = LeastSquaresSolver
LinearPositioner = LinearSolver


class NoPostProcessing(PostProcessor):
    """기본 뷰어에 보조 표시를 추가하지 않는 단계."""

    def process(self, position, config):
        return None


class DistanceStatus(PostProcessor):
    """후속 처리 예제로 마스터까지의 거리와 보조 위치를 표시한다."""

    def process(self, position, config):
        return {'status': f'{config.master} 기준 거리 {position["master_distance_m"]:.2f}m',
                'marker': [position['x'], position['y']]}


class ReportLatency(Performance):
    """호스트의 작업별 시간 [ns]과 첫 이벤트 시점을 집계한다."""

    def __init__(self):
        """작업별 건수와 합계·최소·최대·최근 시간을 보호할 잠금을 준비한다."""
        self._lock = Lock()
        self._stats = {}
        self._checkpoints = {}
        self._updates = 0

    def observe(self, stage, started_ns, finished_ns):
        """stage의 처리 시간 [ns]을 집계한다."""
        duration = finished_ns - started_ns
        sampled = self._updates % 64 == 0
        started = time.monotonic_ns() if sampled else None
        with self._lock:
            self._updates += 1
            self._add_duration(stage, duration)
            if sampled:
                self._add_duration('performance.observe_sample', time.monotonic_ns() - started)

    def _add_duration(self, stage, duration):
        """잠금 범위 안에서 한 단계의 누적 통계를 갱신한다."""
        count, total, shortest, longest, _ = self._stats.get(stage, (0, 0, duration, duration, 0))
        self._stats[stage] = (count + 1, total + duration, min(shortest, duration), max(longest, duration), duration)

    def checkpoint(self, name, timestamp_ns):
        """같은 이벤트가 여러 스레드에서 발생해도 이른 시각을 보존한다."""
        with self._lock:
            self._checkpoints[name] = min(timestamp_ns, self._checkpoints.get(name, timestamp_ns))

    def snapshot(self):
        """체크포인트와 각 작업의 건수, 평균·최소·최대·최근 처리 시간 [ns]을 반환한다."""
        with self._lock:
            return {'checkpoints_ns': self._checkpoints.copy(),
                    'durations': {stage: dict(count=count, mean_ns=total / count, min_ns=shortest,
                                              max_ns=longest, last_ns=latest)
                                  for stage, (count, total, shortest, longest, latest) in self._stats.items()}}


class BinaryRecording(Recording):
    """실행별 바이너리 파일에 원시 보고와 측위 결과를 남긴다."""

    def open(self, directory, config, *, on_sensor, metadata, performance):
        """센서 화면 콜백과 세션 메타데이터가 연결된 Logger를 연다."""
        return Logger(directory, config, on_sensor=on_sensor, metadata=metadata, performance=performance)
