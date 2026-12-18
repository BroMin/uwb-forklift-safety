"""호스트 시작 시 run.config 순서로 모듈을 읽고 실행 중에는 사용 여부만 바꾼다."""

from dataclasses import replace
from importlib import import_module
from inspect import signature
from math import isfinite
from time import perf_counter_ns

import numpy as np

from ..common.constants import CNT_M
from ..common.positioning import make_xy_solver
from ..stages.defaults import LeastSquaresSolver
from .base import Frame


def load_filters(files):
    """검증된 로컬 설정의 파일명 목록으로 표시 이름과 태그별 생성자를 준비한다."""
    modules = {}
    for name in files:
        try:
            module = import_module(f'.{name[:-3]}', __name__)
            title, factory = module.FILTER_NAME, module.Filter
            if not isinstance(title, str) or not title.strip():
                raise ValueError('FILTER_NAME에 표시 이름을 지정하세요.')
            if not isinstance(factory, type) or not callable(getattr(factory, 'process', None)):
                raise TypeError('Filter 클래스에 process(frame)이 필요합니다.')
            signature(factory).bind()
            modules[name] = (title.strip(), factory)
        except Exception as error:
            raise ValueError(f'필터 {name} 로드 실패 · {error}') from error
    return modules


def layer_order(modules):
    """Solver 입력을 먼저 실행하고 각 레이어 안에서는 설정 파일 순서를 유지한다."""
    def order(key):
        cls = modules[key][1]
        if getattr(cls, 'check_signals', False):
            return 0
        if getattr(cls, 'solver_input', False):
            return 1
        if getattr(cls, 'range_solver', False):
            return 2
        return 3
    return sorted(modules, key=order)


def validate(selection, modules):
    """허용된 파일의 켜짐 여부만 받아 시작 시 확정한 실행 순서를 유지한다."""
    if (not isinstance(selection, list) or any(not isinstance(k, str) or k not in modules for k in selection)
            or len(set(selection)) != len(selection)):
        raise ValueError('시작할 때 불러온 필터만 한 번씩 선택할 수 있습니다.')
    enabled = set(selection)
    return [key for key in layer_order(modules) if key in enabled]


class FilterChain:
    """한 설정의 태그별 모듈과 호출 통계를 관리한다. 기본 측위 결과는 변경하지 않는다."""

    def __init__(self, selection, config, modules, *, solver=None):
        self.selection = validate(selection, modules)
        self.modules = modules
        self.anchors = (config.master, *getattr(config, 'slaves', ()))
        self.positions = tuple(tuple(config.anchor_positions_m[k]) for k in self.anchors)
        self.factories = {k: modules[k][1] for k in self.selection}
        self.needs_sensors = any(getattr(cls, 'sensors', False) for cls in self.factories.values())
        self.needs_motion = any(getattr(cls, 'needs_motion', False) for cls in self.factories.values())
        self.needs_cir = any(getattr(cls, 'needs_cir', False) for cls in self.factories.values())
        self.instances = {}
        self.previous = {}
        self.times = {k: [0, 0] for k in self.selection}
        self.errors = {}
        self.input_keys = [k for k, cls in self.factories.items() if getattr(cls, 'solver_input', False)]
        self.solve = (solver or LeastSquaresSolver()).build_filtered(config) if self.input_keys else None
        self.legacy_solver = None

    def status(self, mac):
        """선택한 태그의 오류와 실행 전체의 모듈별 평균 처리 시간(µs)을 제공한다."""
        layers = self.instances.get(mac, {})
        return dict(selection=self.selection, error=self.errors.get(mac),
                    cir_wls=getattr(layers.get('cir_wls.py'), 'status', None),
                    validity=getattr(layers.get('signal_quality.py'), 'status', None),
                    ekf=getattr(layers.get('range_ekf.py'), 'status', None),
                    mean_us={k: round(total / count / 1000, 2) for k, (total, count) in self.times.items() if count})

    def run(self, mac, wall, seq, x, y, d1, dts, delta, rsls, sensors=None, *,
            timing=None, tag_k=None, comparison=None):
        """보정된 관측 한 건을 순서대로 처리해 (x, y, 마스터 거리)[m] 또는 None을 반환한다."""
        stage = '입력'
        try:
            if mac not in self.instances:
                self.instances[mac] = {key: factory() for key, factory in self.factories.items()}
            ranges = () if dts is None else (d1, *(d1 + dt * CNT_M + delta for dt in dts))
            frame = Frame(mac, wall, seq, self.anchors, self.positions, ranges, tuple(rsls), (x, y), d1, sensors,
                          original_ranges_m=ranges, tdoa_counts=tuple(dts) if dts is not None else (),
                          timing=timing, tag_k_m=tag_k, ant_delay_m=delta if dts is not None else None,
                          comparison=comparison)
            self.errors.pop(mac, None)
            for key in ('cir_wls.py', 'range_ekf.py'):
                if key in self.instances[mac]:
                    self.instances[mac][key].status = None
            for stage, module in self.instances[mac].items():
                previous = frame
                started = perf_counter_ns()
                try:
                    frame = module.process(frame)
                    if frame is None:
                        return None
                    if not isinstance(frame, Frame) or (frame.tag_mac, frame.wall_s, frame.blink_seq) != (mac, wall, seq):
                        raise ValueError('입력 식별자 또는 반환 형식 오류')
                    if frame.ranges_m != previous.ranges_m and (
                            len(frame.ranges_m) != len(self.anchors) or not all(map(isfinite, frame.ranges_m))):
                        raise ValueError('앵커별 거리 오류')
                    if stage in self.input_keys:
                        if frame.xy_m != previous.xy_m or frame.original_ranges_m != ranges:
                            raise ValueError('Solver 입력 필터는 원본 거리나 좌표를 바꿀 수 없습니다.')
                        if stage == self.input_keys[-1]:
                            frame, reason = self.solve(frame)
                            wls = self.instances[mac].get('cir_wls.py')
                            if reason and wls and wls.status:
                                wls.status = dict(wls.status, fallback=reason)
                        continue
                finally:
                    self.times[stage][0] += perf_counter_ns() - started
                    self.times[stage][1] += 1
                if frame.ranges_m != previous.ranges_m:
                    # 기존 사용자 모듈에서 좌표 단계에 거리만 바꾸던 동작을 유지한다.
                    if frame.xy_m == previous.xy_m:
                        if self.legacy_solver is None:
                            self.legacy_solver = make_xy_solver(self.positions)
                        frame = replace(frame, xy_m=tuple(self.legacy_solver(np.asarray(frame.ranges_m, dtype=float))))
                    frame = replace(frame, master_distance_m=frame.ranges_m[0])
            x, y = map(float, frame.xy_m)
            distance = None if frame.master_distance_m is None else float(frame.master_distance_m)
            if not isfinite(x) or not isfinite(y) or (distance is not None and not isfinite(distance)):
                raise ValueError('유한하지 않은 측위 결과')
            return x, y, distance
        except Exception as error:
            self.instances.pop(mac, None)
            title = self.modules[stage][0] if stage in self.modules else stage
            self.errors[mac] = f'{title} · {type(error).__name__}'
            return None
        finally:
            self.previous[mac] = wall
