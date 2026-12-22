"""호스트 시작 시 등록한 모듈만 사용하고 적용한 순서대로 각 단계의 필터를 실행한다."""

from copy import deepcopy
from dataclasses import replace
from importlib import import_module
from inspect import signature
from math import isfinite
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from ..common.constants import CNT_M
from ..common.positioning import make_xy_solver
from ..stages.defaults import LeastSquaresSolver
from .position import PositionFilter, PositionFrame
from .solver import SolverFilter, SolverFrame


def load_filters(files):
    """검증된 로컬 설정의 파일명 목록으로 표시 이름과 태그별 생성자를 준비한다."""
    modules = {}
    root = Path(__file__).parent
    folders = {'solver': SolverFilter, 'position': PositionFilter}
    for name in files:
        try:
            # 기존 run.config와 기록된 필터 조합은 파일명만 저장한다.
            matches = [d for d in (*folders, '') if (root / d / name).is_file()]
            if len(matches) > 1:
                raise ValueError('여러 필터 폴더에서 같은 파일명을 사용할 수 없습니다.')
            folder = matches[0] if matches else ''
            module = import_module(f'.{name[:-3]}', f'{__name__}.{folder}' if folder else __name__)
            title, factory = module.FILTER_NAME, module.Filter
            if not isinstance(title, str) or not title.strip():
                raise ValueError('FILTER_NAME에 표시 이름을 지정하세요.')
            if not isinstance(factory, type) or not callable(getattr(factory, 'process', None)):
                raise TypeError('Filter 클래스에 process(frame)이 필요합니다.')
            if folder and not issubclass(factory, folders[folder]):
                raise TypeError(f'{folder} 폴더의 Filter는 {folders[folder].__name__}를 상속해야 합니다.')
            signature(factory).bind()
            modules[name] = (title.strip(), factory)
        except Exception as error:
            raise ValueError(f'필터 {name} 로드 실패 · {error}') from error
    return modules


def filter_groups(selection, modules):
    """실시간·로그 재생·설정 창에서 동일한 두 필터 목록을 사용한다."""
    if (not isinstance(selection, list) or any(not isinstance(k, str) or k not in modules for k in selection)
            or len(set(selection)) != len(selection)):
        raise ValueError('시작할 때 불러온 필터만 한 번씩 선택할 수 있습니다.')
    solver, position = [], []
    for key in selection:
        cls = modules[key][1]
        if issubclass(cls, SolverFilter) or getattr(cls, 'solver_input', False):
            solver.append(key)
        else:
            position.append(key)
    return solver, position


def validate(selection, modules):
    """기록 및 전송에는 기존 파일명 목록을 유지한다."""
    solver, position = filter_groups(selection, modules)
    return solver + position


class FilterChain:
    """한 설정의 태그별 모듈과 호출 통계를 관리한다. 기본 측위 결과는 변경하지 않는다."""

    def __init__(self, selection, config, modules, *, solver=None, performance=None):
        self.config = config
        self.spatial = getattr(config, "positioning_mode", "2D") != "2D"
        self.performance = performance
        self.solver_keys, self.position_keys = filter_groups(selection, modules)
        self.selection = self.solver_keys + self.position_keys
        self.modules = modules
        self.anchors = (config.master, *getattr(config, 'slaves', ()))
        self.positions = tuple(tuple(config.anchor_positions_m[k]) for k in self.anchors)
        self.factories = {k: modules[k][1] for k in self.selection}
        self.legacy_keys = {k for k in self.position_keys if not issubclass(self.factories[k], PositionFilter)}
        self.needs_motion = any(getattr(cls, 'needs_motion', False) for cls in self.factories.values())
        full = any(getattr(cls, 'sensors', False) for cls in self.factories.values())
        self.needs_sensors = self.needs_motion or full
        self.needs_inference = any(getattr(cls, 'needs_inference', False) for cls in self.factories.values())
        self.needs_cir = self.needs_inference or full or any(getattr(cls, 'needs_cir', False) for cls in self.factories.values())
        self.instances = {}
        self.previous = {}
        self.times = {k: [0, 0] for k in self.selection}
        self.errors = {}
        self.solver_ranges = {}
        self.rejections = {}
        # 연속된 거리 필터는 한 번만 풀고, 좌표가 필요한 모듈 앞에서 해를 갱신한다.
        self.solution_keys = {k for k in self.solver_keys if getattr(self.factories[k], 'needs_solution', False)}
        self.solve_after = {k for i, k in enumerate(self.solver_keys) if k not in self.solution_keys and
                            (i+1 == len(self.solver_keys) or self.solver_keys[i+1] in self.solution_keys)}
        self.solve = (solver or LeastSquaresSolver()).build_filtered(config) if self.solve_after else None
        self.legacy_solver = None

    def status(self, mac):
        """선택한 태그의 오류와 실행 전체의 모듈별 평균 처리 시간(µs)을 제공한다."""
        layers = self.instances.get(mac, {})
        return dict(selection=self.selection, error=self.errors.get(mac), rejected=self.rejections.get(mac),
                    cir_wls=getattr(layers.get('cir_wls.py'), 'status', None),
                    nlos_wls=getattr(layers.get('nlos_wls.py'), 'status', None),
                    validity=getattr(layers.get('signal_quality.py'), 'status', None),
                    ekf=getattr(layers.get('range_ekf.py'), 'status', None),
                    mean_us={k: round(total / count / 1000, 2) for k, (total, count) in self.times.items() if count})

    def _process(self, stage, frame):
        """한 필터의 입력·출력 형식과 관측 식별자를 확인하고 처리 시간을 기록한다."""
        modules = self.instances[frame.tag_mac]
        started = perf_counter_ns()
        try:
            # 각 레이어의 전처리는 원본과 다음 레이어에 영향을 주지 않는다.
            layer = modules[stage]
            sensors = frame.sensors
            if sensors is not None and getattr(layer, 'needs_motion', False) and not getattr(layer, 'sensors', False):
                inputs = dict(imu=sensors.get('imu', []), anchor_imu=sensors.get('anchor_imu', {}))
            elif sensors is not None and getattr(layer, 'sensors', False):
                inputs = deepcopy(sensors)
            elif sensors is not None and getattr(layer, 'needs_cir', False):
                inputs = {'blink_cir': deepcopy(sensors.get('blink_cir', {}))}
            else:
                inputs = None
            inference = None
            if getattr(layer, 'needs_inference', False):
                inference = {key: rows.copy() for key, rows in (frame.inference or {}).items()}
            result = layer.process(replace(frame, sensors=inputs, inference=inference))
            if result is None:
                return None
            if type(result) is not type(frame) or (result.tag_mac, result.wall_s, result.blink_seq) != (
                    frame.tag_mac, frame.wall_s, frame.blink_seq):
                raise ValueError('입력 식별자 또는 반환 형식 오류')
            result = replace(result, sensors=sensors, inference=frame.inference)
            if isinstance(frame, PositionFrame):
                if result.master_distance_m != frame.master_distance_m:
                    raise ValueError('측위 결과 필터는 좌표만 변경할 수 있습니다.')
                return result
            if result.ranges_m != frame.ranges_m and (
                    len(result.ranges_m) != len(self.anchors) or not all(map(isfinite, result.ranges_m))):
                raise ValueError('앵커별 거리 오류')
            if stage in self.solver_keys:
                if result.original_ranges_m != frame.original_ranges_m:
                    raise ValueError('원본 거리 변경 오류')
                if stage in self.solution_keys:
                    if result.ranges_m != frame.ranges_m:
                        raise ValueError('좌표 계산 이후 거리 변경 오류')
                elif result.xy_m != frame.xy_m:
                    raise ValueError('거리 처리 중 좌표 변경 오류')
            return result
        finally:
            finished = perf_counter_ns()
            if self.performance is not None:
                group = 'solver' if stage in self.solver_keys else 'post'
                self.performance.observe(f'{group}.{stage}', started, finished)
            self.times[stage][0] += finished - started
            self.times[stage][1] += 1

    def _solve(self, frame):
        """현재까지 변경된 거리·가중치·사용 앵커를 좌표에 반영한다."""
        started = perf_counter_ns()
        try:
            result, reason = self.solve(frame)
        finally:
            if self.performance is not None:
                self.performance.observe('positioning.filtered', started, perf_counter_ns())
        if reason:
            for key in ('cir_wls.py', 'nlos_wls.py'):
                wls = self.instances[frame.tag_mac].get(key)
                if wls and wls.status and not wls.status['fallback']:
                    wls.status = dict(wls.status, fallback=reason)
        return result

    def run(self, mac, wall, seq, x, y, d1, dts, delta, rsls, sensors=None, *,
            timing=None, tag_k=None, comparison=None, inference=None, z_m=None):
        """보정된 관측 한 건을 순서대로 처리해 (x, y, 마스터 거리[, z])[m] 또는 None을 반환한다."""
        coordinates = (x, y, z_m) if self.spatial else (x, y)
        stage = '입력'
        self.solver_ranges.pop(mac, None)
        try:
            if mac not in self.instances:
                self.instances[mac] = {key: factory() for key, factory in self.factories.items()}
            self.errors.pop(mac, None)
            self.rejections.pop(mac, None)

            #[1]: Solver 필터링. 사용자가 지정한 순서를 유지하고 관측이 바뀐 구간만 다시 푼다.
            if self.solver_keys or self.legacy_keys:
                ranges = () if dts is None else (d1, *(d1 + dt * CNT_M + delta for dt in dts))
                frame = SolverFrame(mac, wall, seq, self.anchors, self.positions, ranges, tuple(rsls), coordinates,
                                    d1, sensors, original_ranges_m=ranges, tdoa_counts=tuple(dts) if dts is not None else (),
                                    timing=timing, tag_k_m=tag_k, ant_delay_m=delta if dts is not None else None,
                                    comparison=comparison, inference=inference,
                                    positioning_mode=getattr(self.config, "positioning_mode", "2D"),
                                    anchor_height_m=getattr(self.config, "anchor_height_m", 0.),
                                    height_side=getattr(self.config, "height_side", "below"))
                for key in ('cir_wls.py', 'nlos_wls.py', 'range_ekf.py'):
                    if key in self.instances[mac]:
                        self.instances[mac][key].status = None
                base = None
                all_used = (True,) * len(frame.anchors)
                for stage in self.solver_keys:
                    frame = self._process(stage, frame)
                    if frame is None:
                        status = getattr(self.instances[mac][stage], 'status', None)
                        if isinstance(status, dict) and status.get('rejected'):
                            self.rejections[mac] = status['fallback']
                        return None
                    if stage in self.solution_keys:
                        base = frame
                    elif stage in self.solve_after and (
                            base is None or frame.ranges_m != base.ranges_m or frame.weights != base.weights or
                            (frame.accepted or all_used) != (base.accepted or all_used)):
                        frame = self._solve(frame)
                coordinates, d1, sensors = frame.xy_m, frame.master_distance_m, frame.sensors
                if self.solver_keys and frame.ranges_m:
                    used = frame.accepted or (True,) * len(frame.ranges_m)
                    self.solver_ranges[mac] = tuple(float(d) if ok and isfinite(d) else None
                                                    for d, ok in zip(frame.ranges_m, used))

            #[2]: 측위 결과 필터링. 새 좌표 모듈에는 앵커별 관측을 넘기지 않는다.
            point = PositionFrame(mac, wall, seq, coordinates, d1, sensors, inference)
            for stage in self.position_keys:
                if stage not in self.legacy_keys:
                    point = self._process(stage, point)
                    if point is None:
                        return None
                    continue
                # 이전 형식의 사용자 모듈은 전체 Frame을 받는다.
                previous = replace(frame, xy_m=point.xy_m)
                frame = self._process(stage, previous)
                if frame is None:
                    return None
                if frame.ranges_m != previous.ranges_m:
                    # 기존 사용자 모듈에서 좌표 단계에 거리만 바꾸던 동작을 유지한다.
                    if frame.xy_m == previous.xy_m:
                        if self.legacy_solver is None:
                            if self.spatial:
                                from ..common.positioning import make_spatial_solver
                                self.legacy_solver = make_spatial_solver(self.positions, self.config)
                            else:
                                self.legacy_solver = make_xy_solver(self.positions)
                        frame = replace(frame, xy_m=tuple(self.legacy_solver(np.asarray(frame.ranges_m, dtype=float))))
                    frame = replace(frame, master_distance_m=frame.ranges_m[0])
                point = PositionFrame(mac, wall, seq, frame.xy_m, frame.master_distance_m, frame.sensors, inference)
            values = tuple(map(float, point.xy_m))
            if len(values) != (3 if self.spatial else 2) or not all(map(isfinite, values)):
                raise ValueError('좌표 차원 또는 값 오류')
            if self.spatial:
                z = values[2]
                if self.config.positioning_mode == "2.5D":
                    z = self.config.tag_height_m
                elif self.config.height_side == "below":
                    z = min(self.config.anchor_height_m, max(0., z))
                else:
                    z = max(self.config.anchor_height_m, z, 0.)
                values = (*values[:2], z)
            x, y = values[:2]
            distance = None if point.master_distance_m is None else float(point.master_distance_m)
            if distance is not None and not isfinite(distance):
                raise ValueError('유한하지 않은 측위 결과')
            return (x, y, distance, values[2]) if self.spatial else (x, y, distance)
        except Exception as error:
            self.instances.pop(mac, None)
            title = self.modules[stage][0] if stage in self.modules else stage
            self.errors[mac] = f'{title} · {type(error).__name__}'
            return None
        finally:
            self.previous[mac] = wall
