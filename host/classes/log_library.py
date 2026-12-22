"""기록 폴더에서 실행별 로그를 찾고, 지정한 시각의 좌표·센서·성능 지표를 복원한다."""

from bisect import bisect_left, bisect_right
from collections import OrderedDict
from copy import copy
from dataclasses import replace
import csv
import json
import math
from operator import itemgetter
import os
from pathlib import Path
import re
from threading import Lock

from ..common.binlog import fix_comparison_slaves, fix_fields, fix_timing, read_log_header, read_records, sensor_fields
from ..common.constants import I_MAC, I_SEQ
from ..common.imu_motion import ImuMotion, TagMotion, board_motion, board_window
from ..common.protocol import parse_listener_report
from ..common.sensors import TAG_MAC, parse_tag_accel
from ..filters import FilterChain, validate
from ..filters.imu import ImuFilters
from ..networks.runtime import Networks
from ..filters.base import CIR_HISTORY, CIR_EXACT_AGE_S, match_cir
from .zone import DEFAULT_RADII_M, make_zones, zone_state
from .web_viewer import (GRAPH_WINDOW_S, LIMIT_M, POSITION_HISTORY, SENSOR_ANCHORS, TagHistory, filter_sensors,
                         blink_measurement, imu_window, normalize_view, observation_row, observation_window,
                         sensor_log_record, twr_window)


def matching_sensor_log(csv_path):
    """좌표 CSV와 같은 실행에서 만든 센서 JSONL의 경로를 반환한다.

    입력
        csv_path (Path | None) — fix_<실행 시각>.csv 경로
    """
    if csv_path is not None and csv_path.name.startswith('fix_') and csv_path.suffix == '.csv':
        return csv_path.with_name(f'sensor_{csv_path.stem[4:]}.jsonl')
    return None


class LogPlayback:
    """기록 시각으로 좌표·센서 표본과 성능 지표를 찾아 웹 재생 화면에 전달한다."""

    def __init__(self, path, trail=400):
        """바이너리 로그 또는 기존 실행의 파일을 읽고 시각순 탐색 인덱스를 만든다.

        입력
            path (Path | str) — 바이너리 로그 또는 기존 좌표 CSV·센서 JSONL
            trail (int)       — 지도에 남길 최근 좌표 개수
        """
        #[1]: 선택한 실행의 파일 확인
        path = Path(path).expanduser()
        if path.is_symlink() or not path.is_file():
            raise FileNotFoundError(f'로그 파일을 찾을 수 없습니다: {path}')
        self.binary = path.suffix.lower() == '.binlog'
        fix_path = sensor_path = None
        if self.binary:
            sensor_path = path
        elif path.suffix == '.csv':
            fix_path = path
            sensor_path = matching_sensor_log(path)
        elif path.suffix == '.jsonl' and path.name.startswith('sensor_'):
            sensor_path = path
            fix_path = path.with_name(f'fix_{path.stem[7:]}.csv')
        else:
            raise ValueError('바이너리 로그, 좌표 CSV 또는 센서 JSONL을 선택하세요.')

        self.filename = path.name
        self.point_limit = max(POSITION_HISTORY, trail)
        self.sensor_path = sensor_path
        self.points = []
        self.bad_times = []
        self.comparison = []
        self.comparison_bad_times = []
        self.imu = {name: [] for name in SENSOR_ANCHORS}
        self.tag_imu = []
        self.anchor_imu = {name: [] for name in SENSOR_ANCHORS}
        self.imu_zeros = {}
        self.cir = {name: [] for name in SENSOR_ANCHORS}
        self.signal = {name: [] for name in SENSOR_ANCHORS}
        self.counter_offsets = []
        self.views = []
        self.filter_offsets = []
        self.recorded_filters = []
        self.filter_lock = Lock()
        self.motion_lock = Lock()
        self.recalculation = None
        self.config = None
        # 태그가 바뀌어도 측위 설정은 전체 데이터에 동시에 적용한다.
        self.positioning_events = []
        self.tags = {TAG_MAC: self}

        #[2]: 좌표·IMU는 표본을, CIR과 성능 집계는 파일 위치를 저장
        if self.binary:
            self.start_time, self.end_time = self._index_binary(path)
            self.duration = self.end_time - self.start_time
            for tag in self.tags.values():
                tag.start_time, tag.end_time, tag.duration = self.start_time, self.end_time, self.duration
            self._prepare_motion()
            return
        if fix_path is not None and not fix_path.is_symlink() and fix_path.is_file():
            self.filename = fix_path.name
            self._read_fixes(fix_path)
        if sensor_path is not None and not sensor_path.is_symlink() and sensor_path.is_file():
            self._index_sensors(sensor_path)

        #[3]: 첫 보고와 마지막 보고로 전체 재생 시간 결정
        bounds = []
        if self.points:
            bounds.extend((self.points[0][0], self.points[-1][0]))
        if self.bad_times:
            bounds.extend((self.bad_times[0], self.bad_times[-1]))
        for samples in (*self.imu.values(), *self.anchor_imu.values()):
            if samples:
                bounds.extend((samples[0]['wall_s'], samples[-1]['wall_s']))
        for records in self.cir.values():
            if records:
                bounds.extend((records[0][0], records[-1][0]))
        self.start_time = min(bounds, default=0.0)
        self.end_time   = max(bounds, default=0.0)
        self.duration   = self.end_time - self.start_time
        self._prepare_motion()

    def _prepare_motion(self):
        """기본 저역통과 결과를 준비한다. 로그에 든 파일명으로 모듈을 불러오지 않는다."""
        self.motion_streams = dict(self.anchor_imu)
        for mac, tag in self.tags.items():
            master = self.config.master if self.config else next((k for k, v in tag.imu.items() if v), 'RX1')
            tag.motion_rows = tag.tag_imu or tag.imu[master]
            self.motion_streams[mac] = tag.motion_rows
        self.motion_plan = None
        self._apply_motion(ImuFilters(), self.end_time)

    def _apply_motion(self, plan, wall):
        """조합이 바뀌면 처음부터, 전진 재생은 아직 처리하지 않은 표본까지만 계산한다."""
        if (self.motion_plan is None or self.motion_plan.selection != plan.selection
                or self.motion_plan.factories != plan.factories):
            self.motion_plan = plan
            self.motion_state = {}
            for name in self.motion_streams:
                motion = TagMotion(filters=plan) if name in self.tags else ImuMotion(filters=plan)
                events = sorted(self.imu_zeros.get(name, ()), key=itemgetter(0))
                self.motion_state[name] = (motion, events, 0, 0)
            self.motion_until = -math.inf
        if wall <= self.motion_until:
            return
        # 태그 자동 영점에서 같은 시각의 보드 속력을 사용할 수 있도록 앵커를 먼저 처리한다.
        for name, rows in self.motion_streams.items():
            tag = self.tags.get(name)
            motion, events, event, start = self.motion_state[name]
            end = bisect_right(rows, wall, key=itemgetter('wall_s'))
            for i in range(start, end):
                row = rows[i]
                while event < len(events) and events[event][0] < row['wall_s']:
                    motion.set_zero(events[event][1])
                    event += 1
                if tag:
                    row.pop('auto_zero', None)
                    motion.update_tag(row, tag.points, self.anchor_imu)
                else:
                    motion.update(row)
            self.motion_state[name] = motion, events, event, end
        self.motion_until = wall

    def _tag(self, mac):
        """파일, 앵커 IMU와 성능 지표를 공유하고 태그별 인덱스만 분리한다."""
        if mac not in self.tags:
            tag = copy(self)
            tag.points, tag.bad_times, tag.views = [], [], []
            tag.filter_offsets, tag.recorded_filters = [], []
            tag.comparison, tag.comparison_bad_times = [], []
            tag.imu = {name: [] for name in SENSOR_ANCHORS}
            tag.tag_imu = []
            tag.signal = {name: [] for name in SENSOR_ANCHORS}
            tag.cir = {name: [] for name in SENSOR_ANCHORS}
            self.tags[mac] = tag
        return self.tags[mac]

    def _index_binary(self, path: Path):
        """바이너리 로그에서 배치와 시간 범위를 읽고 좌표·센서 탐색 위치를 만든다."""
        start = end = None
        with path.open('rb') as stream:
            self.config, metadata = read_log_header(stream)
            first_only = metadata.get('tag_imu_first') is True
            #[1]: 마스터 IMU만 저장한 로그에서는 다른 앵커의 LSTN에서 가속도를 복원
            recovered = {anchor: [] for anchor in SENSOR_ANCHORS} if metadata.get('imu_by_anchor') is not True else {}
            optional = frozenset({'report'})
            for offset, record in read_records(stream, kinds={'fix', 'imu', 'anchor_imu', 'view'}, optional_kinds=optional):
                if start is None:
                    start = end = record.wall
                end = max(end, record.wall)
                if record.kind == 'fix':
                    row = fix_fields(record, self.config)
                    self._tag(record.tag_mac).filter_offsets.append((record.wall, offset))
                    rsls = [row[f'rsl_{anchor}'] for anchor in (self.config.master, *self.config.slaves)]
                    self._tag(record.tag_mac)._add_fix(
                        record.wall, row['x'], row['y'], row['d1'], rsls, z_m=row.get('z'),
                        positioning=row.get('positioning', dict(mode='2D', revision=0)))
                    if 'x_no_prediction' in row:
                        self._tag(record.tag_mac)._add_fix(record.wall, row['x_no_prediction'], row['y_no_prediction'],
                                      row['d1_no_prediction'], rsls, comparison=True, z_m=row.get("z_no_prediction"))
                elif record.kind == 'imu':
                    tag = self._tag(record.tag_mac)
                    sample = sensor_fields(record)
                    tag.imu[record.anchor].append(sample)
                    if first_only and (record.sample_info is not None or record.anchor == self.config.master):
                        tag.tag_imu.append(sample)
                    recovered.pop(record.anchor, None)
                elif record.kind == 'anchor_imu':
                    self.anchor_imu[record.anchor].append(sensor_fields(record))
                elif record.kind == 'report' and b'"LSTN":[' in record.payload:
                    parsed = parse_listener_report(record.payload.decode('utf-8', errors='replace'))
                    if parsed is not None:
                        ts, frame, rsl, fsl = parsed
                        mac = frame[I_MAC] | (frame[I_MAC + 1] << 8)
                        if not TAG_MAC <= mac < 65535:
                            continue
                        self._tag(mac).signal[record.anchor].append((record.wall, frame[I_SEQ], rsl, fsl))
                        if mac == TAG_MAC and record.anchor in recovered and (axes := parse_tag_accel(frame)) is not None and 0 <= ts < 1 << 40:
                            recovered[record.anchor].append(dict(
                                kind='imu', anchor=record.anchor, wall_s=record.wall, blink_seq=frame[I_SEQ],
                                rx_ts40=ts, tag_mac=TAG_MAC, xyz_mg=list(axes),
                            ))
                elif record.kind == 'cir':
                    self._tag(record.tag_mac).cir[record.anchor].append((record.wall, offset))
                elif record.kind == 'counters':
                    self.counter_offsets.append((record.wall, offset))
                elif record.kind == 'view':
                    try:
                        view = json.loads(record.payload)
                        if isinstance(view, dict) and isinstance(view.get('imu_zero'), dict):
                            for key, data in view['imu_zero'].items():
                                if key != 'tag' and key not in self.anchor_imu:
                                    continue
                                if (isinstance(data, list) and len(data) == 2 and isinstance(data[1], list)
                                        and len(data[1]) == 3 and type(data[0]) in (int, float)
                                        and abs(data[0]) < 1e12
                                        and all(type(x) in (int, float) and abs(x) <= 32768 for x in data[1])):
                                    name = record.tag_mac if key == 'tag' else key
                                    self.imu_zeros.setdefault(name, []).append(data)
                        elif isinstance(view, dict) and 'filter_result' in view:
                            self._tag(record.tag_mac)._index_filter(record.wall, view['filter_result'])
                        else:
                            self._tag(record.tag_mac).views.append((record.wall, normalize_view(view)))
                    except (ValueError, RecursionError):
                        continue
        self.imu.update(recovered)
        self.positioning_events.sort(key=itemgetter(0))
        for tag in self.tags.values():
            tag.points.sort(key=itemgetter(0))
            tag.bad_times.sort()
            tag.comparison.sort(key=itemgetter(0))
            tag.comparison_bad_times.sort()
            tag.views.sort(key=itemgetter(0))
            tag.filter_offsets.sort()
            tag.recorded_filters.sort(key=itemgetter(0))
            tag.tag_imu.sort(key=itemgetter('wall_s'))
            for samples in tag.imu.values():
                samples.sort(key=itemgetter('wall_s'))
            for rows in (*tag.signal.values(), *tag.cir.values()):
                rows.sort(key=itemgetter(0))
        for samples in self.anchor_imu.values():
            samples.sort(key=itemgetter('wall_s'))
        self.counter_offsets.sort(key=itemgetter(0))
        return start if start is not None else 0.0, end if end is not None else 0.0

    def _index_filter(self, wall, data):
        """기록된 모듈은 이름과 결과만 읽는다. 로그에 든 코드를 로드하지 않는다."""
        if not isinstance(data, dict):
            return
        selection = data.get('selection')
        if isinstance(selection, dict):
            # 기존 단계별 기록은 표시 전용으로 유지한다.
            selection = [f'{k} · {v}' for k, v in selection.items() if isinstance(v, str)]
        if not isinstance(selection, list) or not all(isinstance(k, str) for k in selection):
            return
        result = data.get('result')
        if result is not None:
            if (not isinstance(result, list) or len(result) not in (3, 4) or
                    not all(type(v) in (float, int) and -LIMIT_M < v < LIMIT_M for v in result[:2]) or
                    (len(result) == 4 and (type(result[3]) not in (float, int) or not math.isfinite(result[3]))) or
                    (result[2] is not None and (type(result[2]) not in (float, int) or not math.isfinite(result[2])))):
                result = None
        revision = data.get('revision')
        if self.recorded_filters and self.recorded_filters[-1][1] == selection:
            selection = self.recorded_filters[-1][1]
        solver = data.get('solver')
        if not (isinstance(solver, list) and len(solver) == 3
                and (solver[2] is None or isinstance(solver[2], list) and len(solver[2]) == 4)
                and all(v is None or type(v) in (float, int) and abs(v) < 1e12
                        for v in (*solver[:2], *(solver[2] or [])))):
            solver = None
        reason = data.get('rejected')
        self.recorded_filters.append((wall, selection, revision, result, solver,
                                      reason[:200] if isinstance(reason, str) else None))

    def apply_filters(self, state, selection, config, modules, *, solver=None, since=None):
        """선택한 로그의 현재 재생 시각까지 태그별로 기록 결과를 복원하거나 다시 계산한다."""
        recorded = selection == 'recorded'
        if not recorded:
            selection = validate(selection, modules)
            if not selection:
                return
        wall, limit = state['server_time'], state['point_limit']
        with self.filter_lock:
            for mac, target in [(state['tag_mac'], state), *state.get('other_trails', {}).items()]:
                tag = self.tags[mac]
                rows = tag.recorded_filters if recorded else tag.filter_offsets if tag.binary else tag.points
                end = bisect_right(rows, wall, key=itemgetter(0))
                # 재생 중에는 새 관측만 순서대로 처리한다. 되감거나 모듈을 교체하면 처음부터 다시 계산한다.
                cached = tag.recalculation
                if (cached is None or cached[0] != selection or end < cached[1]
                        or (not recorded and cached[2].modules is not modules)):
                    chain = None if recorded else FilterChain(selection, tag.config or config, modules, solver=solver)
                    if chain and chain.needs_inference:
                        # 실행할 코드는 로컬 설정에서만 가져온다.
                        chain.replay_networks = Networks(getattr(config, 'neural_networks', []))
                    history = TagHistory(limit)
                    if chain:
                        chain.replay_solver = solver
                    start = 0
                else:
                    _, start, chain, history = cached
                tag.recalculation = None
                if end > start:
                    if recorded:
                        for i in range(start, end):
                            stamp, active, revision, value, observed, _ = rows[i]
                            if i and rows[i-1][1:3] != (active, revision):
                                history.clear_filtered()
                            events = tag.positioning_events
                            point_index = bisect_right(events, stamp, key=itemgetter(0))
                            position = events[point_index-1][1] if point_index else None
                            if getattr(history, 'replay_positioning', None) != position:
                                history.clear_filtered()
                                history.replay_positioning = position
                            if active:
                                history.append_filtered(stamp, value, solver=observed)
                    else:
                        chain = tag._recalculate(chain, history, mac, start, end)
                tag.recalculation = selection, end, chain, history
                index = bisect_right(tag.positioning_events, wall, key=itemgetter(0))
                if index and end and rows[end-1][0] < tag.positioning_events[index-1][0]:
                    history.clear_filtered()
                target['filtered'] = list(history._filtered)[-limit:]
                if target is state:
                    if 'observations' in state and (recorded or chain.solver_keys):
                        state['solver_observations'] = observation_window(history.solver_observations, wall, since)
                        if recorded:
                            state['solver_revision'] = rows[end-1][2] if end else None
                    state.update(filtered_rows=history._filtered_rows, filtered_bad=history._filtered_bad,
                                 filtered_twr=twr_window(history._filtered, wall),
                                 filters=chain.status(mac) if chain else dict(recorded=True,
                                     selection=rows[end-1][1] if end else [], rejected=rows[end-1][5] if end else None))

    def _recent_cir(self, stream, mac, anchor, wall):
        """재계산에 필요한 최근 CIR만 최신순으로 검증해 읽는다."""
        rows = self.cir[anchor]
        end = bisect_right(rows, wall, key=itemgetter(0))
        for stamp, offset in reversed(rows[max(0, end-CIR_HISTORY):end]):
            if wall - stamp > CIR_EXACT_AGE_S:
                break
            stream.seek(offset)
            entry = next(read_records(stream), None)
            if not entry or (entry[1].kind, entry[1].wall, entry[1].tag_mac, entry[1].anchor) != ('cir', stamp, mac, anchor):
                raise ValueError('CIR 로그가 변경됐습니다.')
            yield sensor_fields(entry[1])

    def _recalculate(self, chain, history, mac, start, end):
        """BINLOG는 원래 블링크의 거리와 수신 세기까지 복원한다. CSV는 저장된 좌표만 사용한다."""
        def process(wall, seq, x, y, d1, dts, delta, rsls, timing=None, tag_k=None, comparison=None, z_m=None):
            nonlocal chain
            events = self.positioning_events
            index = bisect_right(events, wall, key=itemgetter(0))
            position = events[index-1][1] if index else dict(mode='2D', revision=0)
            if getattr(chain, 'replay_positioning', None) != position:
                configured = replace(chain.config, positioning_mode=position['mode'],
                                     anchor_height_m=position.get('anchor_height_m', 2.),
                                     tag_height_m=position.get('tag_height_m', 1.),
                                     height_side=position.get('height_side', 'below'))
                networks = getattr(chain, 'replay_networks', None)
                solver = getattr(chain, 'replay_solver', None)
                chain = FilterChain(chain.selection, configured, chain.modules, solver=solver)
                chain.replay_solver = solver
                chain.replay_networks = networks
                chain.replay_positioning = position
                history.clear_filtered()
            inference = None
            sensors = {} if chain.needs_cir else None
            if chain.needs_sensors:
                previous = chain.previous.get(mac)
                with self.motion_lock:
                    samples = None
                    if timing and timing.sync_id is not None and self.motion_rows:
                        ticks = {k: t % (1 << 40) for k, t in zip(chain.anchors, timing.rx)}
                        end_imu = bisect_right(self.motion_rows, wall, key=itemgetter('wall_s'))
                        start_imu = bisect_left(self.motion_rows, wall-CIR_EXACT_AGE_S, hi=end_imu, key=itemgetter('wall_s'))
                        samples = [{k: v for k, v in row.items() if k not in
                                    ('kind', 'tag_mac', 'rx_ts40', 'xyz_filtered_mg', 'speed_mps', 'auto_zero')}
                                   for row in self.motion_rows[start_imu:end_imu]
                                   if row.get('blink_seq') == seq and row.get('rx_ts40') == ticks.get(row.get('anchor'))]
                    sensors = filter_sensors(wall, previous, self.motion_rows, self.anchor_imu, blink_imu=samples)
            if chain.needs_cir:
                sensors['blink_cir'] = {
                    k: match_cir(self._recent_cir(stream, mac, k, wall), wall, seq, rsl,
                                 timing.rx[i] if timing else None)
                    for i, (k, rsl) in enumerate(zip(chain.anchors, rsls))} if self.binary else {}
                if chain.needs_sensors:
                    sensors['cir'] = {k: v for k, v in sensors['blink_cir'].items() if v}
                if chain.needs_inference:
                    inference = chain.replay_networks.match(mac, sensors['blink_cir'], replay=True)
            value = chain.run(mac, wall, seq, x, y, d1, dts, delta, rsls, sensors,
                              timing=timing, tag_k=tag_k, comparison=comparison, inference=inference, z_m=z_m)
            observed = (tag_k, delta, chain.solver_ranges.get(mac)) if chain.solver_keys and dts is not None else None
            history.append_filtered(wall, value, solver=observed)

        if not self.binary:
            for wall, x, y, d1, rsl, *height in self.points[start:end]:
                process(wall, None, x, y, d1, None, 0, () if rsl is None else (rsl,),
                        z_m=height[0] if height else None)
            return chain
        if self.sensor_path.is_symlink():
            raise FileNotFoundError
        with self.sensor_path.open('rb') as stream:
            for wall, offset in self.filter_offsets[start:end]:
                stream.seek(offset)
                entry = next(read_records(stream), None)
                if not entry or (entry[1].kind, entry[1].wall, entry[1].tag_mac) != ('fix', wall, mac):
                    raise ValueError('좌표 로그가 변경됐습니다.')
                row = fix_fields(entry[1], self.config)
                comparison = None
                if 'x_no_prediction' in row:
                    comparison = (row['x_no_prediction'], row['y_no_prediction'], row['d1_no_prediction'])
                    if row.get('z_no_prediction') is not None:
                        comparison += (row['z_no_prediction'],)
                process(wall, row['seq'], row['x'], row['y'], row['d1'],
                        [row[f'dt_{k}'] for k in self.config.slaves], row['delta'],
                        [row[f'rsl_{k}'] for k in chain.anchors], fix_timing(entry[1]), row['k'],
                        comparison, z_m=row.get('z'))
        return chain

    def _add_fix(self, wall, x, y, d1, rsls, *, comparison=False, z_m=None, positioning=None):
        """공통 지도 범위와 신호 세기 표시 규칙을 적용해 좌표를 보관한다."""
        if not math.isfinite(wall):
            return
        if positioning is not None:
            if not self.positioning_events or self.positioning_events[-1][1] != positioning:
                self.positioning_events.append((wall, positioning))
            elif wall < self.positioning_events[-1][0]:
                self.positioning_events[-1] = (wall, positioning)
        if not (abs(x) < LIMIT_M and abs(y) < LIMIT_M):
            (self.comparison_bad_times if comparison else self.bad_times).append(wall)
            return
        if d1 is not None and not math.isfinite(d1):
            d1 = None
        rsl = min((value for value in rsls if math.isfinite(value)), default=None)
        (self.comparison if comparison else self.points).append((wall, x, y, d1, rsl) + ((z_m,) if z_m is not None else ()))

    def _read_fixes(self, path):
        """CSV에서 유효한 좌표와 표시 범위를 벗어난 시각을 읽는다.

        입력
            path (Path) — 좌표 CSV 경로
        """
        with path.open(encoding='utf-8-sig', newline='') as stream:
            rows = csv.DictReader(stream)
            if not rows.fieldnames:
                return
            if not {'wall', 'x', 'y'}.issubset(rows.fieldnames):
                raise ValueError(f'{path.name}에 wall, x, y 열이 필요합니다.')
            rsl_fields = [name for name in rows.fieldnames if name.startswith('rsl_')]
            for row in rows:
                try:
                    if row.get('kind') and row['kind'] != 'fix':
                        continue
                    wall = float(row['wall'])
                    x, y = float(row['x']), float(row['y'])
                    z = None
                    mode = row.get('positioning_mode') or '2D'
                    settings = dict(mode='2D', revision=0) if 'positioning_mode' in row else None
                    if mode in ('2.5D', '3D'):
                        z = float(row.get('z', ''))
                        anchor, tag = float(row.get('anchor_height_m', '')), float(row.get('tag_height_m', ''))
                        if not all(math.isfinite(v) and v >= 0 for v in (z, anchor, tag)):
                            continue
                        settings = dict(mode=mode, revision=int(row.get('positioning_revision') or 0),
                                        anchor_height_m=anchor, tag_height_m=tag, height_side=row.get('height_side'))
                    d1   = float(row['d1']) if row.get('d1') else None
                    rsls = [float(row[name]) for name in rsl_fields if row.get(name)]
                except (ValueError, TypeError):
                    continue
                self._add_fix(wall, x, y, d1, rsls, z_m=z, positioning=settings)
        self.points.sort(key=itemgetter(0))
        self.positioning_events.sort(key=itemgetter(0))
        self.bad_times.sort()

    def _index_sensors(self, path):
        """IMU 표본과 앵커별 CIR의 파일 오프셋을 기록 시각순으로 정렬한다.

        입력
            path (Path) — 좌표 CSV와 같은 실행의 센서 JSONL 경로
        """
        with path.open('rb') as stream:
            offset = 0
            for line in stream:
                parsed = sensor_log_record(line)
                if parsed is not None:
                    kind, anchor, sample = parsed
                    if kind == 'imu':
                        self.imu[anchor].append(sample)
                    elif kind == 'anchor_imu':
                        self.anchor_imu[anchor].append(sample)
                    else:
                        self.cir[anchor].append((sample['wall_s'], offset))
                offset += len(line)
        for samples in (*self.imu.values(), *self.anchor_imu.values()):
            samples.sort(key=itemgetter('wall_s'))
        for records in self.cir.values():
            records.sort(key=itemgetter(0))

    def _read_performance(self, stream, position: int) -> dict | None:
        """파일에서 position에 해당하는 누적 성능 집계를 읽는다."""
        stamp, offset = self.counter_offsets[position]
        stream.seek(offset)
        try:
            entry = next(read_records(stream), None)
            if entry is not None and (entry[1].kind, entry[1].wall) == ('counters', stamp):
                counters = json.loads(entry[1].payload)
                if isinstance(counters, dict):
                    return counters.get('performance')
        except (ValueError, RecursionError):
            return None
        return None

    def snapshot(self, seconds, *, tag_mac=TAG_MAC, all_tags=False, imu_filters=None, **options):
        """선택한 MAC의 상세 데이터와 같은 시각에 관측한 다른 태그들의 위치를 반환한다."""
        mac = tag_mac if tag_mac in self.tags else TAG_MAC
        tag = self.tags[mac]
        with self.motion_lock:
            if not math.isfinite(seconds):
                raise ValueError('재생 시각은 유한한 수여야 합니다.')
            target = self.end_time if seconds >= self.duration else self.start_time + max(0., seconds)
            self._apply_motion(imu_filters or ImuFilters(), target)
            state = tag._snapshot(seconds, blink_mac=mac, **options)
            if imu_filters is not None:
                state['imu_filters'] = self.motion_plan.status()
            # 다른 창이 조합을 바꾸더라도 이미 만든 응답은 바뀌지 않는다.
            if 'imu' in state:
                state['imu'] = [r.copy() for r in state['imu']]
                if state['latest_imu']:
                    state['latest_imu'] = state['latest_imu'].copy()
            for group in ('anchor_imu', 'imu_by_anchor'):
                for series in state.get(group, {}).values():
                    series['samples'] = [r.copy() for r in series['samples']]
                    if series['latest']:
                        series['latest'] = series['latest'].copy()
        wall = state['server_time']
        latest = {}
        limit = options.get('point_limit') or self.point_limit
        for mac, item in self.tags.items():
            end = bisect_right(item.points, wall, key=itemgetter(0))
            if end:
                latest[mac] = item.points[end-1]
            if all_tags and item is not tag:
                events = item.positioning_events
                index = bisect_right(events, wall, key=itemgetter(0))
                cutoff = events[index-1][0] if index else -math.inf
                row = dict(pts=[p for p in item.points[max(0, end-limit):end] if p[0] >= cutoff])
                if options.get('include_comparison'):
                    n = bisect_right(item.comparison, wall, key=itemgetter(0))
                    row['comparison'] = [p for p in item.comparison[max(0, n-limit):n] if p[0] >= cutoff]
                state.setdefault('other_trails', {})[mac] = row
        state.update(tags=sorted(self.tags), tag_mac=tag_mac if tag_mac in self.tags else TAG_MAC, latest_tags=latest)
        return state

    def _snapshot(self, seconds, *, include_comparison: bool = False, include_performance: bool = False,
                 include_anchor_imu: bool = False, include_local_imu: bool = False, next_update: bool = False,
                 point_limit: int | None = None, imu_since: float | None = None, blink_mac: int | None = None,
                 include_observations: bool = False):
        """지정한 재생 시각의 궤적, 센서와 선택한 성능 집계를 반환한다.

        입력
            seconds (float) — 첫 보고로부터의 경과 시간 [s]
            include_comparison (bool) — 예측 미적용 좌표도 포함할지 여부
            include_performance (bool) — 직전 성능 집계도 포함할지 여부
            include_anchor_imu (bool) — 앵커별로 수신한 태그 가속도를 포함할지 여부
            include_local_imu (bool) — 앵커가 자체 센서에서 읽은 가속도를 포함할지 여부
            next_update (bool) — 다음으로 표시 데이터가 바뀌는 재생 시각도 반환할지 여부
            point_limit (int | None) — 좌표 종류별로 반환할 최근 표본 수
            blink_mac (int | None) — 선택 태그의 최신 TX/RX를 읽는다. 필터 재계산 중에는 생략한다.
            imu_since (float | None) — 이미 받은 가속도를 제외할 때의 시작 시각 [s]
        """
        #[1]: 재생 시각까지의 좌표 궤적과 최근 가속도 구간
        if not math.isfinite(seconds):
            raise ValueError('재생 시각은 유한한 수여야 합니다.')
        wall = min(self.end_time, self.start_time + max(0.0, seconds))
        if seconds >= self.duration:
            wall = self.end_time
        n_points  = bisect_right(self.points, wall, key=itemgetter(0))
        limit = self.point_limit if point_limit is None else point_limit

        #[2]: 선택한 Blink와 최신 CIR, 성능 집계를 같은 파일에서 읽는다.
        blink = None
        observations = []
        fix_end = bisect_right(self.filter_offsets, wall, key=itemgetter(0)) if blink_mac is not None else 0
        latest = {}
        performance = None
        offsets = []
        for anchor, records in self.cir.items():
            end = bisect_right(records, wall, key=itemgetter(0))
            if end:
                offsets.append((anchor, *records[end - 1]))
        counter_end = bisect_right(self.counter_offsets, wall, key=itemgetter(0)) if include_performance else 0
        if (offsets or counter_end or fix_end) and not self.sensor_path.is_symlink() and self.sensor_path.is_file():
            with self.sensor_path.open('rb') as stream:
                begin = max(0, fix_end - 1)
                cutoff = wall - GRAPH_WINDOW_S
                if include_observations:
                    if imu_since is not None:
                        cutoff = max(cutoff, imu_since)
                    begin = min(begin, bisect_left(self.filter_offsets, cutoff, key=itemgetter(0)))
                for stamp, offset in self.filter_offsets[begin:fix_end]:
                    stream.seek(offset)
                    entry = next(read_records(stream), None)
                    if entry and (entry[1].kind, entry[1].wall, entry[1].tag_mac) == ('fix', stamp, blink_mac):
                        row = fix_fields(entry[1], self.config)
                        timing = fix_timing(entry[1])
                        if offset == self.filter_offsets[fix_end - 1][1]:
                            blink = blink_measurement(self.config, stamp, row['seq'], timing, row['d1'])
                        if include_observations and stamp >= cutoff:
                            previous = None
                            if 'd1_no_prediction' in row:
                                previous = (row['d1_no_prediction'], *(fix_comparison_slaves(entry[1]) or ()))
                            observations.append(observation_row(
                                stamp, row['k'], row['delta'], row['d1'],
                                [row[f'dt_{k}'] for k in self.config.slaves], timing, comparison_ranges=previous))
                for anchor, stamp, offset in offsets:
                    stream.seek(offset)
                    if self.binary:
                        entry = next(read_records(stream), None)
                        if entry and (entry[1].kind, entry[1].anchor, entry[1].wall) == ('cir', anchor, stamp):
                            latest[anchor] = sensor_fields(entry[1])
                        continue
                    parsed = sensor_log_record(stream.readline())
                    if parsed is not None and parsed[:2] == ('cir', anchor) and parsed[2]['wall_s'] == stamp:
                        latest[anchor] = parsed[2]
                if counter_end:
                    performance = self._read_performance(stream, counter_end - 1)

        signal = {}
        for anchor, samples in self.signal.items():
            end = bisect_right(samples, wall, key=itemgetter(0))
            if end:
                stamp, seq, rsl, fsl = samples[end - 1]
                signal[anchor] = dict(wall_s=stamp, blink_seq=seq, rsl_dbm=rsl if -120 <= rsl < 0 else None,
                                      fsl_dbm=fsl if -120 <= fsl < 0 else None)

        state = {
            'file':        self.filename,
            'server_time': wall,
            'duration':    self.duration,
            'pts':         self.points[max(0, n_points - limit):n_points],
            'point_limit': limit,
            'twr':         twr_window(self.points, wall),
            'blink':       blink,
            'rows':        n_points,
            'bad':         bisect_right(self.bad_times, wall),
            'cir':         latest,
            'signal':      signal,
        }
        events = self.positioning_events
        index = bisect_right(events, wall, key=itemgetter(0))
        state['positioning'] = events[index-1][1] if index else dict(mode='2D', revision=0)
        if index:
            cutoff = events[index-1][0]
            state['pts'] = [row for row in state['pts'] if row[0] >= cutoff]
        if include_observations:
            state['observations'] = observations
        if include_anchor_imu:
            state['imu_by_anchor'] = {anchor: imu_window(samples, wall, imu_since) for anchor, samples in self.imu.items() if samples}
        else:
            anchor = self.config.master if self.config else next((name for name in self.imu if self.imu[name]), 'RX1')
            # 기존 로그는 같은 배치가 앵커별로 있어 종전처럼 마스터만 표시한다.
            samples = self.tag_imu or self.imu[anchor]
            primary = imu_window(samples, wall, imu_since)
            state.update(imu=primary['samples'], latest_imu=primary['latest'])
        if include_local_imu:
            state['zones'] = zone_state(*board_motion(self.anchor_imu, wall),
                                        zones=make_zones(getattr(self.config, 'detection_radii_m', DEFAULT_RADII_M)))
            state['board_speed'] = board_window(self.anchor_imu, wall, imu_since, GRAPH_WINDOW_S)
            state['anchor_imu'] = {anchor: imu_window(samples, wall, imu_since) for anchor, samples in self.anchor_imu.items() if samples}
        if include_comparison:
            end = bisect_right(self.comparison, wall, key=itemgetter(0))
            cutoff = events[index-1][0] if index else -math.inf
            state.update(comparison=[row for row in self.comparison[max(0, end - limit):end] if row[0] >= cutoff],
                         comparison_twr=twr_window(self.comparison, wall),
                         comparison_rows=end, comparison_bad=bisect_right(self.comparison_bad_times, wall))
        if include_performance:
            state['performance'] = performance
        view_end = bisect_right(self.views, wall, key=itemgetter(0))
        if view_end:
            state['view'] = self.views[view_end - 1][1]
        if next_update:
            events = [*(tag.points for tag in self.tags.values()), self.views, *self.cir.values(), *self.signal.values()]
            if include_comparison:
                events.extend(tag.comparison for tag in self.tags.values())
            times = [self.bad_times, self.comparison_bad_times] if include_comparison else [self.bad_times]
            imu_series = self.imu.values() if include_anchor_imu else (samples,)
            if include_local_imu:
                imu_series = (*imu_series, *self.anchor_imu.values())
            next_times = [rows[index][0] for rows in events
                          if (index := bisect_right(rows, wall, key=itemgetter(0))) < len(rows)]
            next_times.extend(rows[index] for rows in times if (index := bisect_right(rows, wall)) < len(rows))
            next_times.extend(rows[index]['wall_s'] for rows in imu_series
                              if (index := bisect_right(rows, wall, key=itemgetter('wall_s'))) < len(rows))
            state['next_frame'] = min(next_times) - self.start_time if next_times else None
            next_counter = self.counter_offsets[counter_end:counter_end + 1] if include_performance else []
            state['next_performance'] = next_counter[0][0] - self.start_time if next_counter else None
        return state


class LogLibrary:
    """기록 폴더 바로 아래의 좌표·센서·원시 파일을 실행별로 묶는다."""

    def __init__(self, directory, trail=400, selected_path=None):
        """기록 폴더와 재생할 때 유지할 좌표 개수를 설정한다.

        입력
            directory (Path | str)          — 스캔할 기록 폴더
            trail (int)                     — 지도에 표시할 최근 좌표 개수
            selected_path (Path | str | None) — 직접 지정한 CSV도 목록에 포함
        """
        self.directory = Path(directory).expanduser().resolve()
        self.trail = trail
        self.selected_name = None
        if selected_path is not None:
            path = Path(selected_path).expanduser()
            if path.parent == Path('.'):
                path = self.directory / path
            if path.parent.resolve() != self.directory:
                raise ValueError('선택한 파일이 기록 폴더 밖에 있습니다.')
            self.selected_name = path.name
        self._cache = OrderedDict()
        self._lock  = Lock()

    def _identify(self, name):
        """파일명에서 실행 ID와 파일 종류를 찾는다.

        입력
            name (str) — 디렉토리 경로가 없는 파일명
        """
        if Path(name).suffix.lower() == '.binlog':
            return name, '바이너리'
        for prefix, suffix, kind in (('fix_', '.csv', '좌표'), ('sensor_', '.jsonl', '센서'), ('uwb_', '.txt', '원시')):
            if name.startswith(prefix) and name.endswith(suffix):
                session = name[len(prefix):-len(suffix)]
                if session:
                    return f'fix_{session}.csv', kind
        if name == self.selected_name and name.endswith('.csv'):
            return name, '좌표'
        return None

    def _scan(self):
        """현재 폴더에서 확인한 일반 파일의 경로와 수정 시각·크기를 실행별로 수집한다."""
        sessions = {}
        if not self.directory.is_dir():
            return sessions
        for path in self.directory.iterdir():
            entry = self._identify(path.name)
            if entry is None or path.is_symlink() or not path.is_file():
                continue
            try:
                info = path.stat()
            except FileNotFoundError:
                continue
            key, kind = entry
            sessions.setdefault(key, {})[kind] = (path, info.st_mtime_ns, info.st_size)
        return sessions

    def id_for(self, path):
        """직접 고른 파일의 실행 ID를 반환한다.

        입력
            path (Path | str) — 선택한 로그 파일 경로
        """
        path = Path(path).expanduser()
        if path.parent == Path('.'):
            path = self.directory / path
        if path.parent.resolve() != self.directory or path.is_symlink() or not path.is_file():
            raise FileNotFoundError(f'기록 폴더에서 파일을 찾을 수 없습니다: {path}')
        entry = self._identify(path.name)
        if entry is None:
            raise ValueError(f'지원하지 않는 기록 파일입니다: {path.name}')
        return entry[0]

    def list_recordings(self):
        """실행 ID, 표시 이름, 파일 종류와 재생 가능 여부를 최근 수정 순으로 반환한다."""
        sessions = self._scan()
        newest = sorted(sessions, key=lambda key: (max(row[1] for row in sessions[key].values()), key), reverse=True)
        return [
            {'id': key, 'label': self._label(key),
             'files': [kind for kind in ('바이너리', '좌표', '센서', '원시') if kind in sessions[key]],
             'playable': any(kind in sessions[key] for kind in ('바이너리', '좌표', '센서'))}
            for key in newest
        ]

    @staticmethod
    def _label(key):
        """실행 ID(str)에 기록된 날짜와 시각을 드롭다운에 표시할 형식으로 바꾼다."""
        session = key[4:-4] if key.startswith('fix_') else key
        if key.startswith('uwb_') and key.endswith('.binlog'):
            session = Path(key).stem[4:]
        match = re.fullmatch(r'(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})(\d{2})(?:_(\d{6}))?(_\d+)?', session)
        if not match:
            return session
        year, month, day, hour, minute, second, micros, suffix = match.groups()
        fraction = f'.{micros}' if micros else ''
        return f'{year}-{month}-{day} {hour}:{minute}:{second}{fraction}{suffix or ""}'

    @staticmethod
    def _validate_key(key):
        """목록 항목을 가리키는 단일 파일명(str)인지 검사한다."""
        if not isinstance(key, str) or not key or Path(key).name != key or '/' in key or '\\' in key:
            raise ValueError('잘못된 기록 ID입니다.')

    def open_raw(self, key):
        """선택한 실행 ID(str)에 등록된 원시 로그를 바이너리 읽기용으로 연다."""
        self._validate_key(key)
        entry = self._scan().get(key, {}).get('원시')
        if entry is None:
            raise FileNotFoundError('선택한 실행에 원시 로그가 없습니다.')
        path = entry[0]
        stream = path.open('rb')
        try:
            if not os.path.samestat(path.lstat(), os.fstat(stream.fileno())):
                raise FileNotFoundError('원시 로그 파일이 변경됐습니다.')
        except OSError:
            stream.close()
            raise
        return stream

    def load(self, key, *, refresh=False):
        """선택한 실행의 재생 인덱스를 연다. 캐시에는 최근 실행 4개를 보관한다.

        입력
            key (str)      — 목록이 반환한 실행 ID
            refresh (bool) — 파일을 새로 선택했을 때 수정 시각과 크기 재확인
        """
        #[1]: 재생 중인 요청은 기존 인덱스 사용
        self._validate_key(key)
        with self._lock:
            cached = self._cache.get(key)
            if cached and not refresh:
                self._cache.move_to_end(key)
                return cached[1]

        #[2]: 현재 스캔으로 확인한 파일에서만 좌표·센서 인덱스 생성
        session = self._scan().get(key)
        if not session:
            raise FileNotFoundError('선택한 기록을 찾을 수 없습니다.')
        data = [session[kind] for kind in ('바이너리', '좌표', '센서') if kind in session]
        if not data:
            raise ValueError('원시 로그만 있는 실행은 좌표·센서 재생을 지원하지 않습니다.')
        stamp = tuple(data)
        if cached and cached[0] == stamp:
            return cached[1]
        playback = LogPlayback(data[0][0], trail=self.trail)
        with self._lock:
            self._cache[key] = (stamp, playback)
            self._cache.move_to_end(key)
            if len(self._cache) > 4:
                self._cache.popitem(last=False)
        return playback
