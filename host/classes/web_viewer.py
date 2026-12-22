"""실시간 측위와 로그 재생의 좌표·센서·성능 지표 웹 뷰어."""

import argparse
from bisect import bisect_left, bisect_right, insort_right
from collections import deque
from copy import deepcopy
from dataclasses import replace
import csv
import hmac
import ipaddress
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from itertools import islice
import json
import math
import os
from operator import itemgetter
import sys
from pathlib import Path
import threading
import time
from urllib.parse import parse_qs, urlsplit

from display.controller import LAYOUT, MatrixOutput
from .communication import communication_record
from .cpu_activity import mark_cpu
from .system_status import SystemStatus
from .zone import DEFAULT_RADII_M, make_zones, zone_state
from .safety_manager import SafetyManager
from ..common.config import positioning_options
from ..common.constants import ANCHOR_ROLES, CNT_M, POSITION_LIMIT_M as LIMIT_M, U, WRAP
from ..common.imu_motion import ImuMotion, TagMotion, board_motion, board_window, recent_zero
from ..common.serial import is_tag_role, tag_display_names
from ..common.sensors import CIR_WINDOW_KEYS, valid_cir_geometry, valid_cir_payload
from ..filters import FilterChain, filter_groups, load_filters
from ..stages.loading import load_stage
from ..filters.imu import ImuFilters, load_imu_filters
from ..filters.base import CIR_HISTORY, match_cir
from ..networks import Observation
from ..networks._nlos import FIRST, LENGTH
from ..networks.runtime import Networks


SENSOR_ANCHORS = tuple(sorted(ANCHOR_ROLES))
GRAPH_WINDOW_S = 10
TRAIL_MAX      = 2000
POSITION_HISTORY = 400


def blink_measurement(config, wall, seq, timing, d1):
    """한 측위 건의 장치별 원시 40비트 시각 [count]과 보정된 마스터 TWR [m]을 묶는다."""
    if timing is None:
        return None
    return dict(wall_s=wall, seq=seq, sync_id=timing.sync_id, master=config.master,
                tx=int(timing.tx) % WRAP,
                rx={k: int(t) % WRAP for k, t in zip((config.master, *config.slaves), timing.rx)},
                twr_m=d1 if math.isfinite(d1) else None)


def finite(value):
    return float(value) if value is not None and math.isfinite(value) else None


def observation_row(wall, k, delta, d1, dts, timing, comparison=None, comparison_ranges=None):
    """측위 한 건의 시각 [s], 보정값 [m], 보정·직전 Sync 거리 [m], 원시 RX−TX [count]."""
    ranges = [finite(d1)]
    if dts is not None and d1 is not None:
        ranges.extend(finite(d1 + dt * CNT_M + delta) for dt in dts)
    previous = None
    if comparison_ranges is not None:
        previous = [finite(d) for d in comparison_ranges]
    elif comparison is not None:
        previous = [finite(comparison[2])]
    # 각 장치 카운터는 독립적으로 순환한다. 차이는 부호 있는 40비트로 표시한다.
    raw = None if timing is None else [
        (int(rx) - int(timing.tx) + WRAP // 2) % WRAP - WRAP // 2 for rx in timing.rx]
    return wall, finite(k), finite(delta), ranges, previous, raw


def observation_window(rows, wall, since):
    """화면이 이미 받은 표본을 제외한 최근 10초의 관측을 시간순으로 반환한다."""
    start = wall - GRAPH_WINDOW_S
    if since is not None:
        start = max(start, since)
    recent = []
    for row in reversed(rows):
        if row[0] < start:
            break
        if row[0] <= wall:
            recent.append(row)
    return recent[::-1]


def append_imu_history(series, rows):
    """늦게 조합된 Blink도 표시 이력에서는 수신 시각 순으로 보관한다."""
    if series and rows[0]['wall_s'] < series[-1]['wall_s']:
        for row in rows:
            insort_right(series, row, key=itemgetter('wall_s'))
    else:
        series.extend(rows)
    cutoff = series[-1]['wall_s'] - GRAPH_WINDOW_S
    while series[0]['wall_s'] < cutoff:
        series.popleft()


def imu_window(samples, wall: float, since=None) -> dict:
    """기준 시각까지 10초 안의 가속도와 마지막 수신값을 반환한다. since [s]부터 증분 조회할 수 있다."""
    key = itemgetter('wall_s')
    end = bisect_right(samples, wall, key=key)
    cutoff = wall - GRAPH_WINDOW_S
    if since is not None and since <= wall:
        cutoff = max(cutoff, since)
    start = bisect_left(samples, cutoff, hi=end, key=key)
    if isinstance(samples, list):
        rows = samples[start:end]
    elif start > len(samples) - end:
        # 증분 조회는 deque의 뒤에서 시작해 이미 보낸 수천 개 표본을 건너뛰지 않는다.
        rows = list(islice(reversed(samples), len(samples) - end, len(samples) - start))
        rows.reverse()
    else:
        rows = list(islice(samples, start, end))
    return dict(samples=rows, latest=samples[end - 1] if end else None)


def filter_sensors(wall, previous, imu, anchors, *, blink_imu=None):
    """관측 시각까지 새로 들어온 원본 IMU를 복사한다."""
    def batch(samples):
        rows = imu_window(samples, wall, previous)['samples']
        return [{k: v for k, v in row.items() if k not in ('xyz_filtered_mg', 'speed_mps', 'auto_zero')}
                for row in rows if previous is None or row['wall_s'] > previous]

    # 후속 Blink에 실린 TX 시각 때문에 해당 IMU는 이전 측위 발행보다 일찍 도착할 수 있다.
    samples = batch(imu) if blink_imu is None else blink_imu
    return deepcopy(dict(imu=samples, anchor_imu={k: batch(v) for k, v in anchors.items()},
                         cir={}))


def twr_window(points, wall: float) -> list:
    """지도 궤적 개수와 별개로 현재 시각까지 10초간의 유효한 TWR 거리 [s, m]를 반환한다."""
    key = itemgetter(0)
    end = bisect_right(points, wall, key=key)
    start = bisect_left(points, wall - GRAPH_WINDOW_S, hi=end, key=key)
    rows = points[start:end] if isinstance(points, list) else islice(points, start, end)
    return [(row[0], row[3]) for row in rows if row[3] is not None]


def add_viewer_options(parser):
    """웹 서버 포트와 화면 옵션을 등록한다.

    parser (argparse.ArgumentParser) — 실시간 또는 로그 재생 실행기의 인수 파서
    """
    def port_number(value):
        """value (str)를 0~65535 범위의 포트 번호로 변환한다."""
        port = int(value)
        if not 0 <= port <= 65535:
            raise argparse.ArgumentTypeError('포트 번호는 0~65535입니다.')
        return port

    def map_span(value):
        """value (str)를 양수인 화면 한 변의 길이 [m]로 변환한다."""
        span = float(value)
        if not math.isfinite(span) or span <= 0:
            raise argparse.ArgumentTypeError('화면 폭은 유한한 양수여야 합니다.')
        return span

    def trail_length(value):
        """value (str)를 화면에 표시할 좌표 개수로 변환한다."""
        trail = int(value)
        if trail < 1:
            raise argparse.ArgumentTypeError('궤적 길이는 1 이상이어야 합니다.')
        return trail

    def true_position(value):
        """value (str)를 표시용 참값 (x, y) [m]로 변환한다."""
        try:
            x, y = map(float, value.split(','))
        except ValueError:
            raise argparse.ArgumentTypeError('참값은 x,y 형식입니다.') from None
        if not math.isfinite(x) or not math.isfinite(y):
            raise argparse.ArgumentTypeError('참값 좌표는 유한한 수여야 합니다.')
        return x, y

    parser.add_argument('--port', type=port_number, default=8000, help='웹 서버 포트 (기본 8000)')
    parser.add_argument('--span', type=map_span, help='화면 한 변의 길이 [m] (기본 자동)')
    parser.add_argument('--trail', type=trail_length, default=400, help='화면에 남길 최근 좌표 개수 (기본 400)')
    parser.add_argument('--true', dest='true_xy', metavar='X,Y', type=true_position, help='표시용 참값 좌표 [m]')


def sensor_record(row):
    """센서 행에서 화면에 사용할 (종류, 앵커, 표본)을 추출한다.

    row (dict) — Logger 또는 JSONL에서 얻은 센서 기록
    """
    if not isinstance(row, dict):
        return None
    kind, anchor = row.get('kind'), row.get('anchor')
    stamp, seq   = row.get('wall_s'), row.get('blink_seq')
    if (anchor not in SENSOR_ANCHORS or type(stamp) not in (int, float) or not -sys.float_info.max <= stamp <= sys.float_info.max
            or type(seq) is not int or not 0 <= seq < 256):
        return None

    record = {'wall_s': stamp, 'blink_seq': seq}
    if kind == 'cir':
        ts, payload = row.get('rx_ts40'), row.get('iq48_base64')
        samples = row.get('samples')
        window = {key: row[key] for key in CIR_WINDOW_KEYS if key in row}
        if (type(ts) is not int or not 0 <= ts < 1 << 40 or not valid_cir_geometry(samples, window)
                or not valid_cir_payload(samples, payload)):
            return None
        record.update(rx_ts40=ts, iq48_base64=payload, **window)
    elif kind == 'signal':
        for name in ('rsl_dbm', 'fsl_dbm'):
            power = row.get(name)
            record[name] = power if type(power) in (int, float) and -120 <= power < 0 else None
    elif kind in ('imu', 'anchor_imu'):
        axes = row.get('xyz_mg')
        if (not isinstance(axes, (list, tuple)) or len(axes) != 3
                or any(type(axis) is not int or not -32768 <= axis <= 32767 for axis in axes)):
            return None
        record['xyz_mg'] = list(axes)
        if kind == 'imu' and 'sample_seq' in row:
            record['anchor'] = anchor
        for field in ('sample_seq', 'sample_us', 'sample_hz', 'dropped'):
            if field in row:
                record[field] = row[field]
    else:
        return None
    return kind, anchor, record


def sensor_log_record(line):
    """line (bytes | str)에서 센서 JSONL 한 행을 해석한다. 손상된 행은 None을 반환한다."""
    try:
        row = json.loads(line)
    except (ValueError, UnicodeError):
        return None
    return sensor_record(row)


def normalize_view(view: dict | None) -> dict | None:
    """후속 처리 결과의 표시 문구와 유한한 보조 위치 [m]를 골라낸다."""
    if not isinstance(view, dict):
        return None
    info = {}
    if isinstance(status := view.get('status'), str) and status.strip():
        info['status'] = status.strip()[:180]
    marker = view.get('marker')
    if (isinstance(marker, (tuple, list)) and len(marker) in (2, 3) and
            all(type(value) in (int, float) and -LIMIT_M < value < LIMIT_M for value in marker)):
        info['marker'] = list(marker)
    return info or None


def performance_record(snapshot: dict | None) -> dict | None:
    """호스트 지연 [ms], 모듈 계측 [µs]과 통신 집계를 뷰어에 전달한다."""
    if not isinstance(snapshot, dict):
        return None

    #[1]: 단조 시각의 차이를 구한 뒤 밀리초로 변환
    elapsed_ms = {}
    checkpoints = snapshot.get('checkpoints_ns')
    if isinstance(checkpoints, dict) and type(start := checkpoints.get('program_start')) is int:
        elapsed_ms = {name: (stamp - start) / 1e6 for name, stamp in checkpoints.items()
                      if isinstance(name, str) and name != 'program_start' and type(stamp) is int
                      and 0 <= stamp - start <= sys.float_info.max}

    #[2]: 표에 사용할 단계별 건수와 처리 시간
    durations = {}
    stages = snapshot.get('durations')
    if isinstance(stages, dict):
        for name, values in stages.items():
            if not isinstance(name, str) or not isinstance(values, dict):
                continue
            count, mean, maximum = values.get('count'), values.get('mean_ns'), values.get('max_ns')
            if (type(count) is int and 0 < count <= sys.float_info.max and
                    all(type(value) in (int, float) and 0 <= value <= sys.float_info.max
                        for value in (mean, maximum))):
                row = dict(count=count, mean_ms=mean / 1e6, max_ms=maximum / 1e6)
                for key in ('min', 'last'):
                    value = values.get(f'{key}_ns')
                    if type(value) in (int, float) and 0 <= value <= sys.float_info.max:
                        row[f'{key}_ms'] = value / 1e6
                durations[name] = row
    communication = communication_record(snapshot.get('communication'))
    #[3]: 이전 로그에는 모듈 계측이 없다. 시간은 평균과 P99 순서다.
    modules = {}
    source = snapshot.get('modules')
    if isinstance(source, dict):
        for role in (*SENSOR_ANCHORS, *filter(is_tag_role, source)):
            row = source.get(role)
            if not isinstance(row, dict) or type(row.get('records')) is not int or not 0 < row['records'] <= sys.maxsize:
                continue
            values = {key: row[key] for key in ('records', 'drops', 'queue_fail', 'cir_captured', 'cir_request',
                                                'tx_failed', 'tx_late', 'tx_rejected')
                      if type(row.get(key)) is int and 0 <= row[key] <= sys.maxsize}
            for key in ('ready_us', 'queued_us', 'done_us', 'cir_us', 'wait_us'):
                pair = row.get(key)
                if isinstance(pair, list) and len(pair) == 2 and all(type(v) is int and 0 <= v < 0xffffffff for v in pair):
                    values[key] = pair
            modules[role] = values
    if not elapsed_ms and not durations and communication is None and not modules:
        return None
    record = dict(elapsed_ms=elapsed_ms, durations=durations)
    networks = snapshot.get('networks')
    if isinstance(networks, dict):
        record['networks'] = {name: row for name, row in networks.items()
                              if isinstance(name, str) and isinstance(row, dict)
                              and all(type(row.get(k)) is int for k in ('completed', 'failed', 'dropped', 'pending'))}
    if modules:
        record['modules'] = modules
    if communication is not None:
        record['communication'] = communication
    return record


class TagHistory:
    """태그별 위치와 센서 이력. 앵커 자체 IMU는 모든 태그가 공유한다."""

    def __init__(self, trail, performance=None, imu_filters=None):
        self._trail_limit = max(TRAIL_MAX, trail)
        self._points = deque()
        self._blink = None
        self.observations = deque()
        self._comparison = deque()
        self._imu = {anchor: deque() for anchor in SENSOR_ANCHORS}
        self._tag_imu = deque()
        self.motion = TagMotion(performance, imu_filters)
        self._cir     = {}
        self._recent_cir = {anchor: deque(maxlen=CIR_HISTORY) for anchor in SENSOR_ANCHORS}
        self._signal  = {}
        self._view    = None
        self._rows    = 0
        self._bad     = 0
        self._comparison_rows = 0
        self._comparison_bad  = 0
        self.clear_filtered()

    def append_cir(self, anchor, record, *, history=True):
        """표시용 최신값과 Blink 대조용 짧은 이력에서 같은 표본을 참조한다."""
        if anchor not in self._cir or record['wall_s'] >= self._cir[anchor]['wall_s']:
            self._cir[anchor] = record
        if history:
            self._recent_cir[anchor].append(record)

    def clear_filtered(self):
        self.solver_observations = deque()
        self._filtered = deque()
        self._filtered_rows = self._filtered_bad = 0

    def append_filtered(self, wall, result, rsl=None, *, solver=None):
        """실시간·재생에서 동일한 표시 범위와 제외 건수를 유지한다."""
        if solver is not None:
            self.append_point(self.solver_observations, (wall, *solver))
        if result is not None and abs(result[0]) < LIMIT_M and abs(result[1]) < LIMIT_M:
            self.append_point(self._filtered, (wall, *result[:3], rsl, *result[3:]))
            self._filtered_rows += 1
        else:
            self._filtered_bad += 1

    def append_point(self, points, row):
        """지도용 개수와 TWR용 시간 범위를 모두 벗어난 좌표만 버린다."""
        points.append(row)
        while len(points) > self._trail_limit and points[0][0] < row[0] - GRAPH_WINDOW_S:
            points.popleft()


class WebViewer:
    """각 브라우저에 실시간 표본 또는 요청한 재생 시각의 표본을 제공한다."""

    def __init__(self, config, *, port=8000, span=None, trail=400, true_xy=None, playback=None,
                 filename='', library=None, recording_id=None, live=None, controls=None, filter_modules=None, performance=None,
                 imu_modules=None, output_only=False, compute_only=False, network_pipe=None):
        """웹 화면 설정과 실시간 표본 버퍼를 준비한다.

        입력
            config (RunConfig)          — 앵커 좌표와 마스터 설정
            port (int)                  — HTTP 포트. 0이면 빈 포트를 배정한다.
            span (float | None)         — 화면 폭 [m]. None이면 자동 조절한다.
            trail (int)                 — 화면에 남길 좌표 개수
            true_xy (tuple | None)      — 표시용 참값 (x, y) [m]
            playback (LogPlayback | None) — 처음 열었을 때 재생할 기록
            filename (str)              — 화면에 표시할 좌표 로그 이름
            library (LogLibrary | None) — 브라우저에서 선택할 수 있는 로그 폴더
            recording_id (str | None)   — 기본으로 선택한 로그의 목록 ID
            live (bool | None)          — 실시간 수신기가 연결된 실행인지 여부
            controls (DeviceControl | None) — 실행 중 J20 장치 제어
            filter_modules (dict | None) — 장치 탐색 전에 준비한 로컬 모듈
            compute_only (bool) — 계산 자식에서 화면과 그래프 전용 이력을 생략한다.
        """
        #[1]: 화면에 표시할 좌표, 센서와 성능 집계
        self.port     = port
        self.filename = filename
        self.playback = playback
        self.library  = library
        self.recording_id = recording_id
        self.live = playback is None if live is None else live
        self.controls = controls if self.live else None
        self.performance = performance
        started = time.monotonic_ns()
        files = getattr(config, 'neural_networks', [])
        preview = [k for k in files if k in ('cnn_nlos.py', 'cae_nlos.py')]
        self.compute_only = compute_only
        self.output_only = output_only
        self.matrix = MatrixOutput() if self.live and not compute_only else None
        anchors = config.anchor_positions_m
        self.safety = SafetyManager(anchors) if self.live and ANCHOR_ROLES.issubset(anchors) else None
        self.zones = make_zones(getattr(config, 'detection_radii_m', DEFAULT_RADII_M))
        self.zone_revision = 0
        self.stale_macs = ()
        self.computed = {}
        if network_pipe is not None:
            from ..networks.process import RemoteNetworks
            self.networks = RemoteNetworks(files, performance, network_pipe)
        else:
            self.networks = Networks(files if self.live else preview, performance, catalog_only=output_only)
        if output_only:
            preview = []
        self.preview_models = {key[:-3]: self.networks.runners[key[:-3]] for key in preview}
        self._replay_lock = threading.Lock()
        self._preview_log = None
        if performance is not None and self.networks.runners:
            performance.observe('startup.networks', started, time.monotonic_ns())
        self.system_status = SystemStatus() if self.live and not compute_only else None
        self.config = config
        self.on_positioning = None
        self.positioning = dict(mode=getattr(config, 'positioning_mode', '2D'),
                                anchor_height_m=getattr(config, 'anchor_height_m', 2.),
                                tag_height_m=getattr(config, 'tag_height_m', 1.),
                                height_side=getattr(config, 'height_side', 'below'), revision=0)
        self._span    = span
        self._trail   = trail
        self._tags = {}
        self._anchor_imu = {anchor: deque() for anchor in SENSOR_ANCHORS}
        self.imu_modules = (load_imu_filters(getattr(config, 'imu_filters', ['low_pass.py']))
                            if imu_modules is None else imu_modules)
        self.imu_filters = ImuFilters(self.imu_modules)
        self.imu_revision = 0
        self.anchor_motion = {k: ImuMotion(performance, self.imu_filters) for k in SENSOR_ANCHORS}
        self.record_zero = None
        self._performance = None
        self.blink_lock = threading.Lock()
        self.blink_status = None
        self.set_blink_skip = None
        self._updates = threading.Condition()
        revision = time.monotonic_ns() // 1000
        self._graph_revision = self._performance_revision = revision
        self._history_id = revision
        self.filter_modules = (load_filters(getattr(config, 'filters', []))
                               if filter_modules is None else filter_modules)
        solver_keys, position_keys = filter_groups(list(self.filter_modules), self.filter_modules)
        self.solver = load_stage(getattr(config, 'stages', {}), 'solver') if solver_keys else None
        self.filters = None
        self.filter_revision = 0
        self._server  = None
        self._thread  = None

        if compute_only:
            return

        #[2]: 앵커 배치와 재생 모드에 맞는 HTML
        catalog = [dict(key=k, title=self.filter_modules[k][0], group=group)
                   for group, keys in (('solver', solver_keys), ('position', position_keys)) for k in keys]
        imu_catalog = [dict(key=k, title=m.FILTER_NAME, group='imu',
                            enabled=k in self.imu_filters.selection) for k, m in self.imu_modules.items()]
        settings = {'MATRIX_JSON': LAYOUT, 'IMU_CATALOG_JSON': imu_catalog, 'NETWORK_CATALOG_JSON': self.networks.catalog, 'FILTER_CATALOG_JSON': catalog, 'TICK_SECONDS_JSON': U, 'TICK_METERS_JSON': CNT_M,
                    'ZONES_JSON': [dict(level=z.level, name=z.name, stopped_m=z.stopped_m,
                                        maximum_m=z.maximum_m) for z in self.zones],
                    'TRUE_JSON': true_xy, 'SPAN_JSON': span, 'TRAIL_JSON': trail, 'GRAPH_WINDOW_JSON': GRAPH_WINDOW_S,
                    'POSITION_LIMIT_JSON': LIMIT_M, 'TRAIL_MAX_JSON': TRAIL_MAX,
                    'PERFORMANCE_ENABLED_JSON': getattr(config, 'host_performance_monitor', True),
                    'MODULE_MONITOR_JSON': getattr(config, 'uwb_performance_monitor', False)}
        html = Path(__file__).with_name('viewer.html').read_text(encoding='utf-8')
        controls = Path(__file__).with_name('viewer_controls.js').read_text(encoding='utf-8')
        metrics = Path(__file__).with_name('viewer_metrics.js').read_text(encoding='utf-8')
        for name, value in settings.items():
            html = html.replace(name, json.dumps(value, allow_nan=False).replace('<', '\\u003c'))
        self._html = html.replace('/* VIEWER_CONTROLS */', controls).replace('/* VIEWER_METRICS */', metrics)

    def _history(self, mac):
        if mac not in self._tags:
            self._tags[mac] = TagHistory(self._trail, self.performance, self.imu_filters)
        return self._tags[mac]

    def _cir_preview(self, state, history=None, *, compact=False):
        """화면용 사본에 동일한 태그·앵커·시각의 추론만 붙인다. 재생할 때만 동기 실행한다."""
        if self.output_only:
            for name, row in state['cir'].items():
                nlos = row.get('nlos', {})
                if 'wave' in nlos:
                    wave = [round(x, 5) for x in memoryview(nlos['wave']).cast('f')]
                    state['cir'][name] = dict(row, nlos=dict(nlos, wave=wave))
            return
        active = {key: runner for key, runner in self.preview_models.items() if runner.enabled}
        if not active:
            return
        mac = state['tag_mac']
        for name, row in state['cir'].items():
            if 'nlos' in row or 'rx_ts40' not in row or 'blink_seq' not in row:
                continue
            source = Observation.from_row(mac, name, row)
            first = row['fp_index_q6']//64-row['sample_start'] if 'fp_index_q6' in row else None
            if first is None or first < 0 or len(row['iq48_base64'])//8-first < LENGTH-FIRST:
                state['cir'][name] = dict(row, nlos={'message': '첫 경로 정보와 뒤 100표본 필요'})
                continue
            results = {key: runner.lookup(source) for key, runner in active.items()}
            if history is None:
                for key, runner in active.items():
                    if results[key] is None:
                        results[key] = runner.run(source, row)
            output = dict(offset=first-FIRST, length=LENGTH)
            if cnn := results.get('cnn_nlos'):
                output['probability'] = float(cnn.values['nlos'])
            if cae := results.get('cae_nlos'):
                output.update(mae=float(cae.values['mae']), threshold=float(cae.values['threshold']),
                              anomaly=bool(cae.values['anomaly']),
                              wave=cae.values['wave'].astype('f', copy=False).tobytes() if compact else
                              [round(float(x), 5) for x in cae.values['wave']])
            state['cir'][name] = dict(row, nlos=output)

    def set_networks(self, selection):
        """이미 로드된 모델만 활성화한다. 이전 요청의 늦은 결과는 폐기한다."""
        with self.blink_lock, self._updates:
            self.networks.select(selection)
            self._graph_revision += 1
            self._updates.notify_all()
            return dict(selection=selection)

    def set_imu_filters(self, selection):
        """등록된 조합을 일괄 전환한다. 이전 원본은 보존하고 속력과 필터 이력만 초기화한다."""
        if not isinstance(selection, list):
            raise ValueError('IMU 필터 목록이 필요합니다.')
        plan = ImuFilters(self.imu_modules, selection)
        with self.blink_lock, self._updates:
            if plan.selection != self.imu_filters.selection:
                anchors = {k: ImuMotion(self.performance, plan) for k in self.anchor_motion}
                tags = {k: TagMotion(self.performance, plan) for k in self._tags}
                self.imu_filters, self.anchor_motion = plan, anchors
                for mac, tag in self._tags.items():
                    tag.motion = tags[mac]
                # 응답 중인 이전 프레임을 건드리지 않고 원본 이력만 이어받는다.
                def raw(series):
                    return deque({k: v for k, v in row.items() if k not in
                                  ('speed_mps', 'xyz_filtered_mg', 'auto_zero')} for row in series)

                self._anchor_imu = {k: raw(v) for k, v in self._anchor_imu.items()}
                for tag in self._tags.values():
                    tag._tag_imu = raw(tag._tag_imu)
                    tag._imu = {k: raw(v) for k, v in tag._imu.items()}
                self.imu_revision += 1
                self._graph_revision += 1
                self._updates.notify_all()
            return dict(selection=plan.selection, revision=self.imu_revision)

    def set_positioning(self, body):
        """한 Blink의 전체 연산이 끝난 뒤 측위 설정과 필터 이력을 함께 교체한다."""
        if not self.live:
            raise RuntimeError('로그 재생 중에는 측위 설정을 바꿀 수 없습니다.')
        if not isinstance(body, dict) or set(body) != {'mode', 'anchor_height_m', 'tag_height_m', 'height_side'}:
            raise ValueError('측위 모드, 앵커·태그 높이와 방향을 확인하세요.')
        options = positioning_options(dict(body, positioning_mode=body['mode']))
        with self.blink_lock, self._updates:
            config = replace(self.config, **options)
            if config == self.config:
                return dict(positioning=self.positioning)
            filters = FilterChain(self.filters.selection, config, self.filter_modules, solver=self.solver,
                                  performance=self.performance) if self.filters else None
            if self.on_positioning:
                self.on_positioning(config)
            self.config, self.filters = config, filters
            self.positioning = dict(body, revision=self.positioning['revision'] + 1)
            for tag in self._tags.values():
                tag._points.clear()
                tag._comparison.clear()
                tag.observations.clear()
                tag._rows = tag._bad = tag._comparison_rows = tag._comparison_bad = 0
                tag._view = tag._blink = None
                tag.clear_filtered()
            self._history_id += 1
            self._graph_revision += 1
            self._updates.notify_all()
            return dict(positioning=self.positioning)

    def set_filters(self, selection):
        """새 설정을 한 번에 적용하고 이전 필터 궤적과 태그별 내부 상태만 초기화한다."""
        with self.blink_lock, self._updates:
            chain = FilterChain(selection, self.config, self.filter_modules, solver=self.solver, performance=self.performance)
            if (self.filters.selection if self.filters else []) == chain.selection:
                return dict(selection=chain.selection, revision=self.filter_revision)
            self.filters = chain if chain.selection else None
            self.filter_revision += 1
            for tag in self._tags.values():
                tag.clear_filtered()
            self._graph_revision += 1
            self._updates.notify_all()
            return dict(selection=chain.selection, revision=self.filter_revision)

    def publish_fix(self, wall, x, y, d1, rsls, *, tag_mac=2, seq=None, dts=None, delta=0.,
                    comparison: tuple[float, ...] | None = None, comparison_ranges=None, timing=None, tag_k=None,
                    view: dict | None = None, blink_imu=None, report=None, z_m=None):
        """새 좌표를 실시간 궤적에 추가한다.

        입력
            wall (float) — 호스트 기록 시각 [s]
            x, y (float) — 태그 좌표 [m]
            d1 (float)   — 마스터 기준거리 [m]
            rsls (list)  — 앵커별 신호 세기 [dBm]
            comparison (tuple | None) — 예측 미적용 x, y, 마스터 거리 [m]
            view (dict | None) — 후속 처리 표시 상태
            blink_imu (list | None) — 동일 Blink의 태그 원본 가속도 묶음
            seq (int | None) — Blink 번호
            dts (list | None), delta (float) — 슬레이브별 시각차 [count], 거리 보정값 [m]
        """
        # 측위 발행 스레드에서만 실행한다. 모듈 호출 중 J20 수신 잠금은 잡지 않는다.
        chain = self.filters
        k = getattr(self.config, 'tag_k_m', None) if tag_k is None else tag_k
        if not self.output_only and chain and math.isfinite(wall):
            if self.performance is not None:
                started = time.monotonic_ns()
            sensors = inference = None
            if chain.needs_sensors or chain.needs_cir:
                with self._updates:
                    tag = self._history(tag_mac)
                    sensors = {}
                    if chain.needs_sensors:
                        sensors = filter_sensors(wall, chain.previous.get(tag_mac), tag._tag_imu, self._anchor_imu,
                                                 blink_imu=blink_imu)
                    if chain.needs_cir:
                        sensors['blink_cir'] = {
                            k: match_cir(reversed(tag._recent_cir[k]), wall, seq, rsl,
                                         timing.rx[i] if timing else None)
                            for i, (k, rsl) in enumerate(zip(chain.anchors, rsls))}
                        if chain.needs_sensors:
                            sensors['cir'] = {k: v for k, v in sensors['blink_cir'].items() if v}
                if chain.needs_inference:
                    inference = self.networks.match(tag_mac, sensors['blink_cir'])
            if self.performance is not None:
                matched = time.monotonic_ns()
                self.performance.observe('synchronization.sensors', started, matched)
            result = chain.run(tag_mac, wall, seq, x, y, d1, dts, delta, rsls, sensors,
                               timing=timing, tag_k=tag_k, comparison=comparison, inference=inference, z_m=z_m)
            if self.performance is not None:
                self.performance.observe('positioning.chain', matched, time.monotonic_ns())
        with self._updates:
            tag = self._history(tag_mac)
            if not math.isfinite(wall):
                tag._bad += 1
                return
            # 계산 쪽에는 자동 영점에 쓰는 위치와 센서 원본만 남긴다.
            if not self.compute_only:
                self._graph_revision += 1
                self._updates.notify_all()
                tag._view = view
                tag._blink = (wall, seq, timing, d1) if timing is not None else None
                row = observation_row(wall, k, delta, d1, dts, timing, comparison, comparison_ranges)
                tag.append_point(tag.observations, row)
            rsl = min(rsls, default=0)
            rsl = rsl if math.isfinite(rsl) else None
            if abs(x) < LIMIT_M and abs(y) < LIMIT_M:
                point = (wall, x, y, d1 if math.isfinite(d1) else None, rsl)
                tag.append_point(tag._points, point if z_m is None else (*point, z_m))
                tag._rows += 1
            else:
                tag._bad += 1
            if comparison is not None and not self.compute_only:
                x, y, d1, *height = comparison
                if abs(x) < LIMIT_M and abs(y) < LIMIT_M:
                    tag.append_point(tag._comparison, (wall, x, y, d1 if math.isfinite(d1) else None, rsl, *height))
                    tag._comparison_rows += 1
                else:
                    tag._comparison_bad += 1
            if self.output_only:
                if report:
                    tag.append_filtered(wall, report['result'], rsl, solver=report.get('solver'))
                return report
            if chain and chain is self.filters:
                solver = None
                if chain.solver_keys:
                    solver = (finite(k), finite(delta), chain.solver_ranges.get(tag_mac))
                if not self.compute_only:
                    tag.append_filtered(wall, result, rsl, solver=solver)
                report = dict(selection=chain.selection, revision=self.filter_revision, result=result)
                if tag_mac in chain.rejections:
                    report['rejected'] = chain.rejections[tag_mac]
                if solver is not None:
                    report['solver'] = solver
                return report

    def zero_imu(self, body):
        """선택 태그 또는 보드 전체에 직전 정지 구간의 영점을 적용한다."""
        if not isinstance(body, dict) or set(body) != {'target'}:
            raise ValueError('영점 대상을 지정하세요.')
        target = body['target']
        with self.blink_lock, self._updates:
            if target == 'board':
                streams = {k: (self.anchor_motion[k], v) for k, v in self._anchor_imu.items()}
            elif type(target) is int and target in self._tags:
                tag = self._tags[target]
                streams = {'tag': (tag.motion, tag._tag_imu)}
            else:
                raise ValueError('선택한 태그의 IMU 수신을 기다려 주세요.')
            now = time.time()
            zeros = {k: recent_zero(rows, now) for k, (_, rows) in streams.items()}
            missing = [k for k, xyz in zeros.items() if xyz is None]
            if missing:
                raise RuntimeError(', '.join(missing) + ' · 수신을 확인하고 1초간 정지한 뒤 다시 시도하세요.')
            event = {}
            for k, (motion, rows) in streams.items():
                motion.set_zero(zeros[k])
                event[k] = [rows[-1]['wall_s'], zeros[k]]
        # 센서 기록기의 잠금과 뷰어 잠금을 동시에 잡지 않는다.
        if self.record_zero is not None:
            self.record_zero(now, {'imu_zero': event}, tag_mac=2 if target == 'board' else target)
        return {'target': target, 'wall_s': now}

    def publish_anchor_batch(self, anchor: str, samples: list[dict]):
        """검증된 UW1 앵커 IMU 표본을 한 번에 추가하고 한 번만 갱신을 알린다."""
        if not samples or anchor not in self._anchor_imu:
            return
        with self._updates:
            series = self._anchor_imu[anchor]
            if not self.output_only:
                samples = [row.copy() for row in samples]
                for row in samples:
                    self.anchor_motion[anchor].update(row)
            series.extend(samples)
            cutoff = samples[-1]['wall_s'] - GRAPH_WINDOW_S
            while series and series[0]['wall_s'] < cutoff:
                series.popleft()
            if self.compute_only:
                return samples
            self._graph_revision += 1
            self._updates.notify_all()
            return samples

    def publish_tag_batch(self, mac: int, anchor: str, samples: list[dict]):
        """최초 수신한 태그 IMU를 태그와 수신 앵커 이력에 함께 추가한다."""
        if not samples or anchor not in SENSOR_ANCHORS:
            return
        with self._updates:
            tag = self._history(mac)
            if not self.output_only:
                samples = [row.copy() for row in samples]
                for row in samples:
                    tag.motion.update_tag(row, tag._points, self._anchor_imu)
            append_imu_history(tag._tag_imu, samples)
            if self.compute_only:
                return samples
            append_imu_history(tag._imu[anchor], samples)
            self._graph_revision += 1
            self._updates.notify_all()
            return samples

    def publish_binary_cir(self, mac: int, anchor: str, record: dict, *, infer=True):
        """UW1에서 검증한 CIR은 호스트가 만든 Base64를 다시 풀지 않고 표시한다."""
        if anchor not in SENSOR_ANCHORS:
            return
        if not infer:
            record = dict(record, nlos={'message': '자동 스킵'})
        elif not self.output_only:
            self.networks.submit(mac, anchor, record)
        with self._updates:
            tag = self._history(mac)
            if self.compute_only:
                tag._recent_cir[anchor].append(record)
                return
            tag.append_cir(anchor, record, history=not self.output_only)
            self._graph_revision += 1
            self._updates.notify_all()

    def publish_sensor(self, row, *, prepared=None):
        """row (dict)의 CIR 또는 IMU 기록을 실시간 화면에 반영한다."""
        parsed = prepared or sensor_record(row)
        if parsed is None:
            return
        kind, anchor, record = parsed
        if kind == 'cir':
            self.publish_binary_cir(row.get('tag_mac', 2), anchor, record)
            return
        if self.compute_only and kind == 'signal':
            return parsed
        with self._updates:
            if kind != 'anchor_imu':
                tag = self._history(row.get('tag_mac', 2))
            if kind == 'signal':
                if anchor not in tag._signal or record['wall_s'] >= tag._signal[anchor]['wall_s']:
                    tag._signal[anchor] = record
            else:
                if kind == 'anchor_imu':
                    if prepared is None:
                        self.anchor_motion[anchor].update(record)
                    series = (self._anchor_imu[anchor],)
                elif 'sample_seq' in record or anchor == self.config.master:
                    if prepared is None:
                        tag.motion.update_tag(record, tag._points, self._anchor_imu)
                    series = (tag._tag_imu,) if self.compute_only else (tag._imu[anchor], tag._tag_imu)
                else:
                    series = (tag._imu[anchor],)
                for samples in series:
                    append_imu_history(samples, (record,))
            self._graph_revision += 1
            self._updates.notify_all()
            return parsed

    def _zone_state(self, now):
        """탐지 판정과 지도에 동일한 속력 및 반경 [m]을 사용한다."""
        return dict(zone_state(*board_motion(self._anchor_imu, now), self.zones), revision=self.zone_revision)

    def set_zones(self, body):
        """실시간 탐지 기준 반경 [m] 세 개를 함께 바꾸고 유효한 태그들을 재판정한다."""
        if self.matrix is None or not isinstance(body, dict) or body.keys() != {'radii_m'}:
            raise ValueError('실시간 탐지 반경 세 개를 지정하세요.')
        zones = make_zones(body['radii_m'])
        with self._updates:
            if self.zones != zones:
                self.zones = zones
                self.zone_revision += 1
                self._graph_revision += 1
                self._updates.notify_all()
            now = time.time()
            state = self._zone_state(now)
            self._refresh_detection(now, state)
            return dict(zones=state, led_matrix=self._matrix_state())

    def publish_detection(self, observation):
        """출력 프로세스에서만 자동 표시를 통합해 웹과 패널을 함께 갱신한다."""
        with self._updates:
            self.safety.observe(observation)
            self._refresh_detection(time.time())

    def _refresh_detection(self, now, state=None):
        """_updates 잠금 안에서 마지막 유효 좌표와 속력 만료를 함께 반영한다."""
        if self.safety is None or not self.safety.positions:
            return
        sectors, stale = self.safety.evaluate(now, (state or self._zone_state(now))['axes_m'])
        self.publish_matrix(sectors, stale)

    def _check_detection_timeout(self):
        """Blink와 웹 요청이 모두 끊겨도 기존 서버 루프에서 미확인 상태를 갱신한다."""
        with self._updates:
            self._refresh_detection(time.time())

    def publish_matrix(self, sectors, stale=()):
        """실시간 출력 측에서만 패널에 쓰고 색상·태그 상태의 변경을 알린다."""
        with self._updates:
            if self.matrix is None or (not self.matrix.update(sectors) and stale == self.stale_macs):
                return
            self.stale_macs = stale
            self._graph_revision += 1
            self._updates.notify_all()

    def _matrix_state(self):
        return dict(self.matrix.state, stale_macs=self.stale_macs)

    def set_matrix(self, body):
        """같은 출력 장치를 공유하는 모든 실시간 뷰어에 조작 결과를 전달한다."""
        if self.matrix is None:
            raise RuntimeError('실시간 화면에서만 LED 매트릭스를 제어할 수 있습니다.')
        with self._updates:
            previous = self.matrix.state
            if self.matrix.control(body) is not previous:
                self._graph_revision += 1
                self._updates.notify_all()
            return dict(led_matrix=self._matrix_state())

    def publish_performance(self, snapshot: dict) -> None:
        """웹과 BINLOG가 같은 시점의 모델 처리 건수를 받도록 집계에 추가한다."""
        if self.performance is not None and self.networks.runners:
            snapshot['networks'] = self.networks.status()
        with self._updates:
            if self._performance == snapshot:
                return
            self._performance = snapshot
            self._performance_revision += 1
            self._updates.notify_all()

    def selected_recording(self, query, *, refresh=False):
        """브라우저의 query (dict)에서 선택한 기록을 찾는다. refresh (bool)는 파일 변경을 확인한다."""
        if 'log' in query:
            if len(query['log']) != 1 or 'live' in query:
                raise ValueError('로그 하나를 선택하세요.')
            if self.live or self.library is None:
                raise FileNotFoundError
            return self.library.load(query['log'][0], refresh=refresh)
        if 'live' in query:
            if query['live'] != ['1'] or not self.live:
                raise FileNotFoundError
            return None
        return self.playback

    def page(self, query):
        """query (dict)로 선택한 실행의 재생 길이를 화면에 넣는다. 실시간 화면은 현재 시각을 따른다."""
        playback = self.selected_recording(query, refresh=True)
        duration = playback.duration if playback is not None else (None if self.live else 0)
        config = getattr(playback, 'config', None) or self.config
        names = tag_display_names(getattr(config, 'device_group', ''))
        return (self._html.replace('ANCHORS_JSON', json.dumps(config.anchor_positions_m, allow_nan=False))
                .replace('MASTER_JSON', json.dumps(config.master))
                .replace('SLAVES_JSON', json.dumps(getattr(config, 'slaves', ())))
                .replace('PLAYBACK_DURATION_JSON', json.dumps(duration, allow_nan=False))
                .replace('TAG_NAMES_JSON', json.dumps(names).replace('<', '\\u003c')).encode('utf-8'))

    def snapshot(self, seconds=0, *, query=None):
        """query (dict)의 기록에서 seconds (float)초의 상태를 반환한다. 실시간 화면은 최신 표본을 쓴다."""
        query = query or {}
        playback = self.selected_recording(query)
        options = {name: True for name, param in (('include_comparison', 'compare'),
                                                  ('include_observations', 'observations'),
                                                  ('include_performance', 'performance'))
                   if query.get(param) == ['1']}
        if 'points' in query:
            requested = int(query['points'][0])
            if not 1 <= requested <= TRAIL_MAX:
                raise ValueError('지도 좌표 개수는 1~2000이어야 합니다.')
            options['point_limit'] = max(POSITION_HISTORY, requested)
        if 'imu_since' in query:
            since = float(query['imu_since'][0])
            if not math.isfinite(since):
                raise ValueError('IMU 시작 시각은 유한한 수여야 합니다.')
            options['imu_since'] = since
        if query.get('imu') == ['anchors']:
            options['include_anchor_imu'] = True
        elif query.get('imu') == ['local']:
            options['include_local_imu'] = True
        if playback is None:
            return self.live_snapshot(query, options)
        if query.get('next_update') == ['1']:
            options['next_update'] = True
        if 'tag' in query:
            options['tag_mac'] = int(query['tag'][0])
        if query.get('all') == ['1']:
            options['all_tags'] = True
        if 'imu_filters' in query:
            requested = json.loads(query['imu_filters'][0])
            if not isinstance(requested, list):
                raise ValueError('IMU 필터 목록이 필요합니다.')
            options['imu_filters'] = ImuFilters(self.imu_modules, requested)
        elif 'include_local_imu' in options:
            options['imu_filters'] = ImuFilters(self.imu_modules)
        state = playback.snapshot(seconds, **options)
        if query.get('inference') == ['1'] and self.preview_models:
            with self._replay_lock:
                if self._preview_log is not playback:
                    self._preview_log = playback
                    for runner in self.preview_models.values():
                        runner.results.clear()
                        runner.cached_bytes = 0
                self._cir_preview(state)
        if 'filters' in query:
            playback.apply_filters(state, json.loads(query['filters'][0]), self.config, self.filter_modules,
                                   solver=self.solver, since=options.get('imu_since'))
        if 'include_performance' in options:
            state['performance'] = performance_record(state.get('performance'))
        return dict(state, span=self._span, trail=self._trail)

    def live_snapshot(self, query: dict, options: dict) -> dict | None:
        """after(그래프 번호)와 performance_after(성능 번호) 이후 바뀐 데이터만 반환한다."""
        incremental = self.live and 'after' in query
        after = int(query['after'][0]) if incremental else -1
        metrics_after = int(query.get('performance_after', ['-1'])[0]) if incremental else -1
        include_metrics = 'include_performance' in options
        limit = options.get('point_limit', max(POSITION_HISTORY, self._trail))
        state = {}
        with self._updates:
            if incremental and not self._updates.wait_for(
                lambda: after != self._graph_revision or
                        (include_metrics and metrics_after != self._performance_revision),
                timeout=1,
            ) and self.blink_status is None:
                return None
            if self.blink_status is not None:
                state.update(self.blink_status())
            if after != self._graph_revision:
                now = time.time() if self.live else 0
                state['positioning'] = self.positioning
                state['zones'] = self._zone_state(now)
                if self.matrix is not None:
                    state['led_matrix'] = self._matrix_state()
                mac = int(query.get('tag', [2])[0])
                tag = self._tags.get(mac)
                if tag is None:
                    tag = TagHistory(self._trail)
                # 같은 시각의 좌표와 예측별 제외 건을 구분하도록 유효한 좌표 수를 각각 추적한다.
                compare = 'include_comparison' in options
                others = sorted(k for k in self._tags if k != mac) if query.get('all') == ['1'] else []
                scope = f'{self._history_id}:{self.imu_revision}:{self.filter_revision}:{mac}:{limit}:{int(compare)}:' + ','.join(map(str, others))
                history = query.get('history', [''])[0]
                tracks = [tag] + [self._tags[k] for k in others]
                counts = [n for h in tracks for n in (h._rows, h._comparison_rows, h._filtered_rows)]
                delta = [None] * len(counts)
                if self.live:
                    state['history'] = scope + '/' + ','.join(map(str, counts))
                    if history:
                        key, _, suffix = history.partition('/')
                        previous = suffix.split(',')
                        if (key == scope and len(previous) == len(counts)
                                and all(v.isdecimal() and len(v) <= 18 for v in previous)):
                            diff = [n - int(old) for n, old in zip(counts, previous)]
                            if all(0 <= diff[3*i] <= len(h._points) and
                                   (not compare or 0 <= diff[3*i+1] <= len(h._comparison)) and
                                   0 <= diff[3*i+2] <= len(h._filtered)
                                   for i, h in enumerate(tracks)):
                                delta = diff
                        state['points_delta'] = delta[0] is not None
                added, extra, filtered = delta[:3]

                # 다른 태그는 지도 좌표만 보낸다. 상세 센서와 TWR은 선택한 태그에 한정한다.
                if others:
                    def trail(rows, count):
                        n = limit if count is None else min(count, limit)
                        return list(islice(reversed(rows), n))[::-1]

                    state['other_trails'] = {}
                    for i, k in enumerate(others, 1):
                        h = tracks[i]
                        row = dict(pts=trail(h._points, delta[3*i]))
                        if compare:
                            row['comparison'] = trail(h._comparison, delta[3*i+1])
                        if self.filters:
                            row['filtered'] = trail(h._filtered, delta[3*i+2])
                        state['other_trails'][k] = row

                def series(rows, count):
                    if count is None:
                        return list(islice(rows, max(0, len(rows) - limit), None)), twr_window(rows, now)
                    recent = list(islice(reversed(rows), count))
                    recent.reverse()
                    return recent[-limit:], twr_window(recent, now)

                points, twr = series(tag._points, added)
                since = None if history and added is None else options.get('imu_since')
                if options.get('include_observations'):
                    state['observations'] = observation_window(tag.observations, now, since)
                    if self.filters and self.filters.solver_keys:
                        state['solver_observations'] = observation_window(tag.solver_observations, now, since)
                state.update(pts=points, twr=twr, file=self.filename, rows=tag._rows, bad=tag._bad,
                             blink=blink_measurement(self.config, *tag._blink) if tag._blink else None,
                             cir=tag._cir.copy(), signal=tag._signal.copy(), server_time=now,
                             span=self._span, trail=self._trail, point_limit=limit)
                if 'include_anchor_imu' in options:
                    state['imu_by_anchor'] = {anchor: imu_window(samples, now, since) for anchor, samples in tag._imu.items()
                                              if samples}
                else:
                    imu = imu_window(tag._tag_imu, now, since)
                    state.update(imu=imu['samples'], latest_imu=imu['latest'])
                if 'include_local_imu' in options:
                    state['board_speed'] = board_window(self._anchor_imu, now, since, GRAPH_WINDOW_S)
                    state['anchor_imu'] = {anchor: imu_window(samples, now, since) for anchor, samples in self._anchor_imu.items()
                                           if samples}
                if tag._view is not None:
                    state['view'] = tag._view
                if self.filters:
                    state['filtered'], state['filtered_twr'] = series(tag._filtered, filtered)
                    state.update(filtered_rows=tag._filtered_rows, filtered_bad=tag._filtered_bad,
                                 filters=self.computed.get("filters", {}).get(mac) or self.filters.status(mac))
                state['imu_filters'] = self.computed.get('imu') or self.imu_filters.status()
                if self.output_only:
                    active = self.computed.get('active', {})
                    state.update(active_networks=list(active), network_mean_us=active)
                if self.networks.runners:
                    active = {k: runner.mean_us() for k, runner in self.networks.runners.items() if runner.enabled}
                    state['active_networks'] = list(active)
                    state['network_mean_us'] = active
                if self.filter_revision:
                    state['filter_revision'] = self.filter_revision
                if compare:
                    comparison, distances = series(tag._comparison, extra)
                    state.update(comparison=comparison, comparison_twr=distances,
                                 comparison_rows=tag._comparison_rows,
                                 comparison_bad=tag._comparison_bad)
                state.update(tag_mac=mac, tags=sorted(self._tags),
                             latest_tags={k: history._points[-1] for k, history in self._tags.items() if history._points})
                if query.get('inference') == ['1']:
                    self._cir_preview(state, tag)
                elif self.output_only and state.get('cir'):
                    state['cir'] = {k: {field: value for field, value in row.items() if field != 'nlos'}
                                    for k, row in state['cir'].items()}
                if incremental:
                    state['graph_revision'] = self._graph_revision
            if include_metrics and metrics_after != self._performance_revision:
                state['performance'] = self._performance
                if incremental:
                    state['performance_revision'] = self._performance_revision
        if 'performance' in state:
            state['performance'] = performance_record(state['performance'])
        return state

    def start(self):
        """HTTP 서버를 열고 백그라운드에서 요청을 받는다."""
        if self._server is not None:
            return
        server = ThreadingHTTPServer(('0.0.0.0', self.port), _ViewerHandler)
        server.viewer = self
        if self.matrix is not None:
            server.service_actions = self._check_detection_timeout
        thread = threading.Thread(target=server.serve_forever, args=(.1,), name='UWB-WebViewer', daemon=True)
        try:
            thread.start()
        except BaseException:
            server.server_close()
            raise
        self.port    = server.server_port
        self._server = server
        self._thread = thread

    def wait(self):
        """로그 재생 실행기에서 서버가 종료되거나 Ctrl+C가 입력될 때까지 기다린다."""
        thread = self._thread
        if thread is not None:
            while thread.is_alive():
                thread.join(0.5)

    def close(self):
        """HTTP 요청 접수를 종료하고 포트와 서버 스레드를 정리한다."""
        self.networks.close()
        if self._server is not None:
            self._server.shutdown()
            self._server.server_close()
            self._thread.join()
            self._server = self._thread = None


class _ViewerHandler(BaseHTTPRequestHandler):
    """실시간 화면, 재생 데이터와 원시 로그 요청을 처리한다."""
    def log_message(self, format, *args):
        """화면을 주기적으로 갱신하는 HTTP 요청 로그를 생략한다.

        format (str), args (tuple) — 기본 HTTP 로그 포맷과 값
        """

    def send_raw(self, key):
        """key (str)에 해당하는 원시 수신 로그를 요청 시점의 크기만큼 텍스트로 보낸다."""
        viewer = self.server.viewer
        if viewer.live or viewer.library is None:
            raise FileNotFoundError
        with viewer.library.open_raw(key) as stream:
            remaining = os.fstat(stream.fileno()).st_size
            self.send_response(200)
            self.send_header('Content-Type', 'text/plain; charset=utf-8')
            self.send_header('Content-Length', str(remaining))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            try:
                while remaining:
                    chunk = stream.read(min(remaining, 65536))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    remaining -= len(chunk)
            except ConnectionError:
                pass

    def control_code_required(self) -> bool:
        """SSH 포트 포워딩을 포함한 로컬 접속은 장치 제어 코드를 생략한다."""
        host = urlsplit('//' + self.headers.get('Host', '')).hostname
        return host not in ('localhost', '127.0.0.1', '::1') or not ipaddress.ip_address(self.client_address[0]).is_loopback

    def send_control_result(self, result: dict, status: int = 200) -> None:
        body = json.dumps(result, ensure_ascii=False, allow_nan=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            self.wfile.write(body)
        except ConnectionError:
            pass

    def do_POST(self):
        """같은 출처와 제어 코드를 검증한 뒤 호스트 필터와 장치 명령을 분리한다."""
        mark_cpu()
        viewer = self.server.viewer
        controls = viewer.controls
        if self.path not in ('/controls', '/filters', '/imu-filters', '/networks', '/imu-zero', '/led-matrix', '/blink-skip', '/zones', '/positioning') or controls is None:
            self.send_error(404)
            return
        try:
            # Windows에서 요청 본문이 남은 채 연결을 닫으면 거절 응답이 유실될 수 있다.
            # 크기를 제한해 수신하고, 출처·제어 코드를 확인한 뒤에만 JSON을 해석한다.
            length = int(self.headers.get('Content-Length', '0'))
            limit = 16384 if self.path in ('/filters', '/imu-filters', '/networks') else 512
            if not 0 < length <= limit:
                raise ValueError('장치 설정 요청 형식이 잘못됐습니다.')
            self.connection.settimeout(3)
            payload = self.rfile.read(length)
            host = self.headers.get('Host', '')
            origin = self.headers.get('Origin')
            if origin not in (f'http://{host}', f'https://{host}'):
                self.send_control_result({'error': '뷰어를 연 주소에서 장치를 제어하세요.'}, 403)
                return
            code = self.headers.get('X-UWB-Control', '').encode('utf-8')
            if self.control_code_required() and not hmac.compare_digest(code, controls.access_code.encode('ascii')):
                self.send_control_result({'error': '실행 터미널의 장치 제어 코드를 입력하세요.'}, 403)
                return
            if len(payload) != length or self.headers.get_content_type() != 'application/json':
                raise ValueError('장치 설정 요청 형식이 잘못됐습니다.')
            body = json.loads(payload)
            if self.path == '/blink-skip':
                if viewer.set_blink_skip is None:
                    raise RuntimeError('실시간 수신이 시작되면 설정할 수 있습니다.')
                result = viewer.set_blink_skip(body)
            elif self.path == '/positioning':
                result = viewer.set_positioning(body)
            elif self.path == '/zones':
                result = viewer.set_zones(body)
            elif self.path == '/led-matrix':
                result = viewer.set_matrix(body)
            elif self.path == '/imu-zero':
                result = viewer.zero_imu(body)
            elif self.path == '/imu-filters':
                result = viewer.set_imu_filters(body)
            elif self.path == '/networks':
                result = viewer.set_networks(body)
            elif self.path == '/filters':
                result = viewer.set_filters(body)
            else:
                result = controls.set(body)
        except ValueError as error:
            self.send_control_result({'error': str(error)}, 400)
        except RuntimeError as error:
            self.send_control_result({'error': str(error)}, 409)
        except TimeoutError as error:
            self.send_control_result({'error': str(error)}, 504)
        except OSError as error:
            self.send_control_result({'error': str(error)}, 503)
        else:
            self.send_control_result(result)

    def do_GET(self):
        """화면 또는 브라우저가 요청한 시각의 표시 데이터를 반환한다."""
        mark_cpu()
        viewer = self.server.viewer
        url = urlsplit(self.path)
        query = parse_qs(url.query, keep_blank_values=True)
        try:
            if url.path == '/raw':
                ids = query.get('log', [])
                if len(ids) != 1:
                    raise ValueError
                self.send_raw(ids[0])
                return
            if url.path == '/':
                body, content_type = viewer.page(query), 'text/html; charset=utf-8'
            else:
                if url.path == '/logs':
                    if viewer.live:
                        raise FileNotFoundError
                    records = viewer.library.list_recordings() if viewer.library is not None else []
                    result = dict(recordings=records, current=viewer.recording_id, live=viewer.live)
                elif url.path == '/data':
                    seconds = float(query.get('t', ['0'])[0])
                    if not math.isfinite(seconds):
                        raise ValueError
                    result = viewer.snapshot(seconds, query=query)
                    if result is None:
                        self.send_response(204)
                        self.send_header('Cache-Control', 'no-store')
                        self.end_headers()
                        return
                elif url.path == '/system' and viewer.system_status is not None:
                    result = viewer.system_status.snapshot()
                elif url.path == '/controls' and viewer.controls is not None:
                    result = dict(ports=viewer.controls.snapshot(), code_required=self.control_code_required())
                else:
                    raise FileNotFoundError
                body = json.dumps(result, allow_nan=False, separators=(',', ':')).encode('utf-8')
                content_type = 'application/json; charset=utf-8'
        except (FileNotFoundError, KeyError):
            self.send_error(404)
            return
        except (ValueError, csv.Error):
            self.send_error(400, 'Invalid recording or playback request')
            return
        except OSError:
            self.send_error(503, 'Cannot read recording')
            return

        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            self.wfile.write(body)
        except ConnectionError:
            pass
