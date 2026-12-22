"""앵커 수신 스레드, 측위 기록, 실시간 웹 뷰어를 한 실행 동안 관리한다."""

from collections import deque
from contextlib import ExitStack
from dataclasses import asdict, replace
from datetime import datetime
import sys
import threading
import time

import numpy as np

from .blink_pipeline import BlinkPipeline
from .cpu_activity import mark_cpu
from .communication import CommunicationMonitor, PortMonitor
from .device_control import DeviceControl
from .logger import Logger
from .performance_monitor import MonitorCommand, PerformanceMonitor
from .tracker import Tracker
from .web_viewer import WebViewer, normalize_view
from ..common.config import RunConfig
from ..common import telemetry as wire
from ..common.constants import I_MAC, LOG_DIR, PI_GROUPS
from ..common.positioning import position_spread
from ..common.protocol import process_position_report
from ..common.recording_metadata import DeviceStatus, host_metadata, read_device_metadata
from ..common.sensors import TAG_MAC, SensorLog, parse_tag_period, serial_report_lines
from ..common.serial import find_uwb_ports, is_tag_role, open_serial_port
from ..stages.base import Devices, PostProcessor
from ..stages.defaults import BinaryRecording
from ..stages.loading import load_stage


CIR_MISSING_S = 2.0
BLINK_GAP_S = 1.5
CIR_RETRY_S = 5.0


def handle_anchor_report(name: str, line: str | bytes, tracker: Tracker,
                         sensors: SensorLog, logger: Logger | None = None, *, received_ns=None,
                         monitor: PortMonitor | None = None, controls: DeviceControl | None = None, metrics=None):
    """보고를 저장하고 CIR 수신 감시에 사용할 'blink', 'cir' 또는 None을 반환한다.

    입력
        name (str)            — 보고를 보낸 앵커 이름
        line (str | bytes)    — 줄바꿈을 제거한 J20 수신 보고 또는 검증된 UW1 패킷
        tracker (Tracker)     — 앵커들이 공유하는 측위기
        sensors (SensorLog)   — CIR과 가속도 처리 및 웹 표시
        logger (Logger | None) — 원시 보고 기록기
        received_ns (int | None) — 호스트가 보고를 읽은 단조 시각 [ns]
        monitor (PortMonitor | None) — 종류별 수신 보고 집계
        controls (DeviceControl | None) — 무선으로 설정한 태그 주기의 확인 응답
    """
    if not line:
        return
    if monitor is not None:
        waiting = time.monotonic_ns()
    with sensors.lock:
        if monitor is not None:
            acquired = time.monotonic_ns()
        try:
            return _process_report(name, line, tracker, sensors, logger, received_ns, monitor, controls, metrics)
        finally:
            if monitor is not None:
                finished = time.monotonic_ns()
                monitor.observe('lock_wait', waiting, acquired)
                monitor.observe('lock_hold', acquired, finished)


def _process_report(name, line, tracker, sensors, logger, received_ns, monitor, controls, metrics):
    """센서 잠금 안에서 J20 보고 한 건을 처리한다. received_ns는 수신 시각 [ns]."""
    #[1]: 유효한 CIR은 센서 레코드로 한 번만 저장
    if isinstance(line, bytes) and line[0] in (wire.CIR, wire.ACCEL):
        if monitor is not None:
            started = time.monotonic_ns()
        is_wave = sensors.record_binary(name, line)
        if monitor is not None:
            monitor.observe('cir' if line[0] == wire.CIR else 'anchor_imu', started, time.monotonic_ns())
        if is_wave:
            if monitor is not None:
                monitor.cir_report()
            return 'cir'
        return
    is_cir = isinstance(line, str) and line.startswith(('CIR: ', 'CIR2: '))
    if is_cir:
        if line == 'CIR: 1':
            print(f'[{name}] CIR 수집 켜짐')
        elif sensors.record_cir(name, line):
            if monitor is not None:
                monitor.cir_report()
            return 'cir'

    #[2]: 앵커 자체 가속도는 수신한 태그 가속도와 별도로 기록
    if isinstance(line, str) and line.startswith('ANCHORIMU: ') and sensors.record_anchor_accel(name, line):
        return

    #[3]: 원시 보고와 측위 입력의 순서를 맞춰 기록
    if logger is not None:
        logger.record_raw(name, line)
    if is_cir:
        return

    #[4]: TXTS·LSTN을 측위기에 전달하고 앵커별 태그 가속도를 한 번씩 해석
    if monitor is not None:
        started = time.monotonic_ns()
    received = process_position_report(name, line, tracker, received_ns=received_ns, metrics=metrics)
    if monitor is not None:
        monitor.observe('position', started, time.monotonic_ns())
    if received is None:
        return
    ts, frame, rsl, fsl = received
    mac = frame[I_MAC] | (frame[I_MAC + 1] << 8)
    if not TAG_MAC <= mac < 65535:
        return
    batch = wire.blink_header(frame)
    if mac != TAG_MAC and not batch:
        return
    if metrics is not None:
        metrics.blink(name, frame[2], mac)
    primary = name == tracker.master
    if primary and controls is not None and batch:
        controls.observe_schedule(frame[7] | frame[8] << 8, batch[0], batch[1])
    elif primary and controls is not None and (period := parse_tag_period(frame)) is not None:
        controls.observe_tag_period(*period, mac=mac)
    if sensors.on_blink is not None:
        sensors.on_blink(mac, name, ts, frame)
    sensors.record_signal(name, frame[2], rsl, fsl, mac)
    if monitor is not None:
        started = time.monotonic_ns()
    has_imu = sensors.record_accel(name, ts, frame, primary=primary, header=batch)
    if monitor is not None:
        if has_imu:
            monitor.observe('tag_imu', started, time.monotonic_ns())
        monitor.blink_report(has_imu)
    if (frame[:2] == [0x41, 0x88] and frame[3:7] == [0x26, 0, 0xff, 0xff]
            and (len(frame) in (23, 31, 37, 39, 45) or batch)):
        return 'blink'


def reader(*args, **kwargs):
    """단일 포트 도구에서 수신 종료까지 보고를 읽는다."""
    for _ in port_stream(*args, **kwargs):
        pass


def port_stream(serial, port: str, name: str, tr: Tracker, stop: threading.Event,
           sensors: SensorLog, logger: Logger | None = None, performance=None, monitor: PortMonitor | None = None,
           controls: DeviceControl | None = None, metrics=None, multiplex=False):
    """J20 앵커 한 대의 보고를 측위기와 센서 처리기에 전달한다.

    입력
        serial (module)        — pyserial 모듈
        port, name (str)       — 시리얼 포트와 앵커 이름
        tr (Tracker)           — 앵커들이 공유하는 측위기
        stop (threading.Event) — 수신 종료 신호
        sensors (SensorLog)    — CIR·가속도 처리와 웹 표시
        logger (Logger | None) — 파일 저장을 켠 경우의 원시 보고 기록
        performance (Performance | None) — 수신·처리 시각 측정기
        monitor (PortMonitor | None) — 포트별 바이트·보고·버퍼 관측기
        controls (DeviceControl | None) — 실행 중 장치 제어
    """
    #[1]: 앵커 포트 연결
    try:
        connection = open_serial_port(serial, port, timeout=0 if multiplex else 0.2, write_timeout=1)
    except (serial.SerialException, OSError) as error:
        print(f'[{name}] J20 오픈 실패 ({port}): {error}', file=sys.stderr)
        return
    print(f'[{name}] J20 접속 {port}')

    #[2]: CIR을 켜고 앵커 보고 수신
    try:
        def send(command):
            return request_status(connection, command, monitor=monitor)

        controls = controls or DeviceControl()
        with (controls.connect(name, send, starting=True) as channel,
              MonitorCommand(name, channel.send, metrics, retries=2) as ack, ExitStack() as cleanup):
            if not is_tag_role(name):
                cleanup.callback(channel.send, b'CIR 0\r')
            setup = PortSetup(controls, channel, ack, logger, metrics)
            first_report = first_measurement = True
            timing = f'report.{name}'
            sampled = 0
            activity = False
            for line in serial_report_lines(connection, stop, monitor=monitor, metrics=metrics, role=name,
                                            ack=ack, poll=setup.poll, multiplex=multiplex):
                if line is None:
                    yield activity
                    activity = False
                    continue
                activity = True
                if isinstance(line, str):
                    setup.observe(line)
                if is_tag_role(name):
                    continue
                started = time.monotonic_ns()
                if performance is not None:
                    if line and first_report:
                        performance.checkpoint(f'first_report.{name}', started)
                        performance.checkpoint('first_report', started)
                        first_report = False
                    if first_measurement and (isinstance(line, bytes) or '"LSTN":' in line or
                                              (line.startswith(('CIR: ', 'CIR2: ')) and len(line) > 6)):
                        performance.checkpoint(f'first_measurement.{name}', started)
                        performance.checkpoint('first_measurement', started)
                        first_measurement = False
                event = handle_anchor_report(name, line, tr, sensors, logger,
                                             received_ns=started if performance is not None else None,
                                             monitor=monitor, controls=controls, metrics=metrics)
                if event:
                    setup.activity(event)
                if performance is not None:
                    sampled = (sampled + 1) % 16
                    if sampled == 1:
                        performance.observe(timing, started, time.monotonic_ns())
    except (OSError, ValueError) as error:
        print(f'[{name}] 수신 오류: {error}', file=sys.stderr)
    finally:
        connection.close()


def request_status(connection, command: bytes, *, monitor: PortMonitor | None = None) -> bool:
    """connection (Serial)에 CLI 명령을 보내고 전송 성공 여부를 반환한다."""
    try:
        size = connection.write(command)
        if monitor is not None:
            monitor.sent(size)
        return size == len(command)
    except OSError:
        return False


class PortSetup:
    """한 포트의 수신 루프에서 명령 응답을 확인하며 센서 보고를 계속 처리한다."""

    def __init__(self, controls, channel, ack, logger, metrics):
        self.channel = channel
        self.ack = ack
        self.logger = logger
        self.metrics = metrics
        self.commands = deque(controls.startup_commands(channel.role))
        if logger is not None or metrics is not None:
            self.commands.append((b'STAT\r', 'Info', None))
        self.status = DeviceStatus()
        self.next_counters = float('inf')
        self.attempts = 0
        self.deadline = 0
        self.missing_since = None
        self.last_blink = None
        self.next_recovery = 0
        self.recovering = False

    def activity(self, event):
        """앵커별로 유효한 CIR 없이 Blink가 연속 수신되는 시간을 잰다."""
        if not self.channel.cir_requested:
            self.missing_since = self.last_blink = None
            self.recovering = False
            return
        if event == 'cir':
            self.missing_since = None
            # 응답을 놓쳐도 실제 파형이 도착하면 화면의 꺼짐 표시를 해제한다.
            if self.channel.state.get('cir') is not True and not self.channel.command_lock.locked():
                self.channel.observe_state({'cir': True})
            if self.recovering:
                print(f'[{self.channel.role}] CIR 수신 복구 확인')
                self.recovering = False
            return
        now = time.monotonic()
        if self.missing_since is None or now - self.last_blink > BLINK_GAP_S:
            self.missing_since = now
        self.last_blink = now

    def recover_cir(self, now):
        """같은 USB 청크의 CIR까지 처리한 뒤에도 누락이 이어지면 해당 앵커만 다시 켠다."""
        if (self.missing_since is None or now < self.next_recovery
                or self.last_blink - self.missing_since < CIR_MISSING_S or now - self.last_blink > BLINK_GAP_S):
            return
        sent = self.channel.retry_cir()
        if sent is None:
            return
        self.recovering = True
        self.next_recovery = now + CIR_RETRY_S
        self.next_counters = max(self.next_counters, now + 0.5)
        result = '재요청' if sent else '재요청 전송 실패'
        print(f'[{self.channel.role}] Blink 수신 중 CIR 누락 · CIR 1 {result}', file=sys.stderr)

    def poll(self):
        """USB 청크를 읽기 전, 응답을 확인했거나 제한 시간이 지났을 때만 다음 명령을 보낸다."""
        if self.ack.pending:
            return
        now = time.monotonic()
        if self.attempts and now < self.deadline:
            return
        if self.attempts == 3:
            command, _, _ = self.commands.popleft()
            print(f'[{self.channel.role}] {command.decode().strip()} 응답 미확인 (3회 시도)', file=sys.stderr)
            self.attempts = 0
        if not self.commands:
            self.channel.starting = False
            self.recover_cir(now)
            if now < self.next_counters or self.channel.command_lock.locked():
                return
            self.commands.append((b'LSTAT\r', 'RX Events', None))
        command, key, _ = self.commands[0]
        if key == 'RX Events':
            self.next_counters = now + 5
        self.attempts += 1
        self.deadline = now + (2 if key in ('Info', 'RX Events') else 0.5)
        if not self.channel.send(command):
            self.deadline = 0

    def observe(self, line):
        """현재 명령에 해당하는 새 응답만 인정한다. 이전 단계의 에코와 통계는 건너뛴다."""
        state = self.channel.observe(line)
        if not self.attempts:
            return
        _, key, expected = self.commands[0]
        if key in ('Info', 'RX Events'):
            info = self.status.feed(line)
            if not info or key not in info:
                return
            if self.logger is not None:
                self.logger.record_device_info(self.channel.role, info)
            if self.metrics is not None:
                self.metrics.device_info(self.channel.role, info)
            if info.get('Info', {}).get('Current App') == 'LISTENER':
                self.next_counters = 0
        elif not state or key not in state or (expected is not None and state[key] != expected):
            return
        self.commands.popleft()
        self.attempts = 0


def discover_anchors(list_ports, group: str, roles: tuple[str, ...]) -> Devices:
    """J20 일련번호로 이 실행에 사용할 앵커·태그 포트를 찾는다."""
    ports, registered, warnings = find_uwb_ports(list_ports, group, roles, transport='J20', include_tags=True)
    tags = {name: ports.pop(name) for name in tuple(ports) if is_tag_role(name)}
    for warning in warnings:
        print(warning, file=sys.stderr)
    if not ports:
        raise RuntimeError(f'{group}에서 수신할 J20 앵커 포트가 없습니다.')
    if len(ports) < len(roles):
        print('좌표 계산에는 RX1~RX4의 J20 포트가 모두 필요합니다.', file=sys.stderr)
    legacy = tags.pop('TAG', None)
    return Devices(ports, registered, legacy, tags)


class RealtimeSession:
    """한 번의 측위 실행에서 앵커 수신, 좌표 기록과 실시간 표시를 함께 시작하고 종료한다."""

    def __init__(self, args, config: RunConfig, tracker: Tracker, *, performance=None, recording=None,
                 modes=None, comparison_estimator=None, postprocessor: PostProcessor | None = None, filter_modules=None,
                 imu_modules=None, compute_only=False, network_pipe=None):
        """args (Namespace)의 실행 옵션과 config의 앵커 배치를 tracker에 맞춰 사용한다."""
        self.args = args
        self.process_mode = getattr(args, 'execution', 'threads') == 'processes'
        self.process_runtime = self.on_result = None
        self.config  = config
        self.tracker = tracker
        self.group   = config.device_group if args.mode is None else PI_GROUPS[args.mode]
        self.quiet   = args.quiet or not config.print_log_console
        self.performance = performance
        self.metrics = None
        self.communication = None
        self.timing_log = None
        self.pipeline = None
        self.postprocessor = postprocessor
        self.view = None
        self.tag_views = {}
        self.filtered_tags = set()
        self.postprocessing_error = False
        self.comparison_estimator = comparison_estimator
        self.recording = recording if recording is not None else BinaryRecording()
        self.modes = modes or {}
        self.save_metrics = config.uwb_performance_monitor and config.save_performance_logs
        self.device_settings = read_device_metadata(args.device_metadata) if config.save_logs or self.save_metrics else {}
        self.logger  = None
        self.controls = DeviceControl(config.master, config)
        self.viewer  = WebViewer(config, port=args.port, span=args.span, trail=args.trail, true_xy=args.true_xy,
                                 controls=self.controls, filter_modules=filter_modules, performance=performance,
                                 imu_modules=imu_modules, output_only=self.process_mode, compute_only=compute_only,
                                 network_pipe=network_pipe)
        self.stop    = threading.Event()
        self.usb_thread = self.reader_error = None
        self.recent  = deque(maxlen=400)
        self.recent_tags = {TAG_MAC: self.recent}
        self.terminal_fixes = {}
        self.safety = self.viewer.safety
        self.viewer.on_positioning = self.change_positioning

    def change_positioning(self, config):
        """Blink 경계에서 모든 태그의 거리 해법만 교체하고 기존 시계 동기화 상태를 유지한다."""
        estimator = load_stage(config.stages, 'solver').build(config)
        comparison = load_stage(config.stages, 'solver').build(config) if self.comparison_estimator else None
        with self.tracker.lock:
            for tag in self.tracker.by_mac.values():
                tag.estimate_xy = estimator
                tag.config = config
        self.config = config
        self.comparison_estimator = comparison
        self.tag_views.clear()
        self.terminal_fixes.clear()
        for recent in self.recent_tags.values():
            recent.clear()

    def find_anchors(self, list_ports):
        """list_ports (serial.tools.list_ports)로 설정된 앵커 포트와 태그 연결 정보를 찾는다."""
        devices = discover_anchors(list_ports, self.group, self.tracker.roles)
        return devices.anchors, devices.registered, devices.tags

    def recording_metadata(self, ports: dict, registered: dict, tags: dict) -> dict:
        """연결된 포트와 사전에 확인한 설정을 이 실행의 메타데이터로 만든다."""
        connected = {**ports, **tags}
        return {'host': host_metadata(), 'transport': 'J20', 'startup_modes': self.modes, 'imu_by_anchor': True,
                'performance_sampling': {'report_every': 16, 'buffered_write_every': 64,
                                         'performance_update_every': 64} if self.performance else None,
                'devices': {role: {'j20_serial': registered.get(role) or None, 'port': connected.get(role),
                                   'settings_snapshot': self.device_settings.get(role)}
                            for role in (*self.tracker.roles, *filter(is_tag_role, registered))}}

    def print_start(self, registered, tags):
        """앵커 배치, 보정값, 로그 경로와 등록 태그별 J20 연결 정보를 출력한다."""
        tr = self.tracker
        print('앵커 ' + '  '.join(f'{name}{self.config.anchor_positions_m[name]}' for name in tr.roles))
        print(f'마스터 {tr.master}   거리: TWR 실측')
        print(f'K {tr.tag_k * 100:+.1f} cm   delta {tr.delta * 100:+.1f} cm  ⚠️ 둘 다 미검증')
        if self.logger is not None:
            print(f'로그 {self.logger.path}')
        else:
            print('로그 저장 꺼짐')
        print(f'웹 뷰어 http://localhost:{self.viewer.port}  ·  Ctrl+C 로 종료\n')
        print(f'원격 웹 장치 제어 코드 {self.controls.access_code}')
        execution = '멀티스레드'
        if self.process_mode:
            execution = '3프로세스'
            if self.config.neural_networks:
                execution = '4프로세스 · NN 분리' if self.config.nn_process else '3프로세스 · 계산 프로세스에서 NN 실행'
        print(f'수신 설정 {self.group} · J20 · {execution}')
        for role in filter(is_tag_role, registered):
            serial = registered[role] or '미등록'
            print(f'[{self.group}-{role}] J20 S/N {serial} | {tags.get(role, "시리얼 미연결")}')

    def publish_fixes(self, show: bool):
        """완성된 좌표를 파일과 웹에 한 번씩 전달한다. show가 참이면 다음 터미널 출력에 쓸 좌표를 갱신한다."""
        tr = self.tracker
        results = tr.drain_tagged(include_timing=True) if isinstance(tr, Tracker) else (
            (TAG_MAC, fix, ranges) for fix, ranges in tr.drain(with_comparison=True))
        for mac, fix, comparison_ranges in results:
            self.publish_one(mac, fix, comparison_ranges, show)

    def publish_one(self, mac, fix, comparison_ranges, show, *, blink_imu=None, prepared=None):
        """한 Blink의 비교 좌표와 필터 결과를 웹·로그에 같은 시각으로 전달한다."""
        tr = self.tracker
        tag = {} if mac == TAG_MAC else dict(tag_mac=mac)
        self.view = self.tag_views.get(mac)
        wall, seq, x, y, d1, dts, rsls = fix[:7]
        timing = fix[7] if len(fix) > 7 else None
        spatial = dict(z_m=fix[8]) if len(fix) > 8 else {}
        report = None
        if prepared is None:
            comparison = self.estimate_comparison(comparison_ranges)
            if self.postprocessor is not None and np.isfinite(x) and np.isfinite(y):
                self.process_position(wall, seq, x, y, d1, **spatial, **tag)
                self.tag_views[mac] = self.view
        else:
            comparison, view, report = prepared
            if self.view != view and self.logger is not None:
                self.logger.record_view(wall, view, **tag)
            self.view = self.tag_views[mac] = view

        if self.logger is not None:
            metadata = {}
            if spatial or self.viewer.positioning['revision']:
                metadata['positioning'] = self.viewer.positioning
            self.logger.record_fix(wall, seq, x, y, d1, dts, rsls, tr.tag_k, tr.delta, **spatial, **metadata,
                                   comparison=comparison, timing=timing, comparison_ranges=comparison_ranges, **tag)
        filtered = self.viewer.publish_fix(wall, x, y, d1, rsls, seq=seq, dts=dts, delta=tr.delta,
                                           comparison=comparison, comparison_ranges=comparison_ranges,
                                           timing=timing, tag_k=tr.tag_k, view=self.view, blink_imu=blink_imu,
                                           report=report, **spatial, **tag)
        if self.logger is not None:
            if filtered is not None:
                self.filtered_tags.add(mac)
                self.logger.record_view(wall, {'filter_result': filtered}, **tag)
            elif mac in self.filtered_tags:
                self.filtered_tags.remove(mac)
                self.logger.record_view(wall, {'filter_result': {'selection': []}}, **tag)
        if self.on_result is not None:
            self.on_result(mac, fix, comparison_ranges, (comparison, self.view, filtered))
            return filtered
        if mac not in self.recent_tags:
            self.recent_tags[mac] = deque(maxlen=400)
        self.recent_tags[mac].append((x, y))
        if show:
            self.terminal_fixes[mac] = x, y, d1, rsls
        return filtered

    def process_position(self, wall: float, seq: int, x: float, y: float, d1: float, *, tag_mac=TAG_MAC, z_m=None) -> None:
        """완성된 좌표로 생성한 표시 상태가 바뀌면 실시간 뷰어와 로그에 전달한다."""
        position = dict(wall_s=wall, blink_seq=seq, x=float(x), y=float(y), master_distance_m=float(d1))
        if z_m is not None:
            position['z'] = float(z_m)
        if tag_mac != TAG_MAC:
            position['tag_mac'] = tag_mac
        started = time.monotonic_ns() if self.performance is not None else None
        try:
            view = normalize_view(self.postprocessor.process(position, self.config))
        except Exception as error:
            if not self.postprocessing_error:
                print(f'후속 처리 오류: {error}', file=sys.stderr)
                self.postprocessing_error = True
            view = None
        finally:
            if self.performance is not None:
                self.performance.observe('postprocessing.process', started, time.monotonic_ns())
        if view != self.view:
            self.view = view
            if self.logger is not None:
                if tag_mac == TAG_MAC:
                    self.logger.record_view(wall, view)
                else:
                    self.logger.record_view(wall, view, tag_mac=tag_mac)

    def estimate_comparison(self, ranges: np.ndarray | None) -> tuple[float, ...] | None:
        """직전 Sync로 구한 ranges [m]에서 비교용 x, y, 마스터 거리 [m]를 계산한다."""
        if ranges is None or self.comparison_estimator is None:
            return None
        started = time.monotonic_ns() if self.performance is not None else None
        try:
            x, y, *height = self.comparison_estimator(ranges)
            if np.isfinite(x) and np.isfinite(y) and all(np.isfinite(z) for z in height):
                return float(x), float(y), float(ranges[0]), *height
        except (ArithmeticError, ValueError, np.linalg.LinAlgError):
            return None
        finally:
            if self.performance is not None:
                self.performance.observe('positioning.comparison', started, time.monotonic_ns())
        return None

    def print_status(self, elapsed: float):
        """실행 시간 elapsed [s]와 직전 1초의 태그별 최신 좌표, 수신·시스템 상태를 함께 출력한다."""
        system = self.viewer.system_status.snapshot()
        summary = None
        if self.metrics is not None:
            for name in ('cpu_pct', 'cpu_temp_c', 'ram_used', 'ram_total'):
                if system[name] is not None:
                    self.metrics.value('system_' + name, system[name])
            summary = self.metrics.tick(emit=False)
        if not self.config.print_log_console:
            self.terminal_fixes.clear()
            return

        tr = self.tracker
        stats = tr.stat
        lines = [f'\n[{elapsed:6.1f}s] TXTS {stats["txts"]:,}  동기 {stats["sync"]:,}  '
                 f'태그 {stats["tag"]:,}  좌표 {stats["fix"]:,}  ({stats["fix"] / max(elapsed, 1):.0f}/s)']

        #[1]: 새 좌표만 표시하고 이전 초의 좌표는 반복하지 않는다.
        latest, self.terminal_fixes = self.terminal_fixes, {}
        for mac, (x, y, d1, rsls) in sorted(latest.items()):
            mx, my = self.config.anchor_positions_m[tr.master]
            dx, dy = x - mx, y - my
            lines.append(f'TAG {mac} ({x:+7.3f}, {y:+7.3f}) m   TWR {d1:5.2f} m   '
                         f'해 {np.hypot(dx, dy):5.2f} m   방위 {np.degrees(np.arctan2(dy, dx)):+7.1f}°   '
                         f'rsl {min(rsls):6.1f}dBm')
        if isinstance(tr, Tracker):
            with tr.lock:
                for mac, tag in tr.by_mac.items():
                    if mac != TAG_MAC:
                        lines.append(f"TAG {mac} Blink 보고 {tag.stat['tag']}  좌표 {tag.stat['fix']}")
        usb = self.process_runtime.usb if self.process_runtime else {}
        sizes = usb.get('sizes') or {name: len(tr.model[name]) for name in tr.slaves}
        tsize = usb.get('tsize', len(tr.tmodel))
        model_sizes = ' '.join(f'{name}:{sizes[name]}' for name in tr.slaves)
        shifts = ' '.join(str(tr.shift[name]) for name in tr.slaves)
        lines.append(f'          앵커모델 {model_sizes}   태그모델 {tsize}   바퀴 {shifts} / {tr.tshift}')
        lines.append(f'          짝실패 {stats["no_pair"]:,}  앵커모델없음 {stats["no_model"]:,}  '
                     f't1없음 {stats["no_t1"]:,}  태그모델없음 {stats["no_tmodel"]:,}  거리이상 {stats["bad_d1"]:,}')

        #[2]: CIR 수신 건수와 마지막 태그 가속도
        cir_counts, accel, _ = self.sensors.status()
        lines.append('          CIR ' + '  '.join(f'{name}:{cir_counts.get(name, 0):,}' for name in tr.roles))
        if accel is None:
            lines.append('          태그 가속도 수신 대기')
        else:
            received, seq, (x_mg, y_mg, z_mg) = accel
            age = time.monotonic() - received
            if age < 1.0:
                lines.append(f'          태그 가속도 X {x_mg:+d} Y {y_mg:+d} Z {z_mg:+d} mg (Blink {seq:02X})')
            else:
                lines.append(f'          마지막 태그 가속도 {age:.1f}초 전')

        #[3]: 웹과 같은 호스트 측정값을 사용하고 PERF도 한 번에 출력한다.
        cpu = system['cpu_pct']
        temp = system['cpu_temp_c']
        total = system['ram_total']
        load = f'{cpu:.1f}%' if cpu is not None else '—'
        heat = f'{temp:.1f}°C' if temp is not None else '미지원'
        ram = f'{system["ram_used"] / total * 100:.1f}%' if total else '—'
        lines.append(f'          시스템 CPU {load}  RAM {ram}  온도 {heat}')
        comm = self.process_runtime.communication if self.process_runtime else self.communication
        if comm is not None and comm.timing:
            lines.append(comm.summary())
        if self.pipeline:
            p = self.pipeline.counters()
            lines.append(f"[Blink] 조합 {p['assembling']} 동기화 완료 버퍼 {p['work']}/{self.pipeline.capacity} 기록 {p['writer']} "
                         f"처리 중 {p['busy_ms']}ms 완료 {p['complete']} 자동 스킵 {p['skipped']} 미결합 {p['unpaired']} 추론 제외 {p['rejected']}")
            if self.pipeline.last_reason:
                lines.append('        최근 제외 ' + self.pipeline.last_reason)
        if summary:
            lines.append(summary)
        print('\n'.join(lines), flush=True)

    def read_ports(self, serial, ports, tags):
        """한 스레드가 각 J20을 논블로킹으로 한 청크씩 순회하고 동기화한다."""
        streams = {}
        if isinstance(tags, str):
            tags = {'TAG': tags}
        for name, port in {**ports, **(tags or {})}.items():
            monitor = self.communication.ports.get(name) if self.communication else None
            streams[name] = port_stream(serial, port, name, self.tracker, self.stop, self.sensors,
                                        self.logger if name in ports else None, self.performance,
                                        monitor, self.controls, self.metrics, multiplex=True)
        try:
            with ExitStack() as stack:
                for stream in streams.values():
                    stack.callback(stream.close)
                while not self.stop.is_set() and streams.keys() & ports.keys():
                    active = False
                    for name, stream in list(streams.items()):
                        try:
                            active |= next(stream)
                        except StopIteration:
                            del streams[name]
                    if self.pipeline:
                        self.pipeline.expire()
                        self.pipeline.dispatch()
                    if active:
                        mark_cpu()
                    else:
                        time.sleep(.001)
        except Exception as error:
            self.reader_error = error
            self.stop.set()

    def receive(self, serial, ports: dict, tags: dict | None = None):
        """USB 수신·동기화와 분리해 웹 성능 집계 및 터미널 출력을 갱신한다."""
        self.communication = CommunicationMonitor(ports) if self.performance is not None else None
        self.usb_thread = threading.Thread(target=self.read_ports, args=(serial, ports, tags),
                                           name='UWB-USB', daemon=True)
        self.usb_thread.start()

        #[2]: 좌표와 웹 갱신, 기록 파일 비우기, 터미널 출력을 독립적으로 실행
        started = last_flush = last_print = time.monotonic()
        while True:
            time.sleep(0.01)
            if self.pipeline:
                self.pipeline.check()
            else:
                self.publish_fixes(show=not self.quiet)
            if self.reader_error:
                raise RuntimeError('USB 동기화 중단') from self.reader_error
            if not self.usb_thread.is_alive():
                raise RuntimeError('수신 중인 J20 앵커 포트가 없습니다.')
            now = time.monotonic()
            if now - last_flush >= 0.3:
                self.save_counters()
                if self.logger is not None:
                    self.logger.flush()
                last_flush = now
            else:
                self.publish_performance()
            if now - last_print >= 1:
                self.print_status(now - started)
                last_print = now

    def publish_performance(self, *, measure: bool = False) -> dict | None:
        """웹에 새 성능·통신 집계를 전달한다. measure가 참이면 집계 시간 [ns]도 잰다."""
        modules = self.metrics.module_summary if self.metrics is not None else None
        if self.performance is None and not modules:
            return None
        started = time.monotonic_ns()
        snapshot = dict(self.performance.snapshot()) if self.performance is not None else {}
        if self.process_runtime:
            self.process_runtime.merge(snapshot)
        if modules:
            snapshot['modules'] = modules
        if self.communication is not None:
            previous = self.communication.timing
            snapshot['communication'] = self.communication.snapshot(now_ns=started, durations=snapshot.get('durations'))
            timing = self.communication.timing
            tr = self.tracker
            with tr.lock:
                tags = tr.by_mac.values()
                snapshot['communication']['queues'] = dict(blinks=sum(len(tag.ready) for tag in tags),
                                                           fixes=sum(len(tag.fixes) for tag in tags))
                if timing is not previous:
                    timing['sync_pending'] = sum(map(len, tr.psync.values())) + sum(len(tag.tsync) for tag in tags)
                    timing['sync_peak'] = max(tag.sync_peak for tag in tags)
                    for tag in tags:
                        tag.sync_peak = 0
            if self.pipeline:
                snapshot['communication']['queues'].update(self.pipeline.counters())
            if timing is not previous and self.timing_log is not None:
                try:
                    self.communication.write_timing(self.timing_log)
                except OSError as error:
                    self.timing_log = None
                    print(f'J20 계측 기록 중단 ({error})', file=sys.stderr)
        if measure and self.performance is not None:
            self.performance.observe('performance.snapshot', started, time.monotonic_ns())
        self.viewer.publish_performance(snapshot)
        return snapshot

    def save_counters(self):
        """성능 집계를 갱신하고, 로그가 켜져 있으면 수신 카운터와 함께 저장한다."""
        snapshot = self.publish_performance(measure=True)
        if self.logger is None:
            return

        with self.tracker.lock:
            tracker = dict(self.tracker.stat)
        cir, _, _ = self.sensors.status()
        counters = {'tracker': tracker, 'cir': cir}
        if isinstance(self.tracker, Tracker):
            with self.tracker.lock:
                counters['tags'] = {mac: dict(tr.stat) for mac, tr in self.tracker.by_mac.items()}
        if snapshot is not None:
            counters['performance'] = snapshot
        self.logger.record_counters(counters)

    def print_performance(self):
        """종료 시 첫 수신·첫 측위 지연과 주요 단계의 평균 시간을 표시한다."""
        if not self.config.print_log_console:
            return
        stats = self.performance.snapshot()
        if self.process_runtime:
            self.process_runtime.merge(stats)
        checks = stats.get('checkpoints_ns', {})
        origin = checks.get('program_start')
        if origin is not None:
            for key, label in (('first_report', '첫 보고'), ('first_measurement', '첫 측정'), ('first_fix', '첫 좌표')):
                if key in checks:
                    print(f'시작→{label} {(checks[key] - origin) / 1e6:.3f} ms')
        for stage, values in stats.get('durations', {}).items():
            print(f'{stage} 평균 {values["mean_ns"] / 1e6:.3f} ms ({values["count"]:,}건)')

    def finish(self):
        """모든 수신 스레드가 끝나면 남은 좌표까지 저장하고 최근 좌표의 산포를 출력한다."""
        self.stop.set()
        if self.usb_thread is not None:
            self.usb_thread.join()
        if self.pipeline:
            self.pipeline.close()
        self.publish_fixes(show=False)
        if self.logger is not None:
            self.logger.flush()
            self.save_counters()
            self.logger.flush()
            print(f'저장: {self.logger.path}')
        if self.performance is not None:
            self.print_performance()
        if not self.config.print_log_console:
            return
        for mac, recent in self.recent_tags.items():
            if not recent:
                continue
            (mx, my), spread, _ = position_spread(recent)
            print(f'TAG {mac} 최근 {len(recent)}개  중앙값 ({mx:+.3f}, {my:+.3f}) m   산포 {spread * 100:.1f} cm')

    def run(self, devices: Devices | None = None):
        """시리얼 장치와 웹 서버를 열고, 종료나 연결 해제 시 수신 스레드와 기록 파일을 정리한다."""
        import serial
        from serial.tools import list_ports

        #[1]: 장치 확인 후 웹 서버와 센서 처리 시작
        if devices is None:
            ports, registered, tags = self.find_anchors(list_ports)
        else:
            ports, registered, tags = devices.anchors, devices.registered, devices.tags
        with ExitStack() as resources:
            if self.process_mode:
                from .process_runtime import ProcessRuntime
                self.process_runtime = self.pipeline = ProcessRuntime(self)
                resources.callback(self.pipeline.close)
            if self.config.led_matrix:
                resources.callback(self.viewer.matrix.close)
                self.viewer.matrix.start()
            try:
                self.viewer.start()
            except OSError as error:
                raise RuntimeError(f'웹 서버 시작 실패 (포트 {self.viewer.port}): {error}') from error
            resources.callback(self.viewer.close)
            if self.config.save_logs or self.save_metrics:
                metadata = self.recording_metadata(ports, registered, tags)
            if self.config.uwb_performance_monitor:
                if self.save_metrics:
                    config = replace(self.config, device_group=self.group, tag_k_m=self.tracker.tag_k,
                                     ant_delay_m=self.tracker.delta)
                    self.metrics = PerformanceMonitor(LOG_DIR.parent / 'performance', asdict(config), metadata)
                else:
                    self.metrics = PerformanceMonitor()
                self.tracker.metrics = self.metrics
                resources.callback(self.metrics.close)
            if self.performance is not None and self.config.save_performance_logs:
                directory = (self.metrics.path if self.save_metrics else
                             LOG_DIR.parent / 'performance' / datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
                directory.mkdir(parents=True, exist_ok=True)
                path = directory / 'j20_timing.csv'
                self.timing_log = resources.enter_context(path.open('x', encoding='utf-8', newline=''))
                print(f'J20 수신 계측 {path}')
            if self.config.save_logs:
                started = time.monotonic_ns() if self.performance is not None else None
                self.logger = self.recording.open(
                    LOG_DIR, replace(self.config, device_group=self.group,
                                     tag_k_m=self.tracker.tag_k, ant_delay_m=self.tracker.delta),
                    metadata=metadata,
                    on_sensor=self.viewer.publish_sensor, performance=self.performance,
                )
                if self.performance is not None:
                    self.performance.observe('logging.open', started, time.monotonic_ns())
                if self.metrics is not None and isinstance(self.logger, Logger):
                    self.logger.metrics = self.metrics
                self.sensors = self.logger
                self.viewer.record_zero = self.logger.record_view
                self.viewer.filename = self.logger.path.name
            else:
                self.sensors = SensorLog(on_sensor=self.viewer.publish_sensor)
            if isinstance(self.sensors, SensorLog):
                self.sensors.on_anchor_batch = self.viewer.publish_anchor_batch
                self.sensors.on_tag_batch = self.viewer.publish_tag_batch
                self.sensors.on_binary_cir = self.viewer.publish_binary_cir
            resources.callback(self.sensors.close)
            if isinstance(self.logger, Logger):
                self.logger.start_writer()
            self.viewer.system_status.snapshot()
            self.print_start(registered, tags)
            if self.metrics is not None and not tags:
                print('계측 대상은 연결된 앵커입니다. 태그 내부 계측에는 태그 J20 연결이 필요합니다.')

            #[2]: 중단 또는 연결 해제 시 마지막 좌표까지 저장
            try:
                if self.performance is not None:
                    self.performance.checkpoint('runtime_start', time.monotonic_ns())
                if self.process_mode:
                    self.pipeline.run(ports, tags)
                    return
                if isinstance(self.tracker, Tracker) and isinstance(self.sensors, SensorLog):
                    pipeline = BlinkPipeline(self)
                    pipeline.start()
                    self.pipeline = pipeline
                self.receive(serial, ports, tags)
            except KeyboardInterrupt:
                print('\n종료')
            finally:
                self.finish()
