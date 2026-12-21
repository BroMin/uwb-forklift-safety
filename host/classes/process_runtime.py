"""USB·동기화 → 계산(신경망 전용 프로세스와 동기 통신) → 웹·기록. 실행 중인 호스트만 접근하는 공유 메모리와 파이프를 사용한다."""

from collections import deque
from functools import partial
import multiprocessing as mp
from multiprocessing.connection import wait
import signal
import threading
import time
import traceback
from types import SimpleNamespace

from .blink_pipeline import Blink, BlinkPipeline
from .blink_ring import BlinkRing
from .communication import CommunicationMonitor
from .device_control import DeviceControl
from .logger import Logger
from .performance_monitor import PerformanceMonitor
from .cpu_activity import activity, mark_cpu
from .system_status import process_rss
from .realtime_session import RealtimeSession
from .tracker import Tracker
from .web_viewer import WebViewer
from ..common.binlog import pack_record
from ..common.sensors import SensorLog
from ..stages.loading import load_stage


class WireLog(Logger):
    """USB 처리 시점에 BINLOG 레코드를 만들고 한 순회 분량을 출력 프로세스로 보낸다."""

    def __init__(self):
        SensorLog.__init__(self)
        self.data = bytearray()
        self.count = 0

    def write_entry(self, kind, anchor, wall, payload, *, count=None):
        if count is None:
            self.data.extend(pack_record(kind, anchor, wall, payload))
            self.count += 1
        else:
            self.data.extend(b''.join(payload))
            self.count += count


class ModuleEvents(PerformanceMonitor):
    """장치 계측은 수신 시각에 측정하고 집계와 파일 출력은 한 프로세스에서 한다."""

    def __init__(self, saving):
        super().__init__()
        self.saving = saving
        self.events = []

    def value(self, metric, value, role='PI', seq=-1):
        if self.saving or metric == 'solve_us':
            self.events.append(('value', (metric, value, role, seq)))

    def device_info(self, *args):
        self.events.append(('device_info', args))

    def batch(self, *args):
        self.events.append(('batch', args))

    def blink(self, *args):
        self.events.append(('blink', args))


def _reply(target, request):
    number, method, body = request
    try:
        return number, method, body, getattr(target, method)(body), None
    except (ValueError, RuntimeError, OSError) as exc:
        return number, method, body, None, exc


def _device_requests(pipe, controls):
    # 실제 응답은 USB 루프가 읽으므로 명령 대기만 제어 스레드에서 한다.
    try:
        while True:
            key, body = pipe.recv()
            reply = _reply(controls, (key, 'set', body))
            pipe.send((reply, controls.snapshot()))
    except (EOFError, OSError):
        return


class UsbPipeline(BlinkPipeline):
    """기존 조립 규칙으로 확정된 관측만 순서대로 공유 버퍼에 넣는다."""

    def __init__(self, session, ring, output):
        super().__init__(session, ring.capacity)
        self.ring, self.output = ring, output
        self.sent = deque()
        self.ack = 0
        self.next_update = 0.
        self.bind()

    def dispatch(self, final=False):
        s = self.session
        log = s.logger
        events = s.metrics.events if s.metrics else []
        if (log and log.count) or events:
            self.output.send(('raw', log.count if log else 0, log.data if log else None, events))
            if log:
                log.data.clear()
                log.count = 0
            events.clear()
        for item in self.outbox:
            complete = isinstance(item, Blink) and item.solve is not None
            if complete:
                self.sent.append(item.mac)
            self.ring.put(item, complete)
        self.outbox.clear()
        if not final and time.monotonic() < self.next_update:
            return
        self.next_update = time.monotonic() + .1
        while self.ack < self.ring.finished.value:
            self.outstanding[self.sent.popleft()].popleft()
            self.ack += 1
        tr = s.tracker
        tags = tr.by_mac.values()
        perf = s.performance.snapshot() if s.performance else {}
        comm = None
        if s.communication:
            previous = s.communication.timing
            comm = s.communication.snapshot(durations=perf.get('durations'))
            comm['queues'] = dict(blinks=sum(len(t.ready) for t in tags), fixes=0)
            if previous is not s.communication.timing:
                comm['timing']['sync_pending'] = sum(map(len, tr.psync.values())) + sum(len(t.tsync) for t in tags)
                comm['timing']['sync_peak'] = max(t.sync_peak for t in tags)
                for t in tags:
                    t.sync_peak = 0
        self.output.send(('usb', dict(perf=perf, comm=comm, controls=s.controls.snapshot(),
                            cpu=time.process_time(), cpu_sample_time=time.monotonic(), rss=process_rss(), cores=activity.observations(),
                            assembling=len(self.groups), last_rx=self.last_rx,
                            pending={k: q[0] for k, q in self.outstanding.items() if q},
                            stats={k: dict(t.stat) for k, t in tr.by_mac.items()},
                            sizes={k: len(v) for k, v in tr.model.items()}, tsize=len(tr.tmodel),
                            shift=tr.shift, tshift=tr.tshift, cir=s.sensors.cir_counts, accel=s.sensors.latest_accel,
                            acks=s.metrics.acks if s.metrics else {}, totals=s.metrics.stats if s.metrics else {})))


def _usb(output, cfg, ring, commands, stop, ports, tags):
    import serial
    config, k, delta, monitor = cfg
    perf = load_stage(config.stages, 'performance') if monitor else None
    tracker = Tracker(k, delta, config, None, synchronizer=load_stage(config.stages, 'synchronization'),
                      performance=perf, compare_prediction=True)
    if config.uwb_performance_monitor:
        tracker.metrics = ModuleEvents(config.save_performance_logs)
    controls = DeviceControl(config.master, config)
    sensors = WireLog() if config.save_logs else SensorLog()
    # 이름만 전달한다. 뷰어 객체나 파일 핸들은 공유하지 않는다.
    viewer = SimpleNamespace(publish_sensor='publish_sensor', publish_tag_batch='publish_tag_batch',
                             publish_anchor_batch='publish_anchor_batch')
    state = SimpleNamespace(communication=CommunicationMonitor(ports) if perf else None,
                            viewer=viewer, config=config, stop=stop, controls=controls, tracker=tracker,
                            logger=sensors if config.save_logs else None, sensors=sensors, performance=perf,
                            metrics=tracker.metrics, reader_error=None)
    state.pipeline = UsbPipeline(state, ring, output)
    threading.Thread(target=_device_requests, args=(commands, controls), daemon=True).start()
    RealtimeSession.read_ports(state, serial, ports, tags)
    state.pipeline.expire(flush=True)
    state.pipeline.dispatch(final=True)
    ring.put(None)
    if state.reader_error:
        raise RuntimeError('USB 동기화 중단') from state.reader_error
    if not stop.is_set():
        output.send(('disconnected',))


class Calculation:
    """계산을 한 번만 실행하고 처리된 표본과 좌표만 순서대로 출력 파이프에 전달한다."""

    def __init__(self, session):
        self.viewer = session.viewer
        self.rows = []
        self.started = 0
        self.viewer.record_zero = self.zero
        self.last_matrix = None
        session.on_result = self.fix

    def publish_binary_cir(self, mac, anchor, row, *, infer=True):
        if not infer:
            self.rows.append(('cir', mac, anchor, dict(row, nlos={'message': '자동 스킵'})))
            return
        self.viewer.publish_binary_cir(mac, anchor, row)
        preview = dict(tag_mac=mac, cir={anchor: row})
        self.viewer._cir_preview(preview, history=True, compact=True)
        self.rows.append(('cir', mac, anchor, preview['cir'][anchor]))

    def publish_sensor(self, row):
        parsed = self.viewer.publish_sensor(row)
        if parsed:
            self.rows.append(('sensor', row.get('tag_mac', 2), parsed))

    def publish_anchor_batch(self, anchor, samples):
        rows = self.viewer.publish_anchor_batch(anchor, samples)
        if rows:
            self.rows.append(('anchor', anchor, rows))

    def publish_tag_batch(self, mac, anchor, samples):
        rows = self.viewer.publish_tag_batch(mac, anchor, samples)
        if rows:
            self.rows.append(('tag', mac, anchor, rows))
        return rows

    def publish_matrix(self, sectors):
        # 결과가 같은 동안에는 반복 전송하지 않는다. 모델 출력은 계산 프로세스에 남긴다.
        if sectors != self.last_matrix:
            self.rows.append(('matrix', sectors))
            self.last_matrix = sectors

    def fix(self, mac, fix, ranges, prepared):
        self.rows.append(('fix', mac, fix, ranges, self.started, prepared))

    def zero(self, wall, event, *, tag_mac):
        self.rows.append(('zero', wall, event, tag_mac))

    def status(self, s, pipeline):
        v = self.viewer
        return dict(blink_skip=pipeline.skip.snapshot(), completed=pipeline.completed,
                    rejected=pipeline.rejected, reason=pipeline.last_reason,
                    cpu=time.process_time(), cpu_sample_time=time.monotonic(), rss=process_rss(), cores=activity.observations(),
                    unpaired=pipeline.unpaired, last_ms=pipeline.last_delay_ms,
                    perf=s.performance.snapshot() if s.performance else {},
                    stats={k: (t.stat['fix'], t.stat['bad_d1']) for k, t in s.tracker.by_mac.items()},
                    networks=v.networks.status(), computed=dict(
                        filters={k: v.filters.status(k) for k in v._tags} if v.filters else {},
                        imu=v.imu_filters.status(),
                        active={k: r.mean_us() for k, r in v.networks.runners.items() if r.enabled}))


def _neural(output, cfg, ring, pipe):
    """모델은 이 프로세스에서만 로드하고 추론 결과는 계산 프로세스로 직접 돌려준다."""
    from ..networks.process import serve_networks
    next_update = 0.

    def heartbeat():
        nonlocal next_update
        mark_cpu()
        now = time.monotonic()
        if now >= next_update:
            output.send(('nn', dict(cpu=time.process_time(), cpu_sample_time=now,
                                    rss=process_rss(), cores=activity.observations())))
            next_update = now + .1

    serve_networks(pipe, cfg[0].neural_networks, heartbeat)
    next_update = 0.
    heartbeat()


def _compute(output, cfg, ring, commands, args, network_pipe=None):
    config, k, delta, monitor = cfg
    perf = load_stage(config.stages, 'performance') if monitor else None
    tracker = Tracker(k, delta, config, load_stage(config.stages, 'solver').build(config),
                      performance=perf, compare_prediction=True)
    if config.uwb_performance_monitor:
        tracker.metrics = ModuleEvents(config.save_performance_logs)
    args.execution = 'threads'  # 여기서는 서버·수신·기록·계산 스레드를 시작하지 않는다.
    s = RealtimeSession(args, config, tracker, performance=perf, compute_only=True, network_pipe=network_pipe,
                        comparison_estimator=load_stage(config.stages, 'solver').build(config),
                        postprocessor=load_stage(config.stages, 'postprocessing'))
    pipeline = BlinkPipeline(s)
    s.viewer.set_blink_skip = pipeline.skip.configure
    pipeline.viewer = calc = Calculation(s)
    next_update = 0.
    while True:
        while commands.poll():
            reply = _reply(s.viewer, commands.recv())
            output.send(('reply', reply, calc.rows, calc.status(s, pipeline)))
            calc.rows.clear()
        try:
            item = ring.get()
        except TimeoutError:
            item = False
        if item:
            mark_cpu()
        if isinstance(item, Blink):
            item.events = [(getattr(calc, name), args) for name, args in item.events]
            if item.solve is not None:
                pipeline.outstanding[item.mac] = deque([item.ready_ns])
            calc.started = item.started
            pipeline._run_blink(item, pending=ring.pending.value)
            if item.solve is not None:
                ring.finished.value += 1
        elif item:
            name, values = item
            getattr(calc, name)(*values)
        ring.busy.value = 0
        metrics = tracker.metrics.events if tracker.metrics else []
        if calc.rows or metrics:
            output.send(('rows', calc.rows, metrics))
            calc.rows.clear()
            metrics.clear()
        if item is None or time.monotonic() >= next_update:
            output.send(('calculated', calc.status(s, pipeline)))
            next_update = time.monotonic() + .1
        if item is None:
            s.viewer.networks.close()
            return


def _worker(target, output, config, ring, *args):
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    try:
        target(output, config, ring, *args)
        output.send(('done',))
    except Exception:
        output.send(('error', traceback.format_exc()))
    finally:
        output.close()
        if ring is not None:
            ring.close()


class ProcessRuntime:
    """메인 프로세스가 웹 서버와 로그를 소유하고 자식 프로세스의 출력과 제어 응답을 소비한다."""

    def __init__(self, session):
        self.session = session
        self.ctx = mp.get_context('spawn')
        self.ring = BlinkRing(self.ctx)
        self.capacity = self.ring.capacity
        self.stop = self.ctx.Event()
        self.communication = None
        self.usb = {}
        self.calculated = {}
        self.nn = {} if session.config.neural_networks and session.config.nn_process else None
        self.last_reason = ''
        self.commands, self.device = self.ctx.Pipe()
        self.compute, self.settings = self.ctx.Pipe()
        self.access_code = session.controls.access_code
        self.device_lock = threading.Lock()
        self.compute_lock = threading.Lock()
        self.answered = threading.Event()
        self.answer = self.waiting = None
        self.states = {}
        self.closed = False
        v = session.viewer
        v.system_status.worker_samples = dict(usb=None, compute=None)
        if self.nn is not None:
            v.system_status.worker_samples['nn'] = None
        v.controls = self
        v.blink_status = self.status
        for method in ('set_filters', 'set_imu_filters', 'zero_imu', 'set_networks', 'set_blink_skip'):
            setattr(v, method, partial(self.configure, method))

    def snapshot(self):
        return self.states

    def set(self, body):
        with self.device_lock:
            if self.closed:
                raise RuntimeError('USB 수신이 종료됐습니다.')
            key = time.monotonic_ns()
            self.commands.send((key, body))
            end = time.monotonic() + 15
            while self.commands.poll(max(0., end-time.monotonic())):
                (number, _, _, result, error), self.states = self.commands.recv()
                if number == key:
                    if error:
                        raise error
                    return result
            raise TimeoutError('USB 설정 응답 시간 초과')

    def configure(self, method, body):
        with self.compute_lock:
            if self.closed:
                raise RuntimeError('계산이 종료됐습니다.')
            self.waiting = time.monotonic_ns()
            self.answered.clear()
            self.compute.send((self.waiting, method, body))
            if not self.answered.wait(15) or self.closed:
                raise TimeoutError('계산 설정 응답 시간 초과')
            result, error = self.answer
            if error:
                raise error
            return result

    def buffer(self):
        return self.ring.pending.value, self.capacity

    def status(self):
        now = time.monotonic_ns()
        usb = self.usb
        tags = {}
        for mac, stamp in usb.get('last_rx', {}).items():
            start = usb['pending'].get(mac)
            tags[mac] = dict(rx_age_ms=(now-stamp)//1_000_000, pending_ms=(now-start)//1_000_000 if start else None)
        return dict(blink_buffer=self.buffer(), blink_skip=self.calculated.get('blink_skip'),
                    blink_timing=dict(last_ms=self.calculated.get('last_ms'),
                                      usb_blocked=bool(self.ring.blocked.value), tags=tags))

    def counters(self):
        stamp = self.ring.busy.value
        logger = self.session.logger
        return dict(assembling=self.usb.get('assembling', 0), work=self.ring.pending.value, peak=self.ring.peak.value,
                    writer=logger.writes.qsize() if getattr(logger, 'writer', None) else 0,
                    busy_ms=(time.monotonic_ns()-stamp)//1_000_000 if stamp else 0,
                    complete=self.calculated.get('completed', 0), unpaired=self.calculated.get('unpaired', 0),
                    rejected=self.calculated.get('rejected', 0),
                    skipped=self.calculated.get('blink_skip', {}).get('skipped', 0))

    def merge(self, snapshot):
        for source in (self.usb, self.calculated):
            for name, values in source.get('perf', {}).items():
                snapshot.setdefault(name, {}).update(values)
        if self.usb.get('comm'):
            comm = self.usb['comm']
            snapshot['communication'] = dict(comm, queues={**comm['queues'], **self.counters()})
        if self.calculated.get('networks'):
            snapshot['networks'] = self.calculated['networks']

    def _update(self, kind, data):
        s = self.session
        tr = s.tracker
        if kind == 'usb':
            self.usb = data
            self.states = data['controls']
            for mac, stats in data['stats'].items():
                tr.for_mac(mac).stat.update(stats)
            tr.shift, tr.tshift = data['shift'], data['tshift']
            s.sensors.cir_counts, s.sensors.latest_accel = data['cir'], data['accel']
            if s.metrics:
                s.metrics.acks.update(data['acks'])
                for role, totals in data['totals'].items():
                    for key in ('wire_errors', 'usb_bytes'):
                        s.metrics.stats[role][key] = totals.get(key, 0)
            timing = (data['comm'] or {}).get('timing')
            if timing and timing['elapsed_s'] != (self.communication.timing or {}).get('elapsed_s'):
                # USB 1초 구간이 끝났을 때 계산 프로세스의 가장 최근 누적 계측도 함께 기록한다.
                snapshot = dict(s.performance.snapshot())
                self.merge(snapshot)
                timing['stages']['host'] = self.communication.host_timing(snapshot.get('durations', {}))
                self.communication.timing = timing
                if s.timing_log:
                    try:
                        self.communication.write_timing(s.timing_log)
                    except OSError:
                        s.timing_log = None
                        print('J20 계측 기록 중단')
            elif timing:
                data['comm']['timing'] = self.communication.timing
        elif kind == 'nn':
            self.nn = data
        else:
            self.calculated = data
            self.last_reason = data['reason']
            s.viewer.computed = data['computed']
        activity.merge(data['cores'])
        workers = {'usb': self.usb, 'compute': self.calculated}
        if self.nn is not None:
            workers['nn'] = self.nn
        status = s.viewer.system_status
        status.worker_rss = sum(w.get('rss') or 0 for w in workers.values())
        status.worker_samples = {
            role: (worker['cpu_sample_time'], worker['cpu']) if 'cpu_sample_time' in worker else None
            for role, worker in workers.items()}
        if s.metrics:
            s.metrics.worker_cpu = sum(w.get('cpu', 0.) for w in workers.values())
            s.metrics.worker_rss = status.worker_rss
        for mac, (fix, bad) in self.calculated.get('stats', {}).items():
            stats = tr.for_mac(mac).stat
            stats['fix'], stats['bad_d1'] = fix, bad

    def _publish(self, rows):
        s = self.session
        v = s.viewer
        with v._updates:
            for kind, *args in rows:
                if kind == 'fix':
                    mac, fix, ranges, started, prepared = args
                    s.publish_one(mac, fix, ranges, not s.quiet, prepared=prepared)
                    if s.performance:
                        s.performance.observe('blink.receive_to_output', started, time.monotonic_ns())
                elif kind == 'tag':
                    v.publish_tag_batch(*args)
                elif kind == 'anchor':
                    v.publish_anchor_batch(*args)
                elif kind == 'sensor':
                    v.publish_sensor({'tag_mac': args[0]}, prepared=args[1])
                elif kind == 'cir':
                    v.publish_binary_cir(*args)
                elif kind == 'matrix':
                    v.publish_matrix(*args)
                elif kind == 'zero' and s.logger:
                    s.logger.record_view(args[0], args[1], tag_mac=args[2])

    def _consume(self, kind, *args):
        s = self.session
        v = s.viewer
        mark_cpu()
        if kind == 'reply':
            (number, method, body, result, error), rows, status = args
            self._publish(rows)
            if not error and method in ('set_filters', 'set_imu_filters'):
                getattr(WebViewer, method)(v, body)
            elif not error and method == 'set_networks':
                with v._updates:
                    for tag in v._tags.values():
                        tag._cir = {k: {f: x for f, x in row.items() if f != 'nlos'} for k, row in tag._cir.items()}
                    v._graph_revision += 1
                    v._updates.notify_all()
            self._update('calculated', status)
            if number == self.waiting:
                self.answer = result, error
                self.answered.set()
        elif kind in ('usb', 'calculated', 'nn'):
            self._update(kind, args[0])
        elif kind in ('raw', 'rows'):
            if kind == 'raw':
                count, data, metrics = args
                if count:
                    with s.logger.lock:
                        s.logger.write_entry('wire', '', None, [data], count=count)
            else:
                rows, metrics = args
                self._publish(rows)
            for method, values in metrics:
                getattr(s.metrics, method)(*values)
        elif kind == 'error':
            raise RuntimeError('호스트 자식 프로세스 오류\n' + args[0])

    def run(self, ports, tags):
        s = self.session
        if s.logger is not None and not isinstance(s.logger, Logger):
            raise ValueError('프로세스 모드에는 BINLOG 기록기가 필요합니다.')
        self.communication = CommunicationMonitor(ports) if s.performance else None
        config = s.config, s.tracker.tag_k, s.tracker.delta, s.performance is not None
        children = {}
        failed = True
        disconnected = False
        previous = None
        if threading.current_thread() is threading.main_thread():
            previous = signal.signal(signal.SIGINT, lambda *_: s.stop.set())
        nn_client = nn_server = None
        try:
            jobs = []
            if self.nn is not None:
                nn_client, nn_server = self.ctx.Pipe()
                jobs.append(('UWB-NN', _neural, None, (nn_server,)))
            jobs.extend([
                ('UWB-Compute', _compute, self.ring, (self.settings, s.args, nn_client)),
                ('UWB-USB', _usb, self.ring, (self.device, self.stop, ports, tags)),
            ])
            for name, target, ring, args in jobs:
                reader, sender = self.ctx.Pipe(duplex=False)
                child = self.ctx.Process(target=_worker, name=name, args=(target, sender, config, ring, *args))
                child.start()
                children[reader] = child
                sender.close()
                args[0].close()
                if target is _compute and nn_client is not None:
                    nn_client.close()
            active = set(children)
            start = flush = printed = updated = time.monotonic()
            while active:
                if s.stop.is_set():
                    self.stop.set()
                for reader in wait(active, timeout=.01):
                    try:
                        kind, *args = reader.recv()
                    except (EOFError, OSError) as exc:
                        raise RuntimeError(children[reader].name + ' 비정상 종료') from exc
                    if kind == 'done':
                        active.remove(reader)
                    elif kind == 'disconnected':
                        disconnected = True
                    else:
                        self._consume(kind, *args)
                now = time.monotonic()
                if now-flush >= .3:
                    s.save_counters()
                    if s.logger:
                        s.logger.flush()
                    flush = updated = now
                elif now-updated >= .1:
                    s.publish_performance()
                    updated = now
                if now-printed >= 1:
                    s.print_status(now-start)
                    printed = now
            failed = False
            if disconnected:
                raise RuntimeError('수신 중인 J20 앵커 포트가 없습니다.')
        finally:
            if nn_server is not None:
                nn_server.close()
                nn_client.close()
            if previous is not None:
                signal.signal(signal.SIGINT, previous)
            try:
                for reader, child in children.items():
                    if failed and child.is_alive():
                        child.terminate()
                    child.join()
                    reader.close()
                    child.close()
            finally:
                self.close()

    def close(self):
        if not self.closed:
            self.closed = True
            if self.usb:
                self.usb['pending'] = {}
            self.answered.set()
            for conn in (self.commands, self.compute, self.device, self.settings):
                conn.close()
            self.ring.close()
            self.ring.unlink()
