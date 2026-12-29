"""좌표, 센서와 앵커 보고를 실행마다 하나의 바이너리 파일에 기록한다."""

from dataclasses import replace
from datetime import datetime
from itertools import count
import json
import math
from pathlib import Path
import time
from queue import Queue
from threading import Event, Thread

from ..common.binlog import CIR_HEADER, CIR_WINDOW, FIX, FIX_COMPARISON, GROUND_TRUTH, IMU, write_header, pack_record
from .cpu_activity import mark_cpu
from ..common.binlog import FIX_SPATIAL, FIX_SLAVES, FIX_TIMING, SAMPLE_INFO, TAG_ID
from ..common.config import RunConfig
from ..common.sensors import CIR_WINDOW_KEYS, SensorLog


class Logger(SensorLog):
    """실시간으로 수집한 전체 보고를 버퍼링하고 일정 간격마다 파일에 쓴다."""

    def __init__(self, log_dir, config: RunConfig, *, on_sensor=None, tag_k=None, delta=None, metadata=None,
                 performance=None):
        """log_dir에 이 실행의 로그를 만들고 실제 사용한 앵커 배치와 보정값을 기록한다."""
        super().__init__(on_sensor=on_sensor)
        self.performance = performance
        self.metrics = None
        self.record_count = 0
        self.writer = None
        self.write_error = None
        directory = Path(log_dir)
        directory.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        recorded = replace(config, tag_k_m=config.tag_k_m if tag_k is None else tag_k,
                           ant_delay_m=config.ant_delay_m if delta is None else delta)
        metadata = dict(metadata or {}, started_wall_s=time.time(), started_mono_ns=time.monotonic_ns(),
                        tag_imu_first=True)

        #[1]: 같은 시각의 다른 실행과 충돌하면 다음 번호로 파일 생성
        for index in count():
            suffix = "" if index == 0 else f"_{index}"
            self.path = directory / f"uwb_{stamp}{suffix}.binlog"
            try:
                self.stream = self.path.open("xb", buffering=256 * 1024)
            except FileExistsError:
                continue
            try:
                write_header(self.stream, recorded, metadata)
                self.stream.flush()
            except BaseException:
                self.stream.close()
                self.path.unlink()
                raise
            break

    def record_fix(self, wall, seq, x, y, d1, dts, rsls, tag_k, delta, *, tag_mac=None,
                   comparison: tuple[float, ...] | None = None, timing=None, comparison_ranges=None,
                   z_m=None, positioning=None):
        """좌표 [m], Blink 번호, 앵커 시각차 [count], 신호 세기 [dBm]와 보정값을 저장한다."""
        payload = FIX.pack(seq, x, y, d1, tag_k, delta, *dts, *rsls)
        if comparison is not None:
            payload += FIX_COMPARISON.pack(*comparison[:3])
            if timing is not None and comparison_ranges is not None:
                payload += FIX_SLAVES.pack(*comparison_ranges[1:])
        if timing is not None:
            payload += FIX_TIMING.pack(timing.tx, *timing.rx, *timing.offsets,
                                       -1 if timing.sync_id is None else timing.sync_id,
                                       *(math.nan if v is None else v for v in timing.fsl_dbm))
        if positioning is not None or z_m is not None:
            position = positioning or {}
            payload += FIX_SPATIAL.pack(b'XYZ1', math.nan if z_m is None else z_m,
                comparison[3] if comparison is not None and len(comparison) > 3 and comparison[3] is not None else math.nan,
                position.get('anchor_height_m', 0.), position.get('tag_height_m', 0.),
                ('2D', '2.5D', '3D').index(position.get('mode', '3D')),
                int(position.get('height_side') == 'above'), position.get('revision', 0))
        with self.lock:
            if tag_mac is not None:
                self.write_entry("tag_fix", "", wall, TAG_ID.pack(tag_mac) + payload)
            else:
                self.write_entry("fix", "", wall, payload)

    def record_raw(self, role: str, line: str):
        """role 앵커에서 받은 line을 순서대로 기록한다."""
        with self.lock:
            if isinstance(line, bytes):
                self.write_entry("wire", role, time.time(), line)
            else:
                self.write_entry("report", role, time.time(), line.encode('utf-8'))

    def record_view(self, wall: float, view: dict | None, *, tag_mac=2) -> None:
        """좌표 후속 처리로 달라진 표시 상태와 해당 좌표 시각을 저장한다."""
        payload = json.dumps(view, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode("utf-8")
        with self.lock:
            if tag_mac == 2:
                self.write_entry("view", "", wall, payload)
            else:
                self.write_entry("tag_view", "", wall, TAG_ID.pack(tag_mac) + payload)

    def record_ground_truth(self, wall: float, x: float, y: float, z: float | None = None):
        """외부 장치에서 얻은 참값 좌표 [m]를 같은 좌표계와 호스트 시각 [s]으로 기록한다."""
        if not all(map(math.isfinite, (wall, x, y))) or (z is not None and not math.isfinite(z)):
            raise ValueError("참값에는 유한한 시각과 좌표가 필요합니다.")
        payload = GROUND_TRUTH.pack(x, y, z if z is not None else math.nan)
        with self.lock:
            self.write_entry("ground_truth", "", wall, payload)

    def record_device_info(self, role: str, info: dict):
        """role의 펌웨어가 반환한 상태나 하드웨어 수신 카운터를 기록한다."""
        payload = json.dumps(info, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode('utf-8')
        with self.lock:
            self.write_entry("device", role, time.time(), payload)

    def record_counters(self, counters: dict):
        """측위기의 누적 카운터 스냅샷을 기록한다."""
        payload = json.dumps(counters, separators=(",", ":")).encode("utf-8")
        with self.lock:
            self.write_entry("counters", "", time.time(), payload)

    def save_sensor(self, row: dict, iq: bytes | None):
        """CIR은 원본 I/Q로, IMU는 세 축의 부호 있는 정수 [mg]로 기록한다."""
        seq, ts = row["blink_seq"], row["rx_ts40"]
        kind = row["kind"]
        if kind == "cir":
            window = CIR_WINDOW.pack(*(row[key] for key in CIR_WINDOW_KEYS)) if "sample_start" in row else b''
            payload = CIR_HEADER.pack(seq, ts) + window + iq
        else:
            payload = IMU.pack(seq, ts, *row["xyz_mg"])
        if kind == 'cir' and row.get('tag_mac', 2) != 2:
            kind = 'tag_cir'
            payload = TAG_ID.pack(row['tag_mac']) + payload
        elif 'sample_seq' in row:
            kind = 'tag_imu' if kind == 'imu' else 'timed_anchor_imu'
            payload = SAMPLE_INFO.pack(row.get('tag_mac', 0), row['sample_seq'], row['sample_us'],
                                       row['sample_hz'], row['dropped']) + payload
        self.write_entry(kind, row["anchor"], row["wall_s"], payload)

    def save_anchor_batch(self, anchor, ts, samples):
        """앵커 자체 IMU는 MAC 0으로 저장한다."""
        self._write_imu_batch('timed_anchor_imu', 0, anchor, ts, samples)

    def save_tag_batch(self, mac, anchor, ts, samples):
        """태그 IMU는 최초 수신 앵커와 MAC을 함께 저장한다."""
        self._write_imu_batch('tag_imu', mac, anchor, ts, samples)

    def _write_imu_batch(self, kind, mac, anchor, ts, samples):
        """표본별 시각·순번·CRC를 보존해 한 UW1 묶음을 한 번에 쓴다."""
        def records():
            for row in samples:
                info = SAMPLE_INFO.pack(mac, row['sample_seq'], row['sample_us'], row['sample_hz'], row['dropped'])
                imu = IMU.pack(row['blink_seq'], ts, *row['xyz_mg'])
                yield pack_record(kind, anchor, row['wall_s'], info + imu)

        self.write_entry(kind, anchor, None, records(), count=len(samples))

    def start_writer(self):
        """실시간 실행에서만 완성된 BINLOG 레코드의 디스크 쓰기를 분리한다."""
        self.writes = Queue(maxsize=8192)
        self.writer = Thread(target=self._write_loop, name='BINLOG', daemon=True)
        self.writer.start()

    def _write_loop(self):
        """쓰기 실패 후에도 대기 중인 flush 요청을 깨워 호출자에게 오류를 전달한다."""
        while True:
            data = self.writes.get()
            if data is None:
                return
            mark_cpu()
            try:
                if self.write_error is None:
                    if isinstance(data, Event):
                        self.stream.flush()
                    else:
                        self.stream.write(data)
            except Exception as error:
                self.write_error = error
            finally:
                if isinstance(data, Event):
                    data.set()

    def write_entry(self, kind, anchor, wall, payload, *, count=None):
        """단건 또는 이미 포장된 레코드 묶음을 쓰고 64건 경계를 지나는 쓰기를 계측한다."""
        size = 1 if count is None else count
        sample = self.performance is not None and (-self.record_count) % 64 < size
        if sample or self.metrics is not None:
            started = time.monotonic_ns()
        data = pack_record(kind, anchor, wall, payload) if count is None else b''.join(payload)
        if self.writer is None:
            self.stream.write(data)
        else:
            if self.write_error:
                raise self.write_error
            self.writes.put(data)
        self.record_count += size
        if sample or self.metrics is not None:
            finished = time.monotonic_ns()
            if self.metrics is not None:
                self.metrics.value('binlog_write_us', (finished - started) / 1000, anchor or 'PI')
            if sample:
                self.performance.observe('logging.write_sample', started, finished)

    def flush(self):
        """버퍼에 모인 레코드를 운영체제에 전달한다."""
        with self.lock:
            started = time.monotonic_ns() if self.performance is not None else None
            if self.writer is None:
                self.stream.flush()
            else:
                done = Event()
                self.writes.put(done)
                done.wait()
                if self.write_error:
                    raise self.write_error
            if self.performance is not None:
                self.performance.observe('logging.flush', started, time.monotonic_ns())

    def close(self):
        """센서 처리를 종료하고 파일 버퍼를 비운 뒤 기록을 닫는다."""
        with self.lock:
            super().close()
            if self.writer is not None:
                self.writes.put(None)
                self.writer.join()
                self.writer = None
            self.stream.close()
            if self.write_error:
                raise self.write_error
