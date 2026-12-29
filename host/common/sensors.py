"""태그·앵커 가속도와 앵커별 Ipatov CIR 보고를 해석하고 저장한다."""

import base64
import binascii
from collections import Counter, OrderedDict
import re
from struct import Struct
from threading import RLock
import time


from .constants import SYNC_ID_BYTES, TAG_MAC
from .serial import packet_waiter
from . import telemetry as wire

ACCEL_FRAME_LEN = 31
ACCEL_HEADER_OFFSET = 21
ACCEL_HEADER = b"\xa5\x01"
ACCEL_AXES = Struct(">hhh")
TAG_PERIOD = Struct(">BBIH")
ANCHOR_IMU_LINE = re.compile(r"ANCHORIMU: ([0-9A-Fa-f]{2}) ([0-9A-Fa-f]{10}) (-?\d{1,5}) (-?\d{1,5}) (-?\d{1,5})")
CIR_SAMPLE_BYTES = 6
CIR_FULL_SAMPLES = (992, 1016)
CIR_MAX_SAMPLES = max(CIR_FULL_SAMPLES)
CIR_LINE = re.compile(
    r"(CIR2?): ([0-9A-Fa-f]{2}) ([0-9A-Fa-f]{10}) (\d{1,4})"
    r"(?: (\d{1,4}) (\d{1,5}) (-?\d{1,5}) (-?\d{1,5}))? ([A-Za-z0-9+/]+)"
)
CIR_WINDOW_KEYS = ("sample_start", "fp_index_q6", "rsl_cdbm", "fsl_cdbm")
MAX_REPORT_BYTES = 8192


def parse_tag_accel(frame: bytes | list[int]) -> tuple[int, int, int] | None:
    """태그 Blink의 frame에서 X/Y/Z 가속도 [mg]를 복원한다."""
    if len(frame) not in (ACCEL_FRAME_LEN, ACCEL_FRAME_LEN + TAG_PERIOD.size,
                          ACCEL_FRAME_LEN + TAG_PERIOD.size + SYNC_ID_BYTES):
        return None
    try:
        frame = bytes(frame)
    except ValueError:
        return None
    if frame[:2] != b"\x41\x88" or frame[3:9] != b"\x26\x00\xff\xff\x02\x00":
        return None
    start = ACCEL_HEADER_OFFSET + len(ACCEL_HEADER)
    if frame[ACCEL_HEADER_OFFSET:start] != ACCEL_HEADER:
        return None
    return ACCEL_AXES.unpack_from(frame, start)


def parse_tag_period(frame: list[int]) -> tuple[int, int] | None:
    """태그 Blink 끝의 무선 요청 ID와 적용된 주기 [ms]를 반환한다."""
    if len(frame) not in (31, 39, 31 + SYNC_ID_BYTES, 39 + SYNC_ID_BYTES):
        return None
    try:
        data = bytes(frame)
    except ValueError:
        return None
    if data[:2] != b"\x41\x88" or data[3:9] != b"\x26\x00\xff\xff\x02\x00":
        return None
    marker, version, request_id, period_ms = TAG_PERIOD.unpack_from(data, len(data) - TAG_PERIOD.size - 2)
    return (request_id, period_ms) if (marker, version) == (0xA6, 1) else None


def parse_cir_report(line):
    """길이를 검사하고 Blink 번호, 수신 시각, 표본 수, 원시 Base64를 반환한다."""
    parsed = decode_cir_report(line)
    return parsed[:4] if parsed is not None else None


def decode_cir_report(line: str):
    """CIR 보고의 Blink 번호, 시각, 표본 수, Base64, I/Q와 첫 경로 창 정보를 반환한다."""
    if len(line) > MAX_REPORT_BYTES or not (match := CIR_LINE.fullmatch(line)):
        return None
    mode, seq, ts, count, start, fp_index, rsl, fsl, payload = match.groups()
    samples = int(count)
    window = {}
    if mode == 'CIR2':
        if start is None:
            return None
        window = dict(zip(CIR_WINDOW_KEYS, map(int, (start, fp_index, rsl, fsl))))
    elif start is not None:
        return None
    if not valid_cir_geometry(samples, window):
        return None
    iq = decode_cir_payload(samples, payload)
    if iq is not None:
        return int(seq, 16), int(ts, 16), samples, payload, iq, window
    return None


def valid_cir_payload(samples, payload):
    """I/Q 원시 데이터의 표본 수와 Base64 길이를 확인한다."""
    return decode_cir_payload(samples, payload) is not None


def valid_cir_geometry(samples: int, window: dict) -> bool:
    """첫 경로 창이 PRF별 어큐뮬레이터 경계 안에서 읽혔는지 확인한다."""
    if type(samples) is not int:
        return False
    if not window:
        return samples in CIR_FULL_SAMPLES
    start, index, rsl, fsl = (window.get(key) for key in CIR_WINDOW_KEYS)
    if any(type(value) is not int for value in (start, index, rsl, fsl)):
        return False
    if not (0 <= index < 1 << 16 and -12000 <= rsl <= 0 and -12000 <= fsl <= 0):
        return False
    first = index // 64
    return 0 <= start <= first < start + samples <= CIR_MAX_SAMPLES


def decode_cir_payload(samples: int, payload: str) -> bytes | None:
    """표본 수와 데이터 길이가 맞는 Base64를 원본 I/Q 바이트로 변환한다."""
    if type(samples) is not int or not 1 <= samples <= CIR_MAX_SAMPLES or not isinstance(payload, str):
        return None
    if len(payload) != samples * CIR_SAMPLE_BYTES * 4 // 3:
        return None
    try:
        result = base64.b64decode(payload, validate=True)
    except (binascii.Error, ValueError):
        return None
    return result if len(result) == samples * CIR_SAMPLE_BYTES else None


def serial_report_lines(connection, stop, *, monitor=None, metrics=None, role=None, ack=None, poll=None, multiplex=False):
    """USB 청크를 줄로 모으고 허용 길이를 넘긴 보고는 버린다."""
    pending = b""
    dropping = False
    # 빈 포트에서 1바이트와 나머지를 따로 읽지 않도록 운영체제별 도착 대기를 사용한다.
    wait = None if multiplex else packet_waiter(connection)
    first = True
    while not stop.is_set():
        if ack is not None:
            ack.check()
        if poll is not None:
            poll()
        if metrics is not None:
            started = time.monotonic_ns()
        if wait is not None and not first:
            wait()
        waiting = connection.in_waiting
        if wait is not None:
            first = False
            # 시작 전 도착한 바이트도 읽고, 이미 비운 버퍼의 지연 알림은 건너뛴다.
            if not waiting:
                continue
        if monitor is not None:
            read_start = time.monotonic_ns()
        chunk = connection.read(min(waiting or 1, 65536))
        if monitor is not None:
            read_end = time.monotonic_ns()
            monitor.received(len(chunk), waiting, read_start, read_end)
        if metrics is not None:
            metrics.received(role, len(chunk), started)
        if not chunk:
            if multiplex:
                yield None
            continue
        *lines, tail = (pending + chunk).split(b"\n")
        for line in lines:
            if not dropping and line.startswith(wire.MAGIC):
                try:
                    started_decode = time.monotonic_ns() if metrics is not None else None
                    packet = wire.decode(line)
                except ValueError:
                    if metrics is not None:
                        with metrics.lock:
                            metrics.stats[role]['wire_errors'] += 1
                else:
                    if metrics is not None:
                        metrics.elapsed('wire_decode_us', started_decode, role)
                    yield packet
            elif not dropping and 0 < len(line) <= MAX_REPORT_BYTES:
                if line.startswith((b"\x00PM1", b"\x00PM2")):
                    if metrics is not None:
                        metrics.batch(role, line)
                else:
                    text = line.decode("utf-8", errors="ignore").rstrip("\r")
                    if ack is None or not ack.observe(text):
                        yield text
            dropping = False
        if len(tail) > (12400 if tail.startswith(wire.MAGIC) else MAX_REPORT_BYTES):
            dropping = True
        pending = b"" if dropping else tail
        if monitor is not None:
            # yield로 넘긴 보고의 처리와 잠금 대기까지 포함한 청크 한 건의 소요 시간.
            monitor.observe('dispatch', read_end, time.monotonic_ns())
            monitor.assembled(len(pending))
        if multiplex:
            yield None


class SensorLog:
    """앵커 수신 스레드가 공유하는 센서 통계와 웹 표시용 센서 처리기."""

    def __init__(self, *, on_sensor=None):
        """
        수신 통계와 웹 표시 콜백을 준비한다.

        입력
            on_sensor (callable | None)  — 센서 행을 웹 화면에 전달하는 함수
        """
        self.on_sensor = on_sensor
        self.on_anchor_batch = None
        self.on_tag_batch = None
        self.on_binary_cir = None
        self.on_blink = None
        self.lock      = RLock()
        self._closed   = False

        self.cir_counts   = Counter()
        self.latest_cir   = {}
        self.latest_accel = None
        self.imu_batches = {}

    def record_binary(self, anchor, packet):
        """UW1의 원본 I/Q와 앵커 가속도 묶음을 개별 센서 표본으로 기록한다."""
        if packet[0] == wire.CIR:
            mac, seq, raw, start, fp, rsl, fsl = wire.CIR_HEADER.unpack_from(packet, 1)
            iq = packet[1+wire.CIR_HEADER.size:]
            window = dict(zip(CIR_WINDOW_KEYS, (start, fp, rsl, fsl)))
            samples, remainder = divmod(len(iq), CIR_SAMPLE_BYTES)
            if remainder or not valid_cir_geometry(samples, window):
                return False
            payload = base64.b64encode(iq).decode('ascii') if self.on_sensor or self.on_binary_cir else None
            ts = int.from_bytes(raw, 'little')
            if self.on_binary_cir is not None:
                with self.lock:
                    if self._closed:
                        raise ValueError("닫힌 센서 로그입니다.")
                    record = dict(wall_s=time.time(), blink_seq=seq, rx_ts40=ts, iq48_base64=payload, **window)
                    self.save_sensor(dict(kind='cir', anchor=anchor, tag_mac=mac, samples=samples, **record), iq)
                    self.on_binary_cir(mac, anchor, record)
            else:
                self.publish('cir', anchor, seq, ts, tag_mac=mac, iq=iq,
                             samples=samples, iq48_base64=payload, **window)
            self.cir_counts[anchor] += 1
            self.latest_cir[anchor] = seq, payload
            return True
        seq, raw, hz, lost = wire.ACCEL_HEADER.unpack_from(packet, 1)
        if hz not in wire.RATES:
            return False
        ts = int.from_bytes(raw, 'little')
        with self.lock:
            if self._closed:
                raise ValueError("닫힌 센서 로그입니다.")
            samples = [dict(wall_s=time.time(), blink_seq=seq, xyz_mg=[x, y, z], sample_seq=index,
                            sample_us=stamp, sample_hz=hz, dropped=lost)
                       for stamp, x, y, z, index in wire.SAMPLE.iter_unpack(packet[1+wire.ACCEL_HEADER.size:])]
            self.save_anchor_batch(anchor, ts, samples)
            if self.on_anchor_batch is not None:
                self.on_anchor_batch(anchor, samples)
            elif self.on_sensor is not None:
                for row in samples:
                    self.on_sensor(dict(kind='anchor_imu', anchor=anchor, rx_ts40=ts, **row))
        return False

    def save_anchor_batch(self, anchor, ts, samples):
        """기존 행 단위 저장기도 앵커 IMU 묶음을 받을 수 있게 한다."""
        for row in samples:
            self.save_sensor(dict(kind='anchor_imu', anchor=anchor, rx_ts40=ts, **row), None)

    def record_cir(self, anchor, report):
        """
        유효한 CIR 보고를 기록하고 앵커별 최근 파형을 갱신한다.

        입력
            anchor (str) — 수신 앵커 이름
            report (str) — 펌웨어의 CIR 보고 한 줄
        """
        parsed = decode_cir_report(report)
        if parsed is None:
            return False
        seq, ts, samples, payload, iq, window = parsed
        with self.lock:
            self.publish("cir", anchor, seq, ts, iq=iq, samples=samples, iq48_base64=payload, **window)
            self.cir_counts[anchor] += 1
            self.latest_cir[anchor] = seq, payload
        return True

    def record_accel(self, anchor: str, ts: int, frame: bytes | list[int], *, primary: bool = True,
                     header=None) -> bool:
        """
        태그 가속도를 최초 수신 시에만 기록한다. 중복도 해당 앵커의 IMU 수신으로 센다.

        입력
            anchor (str)       — 보고를 전달한 앵커 이름
            ts (int)           — 앵커의 40비트 수신 시각 [count]
            frame (bytes | list[int]) — 수신 프레임의 바이트
            primary (bool)     — 표본 식별자가 없는 구형 보고의 마스터 여부
            header (tuple | None) — 수신 단계에서 검증한 배치 헤더
        """
        if batch := header or wire.blink_header(frame):
            if len(frame) == 43:
                return False
            _, hz, first, stamp, lost = batch
            mac = frame[7] | frame[8] << 8
            # 앵커별 수신 시각과 8비트 Blink 번호 대신 태그의 첫 표본 순번과 시각을 쓴다.
            with self.lock:
                if mac not in self.imu_batches:
                    self.imu_batches[mac] = OrderedDict()
                recent = self.imu_batches[mac]
                key = first, stamp
                if key in recent:
                    return True
                if self._closed:
                    raise ValueError("닫힌 센서 로그입니다.")
                axes_batch = wire.blink_axes(frame)
                samples = [dict(wall_s=time.time(), blink_seq=frame[2], anchor=anchor, xyz_mg=list(xyz),
                                sample_seq=(first+i) & 65535, sample_us=(stamp + i*1000000//hz) & 0xffffffff,
                                sample_hz=hz, dropped=lost)
                           for i, xyz in enumerate(axes_batch)]
                self.save_tag_batch(mac, anchor, ts, samples)
                if self.on_tag_batch is not None:
                    self.on_tag_batch(mac, anchor, samples)
                elif self.on_sensor is not None:
                    for row in samples:
                        self.on_sensor(dict(kind='imu', tag_mac=mac, rx_ts40=ts, **row))
                self.latest_accel = time.monotonic(), frame[2], axes_batch[-1]
                recent[key] = None
                if len(recent) > 128:
                    recent.popitem(last=False)
            return True
        axes = parse_tag_accel(frame)
        if axes is None or not 0 <= ts < 1 << 40:
            return False
        with self.lock:
            self.publish("imu", anchor, frame[2], ts, xyz_mg=list(axes))
            if primary:
                self.latest_accel = time.monotonic(), frame[2], axes
        return True

    def save_tag_batch(self, mac, anchor, ts, samples):
        """행 단위 저장기에 태그별 첫 수신 묶음을 전달한다."""
        for row in samples:
            self.save_sensor(dict(kind='imu', tag_mac=mac, rx_ts40=ts, **row), None)

    def record_signal(self, anchor: str, seq: int, rsl: float, fsl: float, tag_mac=TAG_MAC) -> None:
        """LSTN에 들어 있는 태그 신호 세기 [dBm]를 실시간 뷰어에 전달한다."""
        if self.on_sensor is not None:
            self.on_sensor(dict(kind="signal", anchor=anchor, tag_mac=tag_mac, wall_s=time.time(), blink_seq=seq,
                                rsl_dbm=rsl, fsl_dbm=fsl))

    def record_anchor_accel(self, anchor: str, report: str) -> bool:
        """anchor 자신의 가속도 보고 report를 검증하고 세 축 [mg]을 기록한다."""
        match = ANCHOR_IMU_LINE.fullmatch(report)
        if match is None:
            return False
        seq, ts, *values = match.groups()
        axes = list(map(int, values))
        if not all(-32768 <= axis <= 32767 for axis in axes):
            return False
        self.publish("anchor_imu", anchor, int(seq, 16), int(ts, 16), xyz_mg=axes)
        return True

    def publish(self, kind, anchor, seq, ts, *, iq=None, **data):
        """
        센서 행을 만들고 저장기와 웹 화면에 같은 시각의 표본을 전달한다.

        입력
            kind (str)   — 센서 종류 (cir, imu, anchor_imu)
            anchor (str) — 앵커 이름
            seq (int)    — Blink 번호
            ts (int)     — 수신 시각 [count]
            iq (bytes | None) — 디코딩한 CIR 원본 I/Q
            data (dict)  — CIR 표본 또는 가속도 [mg]
        """
        with self.lock:
            if self._closed:
                raise ValueError("닫힌 센서 로그입니다.")
            row = dict(kind=kind, wall_s=time.time(), anchor=anchor, blink_seq=seq, rx_ts40=ts, **data)
            if kind != "anchor_imu":
                row.setdefault("tag_mac", TAG_MAC)
            self.save_sensor(row, iq)
            if self.on_sensor is not None:
                self.on_sensor(row)

    def save_sensor(self, row: dict, iq: bytes | None):
        """파일 저장을 쓰는 Logger가 센서 행과 원본 I/Q를 기록한다."""

    def status(self):
        """앵커별 CIR 수신 횟수, 마지막 태그 가속도와 최근 CIR을 반환한다."""
        with self.lock:
            return dict(self.cir_counts), self.latest_accel, dict(self.latest_cir)

    def close(self):
        """진행 중인 센서 행의 처리가 끝나면 수집을 닫는다."""
        with self.lock:
            self._closed = True
