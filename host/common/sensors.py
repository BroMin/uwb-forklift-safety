"""태그 가속도와 앵커별 Ipatov CIR 보고를 해석하고 저장한다."""

import base64
import binascii
from collections import Counter
from contextlib import contextmanager
import json
import re
from struct import Struct
from threading import Lock
import time


TAG_MAC = 0x0002
ACCEL_FRAME_LEN = 31
ACCEL_HEADER_OFFSET = 21
ACCEL_HEADER = b"\xa5\x01"
ACCEL_AXES = Struct(">hhh")
CIR_SAMPLE_BYTES = 6
CIR_LINE = re.compile(r"CIR: ([0-9A-Fa-f]{2}) ([0-9A-Fa-f]{10}) (992|1016) ([A-Za-z0-9+/]+)")
MAX_REPORT_BYTES = 8192


def parse_tag_accel(frame):
    """기존 Blink와 구분해 태그의 X/Y/Z 가속도 [mg]를 복원한다."""
    if len(frame) != ACCEL_FRAME_LEN or bytes(frame[:2]) != b"\x41\x88":
        return None
    if bytes(frame[3:9]) != b"\x26\x00\xff\xff\x02\x00":
        return None
    start = ACCEL_HEADER_OFFSET + len(ACCEL_HEADER)
    if bytes(frame[ACCEL_HEADER_OFFSET:start]) != ACCEL_HEADER:
        return None
    return ACCEL_AXES.unpack(bytes(frame[start:start + ACCEL_AXES.size]))


def parse_cir_report(line):
    """길이를 검사하고 Blink 번호, 수신 시각, 표본 수, 원시 Base64를 반환한다."""
    if len(line) > MAX_REPORT_BYTES or not (match := CIR_LINE.fullmatch(line)):
        return None
    seq, ts, count, payload = match.groups()
    samples = int(count)
    if not valid_cir_payload(samples, payload):
        return None
    return int(seq, 16), int(ts, 16), samples, payload


def valid_cir_payload(samples, payload):
    """I/Q 원시 데이터의 표본 수와 Base64 길이를 확인한다."""
    if samples not in (992, 1016) or not isinstance(payload, str):
        return False
    if len(payload) != samples * CIR_SAMPLE_BYTES * 4 // 3:
        return False
    try:
        return len(base64.b64decode(payload, validate=True)) == samples * CIR_SAMPLE_BYTES
    except (binascii.Error, ValueError):
        return False


def serial_report_lines(connection, stop):
    """USB 청크를 줄로 모으고 허용 길이를 넘긴 보고는 버린다."""
    pending = b""
    dropping = False
    while not stop.is_set():
        chunk = connection.read(min(connection.in_waiting or 1, 65536))
        if not chunk:
            continue
        *lines, tail = (pending + chunk).split(b"\n")
        for line in lines:
            if not dropping and 0 < len(line) <= MAX_REPORT_BYTES:
                yield line.decode("utf-8", errors="ignore").rstrip("\r")
            dropping = False
        if len(tail) > MAX_REPORT_BYTES:
            dropping = True
        pending = b"" if dropping else tail


@contextmanager
def cir_output(connection, enabled):
    try:
        if enabled and connection.write(b"CIR 1\r") != len(b"CIR 1\r"):
            raise OSError("CIR 켜기 명령을 모두 보내지 못했습니다.")
        yield
    finally:
        if enabled:
            try:
                connection.write(b"CIR 0\r")
            except OSError:
                pass


class SensorLog:
    """앵커 수신 스레드가 공유하는 JSONL 로그와 화면용 통계."""

    def __init__(self, path):
        self.path = path
        self.lock = Lock()
        self.stream = None
        self.cir_counts = Counter()
        self.latest_cir = {}
        self.latest_accel = None

    def record_cir(self, anchor, report):
        if (cir := parse_cir_report(report)) is None:
            return
        seq, ts, samples, payload = cir
        with self.lock:
            self.write("cir", anchor, seq, ts, samples=samples, iq48_base64=payload)
            self.cir_counts[anchor] += 1
            self.latest_cir[anchor] = seq, payload

    def record_accel(self, anchor, ts, frame):
        if (axes := parse_tag_accel(frame)) is None:
            return
        with self.lock:
            self.write("imu", anchor, frame[2], ts, xyz_mg=axes)
            self.latest_accel = time.monotonic(), frame[2], axes

    def write(self, kind, anchor, seq, ts, **data):
        if self.stream is None:
            self.stream = open(self.path, "x", encoding="utf-8", buffering=1)
        row = dict(kind=kind, wall_s=time.time(), anchor=anchor, tag_mac=TAG_MAC, blink_seq=seq, rx_ts40=ts, **data)
        self.stream.write(json.dumps(row, separators=(",", ":")) + "\n")

    def status(self):
        with self.lock:
            return dict(self.cir_counts), self.latest_accel, dict(self.latest_cir)

    def close(self):
        with self.lock:
            if self.stream is not None:
                self.stream.close()
