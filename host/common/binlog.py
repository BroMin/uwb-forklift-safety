"""버전이 표시된 UWB 바이너리 로그의 헤더와 레코드를 다룬다."""

from base64 import b64encode
from dataclasses import asdict, dataclass, replace
import json
import math
import os
from struct import Struct
import time
from typing import BinaryIO
from zlib import crc32

from . import telemetry
from .config import RunConfig, parse_run_config
from .positioning import BlinkTiming
from .protocol import LINE_RE, TXTS_RE
from .sensors import (
    CIR_FULL_SAMPLES, CIR_MAX_SAMPLES, CIR_SAMPLE_BYTES, CIR_WINDOW_KEYS,
    MAX_REPORT_BYTES, TAG_MAC, valid_cir_geometry,
)


#[1]: 파일 헤더와 리틀엔디언 레코드 구조
MAGIC = b'UWBLOG\x00\x02'
OLD_MAGIC = b'UWBLOG\x00\x01'
SIZE = Struct('<H')
HEADER_V1 = Struct('<BBdHI')
HEADER = Struct('<BBdQHI')
FIX_SPATIAL = Struct('<4s4dbbq')  # marker, z, comparison z, anchor/tag height, mode, side, revision
FIX = Struct('<q12d')
FIX_TIMING = Struct('<5q4dq4d')  # 태그 TX, 앵커 RX, 태그·슬레이브 오프셋, Sync ID, FSL
FIX_COMPARISON = Struct('<3d')  # 같은 Blink의 예측 미적용 x, y, 마스터 거리 [m]
FIX_SLAVES = Struct('<3d')     # 직전 Sync 기준 슬레이브별 거리 [m], 설정 순서
FIX_SIZES = frozenset(FIX.size + n for n in (
    0, FIX_COMPARISON.size, FIX_TIMING.size, FIX_COMPARISON.size + FIX_TIMING.size,
    FIX_COMPARISON.size + FIX_SLAVES.size + FIX_TIMING.size))
IMU = Struct('<BQhhh')
CIR_HEADER = Struct('<BQ')
CIR_WINDOW = Struct('<HHhh')
CIR_FULL_SIZES = tuple(CIR_HEADER.size + samples * CIR_SAMPLE_BYTES for samples in CIR_FULL_SAMPLES)
GROUND_TRUTH = Struct('<ddd')
KINDS = ('', 'fix', 'imu', 'cir', 'report', 'ground_truth', 'device', 'counters', 'view', 'anchor_imu',
         'wire', 'tag_fix', 'tag_cir', 'tag_imu', 'timed_anchor_imu', 'tag_view')
TAGGED = {'tag_view': 'view', 'wire': 'report', 'tag_fix': 'fix', 'tag_cir': 'cir', 'tag_imu': 'imu', 'timed_anchor_imu': 'anchor_imu'}
TAG_ID = Struct('<H')
SAMPLE_INFO = Struct('<HHIHH')  # MAC, sample sequence, sensor tick [us], Hz, lost
ANCHORS = ('', 'RX1', 'RX2', 'RX3', 'RX4')
MAX_METADATA = 16 * 1024


@dataclass(frozen=True)
class Record:
    """바이너리 레코드의 종류, 앵커, 호스트 시각 [s], 페이로드를 담는다."""

    kind: str
    anchor: str
    wall: float
    payload: bytes
    recorded_mono_ns: int | None = None
    tag_mac: int = TAG_MAC
    sample_info: tuple | None = None


def write_header(stream: BinaryIO, config: RunConfig, metadata: dict | None = None):
    """로그를 재생할 때 사용할 앵커 배치·역할과 보정값을 파일 헤더에 넣는다."""
    header = dict(asdict(config), metadata=metadata or {})
    data = json.dumps(header, ensure_ascii=False, allow_nan=False).encode('utf-8')
    if len(data) > MAX_METADATA:
        raise ValueError('로그 설정 헤더가 너무 큽니다.')
    stream.write(MAGIC + SIZE.pack(len(data)) + data)


def read_header(stream: BinaryIO) -> RunConfig:
    """로그의 형식 버전과 설정을 읽고 첫 레코드 위치에 맞춘다."""
    return read_log_header(stream)[0]


def read_log_header(stream: BinaryIO) -> tuple[RunConfig, dict]:
    """로그의 측위 설정과 실행 메타데이터를 읽는다. 기존 버전도 지원한다."""
    if stream.read(len(MAGIC)) not in (MAGIC, OLD_MAGIC):
        raise ValueError('지원하는 UWB 바이너리 로그가 아닙니다.')
    raw = stream.read(SIZE.size)
    if len(raw) != SIZE.size:
        raise ValueError('바이너리 로그 헤더가 잘렸습니다.')
    length, = SIZE.unpack(raw)
    if not 0 < length <= MAX_METADATA:
        raise ValueError('바이너리 로그 헤더의 길이가 잘못됐습니다.')
    metadata = stream.read(length)
    if len(metadata) != length:
        raise ValueError('바이너리 로그 설정이 잘렸습니다.')
    data = json.loads(metadata)
    config = parse_run_config(data)
    session = data.get('metadata', {})
    if not isinstance(session, dict):
        raise ValueError('로그 메타데이터 형식이 잘못됐습니다.')
    return config, session


def pack_record(kind: str, anchor: str, wall: float, payload: bytes) -> bytes:
    """레코드별 시각, 페이로드 길이와 CRC를 포함한 BINLOG 바이트를 만든다."""
    return HEADER.pack(KINDS.index(kind), ANCHORS.index(anchor), wall, time.monotonic_ns(),
                       len(payload), crc32(payload)) + payload


def write_record(stream: BinaryIO, kind: str, anchor: str, wall: float, payload: bytes):
    """시각과 페이로드 길이를 포함한 레코드 한 건을 덧붙인다."""
    stream.write(pack_record(kind, anchor, wall, payload))


def read_records(stream: BinaryIO, *, kinds: set[str] | None = None,
                 optional_kinds: frozenset[str] = frozenset()):
    """레코드 헤더를 순회하고 kinds의 페이로드를 읽는다. optional_kinds는 손상 시 비워 둔다."""
    offset = stream.tell()
    stream.seek(0)
    magic = stream.read(len(MAGIC))
    stream.seek(offset)
    if magic == MAGIC:
        record_header = HEADER
    elif magic == OLD_MAGIC:
        record_header = HEADER_V1
    else:
        raise ValueError('지원하는 UWB 바이너리 로그가 아닙니다.')
    end = os.fstat(stream.fileno()).st_size
    while stream.tell() + record_header.size <= end:
        offset = stream.tell()
        header = stream.read(record_header.size)
        if len(header) != record_header.size:
            return
        if record_header is HEADER:
            kind, anchor, wall, mono_ns, size, checksum = HEADER.unpack(header)
        else:
            kind, anchor, wall, size, checksum = HEADER_V1.unpack(header)
            mono_ns = None
        # 누적 호스트 통계는 단일 USB 보고보다 크다. 일반 보고의 길이 제한은 유지한다.
        limit = 0xffff if kind == KINDS.index('counters') else MAX_REPORT_BYTES
        if not (0 < kind < len(KINDS) and anchor < len(ANCHORS)
                and math.isfinite(wall) and size <= limit):
            raise ValueError(f'바이너리 로그 레코드 헤더가 손상됐습니다 ({offset} B).')
        stored_kind = KINDS[kind]
        kind = TAGGED.get(stored_kind, stored_kind)
        prefix = SAMPLE_INFO.size if stored_kind in ('tag_imu', 'timed_anchor_imu') else (
            TAG_ID.size if stored_kind in ('tag_cir', 'tag_fix', 'tag_view') else 0)
        if not valid_record_size(kind, anchor, size - prefix):
            raise ValueError(f'바이너리 로그 레코드 길이가 잘못됐습니다 ({offset} B).')
        if stream.tell() + size > end:
            return
        if kinds is not None and kind not in kinds and kind not in optional_kinds:
            mac = TAG_ID.unpack(stream.read(2))[0] if prefix else TAG_MAC
            yield offset, Record(kind, ANCHORS[anchor], wall, b'', mono_ns, mac)
            stream.seek(size - (2 if prefix else 0), os.SEEK_CUR)
            continue

        payload = stream.read(size)
        if len(payload) != size:
            return
        if crc32(payload) != checksum:
            if kind not in optional_kinds:
                raise ValueError(f'바이너리 로그 레코드 검사가 실패했습니다 ({offset} B).')
            payload = b''
        mac, info = TAG_MAC, None
        if prefix and payload:
            mac = TAG_ID.unpack_from(payload)[0]
            if prefix == SAMPLE_INFO.size:
                info = SAMPLE_INFO.unpack_from(payload)[1:]
            payload = payload[prefix:]
        if stored_kind == 'wire' and payload:
            if not ((payload[0] == telemetry.TX and len(payload) == 10)
                    or (payload[0] == telemetry.RX and 23 <= len(payload) <= 139)):
                raise ValueError('잘못된 UW1 로그 레코드')
            payload = telemetry.legacy_line(payload).encode()
        yield offset, Record(kind, ANCHORS[anchor], wall, payload, mono_ns, mac, info)


def valid_record_size(kind: str, anchor: int, size: int) -> bool:
    """레코드 종류별 앵커 번호와 페이로드 길이를 확인한다."""
    if kind == 'fix':
        return anchor == 0 and (size in FIX_SIZES or size - FIX_SPATIAL.size in FIX_SIZES)
    if kind == 'ground_truth':
        return anchor == 0 and size == GROUND_TRUTH.size
    if kind in ('counters', 'view'):
        return anchor == 0 and size > 0
    if anchor == 0:
        return False
    if kind in ('imu', 'anchor_imu'):
        return size == IMU.size
    if kind == 'cir':
        cropped = size - CIR_HEADER.size - CIR_WINDOW.size
        return size in CIR_FULL_SIZES or (cropped % CIR_SAMPLE_BYTES == 0 and
               1 <= cropped // CIR_SAMPLE_BYTES <= CIR_MAX_SAMPLES)
    return size > 0


def ground_truth_fields(record: Record) -> dict:
    """참값 좌표를 미터 단위로 복원한다. 높이 미입력은 None이다."""
    x, y, z = GROUND_TRUTH.unpack(record.payload)
    return dict(wall=record.wall, x=x, y=y, z=z if math.isfinite(z) else None)


def split_spatial(record: Record):
    """기존 FIX 레코드와 높이 정보가 붙은 레코드를 길이로 구분한다."""
    if len(record.payload) in FIX_SIZES:
        return record, None
    fields = FIX_SPATIAL.unpack_from(record.payload, -FIX_SPATIAL.size)
    marker, z, comparison, anchor, tag, mode, side, revision = fields
    if (marker != b'XYZ1' or mode not in (0, 1, 2) or side not in (0, 1) or revision < 0
            or not all(math.isfinite(v) and v >= 0 for v in (anchor, tag))
            or (mode != 0 and not math.isfinite(z)) or math.isinf(comparison)):
        raise ValueError('측위 높이 정보가 잘못됐습니다.')
    return replace(record, payload=record.payload[:-FIX_SPATIAL.size]), fields


def fix_timing(record: Record) -> BlinkTiming | None:
    """시각 확장이 없는 기존 좌표 레코드는 None으로 구분한다."""
    record, _ = split_spatial(record)
    if len(record.payload) < FIX.size + FIX_TIMING.size:
        return None
    fields = FIX_TIMING.unpack_from(record.payload, -FIX_TIMING.size)
    return BlinkTiming(fields[0], fields[1:5], fields[5:9], None if fields[9] == -1 else fields[9],
                       tuple(v if math.isfinite(v) else None for v in fields[10:]))


def fix_comparison_slaves(record: Record) -> tuple | None:
    """확장된 좌표 레코드에서만 직전 Sync 기준 슬레이브 거리 [m]를 읽는다."""
    record, _ = split_spatial(record)
    start = FIX.size + FIX_COMPARISON.size
    if len(record.payload) == start + FIX_SLAVES.size + FIX_TIMING.size:
        return FIX_SLAVES.unpack_from(record.payload, start)
    return None


def fix_fields(record: Record, config: RunConfig) -> dict:
    """좌표 레코드를 기존 CSV와 같은 거리·보정값·앵커별 필드로 펼친다."""
    record, spatial = split_spatial(record)
    seq, x, y, d1, k, delta, *values = FIX.unpack_from(record.payload)
    fields = dict(tag_mac=record.tag_mac, wall=record.wall, seq=seq, x=x, y=y, d1=d1, tof1=2 * d1 + k, k=k, delta=delta,
                  **{f'dt_{name}': value for name, value in zip(config.slaves, values[:3])},
                  **{f'rsl_{name}': value for name, value in zip((config.master, *config.slaves), values[3:])})
    if len(record.payload) - FIX.size in (FIX_COMPARISON.size, FIX_COMPARISON.size + FIX_TIMING.size,
                                         FIX_COMPARISON.size + FIX_SLAVES.size + FIX_TIMING.size):
        x, y, d1 = FIX_COMPARISON.unpack_from(record.payload, FIX.size)
        fields.update(x_no_prediction=x, y_no_prediction=y, d1_no_prediction=d1)
    if spatial is not None:
        _, z, cz, ah, th, mode, side, revision = spatial
        fields.update(z=z if math.isfinite(z) else None, z_no_prediction=cz if math.isfinite(cz) else None,
                      positioning=dict(mode=("2D", "2.5D", "3D")[mode], anchor_height_m=ah, tag_height_m=th,
                                       height_side="above" if side else "below", revision=revision))
    return fields


def cir_fields(payload: bytes) -> tuple[int, int, dict, bytes]:
    """기존 또는 첫 경로 창 CIR의 식별자, 창 메타데이터와 원본 표본을 읽는다."""
    seq, ts = CIR_HEADER.unpack_from(payload)
    start = CIR_HEADER.size
    window = {}
    if len(payload) not in CIR_FULL_SIZES:
        window = dict(zip(CIR_WINDOW_KEYS, CIR_WINDOW.unpack_from(payload, start)))
        start += CIR_WINDOW.size
        if not valid_cir_geometry((len(payload) - start) // CIR_SAMPLE_BYTES, window):
            raise ValueError('바이너리 로그의 CIR 구간이 잘못됐습니다.')
    return seq, ts, window, payload[start:]


def sensor_fields(record: Record) -> dict:
    """IMU 또는 CIR 레코드를 웹 뷰어와 내보내기에서 사용할 센서 행으로 변환한다."""
    if record.kind in ('imu', 'anchor_imu'):
        seq, ts, *axes = IMU.unpack(record.payload)
        data = {'xyz_mg': axes}
    else:
        seq, ts, window, iq = cir_fields(record.payload)
        data = dict(samples=len(iq) // CIR_SAMPLE_BYTES, iq48_base64=b64encode(iq).decode('ascii'), **window)
    if record.kind != 'anchor_imu':
        data['tag_mac'] = record.tag_mac
    if record.sample_info is not None:
        data.update(zip(('sample_seq', 'sample_us', 'sample_hz', 'dropped'), record.sample_info))
    return dict(kind=record.kind, anchor=record.anchor, wall_s=record.wall, blink_seq=seq, rx_ts40=ts, **data)


def report_kind(line: str) -> str:
    """원시 보고를 TXTS, LSTN 또는 기타 보고로 구분한다."""
    if line.startswith('TXTS:') or TXTS_RE.search(line):
        return 'txts'
    if LINE_RE.search(line):
        return 'lstn'
    return 'raw'


def iq_samples(payload: bytes):
    """CIR 레코드에서 순서대로 (I, Q) 부호 있는 18비트 표본 쌍을 복원한다."""
    def signed18(part: bytes) -> int:
        """3바이트 표본 part의 18비트 부호를 확장한다."""
        word = int.from_bytes(part, 'little') & 0x3ffff
        return word - 0x40000 if word & 0x20000 else word

    _, _, _, iq = cir_fields(payload)
    for offset in range(0, len(iq), CIR_SAMPLE_BYTES):
        yield signed18(iq[offset:offset + 3]), signed18(iq[offset + 3:offset + 6])
