"""UWB 보고의 장치 시각과 패킷 번호를 해석한다."""

from math import isfinite
import re
import time

from . import telemetry as wire
from .constants import I_MAC, I_SEQ, I_SSEQ, SEQ_WRAP, SYNC_ID_BYTES, SYNC_MAC, TAG_MAC, WRAP


#[1]: LSTN 수신 보고와 TXTS 송신 시각 형식
LINE_RE = re.compile(r'JS[0-9A-Fa-f]{4}\{"LSTN":\[(?P<lstn>[^\]]+)\].*?'
                     r'"TS40":"0x(?P<ts>[0-9A-Fa-f]+)".*?'
                     r'"O":(?P<o>-?\d+),"rsl":(?P<rsl>-?\d+(?:\.\d+)?),"fsl":(?P<fsl>-?\d+(?:\.\d+)?)')
TXTS_RE = re.compile(r'TXTS:\s+(?P<seq>[0-9A-Fa-f]{2})\s+0x(?P<ts>[0-9A-Fa-f]{10})'
                     r'(?:[ \t]+ID=(?P<sync_id>[0-9A-Fa-f]{8}))?\s*$')


def parse_listener_report(line: str) -> tuple[int, list[int], float, float] | None:
    """LSTN 보고 line에서 수신 시각 [count], 프레임 바이트와 RSL·FSL [dBm]을 읽는다."""
    match = LINE_RE.search(line)
    if not match:
        return None
    try:
        frame = [int(byte, 16) for byte in match['lstn'].split(',')]
        rsl, fsl = float(match['rsl']), float(match['fsl'])
        if len(frame) >= 11 and isfinite(rsl) and isfinite(fsl):
            return int(match['ts'], 16), frame, rsl, fsl
    except ValueError:
        pass
    return None


def process_position_report(name, line, tracker, *, received_ns=None, metrics=None):
    """앵커의 TXTS·LSTN 한 줄을 측위기에 전달하고 LSTN이면 수신 시각, 프레임, RSL과 FSL을 반환한다.

    입력
        name (str)        — 보고를 받은 앵커 이름
        line (str)        — 줄바꿈과 원시 로그의 시각·앵커 표시를 제거한 보고
        tracker (Tracker) — 이 실행의 앵커들이 공유하는 측위기
        received_ns (int | None) — 호스트 수신 단조 시각 [ns]
    """
    #[1]: 마스터의 Sync 송신 시각
    if isinstance(line, bytes) and line[0] == wire.TX:
        sync_id, stamp = wire.parse_tx(line)
        if name == tracker.master:
            tracker.on_txts(sync_key(sync_id & 255, sync_id), stamp)
        return None
    match = TXTS_RE.search(line) if isinstance(line, str) else None
    if match:
        seq = int(match['seq'], 16)
        sync_id = int(match['sync_id'], 16) if match['sync_id'] is not None else None
        if name == tracker.master and (sync_id is None or sync_id % SEQ_WRAP == seq):
            tracker.on_txts(sync_key(seq, sync_id), int(match['ts'], 16))
        return None

    #[2]: 앵커가 수신한 프레임과 40비트 장치 시각
    started = time.monotonic_ns() if metrics is not None else None
    report = wire.parse_rx(line) if isinstance(line, bytes) else parse_listener_report(line)
    if report is None:
        return None
    ts, frame, rsl, fsl = report
    if metrics is not None:
        metrics.elapsed("parse_us", started, name, frame[I_SEQ])
    observation = dict(name=name, raw=ts, lstn=frame, rsl=rsl, fsl=fsl)
    if received_ns is not None:
        observation['received_ns'] = received_ns
    tracker.on_lstn(**observation)
    return report


def read_timestamp(data):
    """상위 바이트부터 읽어 프레임의 시각 [count]을 복원한다."""
    value = 0
    for byte in data:
        value = (value << 8) | byte
    return value


def sync_key(seq: int, sync_id: int | None) -> int:
    """8비트 seq(0~255)와 32비트 sync_id를 겹치지 않는 정수 키로 구분한다."""
    return seq if sync_id is None else SEQ_WRAP + sync_id


def frame_sync_id(frame: bytes | list[int]) -> int | None:
    """Sync 프레임이나 태그의 t4 보고에 포함된 32비트 ID를 읽는다."""
    if len(frame) < 11:
        return None
    mac = frame[I_MAC] | (frame[I_MAC + 1] << 8)
    scheduled = 29 <= len(frame) <= 127 and (len(frame)-25) % 4 == 0 and bytes(frame[15:17]) == b'\xa9\x01'
    if mac == SYNC_MAC and (scheduled or len(frame) in (11 + SYNC_ID_BYTES, 19 + SYNC_ID_BYTES)):
        start, seq = 9, frame[I_SEQ]
    elif TAG_MAC <= mac < 65535 and wire.blink_header(frame) is not None:
        start, seq = 21, frame[I_SSEQ]
    elif mac == TAG_MAC and len(frame) in (31 + SYNC_ID_BYTES, 39 + SYNC_ID_BYTES):
        start, seq = len(frame) - 10 - SYNC_ID_BYTES, frame[I_SSEQ]
    else:
        return None
    if frame[start] != 0xA7 or frame[start + 1] != 1 or frame[start + SYNC_ID_BYTES - 1] != seq:
        return None
    return read_timestamp(frame[start + 2:start + SYNC_ID_BYTES])


def timestamp_near(value: int, reference: int) -> int:
    """40비트 value와 같은 시각 중 reference에 가장 가까운 값을 반환한다."""
    delta = (value - reference) % WRAP
    return reference + (delta - WRAP if delta > WRAP // 2 else delta)


def unwrapper():
    """40비트 카운터를 연속 시각 [count]으로 바꾸는 함수를 만든다."""
    st = {'prev': None, 'acc': 0}

    def f(value):
        """value (int)에 받은 40비트 시각 [count]을 연속 카운터로 바꾼다."""
        if st['prev'] is None:
            st['acc'] = value
        else:
            # 반주기보다 큰 차이는 순서가 뒤바뀐 표본의 음수 차이로 해석한다.
            diff = (value - st['prev']) % WRAP
            if diff > WRAP // 2:
                diff -= WRAP
            st['acc'] += diff
        st['prev'] = value
        return st['acc']

    return f


def unwrap_packet_sequence(sequences):
    """8비트 패킷 번호의 순환을 풀어 각 표본의 확장 번호를 돌려준다."""
    out, offset, previous = [], 0, None
    for seq in sequences:
        if previous is not None:
            if seq < previous - SEQ_WRAP // 2:
                offset += SEQ_WRAP
            elif seq > previous + SEQ_WRAP // 2:
                offset -= SEQ_WRAP
        out.append(offset + seq)
        previous = seq
    return out
