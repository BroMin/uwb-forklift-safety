"""UWB 보고의 장치 시각과 패킷 번호를 해석한다."""

from math import isfinite
import re

from .constants import SEQ_WRAP, WRAP


#[1]: LSTN 수신 보고와 TXTS 송신 시각 형식
LINE_RE = re.compile(r'JS[0-9A-Fa-f]{4}\{"LSTN":\[(?P<lstn>[^\]]+)\].*?'
                     r'"TS40":"0x(?P<ts>[0-9A-Fa-f]+)".*?'
                     r'"O":(?P<o>-?\d+),"rsl":(?P<rsl>-?\d+(?:\.\d+)?),"fsl":(?P<fsl>-?\d+(?:\.\d+)?)')
TXTS_RE = re.compile(r'TXTS:\s+(?P<seq>[0-9A-Fa-f]{2})\s+0x(?P<ts>[0-9A-Fa-f]{10})')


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


def process_position_report(name, line, tracker, *, received_ns=None):
    """앵커의 TXTS·LSTN 한 줄을 측위기에 전달하고 LSTN이면 수신 시각, 프레임, RSL과 FSL을 반환한다.

    입력
        name (str)        — 보고를 받은 앵커 이름
        line (str)        — 줄바꿈과 원시 로그의 시각·앵커 표시를 제거한 보고
        tracker (Tracker) — 이 실행의 앵커들이 공유하는 측위기
        received_ns (int | None) — 호스트 수신 단조 시각 [ns]
    """
    #[1]: 마스터의 Sync 송신 시각
    match = TXTS_RE.search(line)
    if match:
        if name == tracker.master:
            tracker.on_txts(int(match['seq'], 16), int(match['ts'], 16))
        return None

    #[2]: 앵커가 수신한 프레임과 40비트 장치 시각
    report = parse_listener_report(line)
    if report is None:
        return None
    ts, frame, rsl, _ = report
    observation = dict(name=name, raw=ts, lstn=frame, rsl=rsl)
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
