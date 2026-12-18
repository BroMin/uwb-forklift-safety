"""UW1 USB 프레임. CLI 줄과 한 스트림에서 전송하며 길이와 CRC는 리틀엔디언이다."""

import re
from binascii import crc_hqx
from struct import Struct

MAGIC = b'\0UW1'
INVALID_ESCAPE = re.compile(rb'}(?!\*|\])')
RX, TX, CIR, ACCEL = 1, 2, 3, 4
HEAD = Struct('<BH')
RX_HEADER = Struct('<5shhh')
TX_HEADER = Struct('<I5s')
CIR_HEADER = Struct('<HB5sHHhh')
ACCEL_HEADER = Struct('<B5sHH')
SAMPLE = Struct('<IhhhH')
TAG_AXES = Struct('<hhh')
RATES = (10, 25, 50, 100, 200, 400)
BLINK = Struct('<2sHHHIH')  # marker, schedule, Hz, first sequence, time [us], lost
MAX_SAMPLES = (127 - 21 - 6 - BLINK.size - 2) // 6


def decode(line: bytes) -> bytes:
    """LF를 제거한 한 프레임을 검증하고 종류 1바이트와 본문을 반환한다."""
    if not line.startswith(MAGIC):
        raise ValueError('UW1 magic')
    data = line[4:]
    # 이스케이프가 없는 짧은 보고는 그대로 사용한다. 끝에 홀로 남은 }도 거부한다.
    if 0x7d in data:
        if INVALID_ESCAPE.search(data):
            raise ValueError('UW1 escape')
        data = data.replace(b'}*', b'\n').replace(b'}]', b'}')
    if len(data) < 5 or crc_hqx(data[:-2], 0xffff) != int.from_bytes(data[-2:], 'little'):
        raise ValueError('UW1 CRC')
    kind, n = HEAD.unpack_from(data)
    if n != len(data) - 5:
        raise ValueError('UW1 size')
    if not ((kind == RX and RX_HEADER.size + 11 <= n <= RX_HEADER.size + 127)
            or (kind == TX and n == TX_HEADER.size)
            or (kind == CIR and 6 <= n - CIR_HEADER.size <= 1016*6 and (n-CIR_HEADER.size) % 6 == 0)
            or (kind == ACCEL and 12 <= n - ACCEL_HEADER.size <= 16*12 and (n-ACCEL_HEADER.size) % 12 == 0)):
        raise ValueError('UW1 payload')
    return data[:1] + data[3:-2]


def parse_rx(packet):
    stamp, _, rsl, fsl = RX_HEADER.unpack_from(packet, 1)
    return int.from_bytes(stamp, 'little'), list(packet[1+RX_HEADER.size:]), rsl/100, fsl/100


def parse_tx(packet):
    sync_id, stamp = TX_HEADER.unpack_from(packet, 1)
    return sync_id, int.from_bytes(stamp, 'little')


def blink_header(frame):
    """A8 01 배치의 형식과 주파수를 검사한다. XYZ 표본은 아직 풀지 않는다."""
    if not 43 <= len(frame) <= 127 or (len(frame)-43) % 6 or bytes(frame[27:29]) != b'\xa8\x01':
        return None
    _, version, hz, seq, stamp, lost = BLINK.unpack(bytes(frame[27:41]))
    if hz not in (0, *RATES) or (not hz and len(frame) != 43):
        return None
    return version, hz, seq, stamp, lost


def blink_axes(frame):
    """검증된 Blink의 태그 가속도 묶음을 XYZ [mg]로 복원한다."""
    return tuple(TAG_AXES.iter_unpack(bytes(frame[41:-2])))


def blink_batch(frame):
    """A8 01 배치의 센서 읽기 완료 시각 [µs]과 전체 가속도 표본을 반환한다."""
    header = blink_header(frame)
    if header:
        return (*header, blink_axes(frame))


def legacy_line(packet):
    """기존 TXT 분석기와 CSV 내보내기에만 사용하는 호환 표현."""
    if packet[0] == TX:
        sync_id, stamp = parse_tx(packet)
        return f'TXTS: {sync_id & 255:02X} 0x{stamp:010X} ID={sync_id:08X}'
    ts, frame, rsl, fsl = parse_rx(packet)
    data = ','.join(f'{x:02X}' for x in frame)
    offset = RX_HEADER.unpack_from(packet, 1)[1]
    body = f'{{"LSTN":[{data}],"TS40":"0x{ts:010X}","O":{offset},"rsl":{rsl:.2f},"fsl":{fsl:.2f}}}'
    return f'JS{len(body):04X}{body}'
