"""UW1 USB 프레임. CLI 줄과 한 스트림에서 전송하며 길이와 CRC는 리틀엔디언이다."""

from binascii import crc_hqx
from struct import Struct

MAGIC = b'\0UW1'
RX, TX, CIR, ACCEL = 1, 2, 3, 4
HEAD = Struct('<BH')
RX_HEADER = Struct('<5shhh')
TX_HEADER = Struct('<I5s')
CIR_HEADER = Struct('<HB5sHHhh')
ACCEL_HEADER = Struct('<B5sHH')
SAMPLE = Struct('<IhhhH')
RATES = (10, 25, 50, 100, 200, 400)
BLINK = Struct('<2sHHHIH')  # marker, schedule, Hz, first sequence, time [us], lost
MAX_SAMPLES = (127 - 21 - 6 - BLINK.size - 2) // 6


def decode(line: bytes) -> bytes:
    """LF를 제거한 한 프레임을 검증하고 종류 1바이트와 본문을 반환한다."""
    if not line.startswith(MAGIC):
        raise ValueError('UW1 magic')
    data = line[4:]
    if any(part[:1] not in (b'\x2a', b'\x5d') for part in data.split(b'}')[1:]):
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


def blink_batch(frame):
    """A8 01 배치의 기준 시각은 태그 센서 읽기 완료 시각이다. 이후 시각은 ODR로 복원한다."""
    if not 43 <= len(frame) <= 127 or (len(frame)-43) % 6 or bytes(frame[27:29]) != b'\xa8\x01':
        return None
    data = bytes(frame)
    _, version, hz, seq, stamp, lost = BLINK.unpack_from(data, 27)
    if hz not in (0, *RATES) or (not hz and len(data) != 43):
        return None
    return version, hz, seq, stamp, lost, tuple(Struct('<hhh').iter_unpack(data[41:-2]))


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
