"""UWB 보고의 장치 시각과 패킷 번호를 해석한다."""

from .constants import SEQ_WRAP, WRAP


def read_timestamp(data):
    """상위 바이트부터 읽어 프레임의 시각 [count]을 복원한다."""
    value = 0
    for byte in data:
        value = (value << 8) | byte
    return value


def unwrapper():
    """40비트 카운터를 연속 시각 [count]으로 바꾸는 함수를 만든다."""
    st = {'prev': None, 'acc': 0}

    def f(value):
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
