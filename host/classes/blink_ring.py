"""USB 생산자 한 개와 순차 계산 소비자 한 개가 공유하는 가변 길이 FIFO."""

from multiprocessing.reduction import ForkingPickler
from multiprocessing.shared_memory import SharedMemory
from struct import Struct
from time import monotonic_ns


_HEADER = Struct('<I?')


class BlinkRing:
    """동기화 완료 세트와 독립 센서 이벤트를 한 순서로 보관한다. 포화 시 USB 쪽에서 기다린다."""

    def __init__(self, ctx, capacity=1024, size=16 * 1024 * 1024):
        self.capacity = capacity
        self.size = size
        self.data = SharedMemory(create=True, size=size)
        self.ready = ctx.Condition()
        self.head = ctx.RawValue('Q')
        self.tail = ctx.RawValue('Q')
        self.pending = ctx.RawValue('i')
        self.other = ctx.RawValue('i')
        self.peak = ctx.RawValue('i')
        self.blocked = ctx.RawValue('b')
        self.finished = ctx.RawValue('Q')
        self.busy = ctx.RawValue('Q')

    def close(self):
        """현재 프로세스의 매핑을 닫는다. 생산자와 소비자가 종료된 뒤 호출한다."""
        self.data.close()

    def unlink(self):
        """모든 자식이 종료된 뒤 소유자가 공유 메모리를 해제한다."""
        try:
            self.data.unlink()
        except FileNotFoundError:
            pass

    def _transfer(self, pos, buf, *, write):
        """끝 경계를 넘는 레코드를 두 조각으로 나눈다. 읽은 뒤 슬롯을 즉시 반납한다."""
        data = self.data.buf[:self.size]  # Windows에서는 매핑이 페이지 단위로 반올림될 수 있다.
        pos %= len(data)
        first = min(len(buf), len(data)-pos)
        if write:
            data[pos:pos+first] = buf[:first]
            data[:len(buf)-first] = buf[first:]
        else:
            buf[:first] = data[pos:pos+first]
            buf[first:] = data[:len(buf)-first]

    def put(self, item, complete=False):
        # 이 애플리케이션의 두 자식 프로세스에만 이름을 전달한 공유 메모리다.
        # USB·네트워크에서 받은 바이트는 호스트가 파싱한 뒤 이 객체 안의 필드로만 들어간다.
        body = ForkingPickler.dumps(item)
        length = len(body) + _HEADER.size
        if length > self.size:
            raise ValueError('한 건이 공유 버퍼 전체 크기를 넘었습니다.')
        count = self.pending if complete else self.other
        with self.ready:
            while count.value >= self.capacity or self.tail.value - self.head.value + length > self.size:
                self.blocked.value = 1
                self.ready.wait()
            self.blocked.value = 0
            pos = self.tail.value
            self._transfer(pos, memoryview(_HEADER.pack(len(body), complete)), write=True)
            self._transfer(pos + _HEADER.size, body, write=True)
            self.tail.value += length
            count.value += 1
            self.peak.value = max(self.pending.value, self.peak.value)
            self.ready.notify()

    def get(self, timeout=.02):
        """제어 요청도 처리할 수 있게 유휴 시 TimeoutError를 반환한다. None은 정상 종료 표식이다."""
        with self.ready:
            if not self.ready.wait_for(lambda: self.head.value != self.tail.value, timeout):
                raise TimeoutError
            pos = self.head.value
            header = bytearray(_HEADER.size)
            self._transfer(pos, memoryview(header), write=False)
            size, complete = _HEADER.unpack(header)
            body = bytearray(size)
            self._transfer(pos + _HEADER.size, memoryview(body), write=False)
            self.head.value += size + _HEADER.size
            if self.head.value == self.tail.value:
                self.head.value = self.tail.value = 0
            count = self.pending if complete else self.other
            count.value -= 1
            self.busy.value = monotonic_ns()
            self.ready.notify()
        return ForkingPickler.loads(body)
