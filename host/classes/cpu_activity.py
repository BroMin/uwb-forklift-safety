"""실행 중인 스레드가 사용한 논리 CPU를 짧은 시간 동안 기록한다."""

import ctypes
import sys
import time
from threading import Lock, local


def _cpu_sampler():
    """현재 스레드의 CPU 번호를 읽는 운영체제 함수를 준비한다."""
    try:
        if sys.platform == 'win32':
            sample = ctypes.WinDLL('kernel32').GetCurrentProcessorNumber
            sample.restype = ctypes.c_uint32
        elif sys.platform.startswith('linux'):
            sample = ctypes.CDLL(None).sched_getcpu
            sample.restype = ctypes.c_int
        else:
            return None
        sample.argtypes = []
        return sample
    except (AttributeError, OSError):
        return None


class CpuActivity:
    """여러 스레드에서 최근 1.25초간 실행된 논리 CPU 번호를 공유한다."""

    def __init__(self):
        self._sample = _cpu_sampler()
        self._seen = {}
        self._lock = Lock()

    def mark(self):
        """호출한 스레드의 현재 CPU 번호와 시각을 기록한다."""
        if self._sample is None:
            return
        try:
            cpu = self._sample()
        except (OSError, ValueError):
            return
        if cpu < 0:
            return
        with self._lock:
            self._seen[cpu] = time.perf_counter()

    def observations(self):
        """프로세스 간 공유하는 단조 시각으로 만료를 판정한다. 전송이 밀려도 과거 코어는 제외한다."""
        now = time.perf_counter()
        with self._lock:
            self._seen = {core: stamp for core, stamp in self._seen.items() if now - stamp <= 1.25}
            return self._seen.copy()

    def merge(self, observations):
        """USB·계산·신경망 프로세스가 보낸 코어별 실제 관측 시각을 합친다."""
        with self._lock:
            for core, stamp in observations.items():
                self._seen[core] = max(self._seen.get(core, stamp), stamp)

    def recent(self):
        return sorted(self.observations())


activity = CpuActivity()
_thread = local()


def mark_cpu():
    """실행 중인 작업 스레드마다 50 ms에 최대 한 번 현재 CPU를 확인한다."""
    now = time.perf_counter()
    if now >= getattr(_thread, 'next_sample', 0):
        _thread.next_sample = now + .05
        activity.mark()
