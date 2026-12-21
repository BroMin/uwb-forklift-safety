"""실시간 웹 뷰어용 수신 호스트 상태. 그래프 수신 루프와 독립적으로 조회한다."""

import sys
import time
from pathlib import Path
from threading import Lock

from .cpu_activity import activity


def linux_cpu():
    """한 번 읽은 /proc/stat에서 전체와 논리 CPU별 누적·유휴 시간을 구한다 [tick]."""
    cpu, cores = None, {}
    with Path('/proc/stat').open() as stream:
        for line in stream:
            if not line.startswith('cpu'):
                break
            name, *fields = line.split()
            # guest, guest_nice는 user, nice에 이미 들어 있다.
            ticks = list(map(int, fields[:8]))
            pair = (sum(ticks), sum(ticks[3:5])) if len(ticks) >= 4 else None
            if name == 'cpu':
                cpu = pair
            elif name[3:].isdigit():
                cores[int(name[3:])] = pair
    return cpu, [cores.get(i) for i in range(max(cores, default=-1) + 1)]


def linux_memory():
    """Linux 시스템의 전체 RAM과 사용 가능한 RAM [B]을 반환한다."""
    fields = {}
    for line in Path('/proc/meminfo').read_text().splitlines():
        key, _, value = line.partition(':')
        if key in ('MemTotal', 'MemAvailable'):
            fields[key] = int(value.split()[0]) * 1024
    if len(fields) == 2:
        return fields['MemTotal'], fields['MemAvailable']


def cpu_temperature():
    """Pi CPU 또는 CPU 패키지의 센서값 [°C]만 사용한다."""
    for zone in Path('/sys/class/thermal').glob('thermal_zone*'):
        try:
            kind = (zone / 'type').read_text().strip().lower().replace('_', '-')
            if kind in ('cpu-thermal', 'cpu', 'x86-pkg-temp'):
                value = int((zone / 'temp').read_text()) / 1000
                if -50 <= value <= 150:
                    return value
        except (OSError, ValueError):
            continue


if sys.platform == 'win32':
    import ctypes as ct

    def windows_cpu():
        """Windows 전체의 누적 시간과 유휴 시간 [100 ns]을 읽는다."""
        idle, kernel, user = ct.c_uint64(), ct.c_uint64(), ct.c_uint64()
        if ct.windll.kernel32.GetSystemTimes(ct.byref(idle), ct.byref(kernel), ct.byref(user)):
            return kernel.value + user.value, idle.value

    def windows_cpu_cores():
        """Windows 논리 CPU별 누적 시간과 유휴 시간 [100 ns]을 읽는다."""
        class ProcessorTimes(ct.Structure):
            _fields_ = [('idle', ct.c_int64), ('kernel', ct.c_int64),
                        ('user', ct.c_int64), ('dpc', ct.c_int64),
                        ('interrupt', ct.c_int64), ('interrupt_count', ct.c_uint32)]

        # 일부 Windows 빌드는 구조체 크기의 정수 배수가 아닌 버퍼를 거부한다.
        from os import cpu_count
        stride = ct.sizeof(ProcessorTimes)
        size = stride * (cpu_count() or 1)
        for _ in range(3):
            buffer = ct.create_string_buffer(size)
            used = ct.c_ulong()
            result = ct.windll.ntdll.NtQuerySystemInformation(
                8, buffer, size, ct.byref(used))
            if result == 0:
                count = used.value // stride
                rows = (ProcessorTimes * count).from_buffer(buffer)
                return [(row.kernel + row.user, row.idle) for row in rows]
            if result & 0xffffffff != 0xc0000004:
                return []
            size = used.value if used.value and used.value != size else size * 2
        return []

    def windows_memory():
        """MEMORYSTATUSEX에서 물리 메모리 용량과 사용 가능한 양 [B]을 읽는다."""
        class MemoryStatus(ct.Structure):
            _fields_ = [('length', ct.c_uint32), ('load', ct.c_uint32),
                        ('total', ct.c_uint64), ('available', ct.c_uint64),
                        ('remaining', ct.c_uint64 * 5)]

        status = MemoryStatus()
        status.length = ct.sizeof(status)
        if ct.windll.kernel32.GlobalMemoryStatusEx(ct.byref(status)):
            return status.total, status.available

    class ProcessMemory(ct.Structure):
        _fields_ = [('size', ct.c_uint32), ('faults', ct.c_uint32),
                    ('peak', ct.c_size_t), ('working_set', ct.c_size_t),
                    ('remaining', ct.c_size_t * 6)]

    def windows_rss():
        """현재 프로세스의 작업 집합 크기 [B]를 읽는다."""
        memory = ProcessMemory()
        size = ct.sizeof(memory)
        if ct.windll.psapi.GetProcessMemoryInfo(ct.c_void_p(-1), ct.byref(memory), size):
            return memory.working_set


def process_rss():
    """현재 실행 중인 프로세스의 상주 메모리 [B]."""
    if sys.platform == 'win32':
        return windows_rss()
    if sys.platform.startswith('linux'):
        from .performance_monitor import rss_bytes
        return rss_bytes()


class SystemStatus:
    """클라이언트가 공유하는 CPU 차분 기준과 1초간의 호스트 측정값."""

    def __init__(self):
        self.lock = Lock()
        self.previous = None
        self.latest = None
        self.previous_cores = []
        self.worker_rss = 0
        self.worker_samples = None
        self.previous_roles = {}

    def snapshot(self):
        """시스템 자원, 역할별 CPU와 프로그램 합계를 반환한다. 결측값은 None이다."""
        with self.lock:
            workers = self.worker_samples
            now = time.monotonic()
            if self.previous and now - self.previous[0] < 1:
                return self.latest

            #[1]: 지원하지 않는 장치에서는 해당 항목만 비운다.
            cpu = ram = rss = temperature = None
            cores = []
            if sys.platform == 'win32':
                cpu, ram, rss = windows_cpu(), windows_memory(), windows_rss()
                try:
                    cores = windows_cpu_cores()
                except (OSError, AttributeError):
                    pass
            elif sys.platform.startswith('linux'):
                from .performance_monitor import rss_bytes
                try:
                    cpu, cores = linux_cpu()
                except (OSError, ValueError):
                    pass
                try:
                    ram = linux_memory()
                except (OSError, ValueError, IndexError):
                    pass
                rss, temperature = rss_bytes(), cpu_temperature()

            #[2]: 패널을 오래 닫았다가 열면 새 기준부터 다시 잰다.
            # 자식은 IPC 도착 시각 대신 각 프로세스가 CPU 시간을 읽은 시각을 기준으로 한다.
            samples = dict(workers or {})
            samples['output' if workers is not None else 'host'] = (now, time.process_time())
            role_pct = {}
            for role, sample in samples.items():
                previous = self.previous_roles.get(role)
                value = None
                if sample and previous:
                    elapsed = sample[0] - previous[0]
                    delta = sample[1] - previous[1]
                    if (0 < elapsed <= 3 and 0 <= now - sample[0] <= 3
                            and self.previous and now - self.previous[0] <= 3 and delta >= 0):
                        value = round(100 * delta / elapsed, 1)
                role_pct[role] = value
            self.previous_roles = samples
            if rss is not None:
                rss += self.worker_rss
            total_pct = None
            cores_pct = [None] * len(cores)
            if self.previous:
                last, prev_cpu = self.previous
                if now - last <= 3:
                    for index, current in enumerate(cores):
                        previous = self.previous_cores[index] if index < len(self.previous_cores) else None
                        if current and previous:
                            total, idle = current[0] - previous[0], current[1] - previous[1]
                            if total > 0 and 0 <= idle <= total:
                                cores_pct[index] = round(100 * (total - idle) / total, 1)
                    if cpu and prev_cpu:
                        total, idle = cpu[0] - prev_cpu[0], cpu[1] - prev_cpu[1]
                        if total > 0 and 0 <= idle <= total:
                            total_pct = round(100 * (total - idle) / total, 1)
            process_pct = None if None in role_pct.values() else round(sum(role_pct.values()), 1)
            self.previous = now, cpu
            self.previous_cores = cores
            ids = [i for i in activity.recent() if 0 <= i < len(cores)]
            self.latest = dict(cpu_pct=total_pct, cpu_cores_pct=cores_pct, active_cpu_ids=ids, cpu_temp_c=temperature,
                               ram_total=ram[0] if ram else None,
                               ram_used=ram[0] - ram[1] if ram else None,
                               process_cpu_pct=process_pct, process_cpu_by_role=role_pct, process_rss=rss)
            return self.latest
