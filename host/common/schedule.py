"""Standard PHR에 들어가는 Sync 시간표와 태그 IMU 묶음의 공통 한계."""

from .telemetry import RATES, MAX_SAMPLES

MAX_SLOTS = (127 - 25) // 4
SCHEDULE_GAP_US = 100


def schedule_command(revision, period_ms, hz, delays):
    """MAC별 송신 지연 [µs]을 정렬하고 전체 시간표 명령을 반환한다."""
    if type(revision) is not int or not 1 <= revision <= 65535:
        raise ValueError('시간표 버전은 1~65535입니다.')
    if type(period_ms) is not int or not 1 <= period_ms <= 1000:
        raise ValueError('sync_period_ms는 1~1000 사이 정수여야 합니다.')
    if type(hz) is not int or hz not in (0, *RATES):
        raise ValueError('imu_sample_rate_hz는 0, 10, 25, 50, 100, 200, 400 중 하나입니다.')
    if period_ms * hz > (MAX_SAMPLES - 1)*1000:
        raise ValueError('Standard PHR의 IMU 여유분을 위해 주기당 13개 이하로 설정하세요.')
    if not isinstance(delays, dict) or not 1 <= len(delays) <= MAX_SLOTS:
        raise ValueError(f'tag_delays_us에는 1~{MAX_SLOTS}개 MAC이 필요합니다.')
    for mac, delay in delays.items():
        if not (isinstance(mac, str) and 1 <= len(mac) <= 5 and mac.isascii() and mac.isdecimal()
                and 2 <= int(mac) <= 65534 and str(int(mac)) == mac):
            raise ValueError('태그 MAC은 2~65534 사이의 10진 문자열이어야 합니다.')
        if type(delay) is not int or not 0 <= delay <= min(65535, period_ms*1000 - SCHEDULE_GAP_US):
            raise ValueError(f'지연 범위는 0~65535 µs이며 다음 Sync까지 {SCHEDULE_GAP_US} µs가 필요합니다.')
    parts = [f'SCHED {revision} {period_ms} {hz}']
    previous = None
    for mac, delay in sorted(delays.items(), key=lambda item: item[1]):
        if previous is not None and delay - previous < SCHEDULE_GAP_US:
            raise ValueError(f'태그 간격은 최소 {SCHEDULE_GAP_US} µs입니다.')
        parts.append(f'{mac}:{delay}')
        previous = delay
    return (' '.join(parts) + '\r').encode('ascii')
