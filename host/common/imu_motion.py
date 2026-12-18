"""태그·앵커마다 독립적으로 가속도를 평활화하고 짧은 구간의 속력을 추정한다."""

from bisect import bisect_left, bisect_right
from collections import deque
from math import ceil, hypot
from operator import itemgetter
from statistics import median
from time import monotonic_ns

from ..filters.imu import ImuFilters

ZERO_SECONDS = .8
MAX_GAP_S = .25
MAX_MOTION_S = 3.
MG_TO_MPS2 = 9.80665 / 1000


def stationary_mean(samples):
    """최근 정지 후보 구간의 3축 평균 [mg]. 표본 부족이나 진동이 크면 None을 반환한다."""
    if len(samples) < 8:
        return None
    mean = tuple(sum(axis) / len(samples) for axis in zip(*samples))
    if not 800 <= hypot(*mean) <= 1200:
        return None
    for axis, center in zip(zip(*samples), mean):
        if sum((v-center)**2 for v in axis) > len(samples)*18**2:
            return None
    return mean


def recent_zero(rows, now):
    """실시간 영점 요청 직전의 연속된 약 1초를 검사한다. now는 호스트 시각 [s]."""
    if not rows or not 0 <= now - rows[-1]['wall_s'] <= MAX_GAP_S:
        return None
    batch = []
    newer = rows[-1]
    for row in reversed(rows):
        if newer['wall_s'] - row['wall_s'] > MAX_GAP_S:
            return None
        batch.append(row['xyz_mg'])
        if rows[-1]['wall_s'] - row['wall_s'] >= ZERO_SECONDS:
            return stationary_mean(batch)
        newer = row
    return None


class ImuMotion:
    """센서 하나의 상태. 영점에서 정지하고 짧은 이동 중 자세가 유지된다고 가정한다."""

    require_position_after_tilt = False

    def __init__(self, performance=None, filters=None):
        self.performance = performance
        self.filters = filters if filters is not None else ImuFilters()
        self.layers = self.filters.layers()
        self.source = "tag" if self.require_position_after_tilt else "anchor"
        self.wall = self.stamp = self.filtered = self.zero = None
        self.calibration = []
        self.elapsed = 0.
        self.expired = False

    def set_zero(self, xyz):
        """정지 평균 [mg]을 중력·바이어스 기준으로 삼고 적분 상태를 초기화한다."""
        self.zero = self.filtered = tuple(xyz)
        self.layers = self.filters.layers(self.zero)
        self.velocity = self.previous = (0., 0., 0.)
        self.moving = self.tilt = self.quiet = 0.
        self.expired = False
        self.calibration.clear()

    def update(self, row):
        """표본에 필터 가속도 [mg]와 속력 [m/s]을 추가한다. 원본 xyz_mg는 보존한다."""
        wall, stamp, raw = row['wall_s'], row.get('sample_us'), row['xyz_mg']
        dt = wall - self.wall if self.wall is not None else 0.
        if self.stamp is not None and type(stamp) is int and 0 <= dt <= MAX_GAP_S:
            dt = ((stamp - self.stamp) & 0xffffffff) / 1e6
        if self.wall is not None and not 0 <= dt <= MAX_GAP_S:
            self.__init__(self.performance, self.filters)
            dt = 0.
        self.wall, self.stamp = wall, stamp if type(stamp) is int else None

        if self.performance is not None:
            started = monotonic_ns()
        self.filtered = self.filters.process(self.layers, raw, dt, self.source, self.performance)
        row['xyz_filtered_mg'] = tuple(round(v, 1) for v in self.filtered)
        if self.performance is not None:
            filtered = monotonic_ns()
        row['speed_mps'] = self._speed(raw, dt)
        if self.performance is not None:
            finished = monotonic_ns()
            self.performance.observe(f'imu.{self.source}.filter', started, filtered)
            self.performance.observe(f'imu.{self.source}.speed', filtered, finished)

    def _speed(self, raw, dt):
        if self.expired:
            return None
        if self.zero is None:
            self.elapsed += dt
            self.calibration.append(raw)
            if self.elapsed < ZERO_SECONDS and len(self.calibration) < 512:
                return None
            zero = stationary_mean(self.calibration) if self.elapsed >= ZERO_SECONDS else None
            self.calibration.clear()
            self.elapsed = 0.
            if zero is None:
                return None
            self.set_zero(zero)
            return 0.

        #[2]: 큰 자세 변화나 장시간 적분은 신뢰할 수 없어 새 정지 기준을 기다린다.
        x, y, z = self.filtered
        ax, ay, az = x-self.zero[0], y-self.zero[1], z-self.zero[2]
        change = hypot(ax, ay, az)
        # 크기가 거의 그대로인데 방향만 계속 달라지면 완만한 기울기도 적분을 멈춘다.
        tilted = change > 40 and abs(hypot(x, y, z)-hypot(*self.zero)) < 20
        self.tilt = self.tilt + dt if tilted else 0.
        self.quiet = self.quiet + dt if change < 16 else 0.
        if self.moving or change >= 16:
            self.moving += dt
        if self.tilt >= (.15 if change > 200 else .75):
            self.zero = None
            self.expired = self.require_position_after_tilt
            return None
        if self.moving > MAX_MOTION_S:
            # 등속 이동 중인 장치를 정지로 오인하지 않도록 수동 영점을 기다린다.
            self.expired = True
            return None

        #[3]: 사다리꼴 적분. 가속도가 작아도 이미 속력이 있으면 등속 구간을 유지한다.
        factor = MG_TO_MPS2 * dt / 2
        vx, vy, vz = self.velocity
        self.velocity = (vx + (ax+self.previous[0])*factor,
                         vy + (ay+self.previous[1])*factor,
                         vz + (az+self.previous[2])*factor)
        self.previous = ax, ay, az
        speed = hypot(*self.velocity)
        if self.quiet >= .25 and speed < .08:
            self.velocity = (0., 0., 0.)
            self.moving = 0.
            return 0.
        return round(speed, 3)


class TagMotion(ImuMotion):
    """태그는 속력이 누적돼도 보드·상대 좌표·가속도가 함께 안정되면 영점을 복구한다."""

    require_position_after_tilt = True

    def __init__(self, performance=None, filters=None):
        super().__init__(performance, filters)
        self.recent = deque()
        self.next_check = 0.

    def set_zero(self, xyz):
        super().set_zero(xyz)
        self.recent.clear()

    def update_tag(self, row, points, anchors):
        """이 표본의 호스트 시각 [s]까지 확보한 보정 좌표 [m]와 앵커 IMU만 참조한다."""
        self.update(row)
        if self.performance is None:
            return self._auto_zero(row, points, anchors)
        started = monotonic_ns()
        self._auto_zero(row, points, anchors)
        self.performance.observe('imu.tag.zero', started, monotonic_ns())

    def _auto_zero(self, row, points, anchors):
        wall = row['wall_s']
        # 10 Hz에서도 정지 판정에 필요한 8개 이상의 표본을 모은다.
        span = .85 if row.get('sample_hz') == 10 else .55
        start, middle = wall-span, wall-span/2
        self.recent.append((wall, row['xyz_mg']))
        while self.recent[0][0] < start:
            self.recent.popleft()
        if not self.expired and (self.zero is None or self.moving < .3):
            return
        if wall < self.next_check or self.recent[0][0] > start+.11:
            return
        self.next_check = wall+.1
        zero = stationary_mean([xyz for _, xyz in self.recent])
        if zero is None:
            return

        #[1]: 일시적으로 멈춘 앵커 한 대나 오래된 영점으로 판단하지 않는다.
        for t in (start, middle, wall):
            speed = board_speed(anchors, t)
            if speed is None or speed > .04:
                return

        #[2]: 정지 후보 구간 전반과 후반의 평균 위치 및 산포를 확인한다.
        key = itemgetter(0)
        first = bisect_left(points, start, key=key)
        end = bisect_right(points, wall, key=key)
        if end-first < 6 or points[first][0] > start+.12 or points[end-1][0] < wall-.12:
            return
        previous = start
        sx = sy = square = early_x = early_y = 0.
        early = 0
        for i in range(first, end):
            t, x, y = points[i][:3]
            if t-previous > .15:
                return
            previous = t
            sx += x
            sy += y
            square += x*x+y*y
            if t < middle:
                early_x += x
                early_y += y
                early += 1
        count = end-first
        late = count-early
        if min(early, late) < 2 or square/count-(sx/count)**2-(sy/count)**2 > .09**2:
            return
        if hypot(early_x/early-(sx-early_x)/late, early_y/early-(sy-early_y)/late) > .045:
            return
        self.set_zero(zero)
        row['speed_mps'] = 0.
        row['auto_zero'] = True


def motion_mg(wall, tag_rows, anchors):
    """관측 시각 [s]까지 약 100 ms 동안 변한 필터 가속도의 크기 [mg]를 구한다."""
    def change(rows):
        key = itemgetter('wall_s')
        end = bisect_right(rows, wall, key=key)
        if not end:
            return None
        latest = rows[end-1]
        if wall-latest['wall_s'] > .15:
            return None
        before = bisect_right(rows, latest['wall_s']-.1, hi=end, key=key)
        if not before or latest['wall_s']-rows[before-1]['wall_s'] > .24:
            return None
        x, y, z = latest['xyz_filtered_mg']
        a, b, c = rows[before-1]['xyz_filtered_mg']
        return hypot(x-a, y-b, z-c)

    # 앵커 하나의 진동만으로는 보드 전체가 움직였다고 보지 않는다.
    changes = sorted(d for rows in anchors.values() if (d := change(rows)) is not None)
    return change(tag_rows), changes[1] if len(changes) >= 3 else None


def board_motion(anchors, wall):
    """속력 중앙값 [m/s]과 유효한 앵커가 3대 미만으로 줄어드는 호스트 시각 [s]을 구한다."""
    speeds = []
    times = []
    for rows in anchors.values():
        end = bisect_right(rows, wall, key=itemgetter('wall_s'))
        if end:
            row = rows[end-1]
            if wall-row['wall_s'] <= MAX_GAP_S and row.get('speed_mps') is not None:
                speeds.append(row['speed_mps'])
                times.append(row['wall_s'])
    if len(speeds) < 3:
        return None, None
    return round(median(speeds), 3), sorted(times)[-3] + MAX_GAP_S


def board_speed(anchors, wall):
    """같은 판에 고정된 앵커 중 최근 유효한 3대 이상에서 속력 중앙값 [m/s]을 구한다."""
    return board_motion(anchors, wall)[0]


def board_window(anchors, wall, since, span):
    """실시간·재생 공통 20 Hz 보드 속력 그래프. 이전 표본만 사용한다."""
    start = max(wall-span, since) if since is not None and since <= wall else wall-span
    return [dict(wall_s=i/20, speed_mps=board_speed(anchors, i/20))
            for i in range(ceil(start*20), int(wall*20)+1)]
