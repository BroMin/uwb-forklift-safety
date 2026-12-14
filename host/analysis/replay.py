"""원시 수신 로그 또는 측위 CSV에서 태그 좌표를 다시 계산하고 산포를 출력한다."""

import argparse
import csv
from pathlib import Path
import re
import sys

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from host.classes.tracker import Tracker
from host.common.binlog import read_header, read_records
from host.common.config import load_run_config
from host.common.constants import CNT_M
from host.common.positioning import position_spread, prepare_positioning
from host.common.protocol import process_position_report
from host.stages.loading import load_stage


RAW_PREFIX_RE = re.compile(r'^(?:\[[^\]]+\]\s+)?\[(RX[1-4])\]\s+')


def replay(path, delta, tag_k, slaves, estimate_xy, *, tag_mac=2):
    """측위 CSV의 좌표를 다시 계산해 산포를 출력하고 전체 좌표 배열 [m]을 반환한다.

    입력
        path (str | os.PathLike) — 측위 CSV 경로
        delta (float)            — 슬레이브 거리차 보정값 [m]
        tag_k (float | None)     — 왕복 측정량 보정값 [m]. None이면 저장된 d1을 쓴다.
        slaves (tuple[str, ...]) — 슬레이브 앵커 순서
        estimate_xy (callable)   — 마스터·슬레이브 순서의 거리 [m]로 (x, y) [m]를 구하는 함수
    """
    #[1]: 마스터 거리 열과 슬레이브 시각차 열 확인
    positions = []
    with open(path, encoding='utf-8-sig', newline='') as csv_file:
        rows = csv.DictReader(csv_file)
        distance_column = 'tof1' if tag_k is not None else 'd1'
        dt_columns      = [f'dt_{name}' for name in slaves]
        if not {distance_column, *dt_columns}.issubset(rows.fieldnames or ()):
            raise ValueError('CSV의 거리 또는 앵커 열이 현재 설정과 일치하지 않습니다.')

        #[2]: 앵커별 거리 복원과 좌표 계산
        for row in rows:
            if int(row.get("tag_mac") or 2) != tag_mac:
                continue
            try:
                d1 = float(row[distance_column])
                dt_counts = [float(row[column]) for column in dt_columns]
            except (ValueError, TypeError) as error:
                raise ValueError(f'CSV {rows.line_num}행의 거리 또는 시각차를 읽을 수 없습니다.') from error
            if tag_k is not None:
                d1 = (d1 - tag_k) / 2
            ranges_m  = np.array([d1] + [d1 + dt * CNT_M + delta for dt in dt_counts])
            positions.append(estimate_xy(ranges_m))

    #[3]: 중앙 좌표 기준 산포와 95백분위 거리
    return _summarize(positions, delta, tag_k)


def replay_raw(path, delta, tag_k, config, estimate_xy, *, synchronizer=None, tag_mac=2):
    """앵커가 받은 보고를 기록 순서대로 Tracker에 전달해 좌표 배열 [m]을 반환한다.

    입력
        path (str | os.PathLike) — 바이너리 로그 또는 앵커 이름을 포함한 원시 TXT 경로
        delta, tag_k (float)     — 슬레이브 거리차와 태그 왕복 측정량 보정값 [m]
        config (RunConfig)       — 기록할 때의 앵커 배치와 마스터·슬레이브 순서
        estimate_xy (callable)   — 앵커별 거리 [m]로 좌표를 계산하는 함수
        synchronizer (Synchronizer | None) — 로그에 적용할 동기화 모듈
    """
    #[1]: 호스트에 기록된 순서로 각 앵커의 장치 시각 복원
    tracker = Tracker(tag_k, delta, config, estimate_xy, synchronizer=synchronizer)
    positions = []
    for anchor, line in position_reports(Path(path)):
        process_position_report(anchor, line, tracker)
        positions.extend(fix[2:4] for mac, fix, _ in tracker.drain_tagged() if mac == tag_mac)

    #[2]: 좌표가 없는 로그는 수신한 보고 건수 표시
    if not positions:
        counts = tracker.stat
        raise ValueError(f'원시 로그에서 좌표를 계산하지 못했습니다 '
                         f"(TXTS {counts['txts']}, Sync {counts['sync']}, Blink {counts['tag']}).")
    return _summarize(positions, delta, tag_k)


def position_reports(path: Path):
    """path의 바이너리 로그 또는 기존 TXT에서 앵커 이름과 원시 보고를 순서대로 읽는다."""
    if path.suffix.lower() == '.binlog':
        with path.open('rb') as stream:
            read_header(stream)
            for _, record in read_records(stream, kinds={'report'}):
                if record.kind == 'report':
                    yield record.anchor, record.payload.decode('utf-8')
        return

    with path.open(encoding='utf-8-sig', errors='replace') as stream:
        for line in stream:
            prefix = RAW_PREFIX_RE.match(line)
            if prefix:
                yield prefix[1], line[prefix.end():].rstrip('\r\n')


def _summarize(positions, delta, tag_k):
    """positions (좌표 목록 [m])의 산포와 적용한 보정값 delta, tag_k [m]를 출력한다."""
    positions = np.asarray(positions)
    median_xy, mean_m, p95_m = position_spread(positions)
    k_text = f'  K={tag_k * 100:+.1f} cm' if tag_k is not None else ''
    print(f'재계산 {len(positions):,} 개   delta={delta * 100:+.1f} cm{k_text}')
    print(f'  중앙값 ({median_xy[0]:+.3f}, {median_xy[1]:+.3f}) m')
    print(f'  산포 {mean_m * 100:.1f} cm (이상치 5% 제거)  P95 {p95_m * 100:.1f} cm')
    return positions


def main():
    """입력 파일과 선택한 보정값으로 저장된 좌표를 다시 계산한다."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=Path, help='BINLOG, 측위 CSV 또는 앵커별 원시 수신 TXT')
    parser.add_argument('--tag-mac', type=int, default=2, help='재계산할 태그 MAC (기본 2)')
    parser.add_argument('--k', type=float, help='태그 왕복 측정량 보정값 [m] (기본 기록 설정)')
    parser.add_argument('--delta', type=float, help='슬레이브 거리차 보정값 [m] (기본 기록 설정)')
    parser.add_argument('--stage-config', type=Path, help='동기화·측위 모듈만 가져올 비교용 run.config')
    args = parser.parse_args()

    #[1]: 앵커 순서와 보정값 결정
    path = args.log.expanduser()
    suffix = path.suffix.lower()
    if suffix not in ('.binlog', '.csv', '.txt'):
        parser.error('BINLOG, 측위 CSV 또는 원시 수신 TXT를 지정하세요.')
    try:
        if suffix == '.binlog':
            with path.open('rb') as stream:
                config = read_header(stream)
        else:
            config = load_run_config()
        settings = load_run_config(args.stage_config).stages if args.stage_config is not None else config.stages
        positioner = load_stage(settings, 'positioning')
        tag_k, delta, estimate_xy = prepare_positioning(config, args.k, args.delta, positioner=positioner)

        #[2]: 파일 형식에 맞춰 좌표 재계산
        if suffix == '.csv':
            replay(path, delta, tag_k, config.slaves, estimate_xy, tag_mac=args.tag_mac)
        else:
            replay_raw(path, delta, tag_k, config, estimate_xy, tag_mac=args.tag_mac, synchronizer=load_stage(settings, 'synchronization'))
    except (OSError, csv.Error, ValueError, np.linalg.LinAlgError) as error:
        parser.exit(1, f'좌표 재계산 실패 ({path}): {error}\n')


if __name__ == '__main__':
    main()
