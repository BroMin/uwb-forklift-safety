#!/usr/bin/env python3
"""바이너리 로그에서 고른 데이터 종류·앵커·시간 범위만 CSV로 내보낸다."""

import argparse
from contextlib import contextmanager
import csv
from dataclasses import asdict
from itertools import count
import json
import math
from pathlib import Path
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from host.common.binlog import (
    cir_fields, fix_fields, ground_truth_fields, iq_samples, read_header, read_log_header,
    read_records, report_kind, sensor_fields,
)
from host.common.constants import LOG_DIR
from host.common.protocol import LINE_RE, TXTS_RE, frame_sync_id


TYPES = ('fix', 'imu', 'anchor_imu', 'cir', 'txts', 'lstn', 'raw', 'ground_truth', 'device', 'counters', 'view')
ANCHORS = ('RX1', 'RX2', 'RX3', 'RX4')


def build_parser() -> argparse.ArgumentParser:
    """입력 파일, CSV 경로와 종류·앵커·경과 시간 필터를 정의한다."""
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('log', nargs='?', type=Path, help='BINLOG 경로 또는 data/logs의 파일명')
    source.add_argument('--file', type=Path, help='BINLOG 경로 또는 data/logs의 파일명')
    source.add_argument('--list', action='store_true', help='data/logs의 바이너리 로그 목록 표시')
    parser.add_argument('--kind', '--type', nargs='+', type=str.lower, choices=TYPES, help='내보낼 데이터 종류')
    parser.add_argument('--anchor', nargs='+', type=str.upper, choices=ANCHORS, help='내보낼 앵커')
    parser.add_argument('--start', '--from', type=float, default=0, help='로그 시작 기준 시작 시간 [초]')
    parser.add_argument('--end', '--to', type=float, default=math.inf, help='로그 시작 기준 끝 시간 [초]')
    parser.add_argument('--output', '-o', type=Path, help='출력 CSV 경로')
    parser.add_argument('--metadata', action='store_true', help='실행 설정과 장치 정보를 JSON으로 표시')
    return parser


def choose_log(path: Path | None, *, list_only: bool = False) -> Path | None:
    """파일을 직접 지정하거나 기록 폴더의 번호 목록에서 하나를 선택한다."""
    if path is not None:
        path = path.expanduser()
        return LOG_DIR / path if path.parent == Path('.') and not path.is_file() else path

    #[1]: 최근에 시작한 로그부터 표시
    paths = sorted(LOG_DIR.glob('*.binlog'), reverse=True)
    if not paths:
        print(f'바이너리 로그가 없습니다. {LOG_DIR}')
        return None
    for number, candidate in enumerate(paths, 1):
        print(f'[{number}] {candidate.name}')
    if list_only:
        return None

    #[2]: 번호 하나를 선택하고 Enter로 취소
    while True:
        selection = input('변환할 번호 (Enter로 종료) > ').strip()
        if not selection:
            return None
        if selection.isascii() and selection.isdecimal() and len(selection) <= len(str(len(paths))):
            number = int(selection)
            if 1 <= number <= len(paths):
                return paths[number - 1]
        print('목록에 있는 번호를 입력하세요.')


@contextmanager
def create_csv(source: Path, output: Path | None):
    """새 CSV를 열고 변환 실패 시 생성 중이던 파일만 정리한다."""
    if output is None:
        for index in count():
            suffix = '' if index == 0 else f'_{index}'
            path = source.with_name(f'{source.stem}{suffix}.csv')
            try:
                stream = path.open('x', encoding='utf-8', newline='')
            except FileExistsError:
                continue
            break
    else:
        path = output.expanduser()
        stream = path.open('x', encoding='utf-8', newline='')
    try:
        with stream:
            yield path, stream
    except BaseException:
        path.unlink(missing_ok=True)
        raise


def csv_columns(kinds: set[str]) -> list[str]:
    """선택한 레코드의 상세 열을 공용 시각·종류·앵커 열 뒤에 붙인다."""
    fields = ['wall', 'elapsed_s', 'recorded_mono_ns', 'kind', 'anchor', 'seq', 'rx_ts40']
    if 'fix' in kinds:
        fields += ['x', 'y', 'd1', 'tof1', 'k', 'delta']
        fields += [f'{kind}_{anchor}' for kind in ('dt', 'rsl') for anchor in ANCHORS]
        fields += ['x_no_prediction', 'y_no_prediction', 'd1_no_prediction', 'z', 'z_no_prediction',
                   'positioning_mode', 'anchor_height_m', 'tag_height_m', 'height_side', 'positioning_revision']
    if 'ground_truth' in kinds:
        fields += [axis for axis in ('x', 'y', 'z') if axis not in fields]
    if kinds.intersection(('fix', 'imu', 'cir', 'lstn', 'view')):
        fields.append('tag_mac')
    if kinds.intersection(('imu', 'anchor_imu')):
        fields += ['sample_seq', 'sample_us', 'sample_hz', 'dropped']
        fields += ['ax_mg', 'ay_mg', 'az_mg']
    if 'cir' in kinds:
        fields += ['sample', 'i', 'q', 'first_path_sample']
    if kinds.intersection(('cir', 'lstn')):
        fields += ['rsl_dbm', 'fsl_dbm']
    if kinds.intersection(('txts', 'lstn', 'raw')):
        fields += ['report']
    if kinds.intersection(('txts', 'lstn')):
        fields += ['sync_id']
    if 'txts' in kinds:
        fields += ['tx_ts40']
    if kinds.intersection(('device', 'counters', 'view')):
        fields += ['details']
    return fields


def csv_rows(record, config, base: dict):
    """레코드를 CSV 행으로 펼친다. CIR은 표본 하나를 한 행에 저장한다."""
    if record.kind == 'fix':
        fields = fix_fields(record, config)
        fields.pop('wall')
        if settings := fields.pop('positioning', None):
            fields.update(positioning_mode=settings['mode'], anchor_height_m=settings['anchor_height_m'],
                          tag_height_m=settings['tag_height_m'], height_side=settings['height_side'],
                          positioning_revision=settings['revision'])
        yield base | fields
    elif record.kind == 'ground_truth':
        yield base | ground_truth_fields(record)
    elif record.kind in ('device', 'counters', 'view'):
        if record.kind == 'view':
            base = dict(base, tag_mac=record.tag_mac)
        yield dict(base, details=record.payload.decode('utf-8'))
    elif record.kind in ('imu', 'anchor_imu'):
        imu = sensor_fields(record)
        base.update({k: imu[k] for k in ('tag_mac', 'sample_seq', 'sample_us', 'sample_hz', 'dropped') if k in imu})
        ax, ay, az = imu['xyz_mg']
        yield dict(base, seq=imu['blink_seq'], rx_ts40=imu['rx_ts40'], ax_mg=ax, ay_mg=ay, az_mg=az)
    else:
        seq, ts, window, _ = cir_fields(record.payload)
        base = dict(base, seq=seq, rx_ts40=ts, tag_mac=record.tag_mac)
        if window:
            base.update(first_path_sample=window['fp_index_q6'] / 64, rsl_dbm=window['rsl_cdbm'] / 100,
                        fsl_dbm=window['fsl_cdbm'] / 100)
        for index, (i, q) in enumerate(iq_samples(record.payload), start=window.get('sample_start', 0)):
            yield dict(base, sample=index, i=i, q=q)


def report_row(line: str, kind: str, base: dict) -> dict:
    """원문은 보존하면서 TXTS·LSTN의 장치 시각과 번호를 CSV 열에 적는다."""
    row = dict(base, kind=kind, report=line)
    if kind == 'txts' and (match := TXTS_RE.search(line)):
        row.update(seq=int(match['seq'], 16), tx_ts40=int(match['ts'], 16))
        if match['sync_id'] is not None:
            row['sync_id'] = int(match['sync_id'], 16)
    elif kind == 'lstn' and (match := LINE_RE.search(line)):
        row.update(rx_ts40=int(match['ts'], 16), rsl_dbm=float(match['rsl']), fsl_dbm=float(match['fsl']))
        parts = match['lstn'].split(',')
        if len(parts) > 2:
            try:
                row['seq'] = int(parts[2], 16)
                frame = [int(part, 16) for part in parts]
                if len(frame) >= 9 and 2 <= (mac := frame[7] | frame[8] << 8) < 65535:
                    row['tag_mac'] = mac
                sync_id = frame_sync_id(frame)
                if sync_id is not None:
                    row['sync_id'] = sync_id
            except ValueError:
                pass
    return row


def inspect_metadata(source: Path) -> dict:
    """source의 헤더와 앵커별로 받은 실제 상태·카운터를 읽는다."""
    devices = {}
    with source.open('rb') as stream:
        config, session = read_log_header(stream)
        for _, record in read_records(stream, kinds={'device'}):
            if record.kind == 'device':
                devices.setdefault(record.anchor, {}).update(json.loads(record.payload))
    return {'config': asdict(config), 'metadata': session, 'device_responses': devices}


def convert(source: Path, output: Path | None, kinds: set[str], anchors: set[str],
            start: float, end: float) -> tuple[Path, int]:
    """BINLOG에서 지정한 조건을 만족하는 레코드를 CSV에 쓰고 경로와 행 수를 반환한다."""
    #[1]: 필터에 맞춰 디코딩할 레코드 종류를 제한
    reports = kinds.intersection(('txts', 'lstn', 'raw'))
    record_kinds = kinds.intersection(('fix', 'imu', 'anchor_imu', 'cir', 'ground_truth', 'device', 'counters', 'view'))
    if reports:
        record_kinds.add('report')
    with source.open('rb') as input_stream:
        config = read_header(input_stream)
        origin = None
        rows_written = 0

        #[2]: 같은 시간 범위에서 필요한 앵커·종류만 CSV로 내보내기
        with create_csv(source, output) as (destination, stream):
            writer = csv.DictWriter(stream, fieldnames=csv_columns(kinds))
            writer.writeheader()
            for _, record in read_records(input_stream, kinds=record_kinds):
                if origin is None:
                    origin = record.wall
                if not origin + start <= record.wall <= origin + end:
                    continue
                if anchors and record.anchor not in anchors:
                    continue
                kind = record.kind
                base = dict(wall=record.wall, elapsed_s=record.wall - origin, recorded_mono_ns=record.recorded_mono_ns,
                            kind=kind, anchor=record.anchor)
                if kind == 'report':
                    if reports:
                        line = record.payload.decode('utf-8')
                        kind = report_kind(line)
                        if kind in kinds:
                            writer.writerow(report_row(line, kind, base))
                            rows_written += 1
                elif kind in kinds:
                    for row in csv_rows(record, config, base):
                        writer.writerow(row)
                        rows_written += 1
    return destination, rows_written


def main() -> int:
    """변환할 로그를 선택하고 지정한 범위만 내보낸다."""
    parser = build_parser()
    args = parser.parse_args()
    if not math.isfinite(args.start) or not 0 <= args.start <= args.end:
        parser.error('시간 범위는 0 <= 시작 <= 끝이어야 합니다.')
    try:
        source = choose_log(args.log or args.file, list_only=args.list)
        if source is None:
            return 0
        if args.metadata:
            print(json.dumps(inspect_metadata(source), ensure_ascii=False, indent=2))
            return 0
        output, rows = convert(source, args.output, set(args.kind or TYPES), set(args.anchor or ()),
                               args.start, args.end)
    except (OSError, ValueError, csv.Error) as error:
        parser.exit(1, f'CSV 변환 실패: {error}\n')
    except (EOFError, KeyboardInterrupt):
        return 130
    print(f'CSV {output} · {rows:,}행')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
