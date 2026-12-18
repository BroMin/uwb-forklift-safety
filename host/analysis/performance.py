"""계측 실행 폴더들을 순서대로 비교한다. python -m host.analysis.performance 기준폴더 변경폴더 ..."""

import argparse
import csv
import json
from pathlib import Path
import sys

from host.classes.performance_monitor import export_metrics


def compare(paths):
    """각 summary.csv의 평균·P99·최대와 최초 및 직전 실행 대비 평균 감소율을 낸다."""
    baseline, previous = {}, {}
    for index, folder in enumerate(paths):
        if not (folder / 'summary.csv').exists():
            export_metrics(folder)
        config = json.loads((folder / 'config.json').read_text(encoding='utf8'))
        with (folder / 'summary.csv').open(encoding='utf8') as stream:
            current = {}
            for row in csv.DictReader(stream):
                key = row['role'], row['metric']
                if not key[1].endswith('_us'):
                    continue
                avg = float(row['mean'])
                current[key] = avg
                gains = [round(100 * (1 - avg / src[key]), 3) if src.get(key) else ''
                         for src in (baseline, previous)]
                counts = config.get('counts', {}).get(key[0], {})
                yield (folder.name, *key, row['count'], avg, row['p95'], row['p99'], row['p99.9'], row['max'],
                       *gains, counts.get('drops', 0), counts.get('queue_fail', 0),
                       config.get('ack', {}).get(key[0], ''))
        if index == 0:
            baseline = current
        previous = current


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('runs', type=Path, nargs='+')
    args = parser.parse_args()
    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow('run role metric count mean p95 p99 p99.9 max gain_baseline_pct gain_previous_pct '
                    'monitor_drops queue_fail ack'.split())
    writer.writerows(compare(args.runs))
