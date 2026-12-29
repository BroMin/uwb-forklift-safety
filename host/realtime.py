#!/usr/bin/env python3
"""J20으로 앵커 보고와 CIR을 받아 실시간 웹 화면을 갱신한다.

    python3 host/realtime.py
    python3 host/realtime.py --port 8000
    python3 host/realtime.py --k -0.5885 --delta -0.268
"""

import argparse
from dataclasses import replace
from pathlib import Path
import sys
import time

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from host.classes.web_viewer import add_viewer_options
from host.common.config import RUN_CONFIG, load_startup_config
from host.common.constants import PI_GROUPS
from host.stages.pipeline import start_realtime


def build_parser() -> argparse.ArgumentParser:
    """실시간 측위의 장치 그룹, 거리 보정과 웹 표시 옵션을 정의한다."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--mode', type=int, choices=PI_GROUPS, help='장치 그룹 선택 (1=PI5, 2=PI4)')
    parser.add_argument('--k', type=float, help='태그 안테나 지연 [m], 기본 run.config의 tag_k_m')
    parser.add_argument('--delta', type=float, help='마스터 안테나 지연 [m], 기본 run.config의 ant_delay_m')
    parser.add_argument('--execution', choices=('threads', 'processes'), default=None,
                        help='실행 구조 (threads 또는 processes, 기본값은 run.config의 multi_processing)')
    parser.add_argument('--quiet', action='store_true', help='좌표 줄 출력 생략')
    parser.add_argument('--device-metadata', type=Path, help='미리 확인한 장치별 설정 JSON')
    add_viewer_options(parser)
    return parser


def main():
    """실행 설정을 확인하고 실시간 측위 세션을 시작한다."""
    started_ns = time.monotonic_ns()
    #[1]: 실행 옵션과 측위 설정
    parser = build_parser()
    args = parser.parse_args()
    try:
        config = load_startup_config(RUN_CONFIG, update_missing=True)
    except (OSError, ValueError, np.linalg.LinAlgError) as error:
        parser.exit(1, f'실행 설정 읽기 실패 ({RUN_CONFIG}): {error}\n')
    if config is None:
        return

    if args.execution is None:
        args.execution = 'processes' if config.multi_processing else 'threads'
    else:
        config = replace(config, multi_processing=args.execution == 'processes')

    #[2]: 실시간 수신·기록·표시
    try:
        start_realtime(args, config, started_ns)
    except ImportError:
        parser.exit(2, 'pyserial이 필요합니다. python3 -m pip install pyserial\n')
    except (OSError, RuntimeError, ValueError, np.linalg.LinAlgError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
