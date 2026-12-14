#!/usr/bin/env python3
"""기록한 좌표·IMU·CIR을 웹 브라우저에서 같은 시각으로 재생한다.

    python3 host/view_log.py
    python3 host/view_log.py data/logs/uwb_20261204_142500.binlog
"""

import argparse
import csv
from pathlib import Path
import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from host.classes.log_library import LogLibrary, LogPlayback
from host.classes.web_viewer import WebViewer, add_viewer_options
from host.common.config import RUN_CONFIG, RunConfig, load_startup_config
from host.common.constants import LOG_DIR


def build_parser() -> argparse.ArgumentParser:
    """재생할 로그 파일과 웹 화면의 실행 옵션을 정의한다."""
    parser = argparse.ArgumentParser(description='브라우저에서 좌표·IMU·CIR 로그를 재생합니다.')
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument('log', nargs='?', type=Path, help='재생할 BINLOG, 좌표 CSV 또는 센서 JSONL')
    selection.add_argument('--csv', type=Path, help='재생할 좌표 CSV')
    add_viewer_options(parser)
    return parser


def select_recording(library: LogLibrary, path: Path | None) -> tuple[str | None, LogPlayback | None]:
    """library에서 처음 표시할 기록의 ID와 재생 데이터를 반환한다. path를 생략하면 최신 기록을 고른다."""
    #[1]: 직접 지정한 파일
    if path is not None:
        selected = library.id_for(path)
        return selected, library.load(selected)

    #[2]: 최신 기록을 열 수 없으면 목록에서 선택하도록 안내
    selected = next((entry['id'] for entry in library.list_recordings() if entry['playable']), None)
    if selected is None:
        return None, None
    try:
        return selected, library.load(selected)
    except (OSError, ValueError, csv.Error) as error:
        print(f'최근 기록을 열 수 없습니다: {error}', file=sys.stderr)
        return None, None


def start_viewer(args: argparse.Namespace, config: RunConfig) -> WebViewer:
    """args의 로그 경로와 config의 기본 앵커 배치로 재생용 웹 서버를 시작한다."""
    #[1]: 로그 폴더와 초기 재생 기록
    path = args.log or args.csv
    if path is not None:
        path = path.expanduser().absolute()
    directory = path.parent if path is not None else Path(LOG_DIR)
    library = LogLibrary(directory, trail=args.trail, selected_path=path)
    selected, playback = select_recording(library, path)

    #[2]: 선택한 기록으로 웹 서버 시작
    viewer = WebViewer(config, port=args.port, span=args.span, trail=args.trail,
                       true_xy=args.true_xy, library=library, playback=playback,
                       recording_id=selected, live=False)
    viewer.start()
    return viewer


def wait_for_exit(viewer: WebViewer) -> None:
    """viewer의 접속 주소를 안내하고 종료할 때 웹 서버를 닫는다."""
    try:
        if viewer.playback is not None:
            print(f'로그 {viewer.playback.filename} · 재생 시간 {viewer.playback.duration:.2f}초')
        else:
            print(f'기록 폴더 {Path(LOG_DIR)} · 브라우저에서 기록을 선택하세요.')
        print(f'웹 뷰어 http://localhost:{viewer.port} · Ctrl+C로 종료', flush=True)
        viewer.wait()
    except KeyboardInterrupt:
        pass
    finally:
        viewer.close()


def main() -> None:
    """실행 옵션을 읽고 로그 재생 뷰어를 연다."""
    parser = build_parser()
    args = parser.parse_args()
    try:
        config = load_startup_config(RUN_CONFIG)
        if config is None:
            return
        viewer = start_viewer(args, config)
    except (OSError, ValueError, csv.Error) as error:
        parser.exit(1, f'로그 재생 시작 실패: {error}\n')
    wait_for_exit(viewer)


if __name__ == '__main__':
    main()
