"""앵커와 호스트의 실행 정보를 수집하고 STAT 응답만 관찰한다."""

import json
from pathlib import Path
import platform
import re
import subprocess

from .serial import is_tag_role


STATUS_HEADER = re.compile(r'JS([0-9a-fA-F]{4})(?=\{"(?:Info|RX Events)":\{)')
MAX_STATUS = 4096


def read_device_metadata(path: Path | None) -> dict:
    """path의 JSON에서 실험 전에 읽어 둔 장치별 설정을 가져온다."""
    if path is None:
        return {}
    with path.expanduser().open(encoding='utf-8-sig') as stream:
        data = json.load(stream)
    if not isinstance(data, dict) or any((role not in ('RX1', 'RX2', 'RX3', 'RX4') and not is_tag_role(role))
                                          or not isinstance(settings, dict) for role, settings in data.items()):
        raise ValueError('장치 설정은 RX1~RX4 또는 태그(TAG, TAG1 등) 이름별 JSON 객체여야 합니다.')
    return data


def host_metadata() -> dict:
    """기록을 만든 호스트의 Python 버전, 운영체제와 확인 가능한 Git 상태를 반환한다."""
    data = {'python': platform.python_version(), 'system': platform.system(),
            'git_commit': None, 'git_dirty': None}
    root = Path(__file__).resolve().parents[2]
    try:
        commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, stderr=subprocess.DEVNULL,
                                         timeout=1, text=True)
        data['git_commit'] = commit.strip()
        status = subprocess.check_output(['git', 'status', '--porcelain', '--untracked-files=normal'],
                                         cwd=root, stderr=subprocess.DEVNULL, timeout=1, text=True)
        data['git_dirty'] = bool(status.strip())
    except (OSError, subprocess.SubprocessError):
        pass
    return data


class DeviceStatus:
    """수신 흐름을 유지하면서 STAT·LSTAT의 여러 줄 JSON을 복원한다."""

    def __init__(self):
        """STAT 헤더까지 기다릴 수 있게 응답 버퍼를 비운다."""
        self.expected = 0
        self.buffer = b''

    def feed(self, line: str) -> dict | None:
        """J20 수신 보고 line을 관찰하고 상태 또는 카운터 JSON 응답을 반환한다."""
        match = STATUS_HEADER.search(line)
        if match:
            self.expected = int(match[1], 16)
            self.buffer = line[match.end():].encode('utf-8')
            if self.expected > MAX_STATUS:
                self.expected = 0
        elif self.expected:
            if line.startswith(('JS', 'TXTS:', 'CIR:')):
                return None
            self.buffer += line.encode('utf-8')
        if not self.expected:
            return None
        if len(self.buffer) < self.expected:
            self.buffer += b'\r\n'
            if len(self.buffer) < self.expected:
                return None

        payload = self.buffer[:self.expected]
        self.expected = 0
        self.buffer = b''
        try:
            data = json.loads(payload)
        except (UnicodeError, ValueError):
            return None
        if isinstance(data, dict):
            for key in ('Info', 'RX Events'):
                if isinstance(data.get(key), dict):
                    return {key: data[key]}
        return None
