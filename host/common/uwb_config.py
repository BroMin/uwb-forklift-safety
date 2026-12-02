"""run.config의 통신 설정, 앵커 배치와 보정값을 읽고 검증한다."""

from dataclasses import dataclass
import json
import math
from pathlib import Path

from .constants import ANCHOR_ROLES
from .uwb_serial import unique_json_keys


RUN_CONFIG = Path(__file__).resolve().parents[2] / "run.config"


@dataclass(frozen=True)
class RunConfig:
    """실시간 측위와 분석 도구에서 사용하는 검증된 설정."""

    com_port: str
    device_group: str
    anchor_positions_m: dict[str, tuple[float, float]]
    master: str
    slaves: tuple[str, ...]
    ant_delay_m: float
    tag_k_m: float


def finite_number(value):
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def load_run_config(path=RUN_CONFIG):
    """파일을 읽고 포트, 앵커 역할, 수치 항목을 검증한다."""
    config = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=unique_json_keys)
    if not isinstance(config, dict):
        raise ValueError("설정은 JSON 객체여야 합니다.")
    com_port = config.get("com_port")
    device_group = config.get("device_group")
    if not isinstance(com_port, str) or com_port.strip().upper() not in ("J9", "J20"):
        raise ValueError("com_port에는 J9 또는 J20을 지정하세요.")
    if not isinstance(device_group, str) or not device_group.strip():
        raise ValueError("device_group에는 일련번호표의 그룹 코드명을 지정하세요.")

    # 앵커 위치는 미터 단위이고, 슬레이브 순서는 거리차와 CSV 열 순서에 쓰인다.
    positions = config.get("anchor_positions_m")
    if not isinstance(positions, dict) or set(positions) != ANCHOR_ROLES:
        raise ValueError("anchor_positions_m에는 RX1~RX4 좌표가 모두 필요합니다.")
    anchors = {}
    for name, coords in positions.items():
        if not isinstance(coords, list) or len(coords) != 2 or not all(map(finite_number, coords)):
            raise ValueError(f"{name}의 앵커 좌표에는 유한한 x, y 값을 지정하세요.")
        anchors[name] = tuple(coords)

    master = config.get("master")
    slaves = config.get("slaves")
    if not isinstance(master, str) or master not in anchors:
        raise ValueError("master에는 RX1~RX4 중 한 앵커를 지정하세요.")
    if (not isinstance(slaves, list) or len(slaves) != len(anchors) - 1
            or not all(isinstance(name, str) for name in slaves) or set(slaves) != set(anchors) - {master}):
        raise ValueError("slaves에는 master를 뺀 세 앵커를 순서대로 한 번씩 지정하세요.")

    # 두 보정값도 거리 단위 [m]로 저장한다.
    ant_delay, tag_k = config.get("ant_delay_m"), config.get("tag_k_m")
    if not finite_number(ant_delay) or not finite_number(tag_k):
        raise ValueError("ant_delay_m과 tag_k_m에는 유한한 숫자를 지정하세요.")

    return RunConfig(com_port.strip().upper(), device_group.strip(), anchors, master, tuple(slaves), ant_delay, tag_k)
