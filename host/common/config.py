"""run.config의 장치 그룹, 앵커 배치, 보정값과 저장 설정을 읽고 검증한다."""

from dataclasses import dataclass, field
import json
import math
from pathlib import Path

from .constants import ANCHOR_ROLES
from .serial import unique_json_keys
from .schedule import schedule_command


RUN_CONFIG = Path(__file__).resolve().parents[2] / "run.config"
DEFAULT_RUN_CONFIG = {
    "save_logs": True,
    "host_performance_monitor": True,
    "uwb_performance_monitor": False,
    "sync_period_ms": 20,
    "imu_sample_rate_hz": 400,
    "tag_delays_us": {"2": 2000},
    "device_group": "PI4",
    "stages": {
        "mode_setup": "host.stages.defaults:SkipModeSetup",
        "mode_check": "host.stages.defaults:StatModeCheck",
        "anchor_layout": "host.stages.defaults:FixedAnchorLayout",
        "synchronization": "host.stages.defaults:WindowSynchronizer",
        "positioning": "host.stages.defaults:LeastSquaresPositioner",
        "postprocessing": "host.stages.defaults:NoPostProcessing",
        "performance": "host.stages.defaults:ReportLatency",
        "logging": "host.stages.defaults:BinaryRecording"
    },
    "anchor_positions_m": {
        "RX1": [0.00, 0.00],
        "RX2": [0.00, -0.45],
        "RX3": [-0.50, -0.45],
        "RX4": [-0.50, 0.00]
    },
    "master": "RX1",
    "slaves": ["RX2", "RX3", "RX4"],
    "ant_delay_m": -0.296,
    "tag_k_m": -0.643
}


@dataclass(frozen=True)
class RunConfig:
    """실시간 측위와 분석 도구에서 사용하는 검증된 설정."""

    device_group: str
    anchor_positions_m: dict[str, tuple[float, float]]
    master: str
    slaves: tuple[str, ...]
    ant_delay_m: float
    tag_k_m: float
    save_logs: bool = True
    stages: dict[str, str] = field(default_factory=dict)
    host_performance_monitor: bool = True
    uwb_performance_monitor: bool = False
    sync_period_ms: int = 20
    imu_sample_rate_hz: int = 400
    tag_delays_us: dict[str, int] = field(default_factory=lambda: {"2": 2000})


def finite_number(value):
    """value (object)가 유한한 정수 또는 실수인지 확인한다."""
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def load_run_config(path: Path | None = None) -> RunConfig:
    """path의 설정을 검증한다. 분석 도구에서 경로를 생략하면 로컬 설정을 읽고 파일이 없으면 기본값을 적용한다."""
    try:
        source = (RUN_CONFIG if path is None else path).read_text(encoding="utf-8-sig")
    except FileNotFoundError:
        if path is not None:
            raise
        return parse_run_config(DEFAULT_RUN_CONFIG)
    config = json.loads(source, object_pairs_hook=unique_json_keys)
    return parse_run_config(config)


def load_startup_config(path: Path) -> RunConfig | None:
    """path의 실행 설정을 읽는다. 파일을 새로 만들면 재실행을 안내하고 None을 반환한다."""
    try:
        return load_run_config(path)
    except FileNotFoundError:
        default = json.dumps(DEFAULT_RUN_CONFIG, ensure_ascii=False, indent=4) + "\n"

    try:
        with path.open("x", encoding="utf-8", newline="\n") as stream:
            stream.write(default)
    except FileExistsError:
        return load_run_config(path)
    print(f"기본 실행 설정을 생성했습니다 ({path}). 설정을 확인한 뒤 프로그램을 다시 실행하세요.")
    return None


def parse_run_config(config: dict) -> RunConfig:
    """config에 담긴 앵커 배치·역할과 보정값을 검증한다."""
    if not isinstance(config, dict):
        raise ValueError("설정은 JSON 객체여야 합니다.")
    device_group = config.get("device_group")
    if not isinstance(device_group, str) or not device_group.strip():
        raise ValueError("device_group에는 일련번호표의 그룹 코드명을 지정하세요.")
    save_logs = config.get("save_logs", True)
    if type(save_logs) is not bool:
        raise ValueError("save_logs에는 true 또는 false를 지정하세요.")
    # 이전 run.config와 BINLOG의 이름도 읽는다. 두 이름이 함께 있으면 새 설정을 우선한다.
    host_performance_monitor = config.get("host_performance_monitor", config.get("analyze_performance", True))
    uwb_performance_monitor = config.get("uwb_performance_monitor", config.get("performance_monitor", False))
    if type(host_performance_monitor) is not bool:
        raise ValueError("host_performance_monitor에는 true 또는 false를 지정하세요.")
    if type(uwb_performance_monitor) is not bool:
        raise ValueError("uwb_performance_monitor에는 true 또는 false를 지정하세요.")
    period = config.get('sync_period_ms', 20)
    rate = config.get('imu_sample_rate_hz', 400)
    delays = config.get('tag_delays_us', {"2": 2000})
    schedule_command(1, period, rate, delays)
    stages = config.get("stages", {})
    if not isinstance(stages, dict) or any(not isinstance(name, str) or not isinstance(path, str)
                                          for name, path in stages.items()):
        raise ValueError("stages에는 단계 이름과 모듈경로:클래스 문자열을 지정하세요.")

    #[1]: 앵커 위치는 미터 단위이고, 슬레이브 순서는 거리차와 CSV 열 순서에 쓰인다.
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

    #[2]: 두 보정값도 거리 단위 [m]로 저장한다.
    ant_delay, tag_k = config.get("ant_delay_m"), config.get("tag_k_m")
    if not finite_number(ant_delay) or not finite_number(tag_k):
        raise ValueError("ant_delay_m과 tag_k_m에는 유한한 숫자를 지정하세요.")

    return RunConfig(device_group.strip(), anchors, master, tuple(slaves), ant_delay, tag_k, save_logs,
                     stages.copy(), host_performance_monitor, uwb_performance_monitor, period, rate, delays.copy())
