"""run.config의 장치 그룹, 앵커 배치, 보정값과 저장 설정을 읽고 검증한다."""

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory

from ..classes.zone import DEFAULT_RADII_M, make_zones
from .constants import ANCHOR_ROLES
from .serial import unique_json_keys
from .schedule import schedule_command


RUN_CONFIG = Path(__file__).resolve().parents[2] / "run.config"
DEFAULT_RUN_CONFIG = {
    "detection_radii_m": list(DEFAULT_RADII_M),
    "positioning_mode": "2D",
    "anchor_height_m": 2.0,
    "tag_height_m": 1.0,
    "height_side": "below",
    "multi_processing": True,
    "nn_process": True,
    "dynamic_delay_control": True,
    "led_matrix": False,
    "save_logs": True,
    "print_log_console": True,
    "save_performance_logs": False,
    "host_performance_monitor": True,
    "uwb_performance_monitor": False,
    "sync_period_ms": 20,
    "imu_sample_rate_hz": 400,
    "tag_delays_us": {"2": 2000},
    "device_group": "PI4",
    "imu_filters": ["low_pass.py", "median.py", "moving_average.py"],
    "neural_networks": ["cnn_nlos.py", "cae_nlos.py"],
    "filters": ["signal_quality.py", "range_kalman.py", "range_imu_kalman.py", "cir_wls.py",
                "nlos_wls.py", "range_ekf.py", "kalman.py", "imu_kalman.py"],
    "stages": {
        "mode_setup": "host.stages.defaults:SkipModeSetup",
        "mode_check": "host.stages.defaults:StatModeCheck",
        "anchor_layout": "host.stages.defaults:FixedAnchorLayout",
        "synchronization": "host.stages.defaults:WindowSynchronizer",
        "solver": "host.stages.defaults:LeastSquaresSolver",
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
    save_performance_logs: bool = False
    filters: list[str] = field(default_factory=list)
    imu_filters: list[str] = field(default_factory=lambda: DEFAULT_RUN_CONFIG["imu_filters"].copy())
    neural_networks: list[str] = field(default_factory=list)
    multi_processing: bool = True
    nn_process: bool = True
    led_matrix: bool = False
    print_log_console: bool = True
    dynamic_delay_control: bool = True
    detection_radii_m: tuple[float, ...] = DEFAULT_RADII_M
    positioning_mode: str = "2D"
    anchor_height_m: float = 2.0
    tag_height_m: float = 1.0
    height_side: str = "below"


def finite_number(value):
    """value (object)가 유한한 정수 또는 실수인지 확인한다."""
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def positioning_options(values):
    """실행 파일과 실시간 설정에서 측위 방식과 지면 기준 높이 [m]를 검증한다."""
    mode = values.get("positioning_mode", DEFAULT_RUN_CONFIG["positioning_mode"])
    side = values.get("height_side", DEFAULT_RUN_CONFIG["height_side"])
    if mode not in ("2D", "2.5D", "3D"):
        raise ValueError("측위 모드는 2D, 2.5D, 3D 중 하나여야 합니다.")
    if side not in ("below", "above"):
        raise ValueError("태그 방향은 below 또는 above여야 합니다.")
    options = dict(positioning_mode=mode, height_side=side)
    for key in ("anchor_height_m", "tag_height_m"):
        height = values.get(key, DEFAULT_RUN_CONFIG[key])
        if not finite_number(height) or height < 0 or height > 1e6:
            raise ValueError(f"{key}에는 0~1,000,000 m 사이의 높이를 입력하세요.")
        options[key] = float(height)
    return options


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


def load_startup_config(path: Path, *, update_missing: bool = False) -> RunConfig | None:
    """실행 설정을 읽고 요청 시 누락된 선택 항목을 보충한다. 최초 생성 시에는 재실행을 안내한다."""
    try:
        source = path.read_text(encoding="utf-8-sig")
    except FileNotFoundError:
        default = json.dumps(DEFAULT_RUN_CONFIG, ensure_ascii=False, indent=4) + "\n"
        try:
            with path.open("x", encoding="utf-8", newline="\n") as stream:
                stream.write(default)
        except FileExistsError:
            return load_run_config(path)
        print(f"기본 실행 설정을 생성했습니다 ({path}). 설정을 확인한 뒤 프로그램을 다시 실행하세요.")
        return None

    # 필수 배치와 보정값을 먼저 검증하고, 이전 계측 키의 값도 그대로 이어받는다.
    raw = json.loads(source, object_pairs_hook=unique_json_keys)
    config = parse_run_config(raw)
    if not update_missing:
        return config
    updated = DEFAULT_RUN_CONFIG | raw
    updated.pop("execution", None)
    updated.pop("auto_skip", None)
    updated["dynamic_delay_control"] = config.dynamic_delay_control
    updated["multi_processing"] = config.multi_processing
    updated["host_performance_monitor"] = config.host_performance_monitor
    updated["uwb_performance_monitor"] = config.uwb_performance_monitor
    updated["filters"] = config.filters
    # stages는 단계별로 보충한다. tag_delays_us는 사용자가 지정한 태그 목록을 유지한다.
    updated["stages"] = DEFAULT_RUN_CONFIG["stages"] | config.stages
    if updated == raw:
        return config
    config = parse_run_config(updated)
    content = json.dumps(updated, ensure_ascii=False, indent=4, allow_nan=False) + "\n"

    # 같은 파일시스템에서 쓰기를 마친 뒤 교체해 저장 실패 시에도 원본을 유지한다.
    target = path.resolve()
    try:
        with TemporaryDirectory(dir=target.parent, prefix=".run.config.") as directory:
            temporary = Path(directory) / target.name
            temporary.write_text(content, encoding="utf-8")
            shutil.copymode(target, temporary)
            if target.read_text(encoding="utf-8-sig") != source:
                raise ValueError("실행 중 설정 파일이 변경됐습니다. 다시 실행하세요.")
            temporary.replace(target)
    except OSError as error:
        print(f"설정 변경을 이번 실행에만 적용합니다. 저장 실패 ({path}) {error}", file=sys.stderr)
    else:
        print(f"실행 설정을 갱신했습니다 ({path}).")
    return config


def parse_run_config(config: dict) -> RunConfig:
    """config에 담긴 앵커 배치·역할과 보정값을 검증한다."""
    if not isinstance(config, dict):
        raise ValueError("설정은 JSON 객체여야 합니다.")
    zones = make_zones(config.get("detection_radii_m", DEFAULT_RADII_M))
    device_group = config.get("device_group")
    if not isinstance(device_group, str) or not device_group.strip():
        raise ValueError("device_group에는 일련번호표의 그룹 코드명을 지정하세요.")
    if "multi_processing" in config:
        multi_processing = config["multi_processing"]
        if type(multi_processing) is not bool:
            raise ValueError("multi_processing에는 true 또는 false를 지정하세요.")
    else:
        # 기존 설정과 BINLOG에서 선택한 실행 방식을 유지한다.
        execution = config.get("execution", "processes")
        if execution not in ("threads", "processes"):
            raise ValueError("execution에는 threads 또는 processes를 지정하세요.")
        multi_processing = execution == "processes"
    nn_process = config.get("nn_process", DEFAULT_RUN_CONFIG["nn_process"])
    if type(nn_process) is not bool:
        raise ValueError("nn_process에는 true 또는 false를 지정하세요.")
    dynamic_delay_control = config.get(
        "dynamic_delay_control", config.get("auto_skip", DEFAULT_RUN_CONFIG["dynamic_delay_control"])
    )
    if type(dynamic_delay_control) is not bool:
        raise ValueError("dynamic_delay_control에는 true 또는 false를 지정하세요.")
    led_matrix = config.get("led_matrix", False)
    if type(led_matrix) is not bool:
        raise ValueError("led_matrix에는 true 또는 false를 지정하세요.")
    print_log_console = config.get("print_log_console", True)
    if type(print_log_console) is not bool:
        raise ValueError("print_log_console에는 true 또는 false를 지정하세요.")
    save_logs = config.get("save_logs", True)
    if type(save_logs) is not bool:
        raise ValueError("save_logs에는 true 또는 false를 지정하세요.")
    save_performance_logs = config.get("save_performance_logs", False)
    if type(save_performance_logs) is not bool:
        raise ValueError("save_performance_logs에는 true 또는 false를 지정하세요.")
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
    networks = config.get('neural_networks', DEFAULT_RUN_CONFIG['neural_networks'])
    filters = config.get("filters", DEFAULT_RUN_CONFIG["filters"])
    imu_filters = config.get('imu_filters', DEFAULT_RUN_CONFIG['imu_filters'])
    for key, files in [('filters', filters), ('neural_networks', networks), ('imu_filters', imu_filters)]:
        if not isinstance(files, list) or any(
            not isinstance(name, str) or not name.endswith(".py") or not name[:-3].isidentifier()
            or name.startswith("_") for name in files
        ):
            raise ValueError(f"{key}에는 로컬 .py 파일명을 목록으로 지정하세요.")
        if len(set(files)) != len(files):
            raise ValueError(f"{key}에 같은 파일을 두 번 지정할 수 없습니다.")
    # 이전 버전의 연결 확인용 모듈은 제외하고 사용자 지정 순서를 유지한다.
    filters = [name for name in filters if name != "passthrough.py"]
    stages = config.get("stages", {})
    if not isinstance(stages, dict) or any(not isinstance(name, str) or not isinstance(path, str)
                                          for name, path in stages.items()):
        raise ValueError("stages에는 단계 이름과 모듈경로:클래스 문자열을 지정하세요.")
    # 이전 설정과 BINLOG를 읽되 사용자 정의 클래스 경로는 바꾸지 않는다.
    stages = stages.copy()
    if "positioning" in stages:
        legacy = stages.pop("positioning")
        if "solver" not in stages and set(filters) in (
                {"kalman.py", "imu_kalman.py"}, {"cir_wls.py", "kalman.py", "imu_kalman.py"}):
            # 이전 기본 모듈을 재배열한 경우에도 두 좌표 칼만의 상대 순서는 유지한다.
            filters = DEFAULT_RUN_CONFIG["filters"][:-2] + [k for k in filters if k != "cir_wls.py"]
        stages.setdefault("solver", legacy)
    if "solver" in stages:
        stages["solver"] = {
            "host.stages.defaults:LeastSquaresPositioner": "host.stages.defaults:LeastSquaresSolver",
            "host.stages.defaults:LinearPositioner": "host.stages.defaults:LinearSolver",
        }.get(stages["solver"], stages["solver"])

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
                     stages, host_performance_monitor, uwb_performance_monitor, period, rate, delays.copy(),
                     print_log_console=print_log_console, save_performance_logs=save_performance_logs,
                     filters=filters, neural_networks=list(networks),
                     imu_filters=list(imu_filters), multi_processing=multi_processing, nn_process=nn_process, led_matrix=led_matrix,
                     dynamic_delay_control=dynamic_delay_control,
                     detection_radii_m=tuple(z.stopped_m for z in zones), **positioning_options(config))
