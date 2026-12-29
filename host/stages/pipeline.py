"""장치 발견, 사전 확인과 런타임을 실행 설정에 맞춰 연결한다."""

from dataclasses import asdict, replace
import sys
import time

from host.classes.realtime_session import RealtimeSession, discover_anchors
from host.classes.tracker import Tracker
from host.common.config import RunConfig, parse_run_config
from host.common.constants import PI_GROUPS
from host.common.positioning import prepare_positioning
from host.filters import load_filters
from host.filters.imu import load_imu_filters

from .loading import STAGES, load_stage, load_stages, stage_reference


def measured(performance, stage: str, operation, *args):
    """성능 분석이 켜졌을 때만 operation의 실행 시간을 잰다."""
    if performance is None:
        return operation(*args)
    started = time.monotonic_ns()
    try:
        return operation(*args)
    finally:
        performance.observe(stage, started, time.monotonic_ns())


def start_realtime(args, config: RunConfig, started_ns: int):
    """run.config로 시작 단계를 구성하고 모드와 앵커 배치를 확인한 뒤 수신을 시작한다."""
    #[1]: 연결 전에 모든 교체 모듈의 계약을 확인
    stages = load_stages(config.stages, host_performance_monitor=config.host_performance_monitor)
    filter_modules = load_filters(config.filters)
    imu_modules = load_imu_filters(config.imu_filters)
    performance = stages.get('performance')
    if performance is not None:
        performance.checkpoint('program_start', started_ns)
        performance.observe('startup.options_and_modules', started_ns, time.monotonic_ns())

    import serial
    from serial.tools import list_ports

    #[2]: 장치 탐색, 모드 설정 및 실제 모드 확인
    group = config.device_group if args.mode is None else PI_GROUPS[args.mode]
    config = replace(config, device_group=group)
    devices = measured(performance, 'startup.discover', discover_anchors, list_ports, group,
                       (config.master, *config.slaves))
    measured(performance, 'startup.mode_setup', stages['mode_setup'].configure, serial, config, devices)
    modes = measured(performance, 'startup.mode_check', stages['mode_check'].verify, serial, config, devices)
    for role, status in modes.items():
        if status['status'] != 'verified':
            text = '모드 미확인' if status['status'] == 'unverified' else '설정된 역할과 실제 모드가 다릅니다.'
            print(f'[{group}-{role}] {text}', file=sys.stderr)

    #[3]: 새 배치 및 사용한 단계의 경로를 실제 실행 설정에 보존
    positions = measured(performance, 'startup.anchor_layout', stages['anchor_layout'].resolve, config, devices, modes)
    options = asdict(config)
    options['anchor_positions_m'] = {name: list(xy) for name, xy in positions.items()}
    options['slaves'] = list(config.slaves)
    options['stages'] = {name: stage_reference(config.stages, name) for name in STAGES}
    config = parse_run_config(options)
    tag_k, delta, estimate_xy = prepare_positioning(config, args.k, args.delta, solver=stages['solver'])

    #[4]: 같은 관측을 동기화·측위·성능 측정·기록 모듈로 전달
    tracker = Tracker(tag_k, delta, config, estimate_xy, synchronizer=stages['synchronization'],
                      performance=performance, compare_prediction=True)
    comparison_estimator = load_stage(config.stages, 'solver').build(config)
    RealtimeSession(args, config, tracker, performance=performance, recording=stages['logging'],
                    modes=modes, comparison_estimator=comparison_estimator,
                    postprocessor=stages.get('postprocessing'), filter_modules=filter_modules,
                    imu_modules=imu_modules).run(devices)
