"""run.config에 지정한 실행 단계 구현을 불러온다."""

from importlib import import_module

from .base import AnchorLayout, ModeCheck, ModeSetup, Performance, Positioner, PostProcessor, Recording, Synchronizer


STAGES = {
    'mode_setup': (ModeSetup, 'SkipModeSetup'),
    'mode_check': (ModeCheck, 'StatModeCheck'),
    'anchor_layout': (AnchorLayout, 'FixedAnchorLayout'),
    'synchronization': (Synchronizer, 'WindowSynchronizer'),
    'positioning': (Positioner, 'LeastSquaresPositioner'),
    'postprocessing': (PostProcessor, 'NoPostProcessing'),
    'performance': (Performance, 'ReportLatency'),
    'logging': (Recording, 'BinaryRecording'),
}


def stage_reference(settings: dict[str, str], name: str) -> str:
    """name 단계의 설정 경로나 내장 기본 구현 경로를 반환한다."""
    return settings.get(name, f'host.stages.defaults:{STAGES[name][1]}')


def load_stage(settings: dict[str, str], name: str):
    """module:Class 경로의 부모 클래스와 인수 없는 생성자를 확인하고 인스턴스를 만든다."""
    reference = stage_reference(settings, name)
    module, sep, symbol = reference.partition(':')
    if not sep or not all(part.isidentifier() for part in module.split('.')) or not symbol.isidentifier():
        raise ValueError(f'stages.{name}은 모듈경로:클래스 형식이어야 합니다 ({reference!r}).')
    parent = STAGES[name][0]
    try:
        cls = getattr(import_module(module), symbol)
        if not isinstance(cls, type) or not issubclass(cls, parent):
            raise TypeError(f'{parent.__name__}을 상속해야 합니다.')
        return cls()
    except (ImportError, AttributeError, TypeError) as error:
        raise ValueError(f'stages.{name} 모듈을 불러올 수 없습니다 ({reference}): {error}') from error


def load_stages(settings: dict[str, str], *, host_performance_monitor: bool = True) -> dict:
    """구성된 모든 단계를 장치 연결 전에 검증해서 불러온다."""
    if unknown := settings.keys() - STAGES.keys():
        raise ValueError(f'알 수 없는 실행 단계: {", ".join(sorted(unknown))}')
    return {name: load_stage(settings, name) for name in STAGES if host_performance_monitor or name != 'performance'}
