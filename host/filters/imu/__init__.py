"""로컬에 등록한 IMU 필터의 순서와 계측만 공유하고 내부 상태는 센서별로 분리한다."""

from importlib import import_module
from inspect import signature
from math import isfinite
from time import perf_counter_ns

from . import low_pass


def load_imu_filters(files):
    """시작 시 로컬 파일명과 3축 가속도·시간 간격을 받는 필터 계약을 검사한다."""
    modules = {}
    for name in files:
        if not name.endswith('.py') or not name[:-3].isidentifier() or name.startswith('_') or name in modules:
            raise ValueError('잘못된 IMU 필터 파일명')
        try:
            module = import_module('.'+name[:-3], __package__)
            if not isinstance(module.FILTER_NAME, str) or not module.FILTER_NAME.strip():
                raise ValueError('FILTER_NAME이 필요합니다.')
            signature(module.Filter().process).bind((0., 0., 0.), .01)
            modules[name] = module
        except Exception as error:
            raise ValueError(f'IMU 필터 {name} 로드 실패 · {error}') from error
    return modules


class ImuFilters:
    """선택된 필터의 실행 순서, 모듈별 표본당 평균 시간과 오류를 관리한다."""

    def __init__(self, modules=None, selection=None):
        if modules is None:
            modules = {'low_pass.py': low_pass}
        if selection is None:
            selection = [k for k, m in modules.items() if getattr(m, 'DEFAULT_ENABLED', True)]
        if (not isinstance(selection, list) or any(not isinstance(k, str) or k not in modules for k in selection)
                or len(set(selection)) != len(selection)):
            raise ValueError('등록된 IMU 필터만 한 번씩 선택할 수 있습니다.')
        self.selection = selection.copy()
        self.factories = {k: modules[k].Filter for k in selection}
        self.times = {k: [0, 0] for k in selection}
        self.error = None

    def layers(self, zero=None):
        """센서마다 새 인스턴스를 만들고 영점 [mg]을 받는 모듈은 초기값을 설정한다."""
        layers = []
        for key, factory in self.factories.items():
            try:
                layer = factory()
                if zero is not None and hasattr(layer, 'set_zero'):
                    layer.set_zero(zero)
                layers.append((key, layer, self.times[key]))
            except Exception as error:
                self.error = f'{key} · {type(error).__name__}'
        return layers

    def process(self, layers, xyz, dt, source, performance=None):
        """입력 3축 [mg]을 순차 처리한다. 오류가 난 레이어의 입력은 그대로 통과시킨다."""
        value = tuple(xyz)
        for key, layer, timing in layers:
            start = perf_counter_ns()
            try:
                result = tuple(layer.process(value, dt))
                if len(result) != 3 or not all(map(isfinite, result)):
                    raise ValueError('3축 가속도 오류')
                value = tuple(v if type(v) in (int, float) else float(v) for v in result)
            except Exception as error:
                self.error = f'{key} · {type(error).__name__}'
            end = perf_counter_ns()
            timing[0] += end-start
            timing[1] += 1
            if performance is not None:
                performance.observe(f'imu.{source}.layer.{key}', start, end)
        return value

    def status(self):
        return dict(selection=self.selection, error=self.error,
                    mean_us={k: round(t/count/1000, 2) for k, (t, count) in self.times.items() if count})
