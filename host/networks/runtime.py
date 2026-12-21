"""실시간 계산과 로그 재생에서 호출한 스레드가 모델을 등록 순서대로 실행한다."""

from collections import OrderedDict
from importlib import import_module
from threading import Lock
from time import monotonic_ns
from types import MappingProxyType

from . import CirInput, Network, Observation, Output, Result


class ResultCache:
    """결과를 최대 256건, 16 MiB 안에서 유지하고 원본 식별자로만 조회한다."""

    def __init__(self):
        self.lock = Lock()
        self.results = OrderedDict()
        self.cached_bytes = 0

    def remember(self, result, limit=256):
        source = result.source
        size = sum(t.nbytes for t in result.values.values())
        self.cached_bytes += size - self.results.pop(source, (None, 0))[1]
        self.results[source] = (result, size)
        while len(self.results) > limit or self.cached_bytes > 16*1024*1024:
            self.cached_bytes -= self.results.popitem(last=False)[1][1]

    def lookup(self, source):
        with self.lock:
            return self.results.get(source, (None, 0))[0]


class Runner(ResultCache):
    """한 모델의 불변 추론 결과와 계측. 모델 연산 중에는 잠금을 잡지 않는다."""

    def __init__(self, name, model: Network, performance=None):
        super().__init__()
        self.name, self.model, self.performance = name, model, performance
        self.specs = MappingProxyType(dict(model.outputs))
        if not self.specs or not all(isinstance(k, str) and k and isinstance(v, Output)
                                     for k, v in self.specs.items()):
            raise ValueError(f'{name} 모델의 출력 선언 오류')
        self.layers = tuple(model.layers)
        self.share_preprocessing = getattr(model, 'share_preprocessing', False)
        if not all(callable(layer) for layer in (*self.layers, model.predict)):
            raise ValueError(f'{name} 모델의 전처리 또는 추론 함수 오류')
        self.busy = False
        self.result_limit = 256
        self.completed = self.dropped = self.failed = 0
        self.error = ''
        self.enabled = True
        self.total_ns = self.timed = 0

    def enable(self, active):
        with self.lock:
            if self.enabled != active:
                self.enabled = active
                self.results.clear()
                self.cached_bytes = 0
                self.total_ns = self.timed = 0

    def mean_us(self):
        """현재 활성 구간에서 성공한 앵커 CIR 한 건당 평균 처리 시간 [µs]."""
        with self.lock:
            return round(self.total_ns / self.timed / 1000, 2) if self.timed else None

    def _measure(self, stage, start):
        end = monotonic_ns()
        if self.performance is not None:
            self.performance.observe(f'network.{self.name}.{stage}', start, end)
        return end

    def run(self, source, row, shared=None):
        """한 모델의 오류는 해당 표본에만 기록한다. 전처리, 추론, 검증은 별도 구간이다."""
        start = monotonic_ns()
        self.busy = True
        try:
            reuse = self.share_preprocessing and shared is not None
            if reuse and self.layers in shared:
                inputs = shared[self.layers]
                stamp = self._measure('reuse', start)
            else:
                inputs = CirInput.decode(source, row)
                stamp = self._measure('decode', start)
                for i, layer in enumerate(self.layers, 1):
                    inputs = layer(inputs)
                    stamp = self._measure(f'layer.{i}.{getattr(layer, "__name__", type(layer).__name__)}', stamp)
                if reuse:
                    inputs.flags.writeable = False
                    shared[self.layers] = inputs
            values = self.model.predict(inputs)
            stamp = self._measure('predict', stamp)
            result = Result.checked(self.name, source, self.specs, values)
            self._measure('output', stamp)
        except Exception as error:
            with self.lock:
                self.failed += 1
                self.error = f"{type(error).__name__} · {str(error)[:100]}"
            return None
        finally:
            self.busy = False

        with self.lock:
            self.completed += 1
            self.remember(result, self.result_limit)
            finished = monotonic_ns()
            self.total_ns += finished - start
            self.timed += 1
        if self.performance is not None:
            self.performance.observe(f'network.{self.name}.total', start, finished)
        return result

    def status(self):
        """표에는 크기와 식별자만 노출한다. 생성 파형이나 대형 텐서는 전송하지 않는다."""
        with self.lock:
            last = next(reversed(self.results.values()))[0] if self.results else None
            return dict(enabled=self.enabled, completed=self.completed, dropped=self.dropped, failed=self.failed,
                        pending=int(self.busy), error=self.error, model=type(self.model).__module__.split('.')[-1],
                        parameter_bytes=getattr(self.model, 'parameter_bytes', None),
                        source=f'{last.source.mac} · {last.source.anchor} · {last.source.seq:02X}' if last else '',
                        outputs=', '.join(f'{k} · {v.kind} {last.values[k].shape if last else v.shape} {v.unit}'.strip()
                                          for k, v in self.specs.items()))


class Networks:
    """로컬 설정만 모듈을 로드한다. 태그나 로그에서 전달된 이름으로 코드를 실행하지 않는다."""

    def __init__(self, files, performance=None, *, catalog_only=False):
        self.runners = {}
        self.catalog = []
        for filename in files:
            name = filename[:-3]
            if not filename.endswith('.py') or not filename[:-3].isidentifier() or filename.startswith('_'):
                raise ValueError('잘못된 모델 파일명')
            try:
                module = import_module('.'+name, __package__)
                if not isinstance(module.MODEL_NAME, str) or not module.MODEL_NAME.strip():
                    raise ValueError('MODEL_NAME이 필요합니다.')
                self.catalog.append(dict(key=name, title=module.MODEL_NAME))
                if catalog_only:
                    continue
                model = module.Model()
                self.runners[name] = Runner(name, model, performance)
            except Exception as error:
                raise ValueError(f'모델 {name} ({filename}) 로드 실패 · {error}') from error

    def validate_selection(self, keys):
        if (not isinstance(keys, list) or any(not isinstance(k, str) or k not in self.runners for k in keys)
                or len(set(keys)) != len(keys)):
            raise ValueError('시작할 때 등록한 모델만 선택할 수 있습니다.')

    def select(self, keys):
        self.validate_selection(keys)
        for name, runner in self.runners.items():
            runner.enable(name in keys)
        self.runners = {k: self.runners[k] for k in keys + [k for k in self.runners if k not in keys]}

    def submit(self, mac, anchor, row):
        if self.runners and 'rx_ts40' in row and 'blink_seq' in row:
            source = Observation.from_row(mac, anchor, row)
            # 이 앵커의 이 CIR 한 건에 한해 동일 전처리를 명시한 모델만 공유한다.
            shared = {}
            for runner in self.runners.values():
                if runner.enabled:
                    runner.run(source, row, shared)

    def match(self, mac, rows, *, replay=False):
        """동일 CIR에 대한 결과만 모델 ID → 앵커 이름 순으로 제공한다."""
        found = {name: {} for name in self.runners}
        for anchor, row in rows.items():
            if not row:
                continue
            source = Observation.from_row(mac, anchor, row)
            for name, runner in self.runners.items():
                if not runner.enabled:
                    continue
                result = runner.lookup(source)
                if result is None and replay:
                    result = runner.run(source, row)
                if result is not None:
                    found[name][anchor] = result
        return found

    def status(self):
        return {name: runner.status() for name, runner in self.runners.items()}

    def close(self):
        for runner in self.runners.values():
            runner.enable(False)
