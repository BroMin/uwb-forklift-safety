"""실시간은 모델별 작업 스레드, 과거 로그 재계산은 같은 모델의 동기 실행을 사용한다."""

from collections import OrderedDict, deque
from importlib import import_module
from threading import Condition, Thread
from time import monotonic_ns
from types import MappingProxyType

from . import CirInput, Network, Observation, Output, Result


class Runner:
    """한 모델의 입력 대기열, 불변 추론 결과와 계측. 모델 연산 중에는 잠금을 잡지 않는다."""

    def __init__(self, name, model: Network, performance=None):
        self.name, self.model, self.performance = name, model, performance
        self.specs = MappingProxyType(dict(model.outputs))
        if not self.specs or not all(isinstance(k, str) and k and isinstance(v, Output)
                                     for k, v in self.specs.items()):
            raise ValueError(f'{name} 모델의 출력 선언 오류')
        self.layers = tuple(model.layers)
        if not all(callable(layer) for layer in (*self.layers, model.predict)):
            raise ValueError(f'{name} 모델의 전처리 또는 추론 함수 오류')
        self.ready = Condition()
        self.pending = deque()
        self.busy = False
        self.results = OrderedDict()
        self.completed = self.dropped = self.failed = self.cached_bytes = 0
        self.error = ''
        self.enabled = True
        self.revision = 0
        self.closed = False
        self.thread = None
        self.on_complete = None

    def submit(self, source, row):
        """같은 태그·앵커의 연속 표본도 수신 순서대로 모두 처리한다."""
        with self.ready:
            if self.closed or not self.enabled:
                return
            if self.thread is None:
                self.thread = Thread(target=self._worker, name='CIR-'+self.name, daemon=True)
                self.thread.start()
            self.pending.append((source, row.copy(), monotonic_ns(), self.revision))
            self.ready.notify()

    def enable(self, active):
        with self.ready:
            if self.enabled != active:
                self.enabled = active
                self.revision += 1
                self.pending.clear()
                self.ready.notify_all()
                self.results.clear()
                self.cached_bytes = 0

    def _worker(self):
        while True:
            with self.ready:
                self.ready.wait_for(lambda: self.pending or self.closed)
                if self.closed:
                    return
                source, row, queued, revision = self.pending.popleft()
                self.busy = True
            try:
                result = self.run(source, row, queued, revision)
            finally:
                with self.ready:
                    self.busy = False
                    self.ready.notify_all()
            if result is not None and self.on_complete:
                self.on_complete(source)

    def wait(self):
        """계산 스레드만 대기한다. 접수한 표본은 성공 또는 실패가 확정될 때까지 기다린다."""
        with self.ready:
            self.ready.wait_for(lambda: self.closed or not (self.busy or self.pending))

    def _measure(self, stage, start):
        end = monotonic_ns()
        if self.performance is not None:
            self.performance.observe(f'network.{self.name}.{stage}', start, end)
        return end

    def run(self, source, row, queued=None, revision=None):
        """한 모델의 오류는 해당 표본에만 기록한다. 큐 대기, 전처리, 추론, 검증은 별도 구간이다."""
        start = monotonic_ns()
        try:
            if queued is not None:
                self._measure('queue', queued)
            inputs = CirInput.decode(source, row)
            stamp = self._measure('decode', start)
            for i, layer in enumerate(self.layers, 1):
                inputs = layer(inputs)
                stamp = self._measure(f'layer.{i}.{getattr(layer, "__name__", type(layer).__name__)}', stamp)
            values = self.model.predict(inputs)
            stamp = self._measure('predict', stamp)
            result = Result.checked(self.name, source, self.specs, values)
            size = sum(t.nbytes for t in result.values.values())
            self._measure('output', stamp)
        except Exception as error:
            with self.ready:
                self.failed += 1
                self.error = type(error).__name__
            return None

        with self.ready:
            if revision is not None and revision != self.revision:
                return None
            self.completed += 1
            self.cached_bytes += size - self.results.pop(source, (None, 0))[1]
            self.results[source] = (result, size)
            while len(self.results) > 256 or self.cached_bytes > 16*1024*1024:
                self.cached_bytes -= self.results.popitem(last=False)[1][1]
        self._measure('total', queued if queued is not None else start)
        return result

    def lookup(self, source):
        with self.ready:
            return self.results.get(source, (None, 0))[0]

    def status(self):
        """표에는 크기와 식별자만 노출한다. 생성 파형이나 대형 텐서는 전송하지 않는다."""
        with self.ready:
            last = next(reversed(self.results.values()))[0] if self.results else None
            return dict(enabled=self.enabled, completed=self.completed, dropped=self.dropped, failed=self.failed,
                        pending=len(self.pending)+int(self.busy), error=self.error, model=type(self.model).__module__.split('.')[-1],
                        parameter_bytes=getattr(self.model, 'parameter_bytes', None),
                        source=f'{last.source.mac} · {last.source.anchor} · {last.source.seq:02X}' if last else '',
                        outputs=', '.join(f'{k} · {v.kind} {last.values[k].shape if last else v.shape} {v.unit}'.strip()
                                          for k, v in self.specs.items()))


class Networks:
    """로컬 설정만 모듈을 로드한다. 태그나 로그에서 전달된 이름으로 코드를 실행하지 않는다."""

    def __init__(self, files, performance=None):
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
                model = module.Model()
                self.runners[name] = Runner(name, model, performance)
            except Exception as error:
                raise ValueError(f'모델 {name} ({filename}) 로드 실패 · {error}') from error

    def select(self, keys):
        if (not isinstance(keys, list) or any(not isinstance(k, str) or k not in self.runners for k in keys)
                or len(set(keys)) != len(keys)):
            raise ValueError('시작할 때 등록한 모델만 선택할 수 있습니다.')
        for name, runner in self.runners.items():
            runner.enable(name in keys)

    def submit(self, mac, anchor, row):
        if self.runners and 'rx_ts40' in row and 'blink_seq' in row:
            source = Observation.from_row(mac, anchor, row)
            for runner in self.runners.values():
                runner.submit(source, row)

    def wait(self):
        """현재 Blink에 제출한 모든 모델의 계산을 마친다."""
        for runner in self.runners.values():
            runner.wait()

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
            with runner.ready:
                runner.closed = True
                runner.pending.clear()
                runner.ready.notify_all()
        for runner in self.runners.values():
            if runner.thread:
                runner.thread.join(timeout=2)
