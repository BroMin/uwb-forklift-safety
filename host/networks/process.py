"""계산과 신경망 사이의 동기식 요청. 한 번에 앵커 한 곳의 CIR 하나만 처리한다."""

from types import MappingProxyType

from . import Observation, Result
from .runtime import Networks, ResultCache


class _Timings:
    def __init__(self):
        self.items = []

    def observe(self, stage, start, end):
        self.items.append((stage, start, end))


def serve_networks(pipe, files, heartbeat=None):
    """전용 프로세스가 모델을 한 번 로드한다. 결과 이력은 계산 쪽에만 유지한다."""
    networks = None
    timings = _Timings()
    try:
        networks = Networks(files, timings)
        for runner in networks.runners.values():
            runner.result_limit = 1
        pipe.send(dict(catalog=networks.catalog, status=networks.status(),
                       specs={k: dict(r.specs) for k, r in networks.runners.items()}))
        while True:
            if heartbeat is not None:
                heartbeat()
                if not pipe.poll(.1):
                    continue
            command, args = pipe.recv()
            if command == 'close':
                break
            if command == 'select':
                networks.select(args)
                pipe.send(dict(status=networks.status()))
                continue
            if command != 'submit':
                raise ValueError('알 수 없는 NN 요청')

            source, row = args
            shared, results = {}, {}
            for name, runner in networks.runners.items():
                if runner.enabled:
                    result = runner.run(source, row, shared)
                    results[name] = (dict(result.values) if result else None, runner.mean_us(), runner.error)
            pipe.send(dict(results=results, timings=timings.items))
            timings.items.clear()
    except (EOFError, BrokenPipeError, ConnectionResetError):
        pass
    except Exception as error:
        try:
            pipe.send(dict(error=f'{type(error).__name__} · {error}'))
        except OSError:
            pass
    finally:
        if networks is not None:
            networks.close()
        pipe.close()


class _RemoteRunner(ResultCache):
    """모델 가중치 없이 로컬 필터·뷰어에서 사용할 출력만 보관한다."""

    def __init__(self, state, specs):
        super().__init__()
        self.enabled = state['enabled']
        self.state = state
        self.specs = MappingProxyType(specs)
        self.mean = None

    def mean_us(self):
        return self.mean

    def status(self):
        return dict(self.state)

    def receive(self, name, source, values, mean, error):
        self.mean = mean
        self.state['error'] = error
        if values is None:
            self.state['failed'] += 1
            return
        result = Result.checked(name, source, self.specs, values)
        self.remember(result)
        self.state['completed'] += 1
        self.state['source'] = f'{source.mac} · {source.anchor} · {source.seq:02X}'
        self.state['outputs'] = ', '.join(
            f'{key} · {spec.kind} {result.values[key].shape} {spec.unit}'.strip()
            for key, spec in self.specs.items())


class RemoteNetworks(Networks):
    """추론 제출 시 한 번만 왕복한다. 필터와 Safety Manager는 동일한 결과를 조회한다."""

    def __init__(self, files, performance, pipe):
        self.pipe, self.performance = pipe, performance
        message = self._receive()
        self.catalog = message['catalog']
        self.runners = {key: _RemoteRunner(state, message['specs'][key])
                        for key, state in message['status'].items()}
        if list(self.runners) != [filename[:-3] for filename in files]:
            raise RuntimeError('신경망 프로세스와 계산 프로세스의 모델 구성이 다릅니다.')

    def _receive(self):
        message = self.pipe.recv()
        if 'error' in message:
            raise RuntimeError(message['error'])
        return message

    def select(self, keys):
        self.validate_selection(keys)
        self.pipe.send(('select', keys))
        status = self._receive()['status']
        self.runners = {key: self.runners[key] for key in status}
        for key, runner in self.runners.items():
            runner.state = status[key]
            if runner.enabled != runner.state['enabled']:
                runner.enabled = runner.state['enabled']
                runner.results.clear()
                runner.cached_bytes = 0
                runner.mean = None

    def submit(self, mac, anchor, row):
        if 'rx_ts40' not in row or 'blink_seq' not in row or not any(r.enabled for r in self.runners.values()):
            return
        source = Observation.from_row(mac, anchor, row)
        self.pipe.send(('submit', (source, row)))
        message = self._receive()
        for name, values in message['results'].items():
            self.runners[name].receive(name, source, *values)
        if self.performance is not None:
            for observation in message['timings']:
                self.performance.observe(*observation)

    def close(self):
        if not self.pipe.closed:
            try:
                self.pipe.send(('close', ()))
            except OSError:
                pass
            finally:
                self.pipe.close()
