"""단일 태그와 수신 전용 앵커 한 대로 Blink 처리량을 측정한다. 기본 동작은 계획 출력이다."""

import argparse
from contextlib import ExitStack
from pathlib import Path
from threading import Event, Thread
import time

from ..classes.performance_monitor import MonitorCommand, PerformanceMonitor
from ..common import telemetry as wire
from ..common.sensors import serial_report_lines
from ..common.serial import open_serial_port


def measure(args, interval, samples):
    import serial

    metrics = PerformanceMonitor(args.output, dict(interval_us=interval, cir_samples=samples,
                                 imu_hz=args.hz, attempts=args.count), dict(mode='single-tag-bench'))
    stop = Event()
    errors = []

    def read(port, role, ack):
        try:
            for line in serial_report_lines(port, stop, metrics=metrics, role=role, ack=ack):
                if isinstance(line, str):
                    if line.startswith(('BENCH:', 'CIR:', 'CIRWIN:', 'IMURATE:')):
                        metrics.device_info(role, {line.split(':')[0]: line})
                elif line[0] == wire.RX:
                    _, frame, *_ = wire.parse_rx(line)
                    batch = wire.blink_batch(frame)
                    if batch and batch[0] == 0:
                        metrics.blink(role, frame[2])
                elif line[0] == wire.CIR:
                    with metrics.lock:
                        metrics.stats[role]['cir_received'] += 1
        except Exception as exc:
            errors.append(exc)
            stop.set()

    try:
        with ExitStack() as stack:
            for role, device in [('RX', args.anchor), ('TAG', args.tag)]:
                port = stack.enter_context(open_serial_port(serial, device, timeout=.1, write_timeout=1))
                ack = stack.enter_context(MonitorCommand(role, port.write, metrics))
                worker = Thread(target=read, args=(port, role, ack))
                worker.start()
                stack.callback(worker.join)
                stack.callback(stop.set)
                if role == 'RX':
                    stack.callback(port.write, b'CIR 0\r')
                    port.write(f'IMURATE {args.hz}\r'.encode())
                    if samples:
                        port.write(f'CIRWIN 32 {samples-32}\r'.encode())
                    port.write(f'CIR {int(bool(samples))}\r'.encode())
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline and not stop.wait(.05):
                if all(metrics.acks.get(r) == 'enabled' for r in ('RX', 'TAG')):
                    break
            else:
                raise RuntimeError('양쪽 PERF 응답을 확인하세요.') from (errors or [None])[0]
            stack.callback(port.write, b'BENCH 0 0 0\r')
            port.write(f'BENCH {interval} {args.count} {args.hz}\r'.encode())
            deadline = time.monotonic() + interval * args.count / 1e6 + 1
            while time.monotonic() < deadline and not stop.wait(.1):
                metrics.tick()
            if errors:
                raise errors[0]
            if 'BENCH' not in metrics.metadata.get('device_status', {}).get('TAG', {}):
                raise RuntimeError('BENCH 명령 미확인')
    finally:
        metrics.close()
    print(f"요청 {args.count}회, USB Blink {metrics.stats['RX']['blinks']}개")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='store_true')
    parser.add_argument('--anchor')
    parser.add_argument('--tag')
    parser.add_argument('--hz', type=int, default=400, choices=(0, *wire.RATES))
    parser.add_argument('--count', type=int, default=1000)
    parser.add_argument('--us', type=int, nargs='+', default=[20000, 10000, 5000, 4000, 3000, 2000, 1500, 1000])
    parser.add_argument('--cir', type=int, nargs='+', default=[0, 64, 128, 160, 256])
    parser.add_argument('--output', type=Path, default=Path('data/performance'))
    args = parser.parse_args()
    if args.run and (not args.anchor or not args.tag or args.anchor == args.tag):
        parser.error('서로 다른 --anchor 및 --tag 포트가 필요합니다.')
    if not 1 <= args.count <= 60000 or any(n and not 33 <= n <= 1016 for n in args.cir):
        parser.error('count 1~60000, cir 0 또는 33~1016')
    if any(not 1000 <= us <= 100000 or us*args.hz > 13000000 for us in args.us):
        parser.error('간격 1000~100000 µs, 주기당 최대 13개 샘플로 설정하세요.')
    for samples in args.cir:
        for interval in args.us:
            print(f'{interval} µs × {args.count}, CIR {samples}, IMU {args.hz} Hz')
            if args.run:
                measure(args, interval, samples)


if __name__ == '__main__':
    main()
