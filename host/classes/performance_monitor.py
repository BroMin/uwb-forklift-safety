"""J20 PM1 계측을 BINLOG와 독립적으로 수집하고 종료 시 원본에서 통계를 계산한다."""

from binascii import crc_hqx
from collections import Counter, defaultdict
from contextlib import ExitStack
import csv
from datetime import datetime
import json
from pathlib import Path
from struct import Struct
import sys
from threading import Lock
import time

import numpy as np


# firmware/.../perf.h와 같은 순서. MCU의 32비트 시계와 호스트 시계는 독립적이다.
FIELDS = """id start_us seq flags interval_us isr_us timestamp_us clock_us rx_data_us
diagnostics_us rsl_us fsl_us counters_us cir_us rx_cmd_us ready_us task_us cir_ready_us
i2c_us conversion_us wait_us imu_interval_us lstn_us base64_us enqueue_us queue_bytes
report_bytes queue_fail queued_us queue_wait_us transfer_us done_us cir_samples rx_overflow drops""".split()
V1 = Struct('<35I')
FIELDS += ['binary_us', 'crc_us', 'imu_age_us', 'imu_lost', 'tag_mac']
SAMPLE = Struct('<40I')
HEADER = Struct('<Q4s')
HOST = Struct('<Q4s24sid')
NA = 0xffffffff
MAGIC = b'\x00PM1'
FLAGS = dict(cir_request=1, imu_ok=2, i2c_error=4, no_new_data=8, tag=16, imu_overrun=32,
             usb_timeout=64, rx_error=128, tx_failed=256, tx_late=512, tx_rejected=1024)
SUMMARY = ['count', 'mean', 'min', 'max', 'std', 'p50', 'p95', 'p99', 'p99.9']


def decode_batch(line: bytes):
    """검증한 PM1 프레임에서 1~3건의 원본 레코드를 반환한다. LF는 호출 전에 제거한다."""
    if not line.startswith((MAGIC, b'\x00PM2')):
        raise ValueError('PM1 magic')
    data = line[len(MAGIC):]
    # 이스케이프 처리 전 임의의 0x7d를 허용하지 않는다.
    if any(part[:1] not in (b'\x2a', b'\x5d') for part in data.split(b'\x7d')[1:]):
        raise ValueError('PM1 escape')
    data = data.replace(b'\x7d\x2a', b'\n').replace(b'\x7d\x5d', b'\x7d')
    body = data[:-2]
    unit = V1 if line.startswith(MAGIC) else SAMPLE
    if not len(body) or len(body) % unit.size or len(body) > 3 * unit.size:
        raise ValueError('PM1 size')
    if crc_hqx(body, 0xffff) != int.from_bytes(data[-2:], 'little'):
        raise ValueError('PM1 CRC')
    if unit is V1:
        return b''.join(SAMPLE.pack(*r, NA, NA, NA, NA, 2) for r in unit.iter_unpack(body))
    return body


def summarize(values):
    """측정값의 모집단 표준편차와 백분위수를 원본 단위로 계산한다."""
    a = np.asarray(values, dtype=float)
    return [a.size, a.mean(), a.min(), a.max(), a.std(), *np.percentile(a, [50, 95, 99, 99.9])]


def rss_bytes():
    """Pi의 현재 프로세스 RSS [B]. procfs가 없는 환경에서는 결측 처리한다."""
    try:
        for line in Path('/proc/self/status').read_text().splitlines():
            if line.startswith('VmRSS:'):
                return int(line.split()[1]) * 1024
    except OSError:
        pass
    return None


class MonitorCommand:
    """공유 J20 수신 루프에서 PERF 응답을 관찰한다. 구버전 무응답이 측위를 막지 않는다."""

    def __init__(self, role, send, metrics, *, retries=0):
        self.role, self.send, self.metrics = role, send, metrics
        self.expected = metrics is not None
        self.pending = True
        self.retries = retries
        self.interval = 0.5 if retries else 2

    def __enter__(self):
        if self.expected:
            self.metrics.acks[self.role] = 'pending'
        self.request()
        return self

    def request(self):
        self.deadline = time.monotonic() + self.interval
        if not self.send(b'PERF 1\r' if self.expected else b'PERF 0\r'):
            self.deadline = 0

    def observe(self, line):
        reply = line.rsplit('\r', 1)[-1].strip()
        if reply not in ('PERF: 1 PM1', 'PERF: 0 PM1', 'PERF: 1 PM2', 'PERF: 0 PM2'):
            return False
        active = reply.startswith('PERF: 1')
        if self.pending and active != self.expected and self.retries:
            self.deadline = 0
            return True
        self.pending = False
        if self.expected:
            self.metrics.acks[self.role] = 'enabled' if active else 'rejected'
        if active != self.expected:
            print(f'[{self.role}] 계측 설정 불일치 ({reply})', file=sys.stderr)
        elif active:
            print(f'[{self.role}] 계측 활성화 확인 ({reply[-3:]})')
        return True

    def check(self, force=False):
        if self.pending and (force or time.monotonic() >= self.deadline):
            if not force and self.retries:
                self.retries -= 1
                self.request()
                return
            self.pending = False
            if self.expected:
                self.metrics.acks[self.role] = 'unconfirmed'
            print(f'[{self.role}] PERF 설정 미확인. 펌웨어와 연결 상태를 확인하세요.', file=sys.stderr)

    def __exit__(self, *exc):
        if self.expected:
            self.check(force=True)
            self.send(b'PERF 0\r')


class PerformanceMonitor:
    """포트별 원본, Pi 처리 시간, 1초 통계와 누락 카운터를 한 실행 단위로 관리한다."""

    def __init__(self, root=None, config=None, metadata=None):
        """저장 경로가 없으면 콘솔과 웹에 제공할 통계만 집계한다."""
        self.path = None
        self.lock = Lock()
        self.stats = defaultdict(Counter)
        self.window = defaultdict(list)
        self.module_summary = {}
        self.last_seq = {}
        self.acks = {}
        self.last_id = {}
        self.last_tick = time.monotonic()
        self.last_cpu = time.process_time()
        self.worker_cpu = self.worker_rss = 0
        self.ports = {}
        self.failed = False
        if root is None:
            return
        self.path = Path(root) / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        self.path.mkdir(parents=True)
        self.metadata = dict(metadata or {}, config=config, started_wall_s=time.time(), protocol='PM2',
                             firmware_fields=FIELDS, firmware_header=HEADER.format, flags=FLAGS,
                             firmware_sample=SAMPLE.format, missing_u32=NA, host_format=HOST.format)
        # 기존 4바이트 필드를 유지하면서 TAG10 같은 긴 이름은 파일별 별칭으로 구분한다.
        self.role_ids = {name: f'@{i:03X}' for i, name in enumerate(self.metadata.get('devices', {}))
                         if len(name.encode()) > 4}
        self.metadata['role_names'] = {code: name for name, code in self.role_ids.items()}
        self.files = ExitStack()
        with self.files as files:
            self.fw = files.enter_context((self.path / 'firmware_metrics.bin').open('xb', buffering=262144))
            self.host = files.enter_context((self.path / 'host_metrics.bin').open('xb', buffering=262144))
            self.save_config()
            self.files = files.pop_all()
        print(f'계측 로그 {self.path}')

    def save_config(self):
        data = dict(self.metadata, ack=self.acks, counts=dict(self.stats), io_failure=self.failed)
        (self.path / 'config.json').write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf8')

    def device_info(self, role, info):
        """STAT 버전과 최근 LSTAT 카운터를 계측 로그에도 보관한다."""
        if self.path is None:
            return
        with self.lock:
            self.metadata.setdefault('device_status', {}).setdefault(role, {}).update(info)

    def write(self, stream, data):
        """계측 디스크 오류가 발생해도 기존 수신 스레드는 계속 동작한다."""
        if not self.failed:
            try:
                stream.write(data)
            except OSError as error:
                self.failed = True
                print(f'계측 기록 중단 ({error})', file=sys.stderr)

    def value(self, metric, value, role='PI', seq=-1):
        live = metric in ('solve_us', 'cpu_pct')
        if self.path is None and not live:
            return
        with self.lock:
            if self.path is not None:
                self.write(self.host, HOST.pack(time.monotonic_ns(), self.role_ids.get(role, role).encode(), metric.encode(), seq, value))
            if live:
                self.window[role, metric].append(value)

    def elapsed(self, metric, started, role='PI', seq=-1):
        self.value(metric, (time.monotonic_ns() - started) / 1000, role, seq)

    def received(self, role, size, started):
        if size:
            self.elapsed('serial_read_us', started, role)
            with self.lock:
                self.stats[role]['usb_bytes'] += size

    def batch(self, role, line):
        """호스트 도착 시각 [ns]과 포트 이름을 각 MCU 레코드 앞에 붙인다."""
        prefix = HEADER.pack(time.monotonic_ns(), self.role_ids.get(role, role).encode()) if self.path is not None else None
        try:
            body = decode_batch(line)
        except ValueError:
            with self.lock:
                self.stats[role]['bad_frames'] += 1
            return
        with self.lock:
            counts = self.stats[role]
            counts['metrics_bytes'] += len(line) + 2
            for index, values in enumerate(SAMPLE.iter_unpack(body)):
                if prefix is not None:
                    self.write(self.fw, prefix + body[index*SAMPLE.size:(index+1)*SAMPLE.size])
                row = dict(zip(FIELDS, values))
                counts['records'] += 1
                previous = self.last_id.get(role, 0)
                if row['id'] > previous + 1:
                    counts['record_gaps'] += row['id'] - previous - 1
                self.last_id[role] = row['id']
                for name, bit in FLAGS.items():
                    counts[name] += bool(row['flags'] & bit)
                counts['cir_captured'] += row['cir_samples'] not in (0, NA)
                counts['queue_fail'] += row['queue_fail']
                for key in ('drops', 'rx_overflow'):
                    counts[key] = max(counts[key], row[key])
                for key in ('ready_us', 'queued_us', 'done_us', 'cir_us', 'wait_us', 'queue_bytes'):
                    if row[key] != NA and not (row['queue_fail'] and key in ('queued_us', 'done_us')):
                        self.window[role, key].append(row[key])

    def blink(self, role, seq, mac=2):
        """8비트 Blink 번호 기반의 관측 누락 추정치. 송신기가 초기화되면 정확하지 않다."""
        with self.lock:
            previous = self.last_seq.get((role, mac))
            counts = self.stats[role]
            counts['blinks'] += 1
            if previous is not None:
                step = (seq - previous) % 256
                if 1 < step < 128:
                    counts['seq_gaps'] += step - 1
                elif step == 0 or step >= 128:
                    counts['ambiguous_seq'] += 1
            self.last_seq[role, mac] = seq
            counts[f"tag_{mac}_blinks"] += 1

    def tick(self, *, emit=True):
        """1초간의 계측 결과를 집계한다. emit=False이면 터미널 요약에 넣을 문자열을 반환한다."""
        now = time.monotonic()
        seconds = now - self.last_tick
        if seconds <= 0 or (emit and seconds < 1):
            return
        cpu = time.process_time() + self.worker_cpu
        self.value('cpu_pct', 100 * (cpu - self.last_cpu) / seconds)
        self.last_cpu, self.last_tick = cpu, now
        memory = rss_bytes()
        if memory is not None:
            memory += self.worker_rss
            self.value('rss_bytes', memory)

        with self.lock:
            window, self.window = self.window, defaultdict(list)
            totals = {role: counts.copy() for role, counts in self.stats.items()}
            if self.path is not None and not self.failed:
                try:
                    self.fw.flush()
                    self.host.flush()
                except OSError as error:
                    self.failed = True
                    print(f'계측 기록 중단 ({error})', file=sys.stderr)
        fixes = len(window['PI', 'solve_us']) / seconds
        self.value('fix_hz', fixes)
        lines = [f'\n[PERF] CPU {window["PI", "cpu_pct"][-1]:.1f}%  좌표 {fixes:.1f}/s  단위 µs']
        if memory is not None:
            label = 'RSS 합계' if self.worker_rss else 'RSS'
            lines[0] += f'  {label} {memory / 1048576:.1f} MiB'
        modules = {}
        for role, counts in sorted(totals.items()):
            speed = (counts['usb_bytes'] - self.ports.get(role, 0)) / seconds
            self.ports[role] = counts['usb_bytes']
            self.value('usb_Bps', speed, role)
            if counts['records']:
                keys = ('tx_failed', 'tx_late', 'tx_rejected') if counts['tag'] else (
                    'cir_captured', 'cir_request', 'queue_fail')
                modules[role] = {key: counts[key] for key in ('records', 'drops', *keys)}
            if counts['tag']:
                lines.append(f'{role}  누적 {counts["records"]}  송신 실패 {counts["tx_failed"]}'
                             f'  시각 경과 {counts["tx_late"]}  예약 거절 {counts["tx_rejected"]}'
                             f'  계측 누락 {counts["drops"]}  손상 {counts["bad_frames"]}  USB {speed/1000:.1f} KB/s')
                continue
            details = []
            for key in ('ready_us', 'queued_us', 'done_us', 'cir_us', 'wait_us'):
                series = window[role, key]
                if series:
                    mean, p99 = round(float(np.mean(series))), round(float(np.percentile(series, 99)))
                    modules[role][key] = [mean, p99]
                    details.append(f'{key[:-3]} {mean}/{p99}')
            lines.append(f'{role}  누적 {counts["records"]}  CIR {counts["cir_captured"]}/{counts["cir_request"]}'
                         f'  큐 실패 {counts["queue_fail"]}  계측 누락 {counts["drops"]}'
                         f'  손상 {counts["bad_frames"]}  USB {speed/1000:.1f} KB/s  평균/P99  ' + '  '.join(details))
        # 콘솔과 뷰어가 같은 1초 집계를 사용한다. 이전 로그에 전달한 값은 수정하지 않는다.
        self.module_summary = modules
        summary = '\n'.join(lines)
        if not emit:
            return summary
        print(summary)

    def close(self):
        """수신 스레드가 종료한 뒤 통계 파일을 생성한다."""
        if self.path is None:
            return
        self.files.close()
        self.save_config()
        export_metrics(self.path)
        print(f'계측 결과 {self.path / "report.md"}')


def export_metrics(path):
    """원본 .bin 두 개에서 CSV와 요약 보고서를 재생성한다. 불완전한 마지막 레코드는 제외한다."""
    path = Path(path)
    metadata = json.loads((path / 'config.json').read_text(encoding='utf8'))
    names = metadata.get('role_names', {})
    summary = []
    lines = ['# UWB 계측 결과', '', 'MCU 시간은 드라이버 ISR 진입 기준이며 Pi 시계와 독립적이다.',
             'ready는 RX 명령 반환, queued는 마지막 보고 적재, done은 마지막 USB 조각 완료 시각이다.',
             '태그 시계는 Blink 준비 시작 기준이다. 빈 값은 미측정 또는 해당 없음이다.', '']
    if metadata.get('io_failure'):
        lines.append('**기록 오류로 일부 데이터가 누락됨**')
    for role, state in metadata['ack'].items():
        lines.append(f'- {role} PERF 응답 {state}')
    for role, count in metadata['counts'].items():
        lines.append(f'- {role} 계측 {count.get("records", 0)}건, 장치 누락 {count.get("drops", 0)}건, '
                     f'번호 누락 {count.get("record_gaps", 0)}건, 손상 {count.get("bad_frames", 0)}건, '
                     f'큐 실패 {count.get("queue_fail", 0)}건, USB 완료 미확인 {count.get("usb_timeout", 0)}건')
        if count.get('tag'):
            lines.append(f'  - 송신 실패 {count.get("tx_failed", 0)}건 중 '
                         f'시각 경과 {count.get("tx_late", 0)}건, 예약 거절 {count.get("tx_rejected", 0)}건')
        if count.get('blinks'):
            n = count['blinks']
            lines.append(f'  - Blink 번호 기준 추정 수신율 {100*n/(n+count.get("seq_gaps", 0)):.2f}%')
        if count.get('cir_request'):
            lines.append(f'  - CIR 확보율 {100*count["cir_captured"]/count["cir_request"]:.2f}%')
    lines += ['', '|장치|항목|평균|P99|최대|', '|---|---|---:|---:|---:|']

    def add(role, key, values):
        if len(values):
            stats = summarize(values)
            summary.append([role, key, *stats])
            if key in ('ready_us', 'queued_us', 'done_us', 'wait_us', 'cir_us', 'solve_us', 'fix_hz'):
                lines.append(f'|{role}|{key}|{stats[1]:.2f}|{stats[-2]:.2f}|{stats[3]:.2f}|')

    for firmware in (True, False):
        source = path / ('firmware_metrics.bin' if firmware else 'host_metrics.bin')
        target = path / ('anchor_metrics.csv' if firmware else 'host_metrics.csv')
        fields = [('mono_ns', '<u8'), ('role', 'S4')]
        fields += ([(k, '<u4') for k in FIELDS] if firmware else
                   [('metric', 'S24'), ('seq', '<i4'), ('value', '<f8')])
        if firmware and metadata.get('protocol') == 'PM1':
            fields = fields[:-5]
        dtype = np.dtype(fields)
        size, tail = divmod(source.stat().st_size, dtype.itemsize)
        if tail:
            lines.append(f'{source.name} 마지막 불완전한 {tail}바이트 제외')
        with target.open('w', encoding='utf8', newline='') as out:
            writer = csv.writer(out)
            writer.writerow(dtype.names)
            if not size:
                continue
            records = np.memmap(source, mode='r', dtype=dtype, shape=(size,))
            for row in records:
                values = list(row.tolist())
                code = values[1].decode()
                values[1] = names.get(code, code)
                if firmware:
                    values[2:] = ['' if v == NA else v for v in values[2:]]
                else:
                    values[2] = values[2].decode()
                writer.writerow(values)
        for name in np.unique(records['role']):
            role = names.get(name.decode(), name.decode())
            mask = records['role'] == name
            if firmware:
                for key in dtype.names[6:]:
                    if key in ('rx_overflow', 'drops', 'tag_mac', 'imu_lost'):
                        continue
                    valid = mask & (records[key] != NA)
                    if key in ('queued_us', 'queue_wait_us', 'transfer_us', 'done_us'):
                        valid &= records['queue_fail'] == 0
                    add(role, key, records[key][valid])
            else:
                for key in np.unique(records['metric'][mask]):
                    add(role, key.decode(), records['value'][mask & (records['metric'] == key)])
    with (path / 'summary.csv').open('w', encoding='utf8', newline='') as out:
        writer = csv.writer(out)
        writer.writerow(['role', 'metric', *SUMMARY])
        writer.writerows(summary)
    (path / 'report.md').write_text('\n'.join(lines) + '\n', encoding='utf8')
