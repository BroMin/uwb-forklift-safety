"""RX1~RX4의 J20 원시 보고를 앵커 이름과 함께 한 파일에 저장한다."""

import argparse
from contextlib import closing
import datetime
import os
import sys
import threading

if __package__:
    from .common.constants import ANCHOR_ROLES, LOG_DIR, PI_GROUPS
    from .common.serial import find_uwb_ports, open_serial_port
    from .common.sensors import cir_output, serial_report_lines
else:
    from common.constants import ANCHOR_ROLES, LOG_DIR, PI_GROUPS
    from common.serial import find_uwb_ports, open_serial_port
    from common.sensors import cir_output, serial_report_lines


# 앵커별 수신과 공용 로그 기록

def log_port(serial, port, role, stop, log, log_lock, enable_cir=False):
    """앵커 이름과 수신 시각을 붙여 원시 보고를 저장한다."""
    try:
        with closing(open_serial_port(serial, port, timeout=0.2, write_timeout=1)) as connection:
            print(f"[{role}] J20 접속 {port}")
            with cir_output(connection, enable_cir):
                for line in serial_report_lines(connection, stop):
                    if not line:
                        continue
                    with log_lock:
                        timestamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")
                        entry = f"[{timestamp}] [{role}] {line}\n"
                        log.write(entry)
                        log.flush()
                        # CIR 표본은 파일에 기록하고 터미널에는 상태 응답만 표시한다.
                        if not line.startswith("CIR: ") or line in ("CIR: 0", "CIR: 1"):
                            print(entry, end="")
    except (serial.SerialException, OSError) as error:
        print(f"[{role}] J20 오류 ({port}): {error}", file=sys.stderr)


# 포트 선택과 수집 실행

def main():
    parser = argparse.ArgumentParser(description="등록된 RX1~RX4의 J20 보고를 하나의 분석용 로그로 저장합니다.")
    parser.add_argument("--mode", type=int, choices=PI_GROUPS, default=2, help="1=Pi5, 2=Pi4 (기본 2)")
    parser.add_argument('--cir', action='store_true', help='연결된 모든 J20 앵커의 CIR 수집')
    args = parser.parse_args()

    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        parser.exit(2, "pyserial이 필요합니다. python3 -m pip install pyserial\n")

    group = PI_GROUPS[args.mode]
    ports, _, warnings = find_uwb_ports(list_ports, group, sorted(ANCHOR_ROLES))
    for warning in warnings:
        print(warning, file=sys.stderr)
    if not ports:
        parser.exit(1, f"{group}에서 수집할 J20 포트가 없습니다.\n")
    if len(ports) != len(ANCHOR_ROLES):
        print("전체 앵커를 사용하는 좌표 분석에는 RX1~RX4의 로그가 필요합니다.", file=sys.stderr)

    os.makedirs(LOG_DIR, exist_ok=True)
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    filename = os.path.join(LOG_DIR, f"uwb_{timestamp}.txt")
    stop = threading.Event()
    log_lock = threading.Lock()
    with open(filename, "x", encoding="utf-8") as log:
        print(f"로그 저장 {filename}")
        threads = []
        try:
            for role, port in ports.items():
                thread = threading.Thread(target=log_port, args=(serial, port, role, stop, log, log_lock, args.cir))
                thread.start()
                threads.append(thread)
            for thread in threads:
                thread.join()
        except KeyboardInterrupt:
            print("\n기록 종료")
        finally:
            # 수신 스레드가 끝난 뒤 공용 로그 파일을 닫는다.
            stop.set()
            for thread in threads:
                thread.join()


if __name__ == "__main__":
    main()
