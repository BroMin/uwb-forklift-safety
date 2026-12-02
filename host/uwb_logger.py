"""Save line logs from the registered J20 ports of RX1 and RX2."""

import argparse
from contextlib import closing
import datetime
import os
import sys
import threading

if __package__:
    from .uwb_serial import PI_GROUPS, find_uwb_ports, open_serial_port
else:
    from uwb_serial import PI_GROUPS, find_uwb_ports, open_serial_port


LOG_DIR = os.path.expanduser("~/uwb_logs")
LOG_NAMES = {"RX1": "listener1", "RX2": "listener2"}


def log_port(serial, port, name, stop):
    timestamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    filename = f"{LOG_DIR}/{name}_{timestamp}.txt"

    try:
        with closing(open_serial_port(serial, port, timeout=1)) as connection, open(filename, "w", encoding="utf-8") as log:
            print(f"[{name}] J20 접속 {port} → {filename}")
            while not stop.is_set():
                line = connection.readline().decode("utf-8", errors="ignore")
                if line:
                    timestamp = datetime.datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")
                    entry = f"[{timestamp}] {line}"
                    print(entry, end="")
                    log.write(entry)
                    log.flush()
    except (serial.SerialException, OSError) as error:
        print(f"[{name}] J20 오류 ({port}): {error}", file=sys.stderr)


def main():
    parser = argparse.ArgumentParser(description="등록된 J20 포트에서 RX1과 RX2 로그를 수집합니다.")
    parser.add_argument("--mode", type=int, choices=PI_GROUPS, default=2, help="1=Pi5, 2=Pi4 (기본 2)")
    args = parser.parse_args()

    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        parser.exit(2, "pyserial이 필요합니다. python3 -m pip install pyserial\n")

    group = PI_GROUPS[args.mode]
    ports, _, warnings = find_uwb_ports(list_ports, group, LOG_NAMES)
    for warning in warnings:
        print(warning, file=sys.stderr)
    if not ports:
        parser.exit(1, f"{group}에서 수집할 J20 포트가 없습니다.\n")

    os.makedirs(LOG_DIR, exist_ok=True)
    stop = threading.Event()
    threads = []
    for role, port in ports.items():
        thread = threading.Thread(target=log_port, args=(serial, port, LOG_NAMES[role], stop))
        thread.start()
        threads.append(thread)

    try:
        for thread in threads:
            thread.join()
    except KeyboardInterrupt:
        stop.set()
        for thread in threads:
            thread.join()


if __name__ == "__main__":
    main()
