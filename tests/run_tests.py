"""번호를 선택해 호스트·펌웨어·실장비 테스트를 실행한다."""

import argparse
from pathlib import Path
import re
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]
TESTS = {
    "1": ("호스트 단위 테스트", ["-m", "unittest", "discover", "-s", "tests/host"]),
    "2": ("펌웨어 업데이트 도구 단위 테스트", ["-m", "unittest", "discover", "-s", "tests/firmware"]),
    "3": ("J20 USB 대역폭 (실장비)", ["tests/usb_bandwidth.py"]),
    "4": ("J9 UART 대역폭 (실장비)", ["tests/usb_bandwidth.py", "--transport", "J9"]),
}


def selection(answer):
    answer = answer.strip().lower()
    if answer == "all":
        return list(TESTS)
    numbers = list(dict.fromkeys(re.split(r"[,\s]+", answer)))
    if any(number not in TESTS for number in numbers):
        raise ValueError("목록 번호를 입력하세요 (예 1, 3 또는 all).")
    return numbers


def ask_selection():
    for number, (name, _) in TESTS.items():
        print(f"[{number}] {name}")
    while True:
        answer = input("테스트 번호 (예 1, 3 / all / Enter로 종료) > ").strip()
        if not answer or answer.lower() == "q":
            return []
        try:
            return selection(answer)
        except ValueError as error:
            print(error)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tests", nargs="*", metavar="번호", help="1 호스트, 2 펌웨어, 3 J20, 4 J9, all 전체")
    args = parser.parse_args(argv)
    if args.tests:
        try:
            chosen = selection(" ".join(args.tests))
        except ValueError as error:
            parser.error(str(error))
    else:
        try:
            chosen = ask_selection()
        except EOFError:
            return 0
        except KeyboardInterrupt:
            return 130

    results = []
    try:
        for number in chosen:
            name, command = TESTS[number]
            print(f"\n[{number}] {name}", flush=True)
            result = subprocess.run([sys.executable, "-B", *command], cwd=ROOT)
            results.append((name, result.returncode))
        if results:
            print("\n테스트 결과")
            for name, code in results:
                status = "통과" if code == 0 else f"실패 또는 미완료 ({code})"
                print(f"- {name} · {status}")
        return 1 if any(code for _, code in results) else 0
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
