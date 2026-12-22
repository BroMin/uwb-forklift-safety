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
    "3": ("J20 USB 대역폭 (실장비)", ["tests/hardware/usb_bandwidth.py", "--transport", "J20"]),
    "4": ("J9 UART 대역폭 (실장비)", ["tests/hardware/usb_bandwidth.py", "--transport", "J9"]),
    "5": ("LED 8구역 고정 표시 (실장비, 10초)", ["display/tests/01_eight_zone.py", "--seconds", "10"]),
    "6": ("LED 8구역 무작위 표시 (실장비, 10초)", ["display/tests/02_random_zone.py", "--seconds", "10"]),
}


def selection(answer: str) -> list[str]:
    """answer에 입력한 번호들을 순서대로 돌려준다. all은 메뉴 전체를 선택한다."""
    answer = answer.strip().lower()
    if answer == "all":
        return list(TESTS)
    numbers = list(dict.fromkeys(re.split(r"[,\s]+", answer)))
    if any(number not in TESTS for number in numbers):
        raise ValueError("목록 번호를 입력하세요 (예 1, 3 또는 all).")
    return numbers


def ask_selection() -> list[str]:
    """테스트 메뉴를 보여주고 실행할 번호를 받는다."""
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


def select_tests(argv: list[str]) -> tuple[list[str], list[str]]:
    """argv에서 메뉴 번호를 읽고 -- 뒤의 대역폭 옵션을 분리한다."""
    #[1]: 메뉴 번호와 개별 시험 인수
    options = []
    if "--" in argv:
        separator = argv.index("--")
        argv, options = argv[:separator], argv[separator + 1:]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("tests", nargs="*", metavar="번호", help="1 호스트, 2 펌웨어, 3 J20, 4 J9, 5~6 LED, all 전체")
    parser.epilog = "대역폭 옵션 예시  3 -- --seconds 5 --rate 100"
    args = parser.parse_args(argv)

    #[2]: 명령줄 또는 대화형 선택
    if args.tests:
        try:
            chosen = selection(" ".join(args.tests))
        except ValueError as error:
            parser.error(str(error))
    else:
        try:
            chosen = ask_selection()
        except EOFError:
            return [], []

    if options and chosen not in (["3"], ["4"]):
        parser.error("-- 뒤의 옵션은 3번이나 4번 하나를 선택할 때 사용하세요.")
    return chosen, options


def run_selected(chosen: list[str], options: list[str]) -> int:
    """선택한 테스트를 저장소 루트에서 실행하고 하나라도 실패하면 1을 반환한다."""
    results = []
    #[1]: 시험별 실행 및 종료 코드 수집
    for number in chosen:
        name, command = TESTS[number]
        print(f"\n[{number}] {name}", flush=True)
        child_args = [command[0], *options, *command[1:]]
        result = subprocess.run([sys.executable, "-B", "-X", "utf8", *child_args], cwd=ROOT)
        results.append((name, result.returncode))

    #[2]: 전체 결과
    if results:
        print("\n테스트 결과")
        for name, code in results:
            status = "통과" if code == 0 else f"실패 또는 미완료 ({code})"
            print(f"- {name} · {status}")
    return int(any(code for _, code in results))


def main(argv: list[str] | None = None) -> int:
    """실행할 테스트를 선택하고 결과에 맞는 종료 코드를 반환한다."""
    try:
        chosen, options = select_tests(sys.argv[1:] if argv is None else argv)
        return run_selected(chosen, options)
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
