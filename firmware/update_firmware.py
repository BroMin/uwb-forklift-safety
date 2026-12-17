#!/usr/bin/env python3
"""DWM3001CDK: 장치 검색·선택 → 변경 확인 → 임시 SDK 빌드 → SWD 기록.

실행 예:
    python3 firmware/update_firmware.py

설정은 같은 폴더의 update_firmware.json에서 읽는다.
설정 파일이 없으면 아래 기본값으로 생성한다.
firmware 안의 파일은 자동 탐색해 SDK 상대경로대로 반영한다.
업데이트 스크립트 자체와 가상환경·캐시는 복사하지 않는다.
검색된 장치를 선택하고 경로·변경 파일을 확인한 뒤 Y/N으로 진행 여부를 정한다.
SDK 원본은 읽기만 하고, ZIP은 data/sdk-cache에 한 번 풀어 재사용한다.
임시 복사본과 빌드 결과는 성공·오류·Ctrl+C 종료 시 함께 삭제한다.
강제 프로세스 종료나 전원 차단 시에는 Python 정리 코드가 실행될 수 없다.
역할 저장, SYNCM 설정, 재부팅 후 통신/측위 확인은 별도로 진행한다.
Python 3.9 이상과 CMake, Make(Windows는 Ninja도 지원), GNU Arm GCC, SEGGER J-Link Commander가 필요하다.
Windows는 기존 PATH를 우선하고 SEGGER 설치 폴더와 data/firmware-validation-tools-*도 탐색한다.
"""

from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path
import re
import shlex
import shutil
import stat
import subprocess
import sys
import tempfile
import time
import zipfile
from typing import NamedTuple, Optional


#[1]: 기기별 JSON 설정의 기본값
DIRECTORY_SDK = Path(r"\DW3_QM33_SDK\SDK\Firmware\DW3_QM33_SDK_1.1.1")

DIRECTORY_SOURCE = Path(__file__).resolve().parent
DIRECTORY_DATA   = DIRECTORY_SOURCE.parent / "data"
DIRECTORY_TARGET = Path("Projects/FreeRTOS/CLI/DWM3001CDK")
BUILD_TYPE       = "Debug"
BUILD_JOBS       = 4
DEVICE           = "nrf52833_xxaa"
FIRMWARE_HEX     = "DWM3001CDK-CLI-FreeRTOS.hex"

#[2]: 임시 SDK 복사에서 제외할 이전 빌드 결과와 개발 환경
SDK_IGNORED_NAMES = {"BuildOutput", ".git", ".venv", "__pycache__"}


class UpdateError(RuntimeError):
    """업데이트를 중단해야 하는 오류."""


def load_settings():
    """기본 설정 JSON을 생성하거나 기존 기기별 설정을 읽어 적용한다."""
    global DIRECTORY_SDK, DIRECTORY_TARGET, BUILD_TYPE, BUILD_JOBS, DEVICE, FIRMWARE_HEX
    settings = {
        "DIRECTORY_SDK": str(DIRECTORY_SDK),
        "DIRECTORY_TARGET": DIRECTORY_TARGET.as_posix(),
        "BUILD_TYPE": BUILD_TYPE,
        "BUILD_JOBS": BUILD_JOBS,
        "DEVICE": DEVICE,
        "FIRMWARE_HEX": FIRMWARE_HEX,
    }
    config = DIRECTORY_SOURCE / "update_firmware.json"
    if not config.exists():
        try:
            with config.open("x", encoding="utf-8") as stream:
                json.dump(settings, stream, ensure_ascii=False, indent=2)
                stream.write("\n")
            print(f"기본 설정 파일 생성: {config}", flush=True)
        except FileExistsError:
            pass
    try:
        with config.open(encoding="utf-8-sig") as stream:
            saved = json.load(stream)
    except (UnicodeError, json.JSONDecodeError) as error:
        raise UpdateError(f"설정 JSON을 읽을 수 없습니다: {config}. {error}") from error
    if not isinstance(saved, dict):
        raise UpdateError(f"설정 JSON은 객체 형식이어야 합니다: {config}")
    unknown = saved.keys() - settings.keys()
    if unknown:
        raise UpdateError("알 수 없는 설정 항목: " + ", ".join(sorted(unknown)))
    settings.update(saved)
    for key in ("DIRECTORY_SDK", "DIRECTORY_TARGET", "BUILD_TYPE", "DEVICE", "FIRMWARE_HEX"):
        if not isinstance(settings[key], str) or not settings[key].strip():
            raise UpdateError(f"{key} 설정은 비어 있지 않은 문자열이어야 합니다: {config}")
    if type(settings["BUILD_JOBS"]) is not int or settings["BUILD_JOBS"] < 1:
        raise UpdateError(f"BUILD_JOBS는 1 이상의 정수여야 합니다: {config}")
    target = Path(settings["DIRECTORY_TARGET"])
    if target.anchor or ".." in target.parts or target == Path("."):
        raise UpdateError(f"DIRECTORY_TARGET은 SDK 내부 상대경로여야 합니다: {config}")
    for key in ("BUILD_TYPE", "FIRMWARE_HEX"):
        value = settings[key]
        if Path(value).name != value or value in (".", ".."):
            raise UpdateError(f"{key}에는 폴더 경로를 넣을 수 없습니다: {config}")
    DIRECTORY_SDK = Path(settings["DIRECTORY_SDK"])
    DIRECTORY_TARGET = target
    BUILD_TYPE = settings["BUILD_TYPE"]
    BUILD_JOBS = settings["BUILD_JOBS"]
    DEVICE = settings["DEVICE"]
    FIRMWARE_HEX = settings["FIRMWARE_HEX"]
    print(f"설정 파일 사용: {config}", flush=True)


class FirmwareFile(NamedTuple):
    """SDK에 반영할 프로젝트 파일의 상대경로와 변경 전후 바이트를 담는다."""

    source: Path
    relative: Path
    content: bytes
    original: Optional[bytes]


def run_command(command, *, cwd=None, capture=False, timeout=None, quiet=False):
    """외부 도구를 shell 없이 실행하고 실패하면 다음 단계를 중단한다."""
    display = subprocess.list2cmdline(command) if os.name == "nt" else shlex.join(command)
    if not quiet:
        print(f"$ {display}", flush=True)
    result = subprocess.run(
        command,
        cwd=cwd,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE if capture else None,
        stderr=subprocess.STDOUT if capture else None,
        text=True,
        errors="replace",
        timeout=timeout,
        check=False,
    )
    if capture and result.stdout and not quiet:
        print(result.stdout.rstrip(), flush=True)
    if result.returncode:
        raise UpdateError(f"외부 도구 실패 (종료 코드 {result.returncode}): {command[0]}")
    return result.stdout or ""


def windows_tool_path():
    """기존 PATH 뒤에 Windows 설치본과 프로젝트에 준비된 빌드 도구의 경로를 추가한다."""
    paths = list(filter(None, os.environ.get("PATH", "").split(os.pathsep)))
    for name in ("ProgramW6432", "ProgramFiles", "ProgramFiles(x86)", "LOCALAPPDATA"):
        if not os.environ.get(name):
            continue
        root = Path(os.environ[name])
        if name == "LOCALAPPDATA":
            root /= "Programs"
        for pattern in ("SEGGER/JLink*/JLink.exe", "CMake/bin/cmake.exe",
                        "Arm GNU Toolchain arm-none-eabi/*/bin/arm-none-eabi-gcc.exe",
                        "GNU Arm Embedded Toolchain/*/bin/arm-none-eabi-gcc.exe"):
            paths.extend(str(tool.parent) for tool in sorted(root.glob(pattern), reverse=True) if tool.is_file())

    for root in sorted(DIRECTORY_DATA.glob("firmware-validation-tools-*"), reverse=True):
        for pattern in ("cmake/*/bin/cmake.exe", "arm/*/bin/arm-none-eabi-gcc.exe", "ninja/ninja.exe"):
            paths.extend(str(tool.parent) for tool in sorted(root.glob(pattern), reverse=True) if tool.is_file())
    return os.pathsep.join(dict.fromkeys(paths))


def find_tool(*names):
    """PATH 또는 지정한 실행 파일 경로를 확인한다."""
    for name in names:
        executable = shutil.which(name)
        if executable:
            return executable
    raise UpdateError(f"실행 파일을 찾을 수 없습니다: {', '.join(names)}")


def run_jlink(executable, commands, *, serial=None, device=None, auto_connect=None,
              timeout=None, quiet=False):
    """Commander 명령을 실행하고 지정된 일련번호의 프로브만 선택한다."""
    with tempfile.TemporaryDirectory(prefix="forklift-jlink-") as temporary:
        script = Path(temporary) / "commands.jlink"
        script.write_text("\n".join(commands) + "\n", encoding="utf-8")
        command = [executable, "-NoGui", "1", "-ExitOnError", "1"]
        if serial is not None:
            if not re.fullmatch(r"[0-9]+", serial):
                raise UpdateError(f"잘못된 J-Link 일련번호: {serial}")
            command += [
                "-USB", serial, "-Device", device or DEVICE, "-If", "SWD", "-Speed", "4000",
            ]
        if auto_connect is None:
            auto_connect = serial is not None
        command += ["-AutoConnect", "1" if auto_connect else "0"]
        command += ["-CommandFile", str(script)]
        output = run_command(command, capture=True, timeout=timeout or (180 if serial else 30), quiet=quiet)
    # 일부 Commander 버전은 명령 오류를 출력하면서도 0을 반환할 수 있다.
    if re.search(
        r"(?im)^\s*(?:J-Link>\s*)?(?:ERROR\s*:|Unknown command|Cannot (?:connect|open|find)|"
        r"Could not (?:connect|open|find)|Failed to|Error (?:while|opening|writing))",
        output,
    ):
        raise UpdateError("J-Link 오류가 출력됐습니다. 위 출력을 확인하세요.")
    return output


#[3]: 업데이트 대상 보드 검색과 선택
def parse_boards(output):
    """ShowEmuList 출력에서 일련번호와 설명을 추출한다.

    한 줄의 'Serial number: ...' 또는 여러 줄의 'S/N: ...' 형식을 처리한다.
    USB에서 발견한 J-Link 목록이며 SWD 대상 칩의 접속 성공을 뜻하지는 않는다.
    """
    boards = {}
    for line in output.splitlines():
        match = re.search(
            r"\b(?:Serial(?:\s*(?:number|no\.?))?|S/N)\s*[:=]\s*([0-9]+)\b",
            line, re.IGNORECASE,
        )
        if match:
            boards.setdefault(match.group(1), line.strip())
    return boards


def scan_boards(executable):
    boards = parse_boards(run_jlink(executable, ["ShowEmuList USB", "exit"]))
    if not boards:
        raise UpdateError(
            "검색 결과에서 J-Link 일련번호를 찾지 못했습니다. "
            "J9 연결/권한과 위 Commander 출력(ShowEmuList 지원 여부)을 확인하세요."
        )
    print("\n검색된 J-Link:")
    for index, (serial, description) in enumerate(boards.items(), 1):
        print(f"  {index}. SN={serial}  {description}")
    return boards


def select_boards(boards, requested=None):
    """명시한 SN 또는 사용자가 고른 번호만 업데이트 대상으로 선택한다."""
    if requested:
        selected = list(dict.fromkeys(requested))
        missing = [serial for serial in selected if serial not in boards]
        if missing:
            raise UpdateError("검색되지 않은 일련번호: " + ", ".join(missing))
        return selected
    answer = input(f"업데이트할 보드 번호 (1~{len(boards)} / 전체: all / 취소: q): ").strip()
    if answer.lower() == "q":
        return []
    if answer.lower() == "all":
        return list(boards)
    tokens = re.split(r"[,\s]+", answer)
    if not answer or not all(token.isdigit() for token in tokens):
        raise UpdateError("보드 번호 또는 all을 입력하세요. 여러 번호는 쉼표로 구분할 수 있습니다.")
    serials = list(boards)
    indices = list(dict.fromkeys(int(token) for token in tokens))
    if any(index < 1 or index > len(serials) for index in indices):
        raise UpdateError("검색 목록에 없는 보드 번호입니다.")
    return [serials[index - 1] for index in indices]


#[4]: 프로젝트 파일 반영과 SDK 빌드
def is_link(path):
    """심볼릭 링크와 Windows junction을 포함한 재분석 지점을 확인한다."""
    if path.is_symlink():
        return True
    try:
        attributes = getattr(path.lstat(), "st_file_attributes", 0)
    except FileNotFoundError:
        return False
    return bool(attributes & getattr(stat, "FILE_ATTRIBUTE_REPARSE_POINT", 0))


def sdk_path(sdk, relative):
    relative = Path(relative)
    if relative.is_absolute() or ".." in relative.parts or relative == Path("."):
        raise UpdateError(f"SDK 내부 상대경로가 아닙니다: {relative}")
    path = sdk / relative
    if not path.resolve().is_relative_to(sdk) or is_link(path):
        raise UpdateError(f"SDK 외부 경로 또는 링크는 복사하지 않습니다: {path}")
    return path


class SDKSource:
    """원본 폴더 또는 ZIP을 읽기 전용으로 열어 같은 SDK 경로로 접근한다."""

    def __init__(self, path):
        self.path = Path(path)
        self.archive = None
        self.members = {}
        self.directories = []

    @staticmethod
    def relative_path(value):
        relative = Path(value)
        if relative.anchor or ".." in relative.parts or relative == Path("."):
            raise UpdateError(f"잘못된 SDK 상대경로입니다: {value}")
        return relative

    def __enter__(self):
        if self.path.is_dir():
            return self
        if not self.path.is_file() or not zipfile.is_zipfile(self.path):
            raise UpdateError(f"SDK 루트 폴더 또는 ZIP 파일이 아닙니다: {self.path}")
        self.archive = zipfile.ZipFile(self.path)
        try:
            seen = set()
            for info in self.archive.infolist():
                relative = self.relative_path(info.filename)
                if relative in seen or stat.S_ISLNK(info.external_attr >> 16):
                    raise UpdateError(f"SDK ZIP에 중복 경로나 링크가 있습니다: {info.filename}")
                seen.add(relative)
                if info.is_dir():
                    self.directories.append(relative)
                else:
                    self.members[relative] = info
        except BaseException:
            self.archive.close()
            raise
        return self

    def __exit__(self, *args):
        if self.archive is not None:
            self.archive.close()

    def read_file(self, relative):
        relative = self.relative_path(relative)
        if self.archive is not None:
            if relative in self.directories:
                raise UpdateError(f"SDK 대상 경로가 파일이 아닙니다: {relative}")
            info = self.members.get(relative)
            return self.archive.read(info) if info is not None else None
        source = sdk_path(self.path, relative)
        if source.exists() and not source.is_file():
            raise UpdateError(f"SDK 대상 경로가 파일이 아닙니다: {source}")
        return source.read_bytes() if source.is_file() else None


def discover_firmware():
    """firmware 전체에서 SDK에 반영할 일반 파일을 찾는다."""
    files = []
    source_root = DIRECTORY_SOURCE.resolve()

    def scan_error(error):
        raise error

    for directory, subdirectories, filenames in os.walk(source_root, onerror=scan_error):
        subdirectories[:] = sorted(name for name in subdirectories if name not in SDK_IGNORED_NAMES)
        for entry in subdirectories + filenames:
            path = Path(directory) / entry
            if is_link(path):
                raise UpdateError(f"펌웨어 폴더의 링크는 복사하지 않습니다: {path}")
        for filename in filenames:
            source = Path(directory) / filename
            if source in (source_root / Path(__file__).name, source_root / "update_firmware.json") or filename in SDK_IGNORED_NAMES:
                continue
            if not source.is_file():
                raise UpdateError(f"일반 파일이 아닌 펌웨어 경로입니다: {source}")
            files.append(source)
    if not files:
        raise UpdateError("firmware에 SDK로 복사할 파일이 없습니다.")
    return sorted(files)


def prepare_files(sdk):
    """복사 범위를 확인하고 승인 화면에 표시할 펌웨어 내용을 고정한다."""
    required = [
        DIRECTORY_TARGET / "CMakeLists.txt",
        Path("Projects/Common/cmakefiles/arm-none-eabi-gcc.cmake"),
        Path("Projects/FreeRTOS/CLI/Common/cmakefiles/CLI-FreeRTOS.cmake"),
    ]
    files = []
    with SDKSource(sdk) as original:
        for relative in required:
            if original.read_file(relative) is None:
                raise UpdateError(f"SDK 파일이 없습니다: {relative} (원본: {sdk})")
        for source in discover_firmware():
            target_relative = source.relative_to(DIRECTORY_SOURCE.resolve())
            if not source.resolve().is_relative_to(DIRECTORY_SOURCE.resolve()):
                raise UpdateError(f"지정 폴더 밖을 가리키는 파일입니다: {source}")
            files.append(FirmwareFile(source, target_relative, source.read_bytes(), original.read_file(target_relative)))
    return files


def show_plan(sdk, files, selected):
    print("\n업데이트 대상 SN: " + ", ".join(selected))
    print(f"SDK 절대경로 (원본, 읽기 전용): {sdk}")
    print("\nfirmware 파일의 상대경로 (SDK 루트 기준):")
    for entry in files:
        status = "추가" if entry.original is None else "변경" if entry.content != entry.original else "동일"
        source_relative = entry.source.relative_to(DIRECTORY_SOURCE.resolve()).as_posix()
        print(f"  [{status}] {source_relative} → {entry.relative.as_posix()}")
    changed = [entry for entry in files if entry.content != entry.original]
    print(f"\n원본 SDK와 내용이 다른 펌웨어 파일: {len(changed)}개")
    for entry in changed:
        print(f"  - {entry.source.relative_to(DIRECTORY_SOURCE.resolve()).as_posix()}")
    print("\n원본 SDK 전체를 임시 폴더에 준비합니다. (이전 빌드 결과·가상환경·캐시 제외)")
    print(f"임시 작업 위치: {DIRECTORY_DATA / 'firmware-update-*'}")
    print("임시 SDK와 빌드 결과는 업데이트 종료 시 삭제합니다.")
    print("ZIP을 풀어 둔 원본 캐시는 data/sdk-cache에 보관해 다음 실행에 재사용합니다.")


class SDKProgress:
    """파일 수와 전송 바이트를 집계하며 진행 표시를 초당 두 번까지 갱신한다."""

    def __init__(self, title, total_files, total_bytes=0, unit="파일"):
        self.title = title
        self.total_files = total_files
        self.total_bytes = total_bytes
        self.unit = unit
        self.files_done = 0
        self.bytes_done = 0
        self.last_update = 0.0
        self.last_width = 0
        self.terminal = sys.stdout.isatty()
        self.display(force=True)

    def display(self, *, force=False, finished=False):
        now = time.monotonic()
        if not force and now - self.last_update < 0.5:
            return
        fraction = self.bytes_done / self.total_bytes if self.total_bytes else (
            self.files_done / self.total_files if self.total_files else 0.0
        )
        percent = 100.0 if finished else min(99.9, fraction * 100)
        message = f"{self.title}: {percent:5.1f}% | {self.files_done:,}/{self.total_files:,} {self.unit}"
        if self.total_bytes:
            message += f" | {self.bytes_done / 1024**2:.1f}/{self.total_bytes / 1024**2:.1f} MiB"
        if self.terminal:
            print("\r" + message.ljust(self.last_width), end="\n" if finished else "", flush=True)
        else:
            print(message, flush=True)
        self.last_width = len(message)
        self.last_update = now

    def copy_stream(self, source, target):
        while True:
            chunk = source.read(1024 * 1024)
            if not chunk:
                break
            target.write(chunk)
            self.bytes_done += len(chunk)
            self.display()

    def file_done(self):
        self.files_done += 1
        self.display()

    def finish(self):
        self.display(force=True, finished=True)


def extract_sdk(original, staging):
    """원본 ZIP을 완성 전용 폴더에 풀며 진행 상황을 표시한다."""
    directories = [relative for relative in original.directories
                   if not any(part in SDK_IGNORED_NAMES for part in relative.parts)]
    members = [(relative, info) for relative, info in original.members.items()
               if not any(part in SDK_IGNORED_NAMES for part in relative.parts)]
    folders = SDKProgress("SDK 폴더 준비", len(directories), unit="폴더")
    for relative in directories:
        sdk_path(staging, relative).mkdir(parents=True, exist_ok=True)
        folders.file_done()
    folders.finish()
    progress = SDKProgress("SDK 압축 해제", len(members), sum(info.file_size for _, info in members))
    for relative, info in members:
        destination = sdk_path(staging, relative)
        destination.parent.mkdir(parents=True, exist_ok=True)
        with original.archive.open(info) as source, destination.open("wb") as target:
            progress.copy_stream(source, target)
        progress.file_done()
    progress.finish()


def cached_sdk(original):
    """ZIP 내용별로 완성된 원본만 보관한다. 펌웨어는 이 폴더에 덮어쓰지 않는다."""
    digest = hashlib.sha256()
    with original.path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            digest.update(chunk)
    key = digest.hexdigest()
    root = DIRECTORY_DATA / "sdk-cache"
    if root.resolve().is_relative_to(original.path) or (root.exists() and is_link(root)):
        raise UpdateError(f"잘못된 원본 SDK 캐시 경로입니다: {root}")
    root.mkdir(parents=True, exist_ok=True)
    root = root.resolve()
    cache = root / key
    stamp = {"archive_sha256": key, "ignored_names": sorted(SDK_IGNORED_NAMES), "version": 1}
    members = [(relative, info) for relative, info in original.members.items()
               if not any(part in SDK_IGNORED_NAMES for part in relative.parts)]

    def complete():
        try:
            if is_link(cache) or is_link(cache / "sdk"):
                raise UpdateError(f"원본 SDK 캐시가 링크입니다: {cache}")
            if json.loads((cache / "complete.json").read_text(encoding="utf-8")) != stamp:
                return False
            for relative, info in members:
                candidate = sdk_path(cache / "sdk", relative)
                if not candidate.is_file() or candidate.stat().st_size != info.file_size:
                    return False
            return True
        except (OSError, ValueError):
            return False

    if complete():
        print(f"원본 SDK 캐시 재사용: {cache / 'sdk'}", flush=True)
        return cache / "sdk"
    temporary = Path(tempfile.mkdtemp(prefix="firmware-update-", dir=root))
    try:
        sdk = temporary / "sdk"
        sdk.mkdir()
        extract_sdk(original, sdk)
        (temporary / "complete.json").write_text(json.dumps(stamp) + "\n", encoding="utf-8")
        if cache.exists():
            if complete():
                return cache / "sdk"
            remove_temporary_sdk(cache, root, cache_key=key)
        for attempt in range(20):
            try:
                temporary.rename(cache)
                break
            except OSError as error:
                if complete():
                    break
                if not isinstance(error, PermissionError) or attempt == 19:
                    raise
                if attempt == 0:
                    print("원본 SDK 캐시 파일 잠금 해제를 기다립니다.", flush=True)
                time.sleep(0.5)
        return cache / "sdk"
    finally:
        remove_temporary_sdk(temporary, root)


def copy_sdk(sdk, staging):
    """SDK 원본 전체를 복사하거나 ZIP을 임시 폴더 안에만 푼다."""
    def ignore(directory, names):
        ignored = []
        for name in names:
            path = Path(directory) / name
            if name in SDK_IGNORED_NAMES:
                ignored.append(name)
            elif is_link(path):
                raise UpdateError(f"SDK의 링크는 복사하지 않습니다: {path}")
        return ignored

    print(f"원본 SDK 준비 중: {sdk}", flush=True)
    with SDKSource(sdk) as original:
        if original.archive is None:
            print("원본 SDK 파일 목록 확인 중...", flush=True)
            total_files = total_bytes = 0

            def scan_error(error):
                raise error

            for directory, subdirectories, filenames in os.walk(sdk, onerror=scan_error):
                ignored = set(ignore(directory, subdirectories + filenames))
                subdirectories[:] = [name for name in subdirectories if name not in ignored]
                for name in filenames:
                    if name not in ignored:
                        total_files += 1
                        total_bytes += (Path(directory) / name).stat().st_size
            progress = SDKProgress("SDK 파일 복사", total_files, total_bytes)

            def copy_file(source, destination):
                if not Path(source).is_file():
                    raise UpdateError(f"일반 파일이 아닌 SDK 경로입니다: {source}")
                with open(source, "rb") as reader, open(destination, "wb") as writer:
                    progress.copy_stream(reader, writer)
                shutil.copystat(source, destination)
                progress.file_done()
                return destination

            shutil.copytree(sdk, staging, ignore=ignore, copy_function=copy_file, dirs_exist_ok=True)
            progress.finish()
        else:
            copy_sdk(cached_sdk(original), staging)


def remove_temporary_sdk(staging, data, *, cache_key=None):
    """전용 임시 폴더만 삭제하고 Windows의 일시적인 파일 잠금은 재시도한다."""
    if is_link(staging):
        raise UpdateError(f"삭제할 수 없는 임시 SDK 링크입니다: {staging}")
    staging, data = staging.resolve(), data.resolve()
    valid_name = staging.name.startswith("firmware-update-") if cache_key is None else (
        re.fullmatch(r"[a-f0-9]{64}", cache_key) is not None and staging.name == cache_key
    )
    if staging.parent != data or not valid_name or is_link(staging):
        raise UpdateError(f"삭제할 수 없는 임시 SDK 경로입니다: {staging}")

    def remove_readonly(function, filename, error):
        if not isinstance(error[1], PermissionError):
            raise error[1]
        Path(filename).chmod(stat.S_IREAD | stat.S_IWRITE | stat.S_IEXEC)
        function(filename)

    for attempt in range(20):
        if not staging.exists():
            return
        try:
            shutil.rmtree(staging, onerror=remove_readonly)
            return
        except OSError as error:
            if attempt == 19:
                raise UpdateError(f"임시 SDK 삭제 실패: {staging}. {error}") from error
            if attempt == 0:
                print("임시 SDK 파일 잠금 해제를 기다린 뒤 삭제를 재시도합니다.", flush=True)
            time.sleep(0.5)


@contextmanager
def temporary_sdk(sdk, files):
    """빌드·기록 전체를 감싸서 복사 실패나 Ctrl+C에도 임시 폴더를 정리한다."""
    data = DIRECTORY_DATA
    if data.resolve().is_relative_to(sdk) or (data.exists() and is_link(data)):
        raise UpdateError(f"임시 폴더는 원본 SDK 밖의 프로젝트 data에 있어야 합니다: {data}")
    data.mkdir(parents=True, exist_ok=True)
    data = data.resolve()
    staging = Path(tempfile.mkdtemp(prefix="firmware-update-", dir=data)).resolve()
    try:
        if staging.parent != data:
            raise UpdateError(f"잘못된 임시 작업 경로입니다: {staging}")
        print(f"\n임시 SDK 생성: {staging}", flush=True)
        copy_sdk(sdk, staging)
        for entry in files:
            destination = staging / entry.relative
            original = destination.read_bytes() if destination.is_file() else None
            if original != entry.original:
                raise UpdateError(f"확인 이후 SDK 파일이 변경됐습니다. 다시 실행하세요: {entry.relative}")
            destination.parent.mkdir(parents=True, exist_ok=True)
            if destination.exists():
                destination.chmod(destination.stat().st_mode | stat.S_IWRITE)
            destination.write_bytes(entry.content)
            print(f"펌웨어 반영: {entry.relative.as_posix()}")
        yield staging
    finally:
        remove_temporary_sdk(staging, data)
        print("임시 SDK와 빌드 결과를 삭제했습니다.", flush=True)


def build_directory(sdk):
    # 매번 새 임시 SDK 안에서 빌드하므로 원본 캐시나 다른 OS의 캐시를 재사용하지 않는다.
    return sdk / "BuildOutput" / "firmware_update" / BUILD_TYPE


def build_commands(sdk, cmake="cmake", make=None, jobs=4):
    target = sdk / DIRECTORY_TARGET
    build = build_directory(sdk)
    common = sdk / "Projects/Common/cmakefiles"
    generator = "MinGW Makefiles" if os.name == "nt" else "Unix Makefiles"
    if make and Path(make).stem.lower() == "ninja":
        generator = "Ninja"
    configure = [
        cmake, "-S", str(target), "-B", str(build), "-G", generator,
        f"-DCMAKE_TOOLCHAIN_FILE={(common / 'arm-none-eabi-gcc.cmake').as_posix()}",
        f"-DMY_TARGET_SCRIPT={(target / 'project_CLI.cmake').as_posix()}",
        f"-DPROJECT_BASE={sdk.as_posix()}",
        f"-DCOMMON_PATH={common.as_posix()}",
        f"-DPROJECT_COMMON={(sdk / 'Projects/FreeRTOS/CLI/Common').as_posix()}",
        "-DLIBS_PATH=Libs", f"-DCMAKE_BUILD_TYPE={BUILD_TYPE}",
    ]
    if make:
        configure.append(f"-DCMAKE_MAKE_PROGRAM={Path(make).as_posix()}")
    compile_command = [
        cmake, "--build", str(build), "--clean-first", "--parallel", str(jobs),
    ]
    return configure, compile_command


def check_build_tools():
    cmake = find_tool("cmake")
    make = find_tool("mingw32-make", "ninja") if os.name == "nt" else find_tool("make", "gmake")
    prefix = os.environ.get("TOOLCHAIN_PREFIX", "arm-none-eabi-")
    for suffix in ("gcc", "g++", "objcopy", "size"):
        find_tool(prefix + suffix)
    return cmake, make


def build_sdk(sdk, cmake, make, jobs):
    for command in build_commands(sdk, cmake, make, jobs):
        run_command(command, cwd=sdk / DIRECTORY_TARGET)
    hex_file = build_directory(sdk) / FIRMWARE_HEX
    if not hex_file.is_file() or not hex_file.stat().st_size:
        raise UpdateError(f"빌드 결과 HEX가 없습니다: {hex_file}")
    print(f"빌드 완료: {hex_file}")
    return hex_file


#[5]: 선택한 보드에 펌웨어 기록
def flash_boards(executable, serials, hex_file):
    """선택한 보드를 차례대로 기록한다. 한 보드라도 실패하면 중단한다."""
    filename = hex_file.as_posix()
    if any(character in filename for character in ('"', '\n', '\r')):
        raise UpdateError("J-Link 명령에 사용할 수 없는 HEX 경로입니다.")
    completed = []
    for index, serial in enumerate(serials, 1):
        print(f"\n[{index}/{len(serials)}] 기록 시작: SN={serial}", flush=True)
        try:
            run_jlink(executable, [f'loadfile "{filename}"', "r", "g", "exit"], serial=serial)
        except (UpdateError, OSError, subprocess.TimeoutExpired) as error:
            done = ", ".join(completed) or "없음"
            raise UpdateError(f"SN={serial} 기록 실패. 완료 {len(completed)}/{len(serials)}대 "
                              f"(SN: {done}). {error}") from error
        completed.append(serial)
        print(f"기록 완료: SN={serial}", flush=True)


def confirm_path(question):
    """Y 또는 N을 명시적으로 입력할 때까지 확인한다."""
    while True:
        answer = input(question + " (Y/N): ").strip().upper()
        if answer in ("Y", "N"):
            return answer == "Y"
        print("Y 또는 N을 입력하세요.")


def main():
    """대상 보드와 파일을 확인한 뒤 임시 SDK를 빌드하고 선택한 보드에 기록한다."""
    try:
        #[1]: 장치 검색과 대상 선택
        print("장치 검색 중...", flush=True)
        load_settings()
        executable = find_tool("JLink.exe", "JLinkExe")
        boards = scan_boards(executable)
        selected = select_boards(boards)
        if not selected:
            print("취소했습니다.")
            return 0

        #[2]: SDK 경로와 변경 파일 확인
        sdk = Path(DIRECTORY_SDK).expanduser()
        if not sdk.is_absolute() and not sdk.root:
            raise UpdateError("update_firmware.json의 DIRECTORY_SDK에 SDK 절대경로를 적어주세요.")
        sdk = sdk.resolve()
        files = prepare_files(sdk)
        show_plan(sdk, files, selected)
        if not confirm_path("위 경로와 변경 파일을 확인했습니다. 빌드와 펌웨어 업데이트를 진행할까요?"):
            print("취소했습니다.")
            return 0
        #[3]: 임시 SDK 빌드와 펌웨어 기록
        cmake, make = check_build_tools()
        with temporary_sdk(sdk, files) as staging:
            hex_file = build_sdk(staging, cmake, make, BUILD_JOBS)
            #[3-1]: 펌웨어를 쓰기 전에 선택한 보드가 모두 연결되어 있는지 다시 확인
            connected = scan_boards(executable)
            select_boards(connected, selected)
            flash_boards(executable, selected, hex_file)
        print(f"\n펌웨어 기록 완료 {len(selected)}/{len(selected)}대 (SN: {', '.join(selected)})")
        print("재부팅 후 각 보드의 모드와 동기 마스터 설정을 확인하세요.")
        return 0
    except KeyboardInterrupt:
        print("\n중단했습니다.", file=sys.stderr)
        return 130
    except (UpdateError, OSError, EOFError, subprocess.TimeoutExpired, zipfile.BadZipFile) as error:
        print(f"오류: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    if len(sys.argv) > 1:
        print("실행 옵션 없이 실행하세요: python3 firmware/update_firmware.py", file=sys.stderr)
        sys.exit(2)
    if os.name == "nt":
        os.environ["PATH"] = windows_tool_path()
    sys.exit(main())
