# .gitignore와 파일 추적 관리

이 프로젝트는 **기본적으로 모든 파일을 제외하고, 명시적으로 허용한 범위와 특정 파일만 Git에 추가하는 방식**을 사용한다. 현재 규칙은 저장소 루트의 [`.gitignore`](../.gitignore)를 기준으로 한다. 아래 명령도 저장소 루트에서 실행한다.

## 1. 기본 동작

```gitignore
*
!*/
```

- `*`: 기본적으로 모든 파일과 폴더를 무시한다.
- `!*/`: 폴더를 다시 허용해 Git이 내부의 파일까지 확인할 수 있게 한다. 파일 자체의 제외 규칙은 유지된다.
- 이후 `!`로 시작하는 규칙으로 필요한 파일을 다시 허용한다.

예를 들어 `!host/*.py`는 `host` 바로 아래의 Python 파일을 허용한다. `host/realtime.py`는 해당하지만 `host/helpers/parser.py`는 해당하지 않는다.

**허용과 추적은 별개다.** `.gitignore`에서 허용한 새 파일은 `git add`할 수 있는 대상이 되며, 자동으로 추가되지는 않는다. `git add`로 스테이징하고 `git commit`으로 변경을 기록한다. 이미 추적 중인 파일에는 `.gitignore`의 제외 규칙이 적용되지 않는다. [Git 공식 문서](https://git-scm.com/docs/gitignore)

Git은 빈 폴더 자체를 추적하지 않는다. `.gitkeep`는 폴더를 저장소에 남기기 위해 넣는 일반 파일이며, 파일명에 별도의 Git 기능이 있는 것은 아니다.

## 2. 현재 허용 범위

| 규칙 | Git에 추가할 수 있는 범위 |
|---|---|
| `!README.md`, `!.gitignore` | 해당 이름의 파일. 경로 제한이 없으므로 접근 가능한 하위 폴더의 같은 이름도 허용한다. |
| 루트 실행 스크립트, `setup.sh`, `setup.bat`, `requirements.txt` | Linux·Windows 실행 파일과 가상환경 설치 설정을 허용한다. |
| `.venv/` | 각 기기에서 설치한 Python 가상환경을 제외한다. |
| `!archive/.gitkeep`, `!archive/**` | `archive`의 모든 파일. 하위 폴더와 확장자에 제한이 없으며 `.gitkeep`도 포함한다. |
| `/data/*` | `data` 바로 아래의 파일과 폴더를 제외한다. 원본 SDK 캐시(`data/sdk-cache/`)와 임시 빌드 폴더(`data/firmware-update-*/`)도 이 규칙으로 제외한다. |
| `!/data/calib/`, `!/data/calib/**` | `data/calib` 폴더와 그 안의 파일을 다시 허용한다. |
| `!/data/logs/`, `/data/logs/*`, `!/data/logs/.gitkeep` | 로그 폴더는 유지하고 실제 바이너리 로그와 내보낸 파일은 제외한다. |
| `!docs/*.png`, `!docs/*.md` | `docs` 바로 아래의 PNG 이미지와 Markdown 문서 |
| `!firmware/**` | `firmware` 아래의 파일을 허용한다. 기기별 설정 JSON과 Python 캐시는 뒤의 제외 규칙을 따른다. |
| `/firmware/update_firmware.json` | 기기별 SDK 경로 등을 저장하는 로컬 업데이트 설정 파일을 제외한다. |
| `!host/classes/viewer.html` | 실시간·재생 웹 뷰어 화면 |
| `!host/classes/viewer_controls.js`, `!host/classes/viewer_metrics.js` | 지도·그래프 조작과 성능·통신 표 |
| `!host/*.py` | `host` 바로 아래의 Python 파일 |
| `!host/analysis/*.py`, `!host/classes/*.py`, `!host/common/*.py` | 분석 도구, 실시간 측위 클래스, 공용 모듈 디렉토리 바로 아래의 Python 파일 |
| `!host/stages/*.py` | 실행 단계 계약과 교체 가능한 구현 |
| `!tests/run_tests.sh`, `!tests/run_tests.bat`, `!tests/run_tests.py` | 지정한 테스트 실행 파일 3개 |
| `!tests/firmware/.gitkeep`, `!tests/firmware/*.py` | `tests/firmware` 바로 아래의 `.gitkeep`와 Python 파일 |
| `!tests/hardware/usb_bandwidth.py` | J20 USB와 J9 UART 대역폭 실장비 테스트 |
| `!tests/host/.gitkeep`, `!tests/host/*.py` | `tests/host` 바로 아래의 `.gitkeep`와 Python 파일 |
| `__pycache__/`, `*.py[co]` | 저장소 전체에서 Python 캐시 폴더와 바이트코드 파일을 제외한다. |

현재 `!docs`는 폴더 접근을 허용하는 규칙이다. 내부 파일 전체를 허용하는 규칙은 아니다. 폴더 접근은 앞의 `!*/`로도 허용되어 있다.

`!archive/.gitkeep`도 `!archive/**`에 포함되므로 현재는 중복이지만, 동작에 문제는 없다.

`firmware` 아래에는 SDK 루트 기준과 같은 상대경로로 소스와 빌드 설정 사본을 보관한다. 이름이 같은 `CMakeLists.txt`도 하위 폴더로 구분되며, 모두 `!firmware/**`에 포함된다. 업데이트 스크립트는 `firmware` 바로 아래에 둔다. 이 저장소의 `.gitignore`는 저장소 밖의 SDK 파일에는 적용되지 않는다.

## 3. 경로 범위와 규칙 순서

| 패턴 예시 | 의미 |
|---|---|
| `!host/parser.py` | 특정 파일 하나만 허용 |
| `!host/*.py` | `host` 바로 아래의 Python 파일 허용 |
| `!host/**/*.py` | `host` 바로 아래와 모든 하위 폴더의 Python 파일 허용 |
| `!archive/**` | `archive` 내부의 모든 파일과 하위 폴더 허용 |
| `!*.py` | 접근 가능한 모든 폴더의 Python 파일 허용. 현재는 사용하지 않는다. |

같은 `.gitignore` 안에서는 나중에 일치하는 규칙이 앞선 규칙을 덮어쓴다. 다만 부모 폴더가 제외되어 있으면 그 안의 파일만 허용하는 규칙으로는 다시 포함할 수 없다. 폴더 접근도 허용되어 있는지 함께 확인해야 한다. [패턴 규칙](https://git-scm.com/docs/gitignore#_pattern_format)

`__pycache__/`와 `*.py[co]`를 허용 목록 뒤에 두므로 `archive`, `data/calib`, `firmware` 아래의 Python 캐시도 제외한다. 앞쪽의 `.venv/`, `.idea/` 규칙은 뒤의 경로별 허용 규칙에 따라 덮어쓰일 수 있다.

## 4. 새로운 파일을 추가하는 절차

### 4.1. 위치·확장자·깊이 확인

먼저 파일을 저장소에 남길 것인지 정하고, 해당 파일의 경로가 현재 허용 범위에 들어가는지 확인한다.

| 새 파일 예시 | 현재 규칙 | 필요한 조치 |
|---|---|---|
| `host/new_tool.py` | 허용 | `.gitignore` 수정 없이 추가 |
| `docs/gitignore.md` | 허용 | `.gitignore` 수정 없이 추가 |
| `tests/host/test_parser.py` | 허용 | `.gitignore` 수정 없이 추가 |
| `archive/old/new.bin` | 허용 | `.gitignore` 수정 없이 추가 |
| `host/helpers/parser.py` | 제외 | 해당 파일이나 하위 폴더의 Python 파일을 허용 |
| `firmware/include/new.h` | 허용 | `firmware` 전체를 허용하므로 `.gitignore` 수정 없이 추가 |
| `tests/firmware/test_listener.c` | 제외 | 현재는 Python만 허용하므로 C 테스트를 별도로 허용 |
| `tests/new_runner.py` | 제외 | `tests` 루트는 지정한 실행 파일만 허용하므로 별도 허용 |
| `docs/setup/guide.md` | 제외 | `docs` 하위 폴더의 문서를 별도로 허용 |
| `data/new_capture.txt` | 제외 | 현재 로그 제외 방침에 맞는 동작. 실제 파일은 로컬에 유지 |

### 4.2. Git이 적용한 규칙 확인

```bash
git status --short --untracked-files=all
git check-ignore -v --no-index -- host/new_tool.py
git ls-files -- host/new_tool.py
```

- `git status`: 추가 가능한 새 파일은 `??`로 표시한다. 무시된 파일은 기본적으로 보이지 않는다.
- `git check-ignore -v --no-index`: 규칙 파일, 줄 번호, 마지막으로 일치한 패턴을 출력한다. 패턴이 `!`로 시작하면 허용, `*` 등의 제외 패턴이면 무시 대상이다. 아무 규칙에도 일치하지 않아 출력이 없는 경우도 무시 대상이 아니다.
- `--no-index`: 이미 추적 중인 파일도 현재 무시 규칙만 기준으로 검사한다. 추적 목록을 변경하지 않는다.
- `git ls-files`: 경로가 출력되면 추적 목록에 들어 있다. 출력이 없으면 아직 추적 목록에 없다.

`check-ignore`는 허용 규칙도 출력할 수 있으므로, 출력이 있다는 이유만으로 제외되었다고 판단하지 않는다. [명령과 출력 해석](https://git-scm.com/docs/git-check-ignore)

### 4.3. 필요한 범위만 허용

예를 들어 `host/helpers/parser.py`를 추가하려면 목적에 맞는 규칙 하나를 선택한다.

```gitignore
# 특정 파일 하나
!host/helpers/parser.py

# helpers 바로 아래의 모든 Python 파일
!host/helpers/*.py

# host 전체 하위 폴더의 Python 파일
!host/**/*.py
```

세 규칙을 모두 추가할 필요는 없다. 특정 파일만 관리할 것인지, 같은 종류의 파일을 계속 추가할 것인지에 따라 범위를 정한다. 다른 폴더도 같은 방식으로 지정한다.

```gitignore
!tests/firmware/*.c
!docs/setup/*.md
```

파일 하나를 추가하기 위해 `!*.py`처럼 저장소 전체를 허용할 필요는 없다. 규칙을 수정한 뒤에는 추가하려는 파일과 계속 제외할 파일을 모두 `git check-ignore -v --no-index`로 확인한다. 실제 출력이 예상과 다르면 나중에 나오는 규칙, 부모 폴더 제외, 하위 폴더의 `.gitignore`, `.git/info/exclude`, 전역 제외 설정을 확인한다.

허용 범위가 바뀌면 이 문서의 현재 범위 표와 예시도 함께 갱신한다.

### 4.4. 파일 추가 및 커밋 내용 확인

기존 규칙이 허용하는 새 파일은 해당 파일만 추가한다.

```bash
git add -- host/new_tool.py
```

규칙을 바꿨다면 `.gitignore`와 새 파일을 함께 추가한다. 아래는 `host/helpers/parser.py`의 허용 규칙을 추가한 경우의 예시다.

```bash
git add -- .gitignore host/helpers/parser.py
git diff --cached --stat
git diff --cached
```

변경 파일과 내용을 확인한 뒤 커밋한다. `git add -f`로 강제 추가하면 허용 목록을 보완하지 않은 채 파일이 추적될 수 있으므로, 새로운 종류의 파일은 규칙을 정리하고 일반 `git add`로 추가한다.

## 5. 기존 파일을 추적에서 제외할 때

`.gitignore` 수정은 이미 추적 중인 파일을 추적 목록에서 제거하지 않는다. 현재 추적 목록 전체는 다음 명령으로 확인한다.

```bash
git ls-files
```

기존 파일을 추적에서 빼려면 제외 규칙을 정리하고 해당 파일에 `git rm --cached -- <파일 경로>`를 사용한다. `--cached`는 로컬 파일을 유지하면서 인덱스에서만 제거하며, 이 변경을 커밋하면 이후 저장소에서는 해당 파일이 빠진다. 폴더 전체에는 `-r`을 사용하고, `.gitkeep`만 남길 경우에는 그 파일을 다시 `git add`한다.

따라서 파일을 로컬에서 지우는 일, 무시 규칙을 바꾸는 일, Git 추적 목록에서 제거하는 일은 구분해서 처리한다.
