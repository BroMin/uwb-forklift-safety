# LED Matrix Display — Raspberry Pi 4 / 5

UWB 지게차–작업자 상대 측위 시스템의 방향별 위험 상태를 표시하기 위한 RGB LED Matrix 모듈입니다.

실시간 측위와 두 점등 테스트는 실행 중인 보드에 맞는 드라이버를 자동으로 선택합니다. 자동 출력은 태그별 위험 상태를 8구역에 표시합니다. 소등을 안전 신호로 해석할 수 없습니다.

## 실시간 실행

물리 패널을 사용하려면 공통 가상환경을 준비한 뒤 `run.config`에서 `"led_matrix": true`로 설정하고 `realtime.py`를 다시 실행합니다. 기본값은 `false`이며, 이때는 GPIO에 접근하지 않고 웹 미리보기만 사용합니다.

`device_group`은 UWB 장치 등록 그룹입니다. LED 드라이버는 이 설정과 별개로 Linux 장치 트리의 `/proc/device-tree/model` 또는 `/sys/firmware/devicetree/base/model`을 읽어서 선택합니다. Pi 4와 Pi 5 중 실제 호스트 한 대만 사용합니다.

- Raspberry Pi 4는 `display/pi4.py`에서 `rgbmatrix`를 사용합니다.
- Raspberry Pi 5는 `display/pi5.py`에서 PioMatter를 사용합니다.
- 모델을 확인할 수 없거나 초기화 중 예외가 발생하면 출력 오류를 표시하고 측위와 미리보기를 계속합니다. 다른 보드의 드라이버로 재시도하지 않습니다. 종료 시에는 패널 소등을 시도합니다.

- `host/classes/safety_manager.py`에서 동일 Blink의 위치, 앵커별 추론, 태그·보드 속력과 시각을 받습니다. 필터에서 제외된 위치는 미확인으로 전달합니다.
- 계산 프로세스는 태그별 상대 좌표와 시각을 보냅니다. 웹·로깅 프로세스에서 탐지 반경을 적용하고, 방향별로 가장 높은 단계를 골라 `display/controller.py`로 출력합니다. 멀티스레드 모드에서도 같은 구역 순서와 드라이버를 사용합니다.
- 구역 순서는 전방 좌·중·우, 후방 좌·중·우, 좌측, 우측입니다. `display/base.py`에 패널 경계와 색상 보정이 정의돼 있습니다.

## 웹 미리보기

실시간 웹 뷰어 상단의 **LED 매트릭스**는 열의 표시 여부만 바꿉니다. 열을 닫아도 패널 출력은 유지됩니다. 화면은 64×32 패널에 요청한 상태를 보여주며, 실제 픽셀의 점등 여부는 확인하지 않습니다. 기록 재생에서는 이 열을 숨깁니다.

- **자동 출력**은 실행할 때 켜집니다. 끄는 순간 8구역이 모두 소등되고 수동 조작이 가능합니다. 여덟 방향을 각각 소등, 초록, 노랑, 빨강 중에서 선택하거나 **전체 소등**을 누르세요.
- `led_matrix`가 `true`이고 드라이버가 열린 경우 수동 변경도 즉시 패널에 전달됩니다. 패널을 사용하지 않거나 오류가 발생하면 미리보기에만 반영됩니다.
- 자동 출력을 다시 켜면 최신 판정으로 복귀합니다. 수동 설정은 실시간 뷰어 전체에 공유되며 실행 종료 시 초기화됩니다. 원격 조작에는 상단의 공통 제어 코드가 필요합니다.

## 1. 하드웨어 구성

| 항목 | 사양 |
|---|---|
| 호스트 | Raspberry Pi 4 또는 5 |
| LED 컨트롤러 | Adafruit RGB Matrix Bonnet |
| LED 패널 | P2.5 RGB LED Matrix |
| 해상도 | 64 × 32 (2,048 pixels) |
| 인터페이스 | HUB75 |
| 스캔 방식 | 1/16 Scan |
| 주소선 | A, B, C, D (4개) |
| 패널 전원 | DC 5V / 2.5A 이상 |
| 현재 테스트 전원 | DC 5V / 3A |
| 제어 라이브러리 | Pi 4는 rgbmatrix, Pi 5는 Adafruit PioMatter |

Pi 5에서 확인한 연결 구성

- Raspberry Pi 5의 40핀 GPIO에 RGB Matrix Bonnet 장착
- Bonnet의 HUB75 출력과 LED 패널의 HUB75 INPUT 연결
- Raspberry Pi 5와 LED 패널에 각각 별도 5V 전원 공급
- Bonnet 자체 전원도 현재 별도로 연결하여 테스트 중

**참고:** 최초 128×64 패널로 가정했으나 실제 제품은 64×32입니다. 따라서 다섯 번째 주소선 E는 사용하지 않습니다. Bonnet에는 이전 테스트에서 E–8 납땜이 적용된 상태이며, 향후 하드웨어 정리 시 점검이 필요합니다.

## 2. 소프트웨어 환경

Pi 4와 Pi 5 모두 `./setup.sh`로 같은 `requirements.txt`를 사용합니다. ARM Linux에서는 프로젝트 `.venv`에 Blinka, PioMatter, rgbmatrix를 함께 설치합니다. 실제 출력 시에만 해당 보드의 드라이버를 불러옵니다. Windows 개발 환경에서는 LED 패키지를 생략합니다.

Python 3.11 이상이 필요합니다. 64비트 Raspberry Pi OS와 Python 3.11~3.13 조합에서는 [PioMatter 배포 휠](https://pypi.org/project/Adafruit-Blinka-Raspberry-Pi5-Piomatter/1.0.0/#files)을 사용할 수 있습니다. 그 외 환경에서는 소스 빌드가 필요할 수 있습니다. [rgbmatrix](https://github.com/hzeller/rpi-rgb-led-matrix/tree/6d137a4abea24dbb543844462862b508938670f7/bindings/python)는 양쪽 모두 같은 버전의 소스로 빌드합니다.

최초 한 번 시스템 빌드 도구와 Python 헤더를 준비합니다.

```bash
sudo apt-get install build-essential cmake python3-dev python3-venv
```

프로젝트를 받거나 의존성이 변경된 경우 아래 명령을 실행합니다.

```bash
cd ~/uwb-forklift-safety
./setup.sh
.venv/bin/python -m pip check
.venv/bin/python -m pip show Adafruit-Blinka Adafruit-Blinka-Raspberry-Pi5-Piomatter rgbmatrix
```

Pi 4에서는 `/dev/gpiomem` 접근 권한을 확인하세요. 기본 Bonnet 배선(`adafruit-hat`)과 `gpio_slowdown=2`를 시작값으로 사용합니다. Pi 5에서는 PIO 장치 접근 권한이 필요합니다. 실제 점등은 아래의 8구역 테스트로 확인하세요.

## 3. LED Matrix 구동 설정

Pi 5에서 기존 패널을 점등할 때 사용한 설정입니다.

```python
WIDTH = 64
HEIGHT = 32

geometry = piomatter.Geometry(
    width=64,
    height=32,
    n_addr_lines=4,
    n_planes=6,
    n_temporal_planes=0,
    rotation=piomatter.Orientation.Normal
)
```

초기 테스트에서 기본 색 깊이 설정은 깜빡임이 심했으며, `n_planes=6` 설정에서 화면이 개선되었습니다.

`n_planes=4`에서는 정상 점등되지 않아 사용하지 않습니다.

### 색상 정의

실제 패널에서 GREEN과 BLUE 채널이 반대로 나타나므로 framebuffer의 색 순서를 보정하여 사용합니다.

```python
OFF    = (0, 0, 0)
GREEN  = (0, 0, 40)
YELLOW = (56, 0, 56)
RED    = (100, 0, 0)
```

- GREEN: 주의
- YELLOW: 경고 (노랑). 패널의 빨강과 초록을 같은 세기로 설정하고 웹에서는 밝기를 정규화해 `#FFFF00`으로 표시합니다.
- RED: 위험

## 4. 8구역 방사형 표시

패널 위쪽이 전방입니다. 중심을 기준으로 45°씩 나누며 모든 픽셀을 가장 가까운 방향에 배정합니다. 전체를 같은 색으로 켜면 경계에 꺼진 LED가 남지 않습니다.

| 좌측 | 중앙 | 우측 |
|---|---|---|
| 0 전방 좌측 (+45°) | 1 정면 (0°) | 2 전방 우측 (−45°) |
| 6 좌측 (+90°) | 기준점 | 7 우측 (−90°) |
| 3 후방 좌측 (+135°) | 4 정후방 (180°) | 5 후방 우측 (−135°) |

각도는 정면에서 좌측으로 갈수록 증가합니다. 정면은 [−22.5°, +22.5°)이고 정확히 +22.5°인 위치는 전방 좌측에 포함됩니다. 중심에 있는 태그는 정면으로 표시합니다.

`display.controller.LAYOUT['pixels']`에 행 우선 순서로 담긴 구역 번호(0~7) 2,048개를 웹과 물리 패널이 공유합니다.

위치 지도의 **탐지 구역**에서 주의·경고·위험 기본 반경을 m 단위로 조정합니다. 같은 방향은 빨강, 노랑, 초록 순으로 우선합니다. 마지막 유효 좌표가 2초 이상 갱신되지 않은 태그는 마지막 표시를 유지하고 웹에 미확인으로 표시합니다. 이 표시는 인증된 안전 장치가 아니며 실제 위험 감지 성능은 별도 검증이 필요합니다.

## 5. 테스트 코드

### 01_eight_zone.py — 고정 색상 테스트

8개 구역을 아래와 같이 고정 점등합니다.

| | 좌측 | 중앙 | 우측 |
|---|---|---|---|
| 전방 | GREEN | YELLOW | RED |
| 좌우 | GREEN | 기준점 | RED |
| 후방 | RED | YELLOW | GREEN |

실행:

```bash
cd ~/uwb-forklift-safety
source .venv/bin/activate
python tests/run_tests.py 5
```

### 02_random_zone.py — 랜덤 색상 테스트

8개 구역의 색상이 1초마다 무작위로 변경됩니다.

- 각 구역은 독립적으로 GREEN, YELLOW, RED 중 한 가지 색상을 선택합니다.
- 직전 색상과 다른 색상을 선택하도록 구현했습니다.
- 점등 변경 간격은 `INTERVAL = 1.0`으로 설정했습니다.

실행:

```bash
cd ~/uwb-forklift-safety
source .venv/bin/activate
python tests/run_tests.py 6
```

실제 패널을 제어하는 실시간 프로그램과 점등 테스트는 한 번에 하나만 실행합니다.

각 테스트는 10초 후 전체 LED를 끕니다. 중간에 끝내려면 `Ctrl+C`를 누릅니다.

## 6. 현재 구현 상태 및 알려진 문제

**구현 완료**

- LED Matrix와 Raspberry Pi 5 연결
- PioMatter를 이용한 RGB 점등
- GREEN / YELLOW / RED 색상 보정
- 중심 기준 45° 방사형 8구역 분할
- 고정 색상 표시
- 랜덤 색상 변경

**추가 점검 필요**

- 일부 LED 행의 밝기가 다른 행보다 약하게 나타남
- 5V 3A 전원 변경 후에도 일부 밝기 불균일 현상이 남아 있음
- HUB75 신호 타이밍, 케이블 및 패널 드라이버 점검 필요
- 실제 안전장치 적용 전 안정적인 점등 및 오류 처리 검증 필요

## 7. 실기 검증 항목

측위 품질, 지게차 기준 방향 설정, 위험 등급별 거리 기준과 여러 태그의 통합 표시를 실제 장비로 검증해야 합니다. 오래된 태그의 마지막 위험 상태 유지가 현장 운영에 적절한지도 확인해야 합니다.

Pi 4와 Pi 5는 모의 드라이버로 픽셀과 프레임 갱신을 검증했습니다. 새 방사형 표시의 물리 패널 방향, 색상과 밝기, 갱신 안정성은 실기 확인이 필요합니다.
