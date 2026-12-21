# LED Matrix Display — Raspberry Pi 5

UWB 지게차–작업자 상대 측위 시스템의 방향별 위험 상태를 표시하기 위한 RGB LED Matrix 모듈입니다.

실시간 측위와 두 점등 테스트는 같은 Pi 5 드라이버를 사용합니다. **위험도 판정은 아직 구현되지 않았습니다.** 실시간 실행 중에는 여섯 구역이 모두 미판정으로 소등됩니다. 소등을 안전 신호로 해석할 수 없습니다.

## 실시간 실행

`run.config`의 `led_matrix`는 기본값이 `false`입니다. 웹 뷰어는 물리 패널 없이도 사용할 수 있습니다. Pi 5에서 아래의 LED 의존성을 설치하고 패널 출력을 사용하려면 기존 설정에서 다음 두 항목을 지정한 뒤 `realtime.py`를 다시 실행합니다.

```json
{
    "device_group": "PI5",
    "led_matrix": true
}
```

Pi 4와 Pi 5 중 실행 중인 호스트 한 대만 사용합니다. Pi 4 드라이버는 구현 전입니다. 패널 초기화 또는 출력에 실패하면 오류를 알리고 측위와 웹 뷰어는 계속 실행합니다. 패널 종료 시에는 소등을 시도합니다.

- `host/classes/safety_manager.py`에서 동일 Blink의 위치, 앵커별 추론, 태그·보드 속력과 시각을 받습니다. 필터에서 제외된 위치는 미확인으로 전달합니다.
- 계산 프로세스가 구역 상태를 만들고 웹·로깅 프로세스가 `display/controller.py`를 통해 패널 출력을 담당합니다. 멀티스레드 모드에서도 같은 구역 순서와 드라이버를 사용합니다.
- 구역 순서는 전방 좌·중·우, 후방 좌·중·우입니다. `display/base.py`에 패널 경계와 색상 보정이 정의돼 있습니다.

## 웹 미리보기

실시간 웹 뷰어 상단의 **LED 매트릭스**를 켜면 64×32 패널에 보낼 6구역 상태와 장치 연결 상태가 표시됩니다. 실제 픽셀의 점등 여부를 측정한 값은 아닙니다. **고정 점등 예시 · 웹 전용**을 펼치면 물리 패널에 명령을 보내지 않고 `01_six_zone.py`와 같은 색 배치를 확인할 수 있습니다. 기존 로그에는 구역 상태가 없어 재생 화면에서는 이 열을 숨깁니다.

## 1. 하드웨어 구성

| 항목 | 사양 |
|---|---|
| 호스트 | Raspberry Pi 5 |
| LED 컨트롤러 | Adafruit RGB Matrix Bonnet |
| LED 패널 | P2.5 RGB LED Matrix |
| 해상도 | 64 × 32 (2,048 pixels) |
| 인터페이스 | HUB75 |
| 스캔 방식 | 1/16 Scan |
| 주소선 | A, B, C, D (4개) |
| 패널 전원 | DC 5V / 2.5A 이상 |
| 현재 테스트 전원 | DC 5V / 3A |
| 제어 라이브러리 | Adafruit Piomatter (RP1 PIO) |

연결 구성:

- Raspberry Pi 5의 40핀 GPIO에 RGB Matrix Bonnet 장착
- Bonnet의 HUB75 출력과 LED 패널의 HUB75 INPUT 연결
- Raspberry Pi 5와 LED 패널에 각각 별도 5V 전원 공급
- Bonnet 자체 전원도 현재 별도로 연결하여 테스트 중

**참고:** 최초 128×64 패널로 가정했으나 실제 제품은 64×32입니다. 따라서 다섯 번째 주소선 E는 사용하지 않습니다. Bonnet에는 이전 테스트에서 E–8 납땜이 적용된 상태이며, 향후 하드웨어 정리 시 점검이 필요합니다.

## 2. 소프트웨어 환경

- OS: Raspberry Pi OS (Raspberry Pi 5)
- Language: Python 3
- LED Library: `adafruit_blinka_raspberry_pi5_piomatter`
- Dependencies: `numpy`, `adafruit-blinka`, `Adafruit-Blinka-Raspberry-Pi5-Piomatter`
- Virtual Environment: 저장소의 `.venv`

### 가상환경과 LED 의존성 설치

```bash
cd ~/uwb-forklift-safety
./setup.sh
source .venv/bin/activate
python -m pip install adafruit-blinka Adafruit-Blinka-Raspberry-Pi5-Piomatter
```

가상환경을 활성화하면 터미널에 `(.venv)`가 표시됩니다. `sh tests/run_tests.sh`는 같은 환경을 사용합니다.

비활성화:

```bash
deactivate
```

## 3. LED Matrix 구동 설정

현재 정상적인 6구역 표시가 확인된 설정입니다.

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
YELLOW = (100, 0, 18)
RED    = (100, 0, 0)
```

- GREEN: 안전
- YELLOW: 주의 (황색/주황색)
- RED: 위험

## 4. 6구역 분할 구조

LED 패널을 2행 × 3열로 분할하여 지게차 주변의 여섯 방향을 표현합니다.

| | 좌측 | 중앙 | 우측 |
|---|---|---|---|
| 전방 (Row 0) | 좌측 전방 | 전방 | 우측 전방 |
| 후방 (Row 1) | 좌측 후방 | 후방 | 우측 후방 |

픽셀 경계:

```python
X_EDGE = [0, 21, 43, 64]
Y_EDGE = [0, 16, 32]
```

각 구역은 가로 21~22픽셀, 세로 16픽셀로 구성됩니다.

## 5. 테스트 코드

### 01_six_zone.py — 고정 색상 테스트

6개 구역을 서로 다른 색상으로 고정 점등합니다.

| | 좌측 | 중앙 | 우측 |
|---|---|---|---|
| 전방 | GREEN | YELLOW | RED |
| 후방 | RED | YELLOW | GREEN |

실행:

```bash
cd ~/uwb-forklift-safety
source .venv/bin/activate
python tests/run_tests.py 5
```

### 02_random_zone.py — 랜덤 색상 테스트

6개 구역의 색상이 1초마다 무작위로 변경됩니다.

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
- 2×3 구역 분할
- 고정 색상 표시
- 랜덤 색상 변경

**추가 점검 필요**

- 일부 LED 행의 밝기가 다른 행보다 약하게 나타남
- 5V 3A 전원 변경 후에도 일부 밝기 불균일 현상이 남아 있음
- HUB75 신호 타이밍, 케이블 및 패널 드라이버 점검 필요
- 실제 안전장치 적용 전 안정적인 점등 및 오류 처리 검증 필요

## 7. 향후 개발 계획

1. 측위 데이터 품질 및 경보 유효 시간 기준 검증
2. 지게차 기준 좌측/중앙/우측 및 전방/후방 영역 결정
3. 작업자와의 거리 및 위험도 계산
4. 위험 등급에 따라 해당 구역 색상 변경
5. 측위 데이터 미수신 또는 오류 시 별도 경고 상태 처리

여러 태그가 같은 구역에 존재할 때의 판정 통합 정책도 별도로 구현하고 검증해야 합니다.

현재 테스트 코드는 Raspberry Pi 5의 PioMatter 환경을 기준으로 작성되었습니다.
