"""호스트 공용 장치 식별자, 프레임 필드와 측위 단위."""

from pathlib import Path


#[1]: USB 연결과 앵커 역할
BAUD = 230400
J9_USB_VID = 0x1366
J20_USB_ID = (0x1915, 0x520F)
PI_GROUPS = {1: "PI5", 2: "PI4"}
ANCHOR_ROLES = {"RX1", "RX2", "RX3", "RX4"}
LOG_DIR = Path(__file__).resolve().parents[2] / 'data' / 'logs'

#[2]: UWB 타임스탬프와 시계 모델
C = 299_792_458.0   # 전파 속도 [m/s]
U = 15.65e-12       # UWB 카운터 한 틱 [s]
WRAP = 2 ** 40      # 40비트 시각 카운터의 순환 주기
CNT_M = U * C       # 카운터 한 틱의 전파 거리 [m]
POSITION_LIMIT_M = 30.0  # 실시간·재생에서 표시하는 각 좌표축의 절댓값 상한
CLOCK_WINDOW = 10   # 시계 모델에 사용하는 표본 수
CLOCK_HISTORY = 1024  # 최대 10초 뒤에 보고되는 t1을 위해 이전 Sync 이력을 보관
CLOCK_MAX_AGE_S = 0.3
SYNC_MATCH_MARGIN_S = 0.02  # 기존 오프셋으로 예측한 송신 시각과의 최대 차이

#[3]: UWB 프레임의 8비트 시퀀스와 필드 위치
SEQ_WRAP = 2 ** 8
SYNC_MAC = 0x0001
TAG_MAC = 0x0002
SYNC_ID_BYTES = 6  # 확장 식별자 2바이트 + 32비트 ID
I_SEQ, I_MAC = 2, 7
I_PSEQ, I_T1, I_SSEQ, I_T4 = 9, 10, 15, 16
