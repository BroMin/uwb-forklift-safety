#!/usr/bin/env python3
"""
uwb_realtime.py — 실시간 태그 측위

RX1(마스터)의 Sync와 태그 Blink에 실린 시각 보고를 이용해 태그의 (x,y)를 추정한다.
같은 Blink의 앵커 4대 수신과 후속 t1 보고를 모아 TWR 기준거리와 TDoA 거리차를 계산한다.

구조
    UART 4채널 수신 (스레드 4개)
        → 줄 파싱 → 시계 모델 갱신(deque)
        → 태그 패킷 짝맞춤 → 기준거리/거리차 → 선형 초기해 및 Gauss-Newton → 좌표
        → 터미널 출력 + CSV 저장 (+ 선택적 실시간 그래프)

TAG_K_M과 ANT_DELAY_M의 기본값은 미검증 보정값이다. 실험에 맞는 --k/--delta를 지정한다.
CSV에 왕복 측정량과 거리차 보정 전 dt를 저장하므로 --replay로 보정값을 바꿔 재계산할 수 있다.
실시간 수신은 Linux 포트 경로를 사용하며, RX1의 LISTENER/SYNCM 1 상태는 별도로 준비한다.

사용법
    python3 uwb_realtime.py --k -0.5885 --delta -0.268
    python3 uwb_realtime.py --k -0.5885 --delta -0.268 --plot
    python3 uwb_realtime.py --quiet                     # 좌표별 출력 생략, 통계는 출력
    python3 uwb_realtime.py --replay <csv> --delta -0.30 # 저장 CSV의 좌표 재계산
"""

import argparse
import csv
import datetime
import os
import re
import struct
import sys
import threading
import time
from collections import defaultdict, deque
import numpy as np

#CONFIGURATIONS =========================================================================================================================================================================================================================================
C     = 299_792_458.0
U     = 15.65e-12
WRAP  = 2 ** 40
CNT_M = U * C # 4.69 mm
BAUD  = 230400

SN_MAPS = {
    # Mode 1: Raspberry Pi 5
    1: {
        '760226605': 'RX1',
        '760226558': 'RX2',
        '760225121': 'RX3',
        '760226526': 'RX4',
    },

    # Mode 2: Raspberry Pi 4
    2: {
        '760197764': 'RX1',
        '760144486': 'RX2',
        '760143773': 'RX3',
        '760197326': 'RX4',
    },
}

ANCHORS = {'RX1': (0.00, 0.00),
           'RX2': (0.00, -0.45),
           'RX3': (-0.50, -0.45),    
           'RX4': (-0.50, 0.00),
           }
MASTER = 'RX1'
SLAVES = [n for n in ANCHORS if n != MASTER]

# ⚠️ 미검증 상수 2개. uwb_xy.py --calib 로 구한 값을 넣을 것.
#    DELTA : 마스터 TX/RX 안테나 지연 차 — 세 TDoA 에 공통으로 더해짐
#    K     : 태그 TX/RX 안테나 지연 차   — 왕복 측정에 들어감
ANT_DELAY_M = -0.296
TAG_K_M     = -0.643

# 태그 프레임 추가 필드
I_PSEQ, I_T1, I_SSEQ, I_T4 = 9, 10, 15, 16
TAG_MAC = 0x0002
ACCEL_FRAME_LEN = 31  # Includes the 2-byte FCS in the listener report.
ACCEL_HEADER_IDX = 21
ACCEL_HEADER = b'\xA5\x01'
ACCEL_AXES = struct.Struct('>hhh')  # Signed X/Y/Z in mg.
ACCEL_STALE_S = 1.0

WIN           = 10   # 시계 모델 창 (AndyA 와 동일)
PENDING       = 600  # 보류 큐. 앵커 간 로그 순서 어긋남을 흡수
BUFLEN        = 1500 # 앵커별 태그 버퍼
ALIGN_VOTE    = 5    # 바퀴 보정 확정에 필요한 동일 후보 수
REALIGN_AFTER = 300  # 연속 조회 실패 시 재정렬
MAX_EXTRAP_S  = 0.3  # 시계 모델 외삽 허용 시간(초).
                     # 이보다 오래된 모델로는 좌표를 내지 않는다
SYNC_MAC = 0x0001
I_SEQ, I_MAC = 2, 7

LOG_DIR = os.path.expanduser('~/uwb_logs')

LINE_RE = re.compile(r'JS[0-9A-Fa-f]{4}\{"LSTN":\[(?P<lstn>[^\]]+)\].*?'
                     r'"TS40":"0x(?P<ts>[0-9A-Fa-f]+)".*?'
                     r'"O":(?P<o>-?\d+),"rsl":(?P<rsl>-?[\d.]+),"fsl":(?P<fsl>-?[\d.]+)')
TXTS_RE = re.compile(r'TXTS:\s+(?P<seq>[0-9A-Fa-f]{2})\s+0x(?P<ts>[0-9A-Fa-f]{10})')
#CONFIGURATIONS END =====================================================================================================================================================================================================================================



#UTILS ==================================================================================================================================================================================================================================================
def unwrapper():
    """
    40비트 시각의 순환을 풀어 연속 카운트로 변환하는 함수를 생성함
    반환: 이전 원시값과 누적값을 기억하는 f(v)
    표본 사이 차이를 반주기 이내로 해석하며, 작은 순서 역전은 음수 차이로 처리함
    """
    #[1]: 이 변환 함수에서 사용할 이전 원시값과 누적값 준비
    st = {'prev': None, 'acc': 0}

    def f(v):
        """새 40비트 시각 v를 받아 순환을 해제한 장치 시각 [count]을 반환함"""
        #[1]: 첫 표본은 원시값을 누적값의 시작점으로 사용
        if st['prev'] is None:
            st['acc'] = v
        else:
            #[2]: 순환을 고려한 차이를 구하고, 반주기보다 크면 음수 차이로 해석
            d = (v - st['prev']) % WRAP
            if d > WRAP // 2:
                d -= WRAP
            st['acc'] += d
        #[3]: 다음 호출을 위해 원시값을 기억하고 확장 시각 반환
        st['prev'] = v
        return st['acc']

    #[2]: 상태를 공유하는 내부 함수 자체를 반환
    return f

def tof_cnt(p, q):
    """
    알려진 두 좌표 사이의 이론 전파 이동 시간을 장치 카운트로 환산함
    p: 첫 지점의 (x,y) 좌표 [m]
    q: 둘째 지점의 (x,y) 좌표 [m]
    반환: 거리 / 전파 속도 / 카운트당 시간 [count]
    """
    #[1]: 직선거리 [m] -> 이동 시간 [s] -> 장치 카운트로 변환
    return float(np.hypot(p[0] - q[0], p[1] - q[1]) / C / U)

"""
TAU:  

_A: 

_A2: 

_M:

_MP:
"""
TAU = {n: tof_cnt(ANCHORS[MASTER], ANCHORS[n]) for n in ANCHORS}
_A  = np.array([ANCHORS[MASTER]] + [ANCHORS[n] for n in SLAVES], dtype=np.float64)
_A2 = (_A ** 2).sum(1)
_M  = 2.0 * (_A[1:] - _A[0])
_MP = np.linalg.inv(_M.T @ _M) @ _M.T # 앵커 고정이므로 미리 계산

def solve_xy(r):
    """
    네 앵커까지의 추정거리로 선형 최소제곱 초기 좌표를 구함
    r: RX1, RX2, RX3, RX4 순서의 거리 배열 [m]
    반환: 태그의 [x,y] 초기 좌표 [m] (이후 Gauss-Newton의 시작점으로 사용)
    """
    #[1]: 앵커별 제곱거리식에서 RX1 식을 뺀 선형방정식의 우변 구성
    b = _A2[1:] - _A2[0] - r[1:]**2 + r[0]**2
    #[2]: 고정된 앵커 배치로 미리 계산한 최소제곱 행렬을 곱해 좌표 반환
    return _MP @ b

def fit_predict(xs, ys, x):
    """
    표본에 1차 회귀를 적용하고 지정한 x에서 y를 예측함
    xs/ys: 서로 대응하는 입력 시각과 시각차 표본, x: 예측할 입력 시각
    반환: 예측한 시각차, 기울기를 구할 수 없으면 np.nan
    큰 장치 시각끼리 계산할 때 소거오차를 줄이도록 첫 표본을 원점으로 옮김
    """
    #[1]: 첫 표본을 기준으로 입력값과 출력값을 중심화
    x0, y0 = xs[0], ys[0]
    a  = np.fromiter((v - x0 for v in xs), float, len(xs))
    b  = np.fromiter((v - y0 for v in ys), float, len(ys))
    n  = a.size
    sa = a.sum()
    #[2]: 최소제곱 기울기의 분모 확인 (입력값이 모두 같으면 계산 불가)
    d = n * (a @ a) - sa * sa
    if d == 0:
        return np.nan
    #[3]: 기울기를 구하고 원래 좌표계의 예측값으로 환산
    k = (n * (a @ b) - sa * b.sum()) / d
    return y0 + k * (x - x0) + (b.sum() - k * sa) / n
#UTILS END ==============================================================================================================================================================================================================================================










#TRACKER ================================================================================================================================================================================================================================================
class Tracker:
    """
    RX1(마스터)을 기준으로 앵커와 태그의 시각 관계 및 패킷을 관리하고, 태그의 (x,y)를 계산함

    입력: reader가 on_txts()로 전달하는 RX1 Sync 송신 시각과 on_lstn()으로 전달하는 수신 보고
    처리: 시각/패킷 번호 순환 해제 -> 시계 모델 및 바퀴 정렬 -> TWR/TDoA -> 좌표 계산
    출력: 완료된 좌표를 fixes에 모아두고, main이 drain()으로 가져가 CSV 및 화면에 사용

    같은 Blink의 앵커 4대 수신과 다음 Blink에 실려 오는 t1 보고를 모아 계산 조건을 확인함
    여러 reader가 하나의 Tracker를 공유하며, 입력 처리와 drain()은 lock으로 상호 접근을 보호함
    좌표 계산은 해당 메서드를 호출한 reader 스레드에서 진행됨
    """
    CYCLE = 256 * 10.19e-3 / U # 기존 주기 가정의 256개 전송 시간 [count], 현재 메서드에서는 미사용

    def __init__(self, tag_k, delta):
        """
        거리 보정값과 앵커/태그의 시각, 패킷, 결과 버퍼를 초기화함
        tag_k: RX1-태그 왕복 측정량에 적용할 보정값 [m]
        delta: RX1 기준 거리차에 공통으로 더할 보정값 [m]

        표기: n은 앵커 이름, g는 앵커별 Blink 확장 번호, gm/gp는 RX1 기준 Blink 확장 번호
        T/rx_ts/t1/t4는 순환을 해제한 장치 시각 [count], rsl은 수신 신호 세기 [dBm]
        """
        #[1]: 거리 계산 보정값과 공유 상태 접근용 lock 준비
        self.tag_k = tag_k            # d1 = (왕복 측정량 - tag_k) / 2에 사용
        self.delta = delta            # d_i = d1 + TDoA 거리차 + delta에 사용
        self.lock  = threading.Lock() # reader 입력 처리와 main의 drain()이 겹치지 않도록 보호

        #[2]: 앵커별 시각 순환 해제와 Sync 시계 모델 준비
        self.uw    = defaultdict(unwrapper)  # 앵커마다 별도 변환 함수 생성, RX1의 TX/RX는 같은 함수를 공유
        self.tx    = deque(maxlen=512)       # RX1의 실제 Sync 송신 보고: (T, 8비트 seq)
        self.model = {n: [] for n in SLAVES} # 각 앵커의 (Sync 수신 시각, 수신 시각 - T) 회귀 표본
        # model은 시각순으로 정렬되며, 예측할 시각 이하의 최근 WIN개 표본을 사용

        #[3]: 앵커별 태그 수신 기록과 8비트 패킷 번호의 확장 상태 준비
        self.tag   = {n: {} for n in ANCHORS}                   # 앵커별 {g: (태그 수신 시각, rsl)}
        self.order = {n: deque(maxlen=BUFLEN) for n in ANCHORS} # 오래된 tag 항목을 지울 때 사용할 g의 도착 순서
        self.gc    = {n: 0 for n in ANCHORS}                    # seq 순환에 따라 256씩 조정할 누적 기준값
        self.pseq  = {n: None for n in ANCHORS}                 # 직전에 받은 8비트 seq, 첫 수신 전에는 None

        #[4]: RX2~4의 Blink 확장 번호를 RX1에 맞출 바퀴 정렬 상태 준비
        self.shift = {n: None for n in SLAVES}             # 256의 배수인 번호 차이: gm = g - shift[n], None은 미확정
        self.vote  = {n: defaultdict(int) for n in SLAVES} # 정렬 후보별 누적 관측 횟수, ALIGN_VOTE 이상이면 확정
        self.miss  = {n: 0 for n in SLAVES}                # 같은 Blink 조회의 연속 실패 수, REALIGN_AFTER 초과 시 재정렬

        #[5]: 동일 Blink의 수신 조건과 아직 짝을 못 찾은 Sync 보고 관리
        self.ready = defaultdict(set) # {gm: 수신한 앵커 이름 집합}, 4대 수신 조건 확인에 사용
        # RX2~4가 Sync를 받았지만 같은 seq의 RX1 TXTS를 아직 찾지 못한 경우 보류
        self.psync = {n: deque(maxlen=400) for n in SLAVES}

        #[6]: 태그의 시각 순환 해제와 RX1 Sync에 대한 회귀 표본 준비
        self.uw_tag = unwrapper()      # 태그 t1/t4는 같은 하드웨어 카운터이므로 하나의 변환 함수를 공유
        self.tmodel = []               # (t4, t4 - T) 표본, 시계차와 Sync 전파시간이 함께 포함됨
        self.tsync  = deque(maxlen=400) # (t4, sync_seq), 대응하는 RX1 TXTS를 찾지 못하면 보류

        #[7]: 기존 태그 시퀀스 정렬용 상태 보존 (현재 입력/계산 경로에서는 갱신하지 않음)
        self.tshift = None             # 화면의 바퀴 출력에 참조되지만 초기값 None이 유지됨
        self.tvote  = defaultdict(int) # 현재 생성 이후 참조되지 않는 정렬 후보 저장소
        self.tgc    = 0                # 현재 생성 이후 참조되지 않는 시퀀스 누적 기준값
        self.tps    = None             # 현재 생성 이후 참조되지 않는 이전 시퀀스 저장값

        #[8]: 후속 Blink에 실려 온 직전 Blink의 태그 송신 시각 보관
        self.rep = {} # {gp: t1}, pseq가 가리키는 RX1 기준 Blink 번호에 태그 송신 시각을 연결

        #[9]: 계산 완료된 좌표의 대기 목록과 처리 통계 준비
        self.fixes = []               # (wall, seq, x, y, d1, dts, rsls), drain()이 가져간 뒤 목록을 비움
        self._accel = None             # (수신 monotonic 시각, Blink 번호, (X, Y, Z) mg)
        self.stat  = defaultdict(int) # 누적 처리 횟수 및 정렬 진단값, 없는 키의 기본값은 0
        # wall은 호스트의 계산 시각 [s], 좌표/거리는 [m], dts는 RX2~4 시각차 [count], rsls는 RX1~4 신호 세기 [dBm]



    #입력 -----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    def on_txts(self, seq, raw):
        """
        RX1의 Sync 실제 송신 시각을 저장하고, 보류 중인 앵커 Sync 보고를 다시 연결함
        seq: Sync의 8비트 번호, raw: RX1의 원시 40비트 송신 시각 [count]
        """
        with self.lock:
            #[1]: RX1의 시각 순환을 해제하고 송신 보고 및 수신 횟수 기록
            self.tx.append((self.uw[MASTER](raw), seq))
            self.stat['txts'] += 1
            #[2]: TXTS보다 먼저 처리되어 보류됐던 RX2~4의 Sync 보고 재시도
            for n in SLAVES:
                if self.psync[n]:
                    self._flush_sync(n)

    def _flush_sync(self, n):
        """
        앵커 n의 보류된 Sync 수신 보고와 RX1 TXTS를 짝지어 시계 모델 표본을 갱신함
        n: RX2~4의 앵커 이름, 연결 기준: 같은 8비트 Sync 번호의 가장 최근 TXTS
        """
        #[1]: 아직 대응하는 TXTS가 없는 수신 보고를 남길 목록 준비
        left = []
        for ts, seq in self.psync[n]:
            #[2]: 최근 송신 보고부터 같은 seq를 찾아 수신 시각차 표본 추가
            for t, sq in reversed(self.tx):
                if sq == seq:
                    md = self.model[n]
                    md.append((ts, ts - t))
                    # 오래된 표본 일부를 지워 모델 보관 크기 제한
                    if len(md) > 400:
                        del md[:100]
                    break
            else:
                # for문에서 짝을 찾지 못했을 때만 다음 재시도 대상으로 보관
                left.append((ts, seq))
        #[3]: 미해결 보고를 다시 보관하고 회귀 표본을 수신 시각순으로 정렬
        self.psync[n] = deque(left, maxlen=400)
        self.model[n].sort(key=lambda x: x[0])

    def on_lstn(self, name, raw, lstn, rsl):
        """
        앵커의 LSTN 보고를 받아 Sync와 태그 경로로 나누고, 좌표 계산에 필요한 관측을 모음
        name: 앵커 이름, raw: 수신 시각 [원시 count], lstn: 수신 프레임 바이트
        rsl: 해당 앵커의 수신 신호 세기 [dBm]
        """
        with self.lock:
            #[1]: 수신 시각의 순환을 해제하고 발신 MAC 및 8비트 패킷 번호 추출
            ts = self.uw[name](raw)
            mac = lstn[I_MAC] | (lstn[I_MAC + 1] << 8)
            seq = lstn[I_SEQ]

            #[2]: Sync이면 수신 보고를 보류 목록에 넣고 RX1 송신 시각과 연결
            if mac == SYNC_MAC:
                if name == MASTER:
                    return
                self.stat['sync'] += 1
                self.psync[name].append((ts, seq))
                self._flush_sync(name)
                return

            #[3]: 그 외 프레임은 태그 경로로 처리하고 앵커별 seq 순환을 확장 번호로 변환
            self.stat['tag'] += 1
            ps = self.pseq[name]
            if ps is not None:
                if seq < ps - 128:
                    self.gc[name] += 256
                elif seq > ps + 128:
                    self.gc[name] -= 256
            self.pseq[name] = seq
            g = self.gc[name] + seq

            #[4]: 버퍼가 차면 오래된 항목부터 지우고 이번 Blink 수신 시각/세기 저장
            if len(self.order[name]) == self.order[name].maxlen:
                self.tag[name].pop(self.order[name][0], None)
            self.tag[name][g] = (ts, rsl)
            self.order[name].append(g)

            #[5]: RX1은 태그의 지연 보고를 읽고, RX2~4는 RX1 기준 번호로 정렬
            if name == MASTER:
                gm = g
                if mac == TAG_MAC and len(lstn) == ACCEL_FRAME_LEN:
                    start = ACCEL_HEADER_IDX + len(ACCEL_HEADER)
                    if bytes(lstn[ACCEL_HEADER_IDX:start]) == ACCEL_HEADER:
                        axes = ACCEL_AXES.unpack(bytes(lstn[start:start + ACCEL_AXES.size]))
                        self._accel = (time.monotonic(), seq, axes)
                self._on_report(g, lstn)
            else:
                if self.shift[name] is None and not self._align(name, g):
                    return
                gm = g - self.shift[name]

            #[6]: 같은 Blink를 받은 앵커를 기록하고 계산 조건 확인
            self.ready[gm].add(name)
            self._maybe_fix(gm)
            # 완성되지 못한 오래된 수신 조건 기록이 계속 쌓이지 않도록 정리
            if len(self.ready) > 6000:
                for k in sorted(self.ready)[:3000]:
                    self.ready.pop(k, None)

    def _maybe_fix(self, g):
        """
        같은 Blink의 앵커 4대 수신과 태그 t1 보고가 모이면 좌표 계산을 요청함
        g: RX1 기준 Blink 확장 번호
        t1은 다음 Blink에 실려 오므로, 수신 기록과 지연 보고 양쪽에서 이 함수를 호출함
        시계 모델과 거리의 유효성은 _fix_one()에서 추가 확인함
        """
        #[1]: 앵커 4대의 수신 기록과 해당 Blink의 송신 시각 보고가 있는지 확인
        if len(self.ready.get(g, ())) != len(ANCHORS):
            return
        if g not in self.rep:
            return
        #[2]: 좌표 계산을 시도한 뒤 사용한 준비 조건과 t1 보고 정리
        self._fix_one(g)
        self.ready.pop(g, None)
        self.rep.pop(g, None)
    #입력 END -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------



    #내부 -----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
    def _on_report(self, gb, lstn):
        """
        태그가 후속 Blink에 실어 보낸 t1/t4와 시퀀스 번호를 읽음
        gb: 이번 보고를 받은 RX1 기준 Blink 확장 번호, lstn: 수신 프레임 바이트 목록
        t1은 pseq가 가리키는 직전 Blink의 태그 송신 시각, t4는 태그의 Sync 수신 시각
        """
        #[1]: 각각 5바이트로 전송된 t1/t4를 40비트 정수로 복원
        t1 = 0
        for b in lstn[I_T1:I_T1 + 5]:
            t1 = (t1 << 8) | b
        t4 = 0
        for b in lstn[I_T4:I_T4 + 5]:
            t4 = (t4 << 8) | b
        #[2]: 태그에 유효한 송신/동기 수신 시각 보고가 아직 없으면 처리 중단
        if t1 == 0 or t4 == 0:
            self.stat['tag_nodata'] += 1
            return

        #[3]: 같은 태그 하드웨어 카운터의 t1/t4를 공유 unwrapper로 순서대로 변환
        v1 = self.uw_tag(t1)
        v4 = self.uw_tag(t4)

        #[4]: pseq가 가리키는 Blink 번호에 t1을 연결하고 수신 조건과 함께 계산 재시도
        gp = gb - ((gb - lstn[I_PSEQ]) % 256)
        self.rep[gp] = v1
        self._maybe_fix(gp)
        # 오래된 송신 시각 보고가 계속 쌓이지 않도록 정리
        if len(self.rep) > 800:
            for k in sorted(self.rep)[:400]:
                self.rep.pop(k, None)

        #[5]: 태그의 Sync 수신 시각과 번호를 보관하고 RX1 TXTS와 연결 재시도
        self.tsync.append((v4, lstn[I_SSEQ]))
        self._flush_tsync()

    def _flush_tsync(self):
        """
        태그의 Sync 수신 시각 t4를 RX1 송신 시각 T와 짝지어 태그 시계 모델을 갱신함
        현재 구현은 8비트 sync_seq가 같은 가장 최근 TXTS를 선택함
        결과: tmodel에 (t4, t4 - T)를 추가하고, 짝이 없는 보고는 tsync에 보관
        """
        #[1]: 보류된 태그 보고마다 같은 번호의 RX1 송신 시각 검색
        left = []
        for v4, sq in self.tsync:
            T = None
            for t, s2 in reversed(self.tx):
                if s2 == sq:
                    T = t
                    break
            #[2]: 대응하는 TXTS가 없으면 보류하고, 있으면 회귀 표본 추가
            if T is None:
                left.append((v4, sq))
                continue
            self.tmodel.append((v4, v4 - T))
            if len(self.tmodel) > 400:
                del self.tmodel[:100]
        #[3]: 미해결 보고를 남기고 태그 수신 시각순으로 회귀 표본 정렬
        self.tsync = deque(left, maxlen=400)
        self.tmodel.sort(key=lambda x: x[0])

    def _tpredict(self, r):
        """
        태그 시각 r에서 t4 - T의 값을 회귀로 예측함
        r: 태그의 확장 시각 [count], 반환: 예측 시각차 [count] 또는 np.nan
        대상 시각 이하의 최근 WIN개 표본을 사용하며, 최소 3개와 최신성 조건을 확인함
        """
        #[1]: 전체 회귀 표본이 최소 개수에 도달했는지 확인
        md = self.tmodel
        if len(md) < 3:
            return np.nan
        #[2]: r보다 뒤의 표본을 제외하고 r 이하의 표본 중 최근 WIN개 선택
        k = len(md)
        while k > 0 and md[k - 1][0] > r:
            k -= 1
        a = max(0, k - WIN)
        if k - a < 3:
            return np.nan
        #[3]: 마지막 선택 표본이 너무 오래됐으면 예측하지 않음
        if (r - md[k - 1][0]) * U > MAX_EXTRAP_S:
            return np.nan
        #[4]: 선택한 태그 시각/시각차 표본으로 r의 시각차 예측
        return fit_predict([x[0] for x in md[a:k]],
                           [x[1] for x in md[a:k]], r)

    def _predict(self, name, r):
        """
        앵커 name의 시각 r에서 Sync 수신 시각 - RX1 송신 시각의 값을 예측함
        name: RX2~4의 앵커 이름, r: 해당 앵커의 확장 시각 [count]
        반환: 예측 시각차 [count], 표본 부족 또는 모델이 오래됐으면 np.nan
        """
        #[1]: 해당 앵커에 회귀 표본이 최소 3개 있는지 확인
        md = self.model[name]
        if len(md) < 3:
            return np.nan
        #[2]: 대상 시각 이후 표본을 제외하고 최근 WIN개 선택
        k = len(md)
        while k > 0 and md[k - 1][0] > r:
            k -= 1
        a = max(0, k - WIN)
        if k - a < 3:
            return np.nan
        #[3]: 마지막 선택 표본부터 대상 시각까지의 간격을 초로 환산해 최신성 확인
        if (r - md[k - 1][0]) * U > MAX_EXTRAP_S:
            return np.nan
        #[4]: 선택한 앵커 시각/시각차 표본으로 r의 시각차 예측
        return fit_predict([x[0] for x in md[a:k]],
                           [x[1] for x in md[a:k]], r)

    def _align(self, n, g):
        """
        앵커 n의 Blink 확장 번호를 RX1 기준으로 맞출 shift를 찾음
        n: RX2~4의 앵커 이름, g: 해당 앵커의 Blink 확장 번호
        같은 8비트 seq의 후보를 256개 단위로 찾고, 보정된 수신 시각차가 가장 작은 후보에 투표함
        반환: 후보가 ALIGN_VOTE번 이상 관측되어 정렬값을 확정하면 True, 아니면 False
        """
        #[1]: 해당 태그 수신 시각을 보정할 앵커 시계 모델 확인
        ri, _ = self.tag[n][g]
        off = self._predict(n, ri)
        if not np.isfinite(off):
            return False

        #[2]: 앞뒤 8바퀴 범위의 RX1 후보 중 보정 시각차가 0에 가장 가까운 항목 검색
        best = None
        for k in range(-8, 9):
            hit = self.tag[MASTER].get(g + k * 256)
            if hit is None:
                continue
            dt = (ri - off) - hit[0] + TAU[n]
            if best is None or abs(dt) < abs(best[1]):
                best = (k, dt)
        if best is None:
            return False

        #[3]: gm = g - shift가 되도록 부호를 정하고 후보별 관측 횟수 누적
        cand = -best[0] * 256
        v = self.vote[n]
        v[cand] += 1
        #[4]: 같은 후보의 누적 횟수가 기준에 도달하면 정렬값 확정
        if v[cand] >= ALIGN_VOTE:
            self.shift[n] = cand
            self.stat['align_' + n] = cand
            return True
        return False

    def _fix_one(self, gm):
        """
        같은 Blink의 RX1 기준거리와 RX2~4 거리차를 구해 태그의 (x,y)를 계산함
        gm: RX1 기준 Blink 확장 번호
        결과: 조건을 통과하면 fixes에 한 건을 추가하고, 필요한 관측/모델이 없으면 중단
        """
        #[1]: RX1의 해당 Blink 수신 시각과 신호 세기 확인
        hit = self.tag[MASTER].get(gm)
        if hit is None:
            return
        r1, rsl1 = hit # 여기의 r1은 거리값이 아닌 RX1 수신 시각 [count]

        #[2]: 태그의 지연 보고와 시각 관계 모델로 RX1-태그 기준거리 계산
        #---[2-1]: 해당 Blink의 태그 송신 시각과 그 시각에서의 모델 예측값 확인
        t1 = self.rep.get(gm)
        if t1 is None:
            self.stat['no_t1'] += 1
            return
        off_t = self._tpredict(t1)
        if not np.isfinite(off_t):
            self.stat['no_tmodel'] += 1
            return
        #---[2-2]: 유효 왕복 측정량 [m]에서 tag_k를 보정하고 2로 나눠 기준거리 복원
        # off_t에는 태그 시계차와 Sync 전파시간이 함께 포함됨
        tof1 = (r1 - (t1 - off_t)) * CNT_M
        d1 = (tof1 - self.tag_k) / 2.0
        # 기준거리가 허용 범위를 벗어나면 좌표 계산 중단
        if not (0.05 < d1 < 60.0):
            self.stat['bad_d1'] += 1
            return

        #[3]: 같은 Blink의 RX2~4 수신 시각을 보정해 RX1 기준 시각차 구성
        dts, rsls = [], [rsl1]
        for n in SLAVES:
            # 앵커별 바퀴 정렬값을 적용해 동일한 태그 패킷 조회
            got = self.tag[n].get(gm + self.shift[n])
            if got is None:
                self.stat['no_pair'] += 1
                self.miss[n] += 1
                # 같은 앵커의 조회 실패가 누적되면 정렬값을 초기화해 다시 찾음
                if self.miss[n] > REALIGN_AFTER:
                    self.shift[n] = None
                    self.vote[n].clear()
                    self.miss[n] = 0
                    self.stat['realign'] += 1
                return
            ri, rsli = got
            off = self._predict(n, ri)
            if not np.isfinite(off):
                self.stat['no_model'] += 1
                return
            self.miss[n] = 0
            # Sync가 앵커 사이를 이동하는 시간 TAU를 보정한 시각차 [count]
            dts.append((ri - off) - r1 + TAU[n])
            rsls.append(rsli)

        #[4]: 기준거리와 보정된 거리차를 결합해 네 거리로부터 좌표 계산
        #---[4-1]: 시각차를 거리차로 바꾸고 delta를 더해 선형 최소제곱 초기 좌표 산출
        rng = np.array([d1] + [d1 + d * CNT_M + self.delta for d in dts])
        p = solve_xy(rng)
        #---[4-2]: 같은 측정의 거리 잔차를 이용해 최대 6회 Gauss-Newton 보정
        for _ in range(6):
            v = p - _A
            dd = np.linalg.norm(v, axis=1)
            try:
                p = p - np.linalg.lstsq(v / dd[:, None], dd - rng,
                                        rcond=None)[0]
            except np.linalg.LinAlgError:
                break
        #[5]: 계산 시각, 8비트 패킷 번호, 좌표 및 관측값을 main이 가져갈 목록에 추가
        self.fixes.append((time.time(), gm & 0xFF, p[0], p[1],
                           d1, dts, rsls))
        self.stat['fix'] += 1

    def latest_accel(self):
        with self.lock:
            return self._accel

    def drain(self):
        """
        계산 완료된 결과 목록을 반환하고 내부 대기 목록을 비움
        반환: [(wall, seq, x, y, d1, dts, rsls), ...], 새 결과가 없으면 빈 목록
        """
        #[1]: 입력 스레드와 겹치지 않도록 기존 결과 목록을 새 빈 목록으로 교체
        with self.lock:
            out, self.fixes = self.fixes, []
            return out
    #내부 END -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
#TRACKER END ============================================================================================================================================================================================================================================





#READER =================================================================================================================================================================================================================================================
def find_port(sn):
    """
    Linux의 시리얼 장치 목록에서 보드 일련번호가 포함된 UART 포트를 찾음
    sn: 보드 일련번호 문자열, 반환: if00 포트 경로 또는 None
    """
    #[1]: 보드 일련번호와 if00이 이름에 포함된 첫 번째 장치 경로 반환
    base = '/dev/serial/by-id/'
    try:
        for e in os.listdir(base):
            if sn in e and 'if00' in e:
                return os.path.join(base, e)
    except OSError:
        pass
    #[2]: 장치 목록에 접근할 수 없거나 일치하는 포트가 없으면 None 반환
    return None

def reader(sn, name, tr, stop):
    """
    앵커 한 대의 UART를 읽고, 줄 단위 보고를 해석해 공유 Tracker로 전달하는 스레드 함수
    sn:   보드 일련번호
    name: 앵커 이름
    tr:   공유 트래커
    stop: 공통 종료 신호
    종료 신호 또는 읽기 오류로 반복을 빠져나오면 UART 포트를 닫음
    """
    #[1]: 시리얼 통신 라이브러리 불러오기
    import serial

    #[2]: 보드 일련번호에 해당하는 포트 찾기 (없으면 이 reader 종료)
    port = find_port(sn)
    if not port:
        print(f'[{name}] 포트 없음 (SN={sn})')
        return

    #[3]: 포트 연결 시도 (읽기 타임아웃 0.2초, 연결 실패 시 이 reader 종료)
    try:
        ser = serial.Serial(port     = port,
                            baudrate = BAUD,
                            timeout  = 0.2)
    except Exception as e:
        print(f'[{name}] 오픈 실패: {e}')
        return

    #[4]: 접속 확인 후 종료 신호가 올 때까지 수신 데이터를 해석해 트래커에 전달
    print(f'[{name}] 접속 {port}')
    buf = ''
    while not stop.is_set():
        #[4-1]: 도착한 바이트 읽기 (없으면 1바이트를 최대 0.2초 기다림)
        try:
            chunk = ser.read(ser.in_waiting or 1).decode('utf-8', 'ignore') #UTF-8 문자열로 변환하고 해석할 수 없는 바이트는 무시
        except Exception as e:
            print(f'[{name}] 읽기 오류: {e}')
            break
        if not chunk:
            continue

        #[4-2]: 수신 문자열을 모아 줄바꿈으로 끝난 한 줄씩 꺼내기
        buf += chunk
        while '\n' in buf:
            #[4-2-1]: 첫 번째 줄만 꺼내고 나머지는 다음 처리에 사용하도록 buf에 유지
            line, buf = buf.split(sep      = '\n', 
                                  maxsplit = 1)
            line = line.strip()
            if not line:
                continue

            #[4-2-2]: TXTS 보고이면 마스터의 Sync 송신 시각을 트래커에 전달
            m = TXTS_RE.search(line)
            if m:
                if name == MASTER:
                    # 시퀀스와 40비트 시각의 16진수 문자열을 정수로 변환
                    tr.on_txts(int(m.group('seq'), 16), int(m.group('ts'), 16))
                continue

            #[4-2-3]: LSTN 수신 보고 형식에 맞는 줄에서 프레임 바이트 추출
            m = LINE_RE.search(line)
            if not m:
                continue
            try:
                a = bytes(int(x, 16) for x in m.group('lstn').split(',')) # 쉼표로 구분된 16진수 값에서 프레임 바이트 복원
            except ValueError:
                continue
            if len(a) < 11:
                continue

            #[4-2-4]: 앵커 이름, 수신 시각, 프레임, 신호 세기를 트래커에 전달
            tr.on_lstn(name = name, 
                       raw  = int(m.group('ts'), 16), 
                       lstn = a, 
                       rsl  = float(m.group('rsl'))) #Sync/태그 구분, 시계 모델 갱신 및 좌표 계산 연결은 on_lstn에서 처리

        #[4-3]: 버퍼 크기가 8192 초과 시 최근 1024 문자만 남기고 폐기
        if 8192 < len(buf):
            buf = buf[-1024:]

    #[5]: 종료 신호 또는 읽기 오류로 수신 반복을 빠져나오면 포트 닫기
    ser.close()
#READER END =============================================================================================================================================================================================================================================





#REPLAY =================================================================================================================================================================================================================================================
def replay(path, delta, tag_k=None):
    """
    저장된 CSV의 dt와 왕복 측정량 ToF1로 좌표를 다시 계산함
    k/delta 보정값을 바꿔 기존 측위 결과를 재검토할 때 사용
    path:  저장 CSV 경로
    delta: 거리차 보정값 [m]
    tag_k: 왕복 측정량 보정값 [m]
    반환: 전체 재계산 좌표 배열 [m], 산포 계산에서 제외한 좌표도 포함
    """
    #[1]: 재계산 좌표 목록 준비
    P = []

    #[2]: CSV 한 행씩 읽기
    with open(path) as f:
        for row in csv.DictReader(f):
            #[2-1]: 저장된 왕복 측정량과 시각차에서 앵커별 거리 4개 복원
            d1  = (float(row['tof1']) - tag_k) / 2 if tag_k else float(row['d1']) #tag_k가 참인 값이면 d1을 재계산하고, None 또는 0이면 저장된 d1 사용
            dts = [float(row[f'dt_{n}']) for n in SLAVES]                         #RX2~4의 시각차(장치 카운트)
            rng = np.array([d1] + [d1 + d * CNT_M + delta for d in dts])          #CNT_M으로 m 단위 거리차로 변환

            #[2-2]: 복원한 거리로 태그의 (x, y) 좌표 재계산
            #---[2-2-1]: 선형 최소제곱으로 초기 좌표 구하기
            p = solve_xy(rng)
            #---[2-2-2]: 최대 6회 Gauss-Newton으로 거리 잔차에 따라 좌표 보정
            for _ in range(6):
                v  = p - _A                    # 각 앵커에서 후보 좌표로 향하는 벡터
                dd = np.linalg.norm(v, axis=1) # 그 벡터의 길이
                try:
                    # 거리 잔차(dd - rng)와 거리의 미분값으로 좌표 수정량 계산
                    p = p - np.linalg.lstsq(a     = v / dd[:, None], 
                                            b     = dd - rng,
                                            rcond = None)[0]
                except np.linalg.LinAlgError: # 선형 계산이 실패하면 현재 좌표를 유지하고 보정 반복 중단
                    break

            #[2-3]: 해당 CSV 행의 최종 좌표를 결과 목록에 추가
            P.append(p)

    #[3]: 전체 재계산 좌표의 중앙값과 중앙값 기준 퍼짐 계산
    P   = np.array(P)                                  # P는 (좌표 개수, 2) 배열
    med = np.median(P, axis=0)                         # med는 x와 y 각각의 중앙값
    e   = np.hypot(P[:, 0] - med[0], P[:, 1] - med[1]) # 각 좌표에서 중앙값까지의 거리이며, 참좌표 대비 절대 오차와는 구분
    k   = e < np.percentile(e, 95)                     # k는 산포 평균에 사용할 선택 마스크: 거리가 95백분위수 미만인 좌표

    #[4]: 재계산 조건, 중앙값, 선택된 거리의 평균 산포와 전체 거리의 P95 출력 (K/delta와 산포/P95는 cm로 변환하고, 중앙 좌표는 m로 표시)
    print(f'재계산 {len(P):,} 개   delta={delta * 100:+.1f} cm' + (f'  K={tag_k * 100:+.1f} cm' if tag_k else ''))
    print(f'  중앙값 ({med[0]:+.3f}, {med[1]:+.3f}) m')
    print(f'  산포 {e[k].mean() * 100:.1f} cm (이상치 5% 제거)  ' + f'P95 {np.percentile(e, 95) * 100:.1f} cm')
    
    #[5]: 산포 계산에서 제외된 좌표도 포함해 전체 재계산 좌표 배열 반환
    return P
#REPLAY END =============================================================================================================================================================================================================================================





#MAIN ===================================================================================================================================================================================================================================================
def main():
    """
    실행 옵션을 읽고, 저장 CSV 재계산 또는 실시간 측위 실행을 준비함
    실시간 경로: CSV 준비 -> reader 스레드 시작 -> 결과 저장/표시 -> 종료 정리
    --replay 경로: 저장 CSV의 좌표를 재계산하고 실시간 수신 준비 전에 반환
    """
    #[1]: 터미널에서 입력한 실행 옵션을 읽어옴
    #---[1-1]: 규칙 등록
    ap = argparse.ArgumentParser()
    ap.add_argument('--k',      type=float, default=TAG_K_M,     help='태그 안테나 지연 (m). ⚠️ 미검증 기본값')
    ap.add_argument('--delta',  type=float, default=ANT_DELAY_M, help='안테나 지연 보정 (m). ⚠️ 미검증 기본값')
    ap.add_argument('--plot',   action='store_true',             help='실시간 그래프')
    ap.add_argument('--quiet',  action='store_true',             help='좌표 줄 출력 생략')
    ap.add_argument('--replay',                                  help='저장된 CSV 재계산')
    #---[1-2]: 입력을 해석하고 타입 변환 및 기본값 적용
    ap.add_argument(
        '--mode',
        type=int,
        choices=[1, 2],
        default=2,
        help='1=Pi5, 2=Pi4 (default: 2)'
    )
    args = ap.parse_args()
    #---[1-3]: --replay로 CSV 경로를 지정하면 재계산 후 main() 종료
    if args.replay:
        replay(args.replay, args.delta, args.k)
        return

    

    #[2]: 결과 저장 준비 및 실행 정보 출력
    #---[2-1]: 로그 폴더와 날짜 및 시각 기반 파일명 준비
    os.makedirs(LOG_DIR, exist_ok=True)
    stamp    = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    csv_path = f'{LOG_DIR}/fix_{stamp}.csv'
    #---[2-2]: 파일 열기 및 CSV Writer 생성
    fcsv = open(csv_path, 'w', newline='')
    w    = csv.writer(fcsv)
    #---[2-3]: CSV 헤더 기록
    w.writerow(['wall', 'seq', 'x', 'y', 'd1', 'tof1', 'k', 'delta'] +
               [f'dt_{n}' for n in SLAVES]                           +
               ['rsl_' + MASTER]                                     + 
               [f'rsl_{n}' for n in SLAVES])
    #---[2-4]: 현재 설정과 저장 경로 출력
    print(f'앵커 ' + '  '.join(f'{k}{v}' for k, v in ANCHORS.items()))
    print(f'마스터 {MASTER}   거리: TWR 실측')
    print(f'K {args.k * 100:+.1f} cm   delta {args.delta * 100:+.1f} cm  '
          f'⚠️ 둘 다 미검증')
    print(f'CSV {csv_path}\nCtrl+C 로 종료\n')



    #[3]: 앵커별 수신 작업 시작
    #---[3-1]: 공유 Tracker 및 종료 신호 생성
    tr   = Tracker(args.k, args.delta)
    stop = threading.Event()
    #---[3-2]: 앵커마다 reader 스레드 시작
    selected_map = SN_MAPS[args.mode]
    print(f'RX MODE {args.mode}: Raspberry Pi {5 if args.mode == 1 else 4}')
    for sn, name in selected_map.items():
        threading.Thread(target = reader,
                         args   = (sn, name, tr, stop),
                         daemon = True).start()

        

    #[4]: 선택적 실시간 그래프 초기화
    ax = None
    if args.plot:
        try:
            import matplotlib
            import matplotlib.pyplot as plt
            plt.ion()
            fig, ax = plt.subplots(figsize=(7, 7))
            A = np.array(list(ANCHORS.values()))
            ax.plot(A[:, 0], A[:, 1], 's', ms=10, color='tab:orange')
            ax.plot(*ANCHORS[MASTER], 'D', ms=10, color='tab:green')
            sc  = ax.plot([], [], '.', ms= 4, alpha=0.4, color='tab:blue')[0]
            cur = ax.plot([], [], 'x', ms=14, mew=3,     color='k')[0]
            ax.set_aspect('equal')
            ax.grid(alpha=0.3)
            ax.set_xlabel('x (m)')
            ax.set_ylabel('y (m)')
        except ImportError:
            print('matplotlib 없음 — 그래프 생략')
            ax = None



    #[5]: 최근 좌표 버퍼와 시간 기준 초기화
    xs, ys = deque(maxlen=400), deque(maxlen=400)
    t0     = time.time()
    last   = t0



    #[6]: 계산 완료된 결과를 반복해서 저장 및 표시
    try:
        while True:
            #[6-1]: 새 결과를 다시 확인하기 전 50ms 대기
            time.sleep(0.05)

            #[6-2]: 트래커에 쌓인 새 결과를 가져와 한 건씩 처리
            for wall, seq, x, y, d1, dts, rsls in tr.drain():
                #[6-2-1]: CSV 헤더 순서로 한 행 기록 (tof1 = 2*d1 + K, 단위 m)
                w.writerow([f'{wall:.6f}', seq, f'{x:.4f}', f'{y:.4f}',
                            f'{d1:.4f}', f'{2*d1+args.k:.4f}',
                            args.k, args.delta] +
                           [f'{d:.2f}' for d in dts] +
                           [f'{r:.2f}' for r in rsls])

                #[6-2-2]: 그래프와 종료 통계에 사용할 최근 최대 400개 좌표 보관
                xs.append(x)
                ys.append(y)

                #[6-2-3]: --quiet을 지정하지 않으면 좌표, 거리, 방위, 최약 수신 세기 출력
                if not args.quiet:
                    print(f'\r({x:+7.3f}, {y:+7.3f}) m   '
                          f'TWR {d1:5.2f} m   '
                          f'해 {np.hypot(x - ANCHORS[MASTER][0], y - ANCHORS[MASTER][1]):5.2f} m   '
                          f'방위 {np.degrees(np.arctan2(y - ANCHORS[MASTER][1], x - ANCHORS[MASTER][0])):+7.1f}°   '
                          f'rsl {min(rsls):6.1f}dBm', end='')

            #[6-3]: 이전 갱신 후 0.3초가 지나면 파일 버퍼 및 화면 갱신
            now = time.time()
            if 0.3 <= now - last:
                #[6-3-1]: CSV 쓰기 버퍼를 비우고 경과시간과 누적 통계 가져오기
                fcsv.flush()
                el = now - t0
                s  = tr.stat

                #[6-3-2]: 누적 처리 통계 출력 (or True로 인해 항상 실행)
                if args.quiet or True:
                    # 누적 수신/좌표 수와 시작 이후 평균 좌표 산출률
                    print(f'\n[{el:6.1f}s] TXTS {s["txts"]:,}  동기 {s["sync"]:,}  '
                          f'태그 {s["tag"]:,}  좌표 {s["fix"]:,}  '
                          f'({s["fix"] / max(el, 1):.0f}/s)')
                    # 시계 모델의 보관 표본 수와 순환 패킷 번호의 정렬값
                    print(f'          앵커모델 ' +
                          ' '.join(f'{n}:{len(tr.model[n])}' for n in SLAVES) +
                          f'   태그모델 {len(tr.tmodel)}'
                          f'   바퀴 ' +
                          ' '.join(str(tr.shift[n]) for n in SLAVES) +
                          f' / {tr.tshift}')
                    # 좌표 계산을 진행하지 못한 원인별 누적 횟수
                    print(f'          짝실패 {s["no_pair"]:,}  '
                          f'앵커모델없음 {s["no_model"]:,}  '
                          f't1없음 {s["no_t1"]:,}  '
                          f'태그모델없음 {s["no_tmodel"]:,}  '
                          f'거리이상 {s["bad_d1"]:,}')

                    sample = tr.latest_accel()
                    if sample is None:
                        print('          태그 가속도 수신 대기')
                    else:
                        received, seq, (ax_mg, ay_mg, az_mg) = sample
                        age = time.monotonic() - received
                        if age >= ACCEL_STALE_S:
                            print(f'          태그 가속도 수신 끊김 ({age:.1f}s 전)')
                        else:
                            print(f'          태그 가속도 X {ax_mg:+5d}  Y {ay_mg:+5d}  '
                                  f'Z {az_mg:+5d} mg  (Blink {seq:02X})')

                #[6-3-3]: 그래프가 있고 좌표가 쌓였으면 최근 궤적과 현재 위치 갱신
                if ax is not None and xs:
                    sc.set_data(list(xs), list(ys))
                    cur.set_data([xs[-1]], [ys[-1]])
                    ax.relim()
                    ax.autoscale_view()
                    import matplotlib.pyplot as plt
                    plt.pause(0.001)

                #[6-3-4]: 주기 검사 기준 시각 갱신
                last = now



    #[7]: Keyboard Interrupt에 의한 종료
    except KeyboardInterrupt:
        print('\n종료')



    #[8]: 종료 처리
    finally:
        #[8-1]: 수신 종료 신호 전달 및 CSV 파일 닫기
        stop.set()
        time.sleep(0.3)
        fcsv.close()
        print(f'저장: {csv_path}')

        #[8-2]: 최근 좌표의 중앙값과 산포 출력
        if xs:
            X,  Y  = np.array(xs), np.array(ys)
            mx, my = np.median(X), np.median(Y)
            e = np.hypot(X - mx, Y - my)
            k = e < np.percentile(e, 95)
            print(f'최근 {len(X)}개  중앙값 ({mx:+.3f}, {my:+.3f}) m   '
                  f'산포 {e[k].mean() * 100:.1f} cm')

if __name__ == '__main__':
    main()
#MAIN END ===============================================================================================================================================================================================================================================
