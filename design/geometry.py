# -*- coding: utf-8 -*-
"""기체 배치 기준값 (설계 2~5단계 공통).

좌표계 (설계 기준):  원점 = 팬 회전축과 로터 회전면의 교점.
  x 전방, y 우측, z 하방 [m].  시뮬레이터(sim/vehicle.py)는 CG 원점을 쓰므로
  to_sim() 으로 변환한다.

치수는 sizing_v0.py / sim/vehicle.py 의 공력 치수를 그대로 두고,
그 둘레에 구조물을 배치한 값이다. 근거 없는 배치값은 주석에 "가정"으로 적었다.
"""
import math

# ---------------------------------------------------------------- 팬 / 덕트
FAN_D = 0.60                 # 로터 지름 (sizing)
HUB_RATIO = 0.30
TIP_GAP = 0.003              # 팁 간극 (가정, 지름의 0.5 %)
DUCT_ID = FAN_D + 2 * TIP_GAP
DUCT_Z_TOP = -0.15           # 상부 립 / 상부 슬레이트 면 (배치 1차의 -0.20에서 낮춤, revalidation.md)
DUCT_Z_EXIT = +0.15          # 하부 슬레이트 출구 면 (덕트 L/D 0.5)
DUCT_H = DUCT_Z_EXIT - DUCT_Z_TOP
DUCT_LIP_R = 0.045           # 흡입 립 반지름 (가정, D의 7.5 %)
DUCT_OD = DUCT_ID + 2 * (DUCT_LIP_R + 0.01)
Z_STATOR = +0.08             # 스테이터 중심 높이
N_STATOR = 7                 # 스테이터 깃 수 (로터 9깃과 공약수 없음, 가정)
N_BLADE = 9

# ---------------------------------------------------------------- 무게중심 목표
# 시뮬레이터는 하부 출구를 CG 전방 8 cm 에 두고 후미 노즐 기준 개도로 피치를 맞춘다.
X_CG_TARGET = -0.08

# ---------------------------------------------------------------- 동체
X_NOSE = +0.72
X_TAIL_NOZZLE = -1.08        # 시뮬 r_tail x = -1.0 (CG 기준)
BODY_W = 1.00                # 덕트 + 좌우 화물칸 포함 최대 폭 (가정)
BODY_H = 0.42

# 화물칸: 덕트 좌우에 하나씩, CG 목표 x 에 중심을 둔다 → 화물 유무로 CG 가 전후로 안 움직인다.
BAY_Y = 0.42
BAY_X = X_CG_TARGET
BAY_Z = -0.05                # 배치 1차 +0.05에서 올림: CG 를 흡입면 쪽으로
BAY_DIM = (0.60, 0.16, 0.22)   # 칸 하나의 내부 치수 (길이, 폭, 높이) → 21 L

Z_BATT = +0.11               # 배터리 팩 중심 높이 (화물칸 바닥 아래, 배치 1차 +0.20에서 올림)

X_INTAKE = +0.47             # 시뮬 r_front x = 0.55 (CG 기준)

# ---------------------------------------------------------------- 날개
S_WING = 1.0                 # 기준값. 질량이 늘면 set_wing() 으로 날개하중을 유지한다
B_WING = 2.8
C_WING = S_WING / B_WING
AR_WING = B_WING ** 2 / S_WING
WS_REF = 35.0 * 9.81 / 1.0   # 기준 날개하중 [N/m2] (sizing: 35 kg / 1.0 m2, 실속 20 m/s)
TC_WING = 0.15               # 두께비 (가정, 저속 고양력 익형)
Z_WING = -0.08               # 날개 평균면 높이 (상부 흡입 면보다 아래, 가정)
Y_WING_ROOT = 0.50           # 동체 측면 = 노출 날개 시작
# 날개 공력중심 위치: 3단계 정적 여유 계산에서 정한다(아래 wing_x_ac()).
SM_TARGET = 0.167            # Cma / CLa = 0.80 / 4.8

# 꼬리날개 (시뮬 Cmde 등은 크기가 정해지지 않은 값 → 여기서 가정)
S_HT = 0.12
S_VT = 0.08
X_TAIL_AC = -1.00
AT_OVER_AW = 0.75            # 꼬리/주익 양력경사 비 (AR 차이, 가정)
EPS_ALPHA = 0.40             # 내리흐름 기울기 (가정)
ETA_T = 0.90
DX_FUSE = -0.02              # 넓은 동체의 불안정 효과 (중립점을 2 cm 앞으로, 가정)

# 날개 노즐 / 덕트
Y_WING_NOZZLE = 1.00

# ---------------------------------------------------------------- 착륙장치
Z_GROUND = DUCT_Z_EXIT + 0.20       # 시뮬 h_exit0 = 0.20 m
GEAR_X = (+0.38, -0.48)             # 전/후 스트럿 (가정)
GEAR_Y = 0.40                       # 좌우 스키드 간격의 절반


def set_wing(S):
    """날개 면적을 바꾸고 가로세로비를 유지한다."""
    global S_WING, B_WING, C_WING
    S_WING = S
    B_WING = math.sqrt(AR_WING * S)
    C_WING = S / B_WING


def wing_x_ac():
    """정적 여유 목표를 만족하는 날개 1/4 시위점 x.

    중립점 = 날개 공력중심 + 꼬리 기여 - 동체 기여 (선형 근사, 꼬리 팔은 반복으로 맞춘다).
    """
    x_np = X_CG_TARGET - SM_TARGET * C_WING
    x_ac = x_np
    for _ in range(20):
        l_t = x_ac - X_TAIL_AC
        d_tail = ETA_T * S_HT / S_WING * l_t * AT_OVER_AW * (1 - EPS_ALPHA)
        x_ac = x_np + d_tail + DX_FUSE
    return x_ac


def to_sim(p, cg):
    """설계 좌표 p 를 CG 원점(시뮬 좌표)으로."""
    return tuple(round(p[i] - cg[i], 4) for i in range(3))


if __name__ == "__main__":
    print("덕트 내경 %.3f m, 외경 %.3f m, 높이 %.2f m" % (DUCT_ID, DUCT_OD, DUCT_H))
    print("날개 1/4 시위점 x = %.3f m (CG 목표 %.3f)" % (wing_x_ac(), X_CG_TARGET))
