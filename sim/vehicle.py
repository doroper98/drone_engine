# -*- coding: utf-8 -*-
"""기체 파라미터. sizing_v0.py 기준안(MTOW 35 kg, 팬 0.6 m)에서 출발한다.

좌표계: 원점 = 무게중심, x 전방, y 우측, z 하방 (기체축).
관성, 공력 미계수, 손실계수는 모두 추정값이다. CFD/질량 분석이 나오면 여기만 바꾼다.
"""
import math
from dataclasses import dataclass, field

RHO = 1.225
G = 9.81
D2R = math.pi / 180.0


@dataclass
class Vehicle:
    # ---- 질량 / 관성 ----
    m: float = 35.0
    Ixx: float = 3.0
    Iyy: float = 3.5
    Izz: float = 6.0

    # ---- 날개 ----
    S: float = 1.0
    b: float = 2.8
    e: float = 0.80

    # ---- 공력 계수 (기준면적 S, 길이 c 또는 b) ----
    CL0: float = 0.35
    CLa: float = 4.8
    CLq: float = 6.0
    CLde: float = 0.35
    CD0: float = 0.040
    CD90: float = 1.3                 # 평판 수직 항력
    alpha_stall: float = 12.5 * D2R   # CLmax = 1.4
    stall_M: float = 40.0
    Cm0: float = 0.02
    Cma: float = -0.80
    Cmq: float = -12.0
    Cmde: float = -1.06               # +de -> 기수 내림
    CYb: float = -0.50
    Clb: float = -0.05
    Clp: float = -0.50
    Clr: float = 0.12
    Clda: float = 0.18                # +da -> 우측 롤
    Cnb: float = 0.09
    Cnp: float = -0.04
    Cnr: float = -0.12
    Cndr: float = 0.07                # +dr -> 우측 요
    CD_open_louver: float = 0.03      # 하부 슬레이트 완전 개방 시 항력 증가
    CD_open_top: float = 0.01         # 상부 슬레이트 개방 시
    d_surf_max: float = 25.0 * D2R

    # ---- 팬 / 모터 ----
    fan_D: float = 0.60
    hub_ratio: float = 0.30
    I_fan: float = 0.032              # kg m2, 로터 관성
    fan_dir: float = 1.0              # +1: 위에서 볼 때 시계방향 (+z 축 회전)
    torque_residual: float = 0.05     # 스테이터가 상쇄하지 못한 반토크 비율
    psi_tip: float = 0.0812           # dp0 / (rho U_tip^2), 호버 설계점 (팁 90 m/s)
    tau_fan: float = 0.4              # 회전수 응답 시정수
    eta_fan0: float = 0.80
    eta_fan_drop: float = 0.08        # 저유량에서 효율 저하 폭
    mdot_ref: float = 10.7            # 호버 설계 유량
    P_max: float = 13000.0            # 축동력 한계 [W]
    dp_max: float = 1600.0            # 팬 전압상승 한계 [Pa] (호버의 약 2배)
    eta_motor: float = 0.92
    eta_esc: float = 0.97
    P_avionics: float = 60.0
    batt_Wh: float = 1800.0
    batt_usable: float = 0.85

    # ---- 유로 손실 ----
    K_top: float = 0.05               # 상부 슬레이트 + 벨마우스 (팬면 동압 기준)
    K_L0: float = 0.10                # 하부 슬레이트 + 스테이터 (출구 동압 기준)
    K_Lv: float = 0.35                # 편향 시 추가 손실 계수 (x sin^2)
    K_duct: float = 0.8               # 팬 -> 덕트 꺾임 + 마찰 + 노즐 (덕트 동압 기준)
    K_fi: float = 0.3                 # 전방 흡입구 덕트 (흡입구 동압 기준)
    eta_ram: float = 0.90
    A_fi: float = 0.08                # 전방 흡입구 단면적
    A_duct_T: float = 0.08            # 후미 덕트 단면적
    A_T_max: float = 0.06             # 후미 노즐 최대 면적
    A_duct_W: float = 0.020           # 날개 덕트 단면적 (한쪽)
    A_W_max: float = 0.016            # 날개 노즐 최대 면적 (한쪽)
    th_L_min: float = -20.0 * D2R     # 하부 슬레이트 편향 (전방)
    th_L_max: float = 50.0 * D2R      # (후방)
    del_T_max: float = 25.0 * D2R     # 후미 노즐 좌우 편향

    # ---- 배치 ----
    r_exit: tuple = (0.08, 0.0, 0.08)     # 하부 슬레이트 출구 중심
    r_top: tuple = (0.08, 0.0, -0.15)     # 상면 흡입 시 운동량 항력 작용점
    r_front: tuple = (0.55, 0.0, -0.02)   # 전방 흡입구
    r_tail: tuple = (-1.0, 0.0, 0.0)      # 후미 노즐
    r_wl: tuple = (-0.15, -1.0, 0.0)      # 좌측 날개 노즐
    r_wr: tuple = (-0.15, 1.0, 0.0)       # 우측 날개 노즐
    h_exit0: float = 0.20                 # 착지 상태에서 하부 출구의 지상고
    D_planform: float = 1.4               # 지면효과 계산용 평면 등가 지름

    # ---- 착륙장치 (단순 스프링-댐퍼) ----
    gear_defl: float = 0.02
    gear_zeta: float = 0.7
    gear_mu: float = 0.6
    gear_k_att: float = 400.0
    gear_c_att: float = 40.0

    # ---- 유도값 ----
    A_f: float = field(init=False)
    c: float = field(init=False)
    AR: float = field(init=False)
    k_gear: float = field(init=False)
    c_gear: float = field(init=False)

    def __post_init__(self):
        self.A_f = math.pi / 4 * self.fan_D ** 2 * (1 - self.hub_ratio ** 2)
        self.c = self.S / self.b
        self.AR = self.b ** 2 / self.S
        self.k_gear = self.m * G / self.gear_defl
        self.c_gear = 2 * self.gear_zeta * math.sqrt(self.k_gear * self.m)
