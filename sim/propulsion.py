# -*- coding: utf-8 -*-
"""팬-플레넘-노즐 추진 모델.

팬 하나가 공통 플레넘을 가압하고, 네 개의 출구가 병렬로 열려 있다고 본다.
  L  : 하부 슬레이트 (수직 분사, 전후 편향 th_L)
  T  : 후미 노즐 (gam_T: 0 = 후방, 90도 = 하방 / del_T: 좌우 편향)
  WL, WR : 좌우 날개 노즐 (gam_W: 0 = 후방, 90도 = 하방)
흡입은 상면(s_front = 0) 또는 전방 흡입구(s_front = 1).

미지수는 플레넘 전압(게이지) p 하나. 각 출구 유량 mdot_i = c_i * sqrt(p),
팬 유체동력 = (mdot / rho) * (p * (1 + kappa) - p0_in) 를 축동력과 맞춰 p 를 푼다.
sizing_v0.py 와 같은 손실 정의를 쓴다.
"""
import math

from .vehicle import RHO
from .mathutil import clamp, cross

HALF_PI = math.pi / 2


class Act:
    """액추에이터 위치 묶음."""
    __slots__ = ("P", "A_L", "th_L", "A_T", "gam_T", "del_T",
                 "A_WL", "A_WR", "gam_W", "s_front", "de", "da", "dr")

    def __init__(self, veh):
        self.P = 0.0
        self.A_L = veh.A_f
        self.th_L = 0.0
        self.A_T = 0.020
        self.gam_T = HALF_PI
        self.del_T = 0.0
        self.A_WL = 0.008
        self.A_WR = 0.008
        self.gam_W = HALF_PI
        self.s_front = 0.0
        self.de = 0.0
        self.da = 0.0
        self.dr = 0.0


class PropOut:
    __slots__ = ("F", "M", "p", "dp", "mdot", "P_shaft", "eta",
                 "TL", "TT", "TWL", "TWR", "tL", "tT", "tWL", "tWR",
                 "F_L", "F_T", "F_W", "F_ram")


def _network(veh, a):
    """출구 컨덕턴스 c_i, 합 C, 상류 손실 계수 kappa, 출구 손실계수 K_i."""
    KL = veh.K_L0 + veh.K_Lv * math.sin(a.th_L) ** 2
    KT = veh.K_duct * (a.A_T / veh.A_duct_T) ** 2
    KWL = veh.K_duct * (a.A_WL / veh.A_duct_W) ** 2
    KWR = veh.K_duct * (a.A_WR / veh.A_duct_W) ** 2
    s2r = math.sqrt(2 * RHO)
    cL = a.A_L * s2r / math.sqrt(1 + KL)
    cT = a.A_T * s2r / math.sqrt(1 + KT)
    cWL = a.A_WL * s2r / math.sqrt(1 + KWL)
    cWR = a.A_WR * s2r / math.sqrt(1 + KWR)
    C = cL + cT + cWL + cWR
    k_up = ((1 - a.s_front) * veh.K_top / (2 * RHO * veh.A_f ** 2)
            + a.s_front * veh.K_fi / (2 * RHO * veh.A_fi ** 2))
    return (cL, cT, cWL, cWR), C, k_up * C * C, (KL, KT, KWL, KWR)


def _eta(veh, mdot):
    return veh.eta_fan0 - veh.eta_fan_drop * (1 - min(1.0, mdot / veh.mdot_ref))


def _ram_pressure(veh, a, vr):
    u = vr[0]
    return a.s_front * veh.eta_ram * 0.5 * RHO * u * u if u > 0 else 0.0


def suckdown_frac(veh, h, A_L):
    """지면 근처 흡착(suckdown)으로 잃는 하방 제트 양력의 비율 (Wyatt 상관식)."""
    h_exit = h + veh.h_exit0
    if h_exit >= 3.0:
        return 0.0
    De = math.sqrt(4 * A_L / math.pi)
    den = max(veh.D_planform - De, 0.3)
    return min(0.15, 0.012 * (max(h_exit, 0.05) / den) ** -2.3)


def power_for_pressure(veh, a, vr, p):
    """현재 개도에서 플레넘 압력 p 를 만들려면 필요한 축동력 (제어기 피드포워드용)."""
    _, C, kappa, _ = _network(veh, a)
    if C < 1e-7 or p <= 0:
        return 0.0
    mdot = C * math.sqrt(p)
    dp = max(0.0, p * (1 + kappa) - _ram_pressure(veh, a, vr))
    return mdot / RHO * dp / _eta(veh, mdot)


def solve(veh, a, vr):
    """a: Act, vr: 기체축 대기 상대속도. PropOut 반환."""
    o = PropOut()
    cs, C, kappa, Ks = _network(veh, a)
    p0_in = _ram_pressure(veh, a, vr)
    P_shaft = clamp(a.P, 0.0, veh.P_max)
    eta = veh.eta_fan0
    x = 0.0
    if C > 1e-7:
        A_ = p0_in / (1 + kappa)
        for _ in range(2):
            B_ = eta * P_shaft * RHO / (C * (1 + kappa))
            x = B_ ** (1.0 / 3.0) + math.sqrt(A_)          # 상계에서 출발하는 뉴턴법
            if x > 1e-9:
                for _ in range(20):
                    g = x * x * x - A_ * x - B_
                    dg = 3 * x * x - A_
                    if dg <= 0:
                        break
                    dx = g / dg
                    x -= dx
                    if abs(dx) < 1e-9 * x:
                        break
            eta = _eta(veh, C * x)
    p = x * x
    dp = p * (1 + kappa) - p0_in
    if dp > veh.dp_max:                                    # 팬이 낼 수 있는 압력 한계
        dp = veh.dp_max
        p = (dp + p0_in) / (1 + kappa)
        x = math.sqrt(p)
        eta = _eta(veh, C * x)
        P_shaft = C * x / RHO * dp / eta
    mdot = C * x

    tL = 2 * p / (1 + Ks[0])
    tT = 2 * p / (1 + Ks[1])
    tWL = 2 * p / (1 + Ks[2])
    tWR = 2 * p / (1 + Ks[3])
    TL, TT, TWL, TWR = tL * a.A_L, tT * a.A_T, tWL * a.A_WL, tWR * a.A_WR

    sL, cL_ = math.sin(a.th_L), math.cos(a.th_L)
    F_L = (TL * sL, 0.0, -TL * cL_)
    sg, cg = math.sin(a.gam_T), math.cos(a.gam_T)
    sd, cd = math.sin(a.del_T), math.cos(a.del_T)
    F_T = (TT * cg * cd, -TT * sd, -TT * sg * cd)
    sw, cw = math.sin(a.gam_W), math.cos(a.gam_W)
    F_WL = (TWL * cw, 0.0, -TWL * sw)
    F_WR = (TWR * cw, 0.0, -TWR * sw)
    F_ram = (-mdot * vr[0], -mdot * vr[1], -mdot * vr[2])  # 흡입 운동량 항력
    s = a.s_front
    r_in = tuple((1 - s) * veh.r_top[i] + s * veh.r_front[i] for i in range(3))

    Fx = Fy = Fz = Mx = My = Mz = 0.0
    for r, F in ((veh.r_exit, F_L), (veh.r_tail, F_T), (veh.r_wl, F_WL),
                 (veh.r_wr, F_WR), (r_in, F_ram)):
        m = cross(r, F)
        Fx += F[0]; Fy += F[1]; Fz += F[2]
        Mx += m[0]; My += m[1]; Mz += m[2]

    o.F = (Fx, Fy, Fz)
    o.M = (Mx, My, Mz)
    o.p, o.dp, o.mdot, o.P_shaft, o.eta = p, dp, mdot, P_shaft, eta
    o.TL, o.TT, o.TWL, o.TWR = TL, TT, TWL, TWR
    o.tL, o.tT, o.tWL, o.tWR = tL, tT, tWL, tWR
    o.F_L, o.F_T, o.F_ram = F_L, F_T, F_ram
    o.F_W = (F_WL[0] + F_WR[0], 0.0, F_WL[2] + F_WR[2])
    return o
