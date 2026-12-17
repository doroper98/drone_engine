# -*- coding: utf-8 -*-
"""전 받음각 공력 모델.

실속 전: 선형 미계수. 실속 후: 평판 모델(CL = sin 2a, CD = CD90 sin^2 a)로 부드럽게 전환.
호버(대기속도 0 근처, 받음각 +-90도, 후진)에서도 발산하지 않는다.
팬 제트와 날개의 간섭(천이 중 양력 손실, 블로운 플랩 효과)은 넣지 않았다.
"""
import math

from .vehicle import RHO
from .mathutil import clamp


class AeroOut:
    __slots__ = ("F", "M", "Va", "alpha", "beta", "qbar", "L", "D")


_ZERO = (0.0, 0.0, 0.0)


def stall_sigma(veh, alpha):
    """박리 정도: 0 = 부착, 1 = 완전 박리."""
    e1 = math.exp(-veh.stall_M * (alpha - veh.alpha_stall))
    e2 = math.exp(veh.stall_M * (alpha + veh.alpha_stall))
    return (1 + e1 + e2) / ((1 + e1) * (1 + e2))


def control_eff(veh, alpha):
    """조종면 효율 계수 (후방 흐름에서 0, 실속 시 절반)."""
    return max(0.0, math.cos(alpha)) * (1 - 0.5 * stall_sigma(veh, alpha))


def forces(veh, vr, om, de, da, dr, louver_frac, top_frac):
    """vr: 기체축 대기 상대속도, om: (p, q, r)."""
    o = AeroOut()
    u, v, w = vr
    Va = math.sqrt(u * u + v * v + w * w)
    o.Va = Va
    if Va < 0.05:
        o.F = o.M = _ZERO
        o.alpha = o.beta = o.qbar = o.L = o.D = 0.0
        return o
    alpha = math.atan2(w, u)
    beta = math.asin(clamp(v / Va, -1.0, 1.0))
    qbar = 0.5 * RHO * Va * Va
    sa, ca = math.sin(alpha), math.cos(alpha)

    sig = stall_sigma(veh, alpha)

    Vd = max(Va, 2.0)
    ph = om[0] * veh.b / (2 * Vd)
    qh = om[1] * veh.c / (2 * Vd)
    rh = om[2] * veh.b / (2 * Vd)
    eff = max(0.0, ca) * (1 - 0.5 * sig)                  # 조종면 효율

    CL_lin = veh.CL0 + veh.CLa * alpha
    CD0 = veh.CD0 + veh.CD_open_louver * louver_frac + veh.CD_open_top * top_frac
    CL = (1 - sig) * (CL_lin + veh.CLq * qh + eff * veh.CLde * de) + sig * (2 * sa * ca)
    CD = (1 - sig) * (CD0 + CL_lin * CL_lin / (math.pi * veh.e * veh.AR)) \
        + sig * (CD0 + veh.CD90 * sa * sa)
    Cm = (1 - sig) * (veh.Cm0 + veh.Cma * alpha) + sig * (-0.3 * sa) \
        + veh.Cmq * qh + eff * veh.Cmde * de
    CY = veh.CYb * beta
    Cl = veh.Clb * beta + veh.Clp * ph + veh.Clr * rh + eff * veh.Clda * da
    Cn = veh.Cnb * beta + veh.Cnp * ph + veh.Cnr * rh + eff * veh.Cndr * dr

    qS = qbar * veh.S
    L, D, Y = qS * CL, qS * CD, qS * CY
    # 항력은 상대속도 반대 방향, 양력은 x-z 평면에서 그에 수직
    o.F = (-D * u / Va + L * sa,
           -D * v / Va + Y,
           -D * w / Va - L * ca)
    o.M = (qS * veh.b * Cl, qS * veh.c * Cm, qS * veh.b * Cn)
    o.alpha, o.beta, o.qbar, o.L, o.D = alpha, beta, qbar, L, D
    return o
