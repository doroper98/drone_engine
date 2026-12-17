# -*- coding: utf-8 -*-
"""작은 벡터/회전 유틸. 속도를 위해 numpy 없이 튜플과 float 만 쓴다."""
import math


def clamp(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def ramp(x, x0, x1):
    """x0 에서 0, x1 에서 1 인 선형 램프."""
    if x <= x0:
        return 0.0
    if x >= x1:
        return 1.0
    return (x - x0) / (x1 - x0)


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def quat_to_R(q0, q1, q2, q3):
    """기체축 -> NED 회전행렬."""
    return ((1 - 2 * (q2 * q2 + q3 * q3), 2 * (q1 * q2 - q0 * q3), 2 * (q1 * q3 + q0 * q2)),
            (2 * (q1 * q2 + q0 * q3), 1 - 2 * (q1 * q1 + q3 * q3), 2 * (q2 * q3 - q0 * q1)),
            (2 * (q1 * q3 - q0 * q2), 2 * (q2 * q3 + q0 * q1), 1 - 2 * (q1 * q1 + q2 * q2)))


def R_apply(R, v):
    """기체축 벡터 -> NED."""
    return (R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2])


def RT_apply(R, v):
    """NED 벡터 -> 기체축."""
    return (R[0][0] * v[0] + R[1][0] * v[1] + R[2][0] * v[2],
            R[0][1] * v[0] + R[1][1] * v[1] + R[2][1] * v[2],
            R[0][2] * v[0] + R[1][2] * v[1] + R[2][2] * v[2])


def quat_from_euler(phi, th, psi):
    cph, sph = math.cos(phi / 2), math.sin(phi / 2)
    cth, sth = math.cos(th / 2), math.sin(th / 2)
    cps, sps = math.cos(psi / 2), math.sin(psi / 2)
    return (cph * cth * cps + sph * sth * sps,
            sph * cth * cps - cph * sth * sps,
            cph * sth * cps + sph * cth * sps,
            cph * cth * sps - sph * sth * cps)


def euler_from_R(R):
    phi = math.atan2(R[2][1], R[2][2])
    th = -math.asin(clamp(R[2][0], -1.0, 1.0))
    psi = math.atan2(R[1][0], R[0][0])
    return phi, th, psi
