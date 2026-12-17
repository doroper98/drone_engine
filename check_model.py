# -*- coding: utf-8 -*-
"""시뮬레이터 모델의 정적 검증: 호버/순항 트림점을 직접 풀어 sizing_v0.py 와 대조한다.

실행:  python check_model.py
"""
import math
import sys

from sim.vehicle import Vehicle, G, RHO
from sim import propulsion, aero

sys.stdout.reconfigure(encoding="utf-8")


def bisect(f, lo, hi, n=60):
    flo = f(lo)
    for _ in range(n):
        mid = 0.5 * (lo + hi)
        fm = f(mid)
        if (fm > 0) == (flo > 0):
            lo, flo = mid, fm
        else:
            hi = mid
    return 0.5 * (lo + hi)


def hover_trim(veh):
    a = propulsion.Act(veh)
    W = veh.m * G

    def net(P):
        a.P = P
        return -propulsion.solve(veh, a, (0.0, 0.0, 0.0)).F[2] - W

    a.P = bisect(net, 500.0, veh.P_max)
    return a, propulsion.solve(veh, a, (0.0, 0.0, 0.0))


def cruise_trim(veh, V, A_T=0.020, A_W=0.004):
    a = propulsion.Act(veh)
    a.A_L, a.s_front, a.gam_T, a.gam_W = 0.0, 1.0, 0.0, 0.0
    a.A_T, a.A_WL, a.A_WR = A_T, A_W, A_W
    W = veh.m * G

    def state(alpha):
        vr = (V * math.cos(alpha), 0.0, V * math.sin(alpha))

        def fx(P):                                   # 수평 비행: 추력 - 항력 (바람축)
            a.P = P
            pr = propulsion.solve(veh, a, vr)
            ae = aero.forces(veh, vr, (0, 0, 0), a.de, 0, 0, 0.0, 0.0)
            F = (pr.F[0] + ae.F[0], pr.F[2] + ae.F[2])
            return F[0] * math.cos(alpha) + F[1] * math.sin(alpha)

        a.P = bisect(fx, 50.0, veh.P_max)
        pr = propulsion.solve(veh, a, vr)
        ae = aero.forces(veh, vr, (0, 0, 0), a.de, 0, 0, 0.0, 0.0)
        Fz = pr.F[2] + ae.F[2]
        Fx = pr.F[0] + ae.F[0]
        lift = Fx * math.sin(alpha) - Fz * math.cos(alpha)
        return lift - W, pr, ae

    alpha = bisect(lambda al: state(al)[0], math.radians(-2), math.radians(11))
    # 엘리베이터로 피칭 모멘트 0
    for _ in range(5):
        _, pr, ae = state(alpha)
        qSc = ae.qbar * veh.S * veh.c
        a.de -= (pr.M[1] + ae.M[1]) / (qSc * veh.Cmde)
        alpha = bisect(lambda al: state(al)[0], math.radians(-2), math.radians(11))
    _, pr, ae = state(alpha)
    return a, pr, ae, alpha


def main():
    veh = Vehicle()
    el = veh.eta_motor * veh.eta_esc
    print("=" * 70)
    print("호버 트림 (하부 슬레이트 완전 개방, 후미/날개 노즐 기준 개도)")
    print("=" * 70)
    a, pr = hover_trim(veh)
    print(f"  축동력 {pr.P_shaft / 1000:.2f} kW   전기 {pr.P_shaft / el / 1000:.2f} kW"
          f"   (sizing_v0: 축 8.8 / 전기 9.8 kW, 추력여유 5% 포함)")
    print(f"  유량 {pr.mdot:.1f} kg/s   플레넘 {pr.p:.0f} Pa   팬 dp0 {pr.dp:.0f} Pa   효율 {pr.eta:.2f}")
    print(f"  추력 분담: 슬레이트 {pr.TL:.0f} N, 후미 {pr.TT:.0f} N, 날개 {pr.TWL + pr.TWR:.0f} N")
    print(f"  잔류 피칭 모멘트 {pr.M[1]:+.1f} N·m (+ 기수 올림)")
    lT = -veh.r_tail[0]
    a2 = propulsion.Act(veh)
    a2.P = a.P
    a2.A_T = veh.A_T_max
    hi = propulsion.solve(veh, a2, (0, 0, 0)).M[1]
    a2.A_T = 0.0
    lo = propulsion.solve(veh, a2, (0, 0, 0)).M[1]
    print(f"  후미 노즐 피치 권한: {hi:+.1f} ~ {lo:+.1f} N·m  (노즐 팔 길이 {lT:.1f} m)")
    a2 = propulsion.Act(veh)
    a2.P = a.P
    a2.A_WL, a2.A_WR = veh.A_W_max, 0.0
    print(f"  날개 노즐 롤 권한: ±{propulsion.solve(veh, a2, (0, 0, 0)).M[0]:.1f} N·m")

    print()
    print("=" * 70)
    print("순항 트림 (슬레이트 닫힘, 전방 흡입, 노즐 후방)")
    print("=" * 70)
    print("  V[m/s]  받음각  엘리베이터  추력[N]  유량   팬 dp0   축동력   전기입력")
    for V in (24.0, 28.0, 32.0):
        a, pr, ae, alpha = cruise_trim(veh, V)
        thrust = pr.F[0] * math.cos(alpha) + pr.F[2] * math.sin(alpha)
        print(f"  {V:5.0f}   {math.degrees(alpha):5.1f}°   {math.degrees(a.de):6.1f}°    {thrust:5.1f}"
              f"   {pr.mdot:4.2f}   {pr.dp:5.0f}    {pr.P_shaft:5.0f} W   {pr.P_shaft / el:5.0f} W")
    print("  (sizing_v0 28 m/s: 필요 추력 32 N, 전기 2.1~3.2 kW)")


if __name__ == "__main__":
    main()
