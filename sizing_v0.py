# -*- coding: utf-8 -*-
"""
단일 리프트팬 + 덕트 추진 VTOL 드론 — 0차(1-digit) 사이징

실행:  python sizing_v0.py
모든 가정은 ASSUME 한 곳에 모여 있다. 값을 바꿔 다시 돌리면 된다.

모델 수준: 운동량 이론 + 집중 손실계수(K). 유효숫자 1~2자리 신뢰.
"""
import math
import sys

sys.stdout.reconfigure(encoding="utf-8")

RHO = 1.225  # kg/m3, 해수면 ISA
G = 9.81

ASSUME = dict(
    # --- 질량 ---
    mtow=35.0,             # kg (페이로드 10 kg -> 탑재율 ~29 %)
    m_payload=10.0,
    m_batt=9.0,
    batt_wh_per_kg=200.0,  # 팩 기준
    batt_usable=0.85,
    # --- 팬 ---
    fan_D=0.60,            # m
    hub_ratio=0.30,
    eta_fan_hover=0.80,    # 팬 전압효율 (로터+스테이터)
    eta_fan_cruise=0.75,   # 순항은 탈설계점이라 낮게
    K_louver=0.15,         # 호버: 상/하 슬레이트 + 스테이터 손실 (출구 동압 기준)
    thrust_margin=1.05,    # 호버 시 제어용 블리드, 차폐 손실분
    TW_peak=1.30,          # 제어/돌풍 여유
    # --- 전기 ---
    eta_motor=0.92,
    eta_esc=0.97,
    v_pack=88.8,           # 24S 공칭
    # --- 날개/공력 ---
    S=1.0, b=2.8, CLmax=1.4, CD0=0.040, e=0.80,
    V_cruise=28.0,
    # --- 순항 덕트 ---
    A_duct_3way=0.10,      # m2, 후미(0.07) + 좌우 날개(0.015 x 2)
    A_duct_2way=0.035,     # m2, 좌우 날개만 (날개 두께가 단면적을 제한)
    K_in=0.5,              # 전방 흡입구 -> 플레넘 -> 팬 (90도 꺾임), 팬면 동압 기준
    K_duct=0.8,            # 팬 -> 덕트 (90도 꺾임) + 마찰 + 분기 + 노즐, 덕트 동압 기준
    eta_ram=0.90,          # 전방 흡입구 램 회복률
    eta_ram_top=0.30,      # 흡입구 없이 상면 개구로 빨아들일 때
    # --- 임무 ---
    t_hover_s=120.0,       # 이륙 + 착륙 호버 합계
    reserve=0.10,
)


def fan_area(D, hub):
    return math.pi / 4 * D ** 2 * (1 - hub ** 2)


def hover(T, A_e, K_l, eta_fan):
    """덕트팬 정지 추력. T = mdot*Ve, 팬 전압상승 = 출구동압*(1+K)."""
    Ve = math.sqrt(T / (RHO * A_e))
    mdot = RHO * A_e * Ve
    dp0 = 0.5 * RHO * Ve ** 2 * (1 + K_l)
    return dict(Ve=Ve, mdot=mdot, dp0=dp0, P_shaft=mdot * dp0 / RHO / eta_fan)


def cruise_jet(T, V0, A_n, A_d, A_f, K_in, K_d, eta_ram):
    """순항: 전방 흡입 -> 팬 -> 덕트 -> 노즐. 순추력 T = mdot*(Vj - V0)."""
    Vj = 0.5 * (V0 + math.sqrt(V0 ** 2 + 4 * T / (RHO * A_n)))
    mdot = RHO * A_n * Vj
    Vd = mdot / (RHO * A_d)
    Vx = mdot / (RHO * A_f)
    dp0 = 0.5 * RHO * (Vj ** 2 - eta_ram * V0 ** 2 + K_in * Vx ** 2 + K_d * Vd ** 2)
    P_fluid = mdot * dp0 / RHO
    return dict(A_n=A_n, Vj=Vj, mdot=mdot, Vd=Vd, Vx=Vx, dp0=dp0, P_fluid=P_fluid,
                eta=T * V0 / P_fluid)


def best_cruise(T, V0, A_d, A_f, K_in, K_d, eta_ram, mdot_min=0.0):
    """노즐 면적을 훑어 유체동력 최소점을 찾는다. mdot_min 은 팬 작동범위 제약."""
    best = None
    A_n = 0.010
    while A_n <= A_d + 1e-9:
        c = cruise_jet(T, V0, A_n, A_d, A_f, K_in, K_d, eta_ram)
        if c["mdot"] >= mdot_min and (best is None or c["P_fluid"] < best["P_fluid"]):
            best = c
        A_n += 0.001
    return best


def transition_point(V0, W, m, S, AR, e, CL_t, CD0_t, A_e, K_l, eta_fan, accel):
    """천이: 팬 배기를 각도 theta 만큼 후방 편향. 상면 흡입이라 램 회복 0 으로 가정.
    수직:  rho*A*Ve^2*cos(theta) = W - L
    수평:  rho*A*Ve^2*sin(theta) = D + m*a + rho*A*Ve*V0 (흡입 운동량 항력)
    """
    q = 0.5 * RHO * V0 ** 2
    L = min(W, q * S * CL_t)
    CL = L / (q * S) if q > 0 else 0.0
    Fv = W - L
    Fh = q * S * (CD0_t + CL ** 2 / (math.pi * AR * e)) + m * accel
    a = RHO * A_e

    def f(Ve):
        return (a * Ve ** 2) ** 2 - Fv ** 2 - (Fh + a * Ve * V0) ** 2

    lo, hi = 0.1, 300.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        if f(mid) > 0:
            hi = mid
        else:
            lo = mid
    Ve = hi
    theta = math.degrees(math.atan2(Fh + a * Ve * V0, Fv))
    P_shaft = 0.5 * a * Ve ** 3 * (1 + K_l) / eta_fan
    return dict(V0=V0, L_frac=L / W, Ve=Ve, theta=theta, P_shaft=P_shaft,
                ram_drag=a * Ve * V0)


def line(title):
    print("\n" + "=" * 78)
    print(title)
    print("=" * 78)


def main():
    A = ASSUME
    W = A["mtow"] * G
    eta_el = A["eta_motor"] * A["eta_esc"]
    A_f = fan_area(A["fan_D"], A["hub_ratio"])
    AR = A["b"] ** 2 / A["S"]

    # ------------------------------------------------------------------ 1. 호버
    line("1. 호버 (기준안: 팬 지름 %.2f m, MTOW %.0f kg)" % (A["fan_D"], A["mtow"]))
    T_h = W * A["thrust_margin"]
    h = hover(T_h, A_f, A["K_louver"], A["eta_fan_hover"])
    k_peak = A["TW_peak"]
    P_h_el = h["P_shaft"] / eta_el
    P_pk_shaft = h["P_shaft"] * k_peak ** 1.5
    P_pk_el = P_pk_shaft / eta_el
    print(f"  중량 W                 {W:7.0f} N")
    print(f"  팬 유로 면적           {A_f:7.3f} m2   (디스크 하중 {T_h / A_f:5.0f} N/m2 = {T_h / A_f / G:4.0f} kg/m2)")
    print(f"  배기 속도 Ve           {h['Ve']:7.1f} m/s")
    print(f"  질량 유량              {h['mdot']:7.1f} kg/s")
    print(f"  팬 전압 상승           {h['dp0']:7.0f} Pa")
    print(f"  축동력  호버 / 피크    {h['P_shaft'] / 1000:5.1f} / {P_pk_shaft / 1000:5.1f} kW")
    print(f"  전기입력 호버 / 피크   {P_h_el / 1000:5.1f} / {P_pk_el / 1000:5.1f} kW")

    # 비교: 개방형 로터 3개 (28 inch x 3)
    A_tri = 3 * math.pi / 4 * (28 * 0.0254) ** 2
    P_tri = W ** 1.5 / math.sqrt(2 * RHO * A_tri) / 0.65 / eta_el
    print(f"  [비교] 28in 프롭 3개   {P_tri / 1000:5.1f} kW (전기)  -> 단일 팬은 {P_h_el / P_tri:.1f} 배")

    # ------------------------------------------------------------ 2. 모터 스펙
    line("2. 모터 요구 스펙 (24S, 공칭 %.1f V)" % A["v_pack"])
    print("  팁속도   RPM(호버/피크)   토크(호버/피크) N·m   KV 근사   팁 마하(피크)")
    for U in (70.0, 90.0, 110.0):
        rpm_h = U / (math.pi * A["fan_D"]) * 60
        rpm_p = rpm_h * math.sqrt(k_peak)
        q_h = h["P_shaft"] / (rpm_h * 2 * math.pi / 60)
        q_p = P_pk_shaft / (rpm_p * 2 * math.pi / 60)
        kv = rpm_p / (0.80 * 84.0)   # 부하 시 무부하 회전수의 ~80 %, 3.5 V/cell
        print(f"  {U:4.0f} m/s   {rpm_h:5.0f} / {rpm_p:5.0f}      {q_h:5.1f} / {q_p:5.1f}          "
              f"{kv:4.0f}       {U * math.sqrt(k_peak) / 340:.2f}")
    print(f"  전류  호버 / 피크      {P_h_el / A['v_pack']:5.0f} / {P_pk_el / A['v_pack']:5.0f} A")
    E_batt = A["m_batt"] * A["batt_wh_per_kg"]
    Ah = E_batt / A["v_pack"]
    print(f"  배터리 {E_batt:.0f} Wh ({Ah:.1f} Ah)  ->  C-rate 호버 {P_h_el / A['v_pack'] / Ah:.1f}C / 피크 {P_pk_el / A['v_pack'] / Ah:.1f}C")

    # ------------------------------------------------------------------ 3. 순항
    line("3. 순항 (날개 양력, 팬 공기를 덕트로 후방 분사)")
    V0 = A["V_cruise"]
    q = 0.5 * RHO * V0 ** 2
    CL = W / (q * A["S"])
    CD = A["CD0"] + CL ** 2 / (math.pi * AR * A["e"])
    D_c = q * A["S"] * CD
    V_stall = math.sqrt(2 * W / (RHO * A["S"] * A["CLmax"]))
    print(f"  날개 S={A['S']} m2, b={A['b']} m, AR={AR:.1f}   실속 {V_stall:.1f} m/s, 순항 {V0:.0f} m/s")
    print(f"  CL={CL:.2f}  CD={CD:.3f}  L/D={CL / CD:.1f}  ->  필요 추력 {D_c:.0f} N (호버 추력의 {D_c / T_h * 100:.0f} %)")
    print(f"  추력 동력 T*V          {D_c * V0:7.0f} W")
    P_prop = D_c * V0 / 0.75 / eta_el
    print(f"  [비교] 전용 푸셔 프롭  {P_prop:7.0f} W (전기, 프롭효율 0.75)")

    print("\n  노즐면적 스윕 (3-덕트, 덕트 단면적 합 %.2f m2)" % A["A_duct_3way"])
    print("   A_n[m2]  Vj[m/s]  mdot[kg/s]  덕트속도  팬 dp0[Pa]  유체동력[W]  종합효율")
    for A_n in (0.02, 0.03, 0.04, 0.06, 0.08, 0.10):
        c = cruise_jet(D_c, V0, A_n, A["A_duct_3way"], A_f, A["K_in"], A["K_duct"], A["eta_ram"])
        print(f"   {A_n:6.3f}   {c['Vj']:6.1f}   {c['mdot']:8.2f}    {c['Vd']:6.1f}    {c['dp0']:7.0f}     {c['P_fluid']:7.0f}      {c['eta']:.2f}")

    def report(tag, A_d, eta_ram, mdot_min=0.0):
        c = best_cruise(D_c, V0, A_d, A_f, A["K_in"], A["K_duct"], eta_ram, mdot_min)
        P_el = c["P_fluid"] / A["eta_fan_cruise"] / eta_el
        print(f"  {tag:<34s} A_n={c['A_n']:.3f}  mdot={c['mdot']:4.1f}  dp0={c['dp0']:5.0f} Pa  "
              f"전기 {P_el:5.0f} W  (푸셔 대비 {P_el / P_prop:.1f}x)")
        return c, P_el

    print("\n  구성별 최적점")
    c3, P3 = report("A) 3-덕트 + 전방 흡입구", A["A_duct_3way"], A["eta_ram"])
    c2, P2 = report("B) 2-덕트(날개만) + 전방 흡입구", A["A_duct_2way"], A["eta_ram"])
    ct, Pt = report("C) 3-덕트, 흡입구 없이 상면 흡입", A["A_duct_3way"], A["eta_ram_top"])
    cv, Pv = report("D) A + 팬 유량 하한 (호버의 30 %)", A["A_duct_3way"], A["eta_ram"],
                    mdot_min=0.30 * h["mdot"])

    # --------------------------------------------------------- 4. 팬 매칭 문제
    line("4. 팬 작동점 매칭 (호버 vs 순항)")
    print("  팬은 한 개인데 두 작동점의 유량/압력 비가 크게 다르다.")
    print("  지름[m]  호버전기[kW]  호버 mdot/dp0      순항 mdot/dp0      유량비   압력비")
    for D in (0.40, 0.50, 0.60, 0.70, 0.80):
        Af = fan_area(D, A["hub_ratio"])
        hh = hover(T_h, Af, A["K_louver"], A["eta_fan_hover"])
        cc = best_cruise(D_c, V0, A["A_duct_3way"], Af, A["K_in"], A["K_duct"], A["eta_ram"])
        print(f"   {D:4.2f}     {hh['P_shaft'] / eta_el / 1000:6.1f}      {hh['mdot']:5.1f} kg/s {hh['dp0']:5.0f} Pa"
              f"   {cc['mdot']:4.1f} kg/s {cc['dp0']:5.0f} Pa   {cc['mdot'] / hh['mdot']:5.2f}   {cc['dp0'] / hh['dp0']:5.2f}")

    # ------------------------------------------------------------------ 5. 천이
    line("5. 천이 구간 (호버 -> 날개 비행), 가속 1.0 m/s2")
    print("  V[m/s]  날개분담  배기속도  편향각[deg]  흡입운동량항력[N]  축동력[kW]")
    P_tr_max = 0.0
    for V in (0.0, 5.0, 10.0, 15.0, 20.0, 24.0):
        t = transition_point(V, W, A["mtow"], A["S"], AR, A["e"], 1.0, 0.08, A_f,
                             A["K_louver"], A["eta_fan_hover"], 1.0)
        P_tr_max = max(P_tr_max, t["P_shaft"])
        print(f"  {V:5.0f}    {t['L_frac'] * 100:4.0f} %    {t['Ve']:6.1f}     {t['theta']:5.0f}         "
              f"{t['ram_drag']:6.0f}          {t['P_shaft'] / 1000:5.1f}")
    print(f"  천이 중 최대 축동력 {P_tr_max / 1000:.1f} kW  (모터 피크 {P_pk_shaft / 1000:.1f} kW 이내면 성립)")

    # ------------------------------------------------------------ 6. 임무 에너지
    line("6. 에너지 / 항속")
    E_use = E_batt * A["batt_usable"]
    E_hover = P_h_el * A["t_hover_s"] / 3600
    E_cruise = E_use * (1 - A["reserve"]) - E_hover
    print(f"  가용 에너지 {E_use:.0f} Wh,  호버 {A['t_hover_s']:.0f} s = {E_hover:.0f} Wh ({E_hover / E_use * 100:.0f} %)")
    for tag, P_el in (("A) 3-덕트 최적 (가변피치/전용 임펠러 전제)", P3),
                      ("D) 3-덕트, 팬 유량 하한 30 %", Pv),
                      ("B) 2-덕트(날개만)", P2),
                      ("[비교] 전용 푸셔 프롭", P_prop)):
        t_min = E_cruise / P_el * 60
        print(f"  {tag:<44s} {P_el:5.0f} W  ->  {t_min:4.0f} 분, {t_min * 60 * V0 / 1000:4.0f} km")

    # ------------------------------------------------------------ 7. MTOW 민감도
    line("7. MTOW 민감도 (팬 지름 %.2f m 고정)" % A["fan_D"])
    for m in (30.0, 35.0, 40.0, 45.0):
        hh = hover(m * G * A["thrust_margin"], A_f, A["K_louver"], A["eta_fan_hover"])
        print(f"  MTOW {m:.0f} kg  ->  전기입력 호버 {hh['P_shaft'] / eta_el / 1000:5.1f} kW / "
              f"피크 {hh['P_shaft'] * k_peak ** 1.5 / eta_el / 1000:5.1f} kW")


if __name__ == "__main__":
    main()
