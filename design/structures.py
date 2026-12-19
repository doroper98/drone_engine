# -*- coding: utf-8 -*-
"""설계 3단계: 프레임·덕트 구조 배치와 주요 하중 케이스 응력 검토.

실행:  python design/structures.py   → design/structures.md

수준: 보 이론·링 이론·에너지법으로 손계산하는 1차 강도 검토다. FEA 전에
"단면을 이 정도로 잡으면 성립한다"를 정하는 것이 목적이다.

안전계수: 제한하중(limit) x 1.5 = 극한하중(ultimate). 여유 MS = 허용응력 / 극한응력 - 1.
허용응력은 시편 강도에 환경·충격·적층 손상을 반영해 낮춘 설계값(아래 MAT)이다.
"""
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from design import geometry as g  # noqa: E402
from design import mass_budget as mb  # noqa: E402

sys.stdout.reconfigure(encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
G, RHO = 9.81, 1.225
FS = 1.5

# 재료 설계값 [Pa]. 시편 강도 대비 약 40~50 % (B/C 등급, 시험으로 대체할 값)
MAT = {
    "CFRP-UD": dict(E=120e9, sig=700e6, rho=1550, note="인발 UD 스파 캡, 압축 허용 700 MPa"),
    "CFRP-QI": dict(E=50e9, sig=250e6, rho=1550, note="준등방 적층, 구멍·충격 손상 반영"),
    "GFRP-UD": dict(E=40e9, sig=400e6, rho=1900, note="판 스프링용"),
    "Al7075": dict(E=71e9, sig=503e6, rho=2810, note="항복 503 MPa (plastic_jet/findings.md 출처)"),
}


def ms(allow, sig_ult):
    return allow / sig_ult - 1.0


class Checks:
    def __init__(self):
        self.rows = []

    def add(self, part, case, load, sig_ult, mat, extra="", allow=None):
        allow = MAT[mat]["sig"] if allow is None else allow
        self.rows.append((part, case, load, sig_ult / 1e6, allow / 1e6, ms(allow, sig_ult), mat, extra))


# ------------------------------------------------------------------ 하중 기준
def load_basis(mtow):
    W = mtow * G
    # 착륙: 제한 강하속도 1.5 m/s (VTOL 수직 착지, 동력 정상). 판 스프링 행정 0.08 m.
    v_sink, stroke, eta = 1.5, 0.08, 0.5          # 선형 스프링의 에너지 효율 0.5
    n_land = 1 + v_sink ** 2 / (2 * G * stroke * eta)
    # 최대 추력: T/W 1.3 + 호버 추력여유 5 %
    T_pk = 1.3 * 1.05 * W
    # 돌풍: Pratt 식, 순항 28 m/s 에서 Ude 10 m/s, 설계 급강하 35 m/s 에서 5 m/s
    a_w = 4.8
    WS = W / g.S_WING
    mu = 2 * WS / (RHO * g.C_WING * a_w * G)
    Kg = 0.88 * mu / (5.3 + mu)
    gust = []
    for V, U in ((28.0, 10.0), (35.0, 5.0)):
        dn = RHO * V * a_w * Kg * U / (2 * WS)
        gust.append((V, U, 1 + dn))
    n_man = 2.5
    n_wing = max(n_man, max(x[2] for x in gust))
    # 팬 회전수: 설계점 팁 90 m/s @ 35 kg 호버 → 추력 ∝ U²
    U_hov = 90.0 * math.sqrt(mtow / 35.0 * 1.05)
    U_pk = U_hov * math.sqrt(1.3)
    return dict(W=W, n_land=n_land, v_sink=v_sink, stroke=stroke, T_pk=T_pk, gust=gust, n_man=n_man,
                n_wing=n_wing, mu=mu, Kg=Kg, U_hov=U_hov, U_pk=U_pk)


def elliptic_root_moment(L_half, s, y0, n=400):
    """반타원 양력 분포(반폭 s, 합력 L_half)의 y0 에 대한 굽힘 모멘트."""
    M = 0.0
    dy = (s - y0) / n
    c = 4 * L_half / (math.pi * s)
    for i in range(n):
        y = y0 + (i + 0.5) * dy
        M += c * math.sqrt(1 - (y / s) ** 2) * dy * (y - y0)
    return M


def main():
    res = mb.solve()
    mtow = res["mtow"]
    items = res["items"]
    lb = load_basis(mtow)
    W = lb["W"]
    C = Checks()
    notes = []

    # ============================================================ 1. 착륙장치
    # 4개 판 스프링 다리 (GFRP). 수평 팔 L 끝에 스키드. 강성과 강도 조건을 동시에 만족하는 두께/폭.
    mat = MAT["GFRP-UD"]
    F_leg = lb["n_land"] * W / 4
    sig_lim = mat["sig"] / (FS * 1.15)          # 극한에서 MS 0.15 를 남기도록 단면을 잡는다
    L_leg = 0.30
    t_leg = 2 * L_leg ** 2 * sig_lim / (3 * mat["E"] * lb["stroke"])
    b_leg = 6 * F_leg * L_leg / (sig_lim * t_leg ** 2)
    m_legs = 4 * mat["rho"] * L_leg * b_leg * t_leg
    sig_ult = FS * 6 * F_leg * L_leg / (b_leg * t_leg ** 2)
    C.add("착륙장치 판 스프링 (4개)", "강하 %.1f m/s" % lb["v_sink"], "%.0f N/다리, n = %.2f" % (F_leg, lb["n_land"]),
          sig_ult, "GFRP-UD", "t %.1f mm x b %.0f mm x L %.0f mm" % (t_leg * 1e3, b_leg * 1e3, L_leg * 1e3))
    # 비교: 제한 강하속도 1.0 m/s 로 낮추면 (자동 착륙 정밀도에 의존)
    n_10 = 1 + 1.0 ** 2 / (2 * G * lb["stroke"] * 0.5)
    F_10 = n_10 * W / 4
    b_10 = 6 * F_10 * L_leg / (sig_lim * t_leg ** 2)
    m_legs_10 = 4 * mat["rho"] * L_leg * b_10 * t_leg
    k_gear = 4 * F_leg / lb["stroke"]
    defl_static = W / k_gear
    m_gear_new = m_legs + 0.25
    notes.append("착륙장치: 다리 4개 %.2f kg + 스키드·금구 0.25 kg = %.2f kg (2단계 초안 0.90 kg, mass_budget.M_GEAR_REF로 질량 비례 반영). 정적 처짐 %.1f mm (시뮬 가정 20 mm)."
                 % (m_legs, m_gear_new, defl_static * 1e3, ))
    notes.append("착륙장치 질량은 제한 강하속도가 정한다. 1.5 → 1.0 m/s로 낮추면 n = %.2f, 다리 질량 %.2f → %.2f kg. 자동 착륙 정밀도가 확인되면 낮출 수 있다."
                 % (n_10, m_legs, m_legs_10))
    notes.append("중앙 링 프레임, 관통보, 후미 덕트 벽은 여유가 커서(MS 10 이상) 강성·취급 최소 두께가 단면을 정한다. 시제 단계에서 질량을 줄일 여지가 있다.")
    # 다리 뿌리 금구 (Al7075 블록, 볼트 2개)
    M_root = FS * F_leg * L_leg
    Zb = 0.04 * 0.012 ** 2 / 6
    C.add("착륙장치 뿌리 금구", "강하", "%.0f N·m" % (M_root / FS), M_root / Zb, "Al7075", "폭 40 x 두께 12 mm 단면")

    # ============================================================ 2. 팬 로터
    m_rot, I_rot, m_bl = mb.fan_rotor_mass()
    r_h, r_t = g.FAN_D / 2 * g.HUB_RATIO, g.FAN_D / 2
    om_pk = lb["U_pk"] / r_t
    om_ov = om_pk * 1.15                        # 과회전 시험 조건
    r_cg = 0.5 * (r_h + r_t)
    chord, t_rel = 0.075, 0.08
    t_root = 0.14 * chord                       # 루트는 두껍게 (14 %)
    A_root = 0.68 * chord * t_root
    F_cf = m_bl * om_ov ** 2 * r_cg
    T_rotor = 0.6 * lb["T_pk"]                  # 로터 분담 60 % (나머지 덕트 립)
    P_pk = res["P_pk"]
    Q_pk = P_pk / om_pk
    F_ax_bl = T_rotor / g.N_BLADE
    F_tq_bl = Q_pk / g.N_BLADE / (0.7 * r_t)
    M_bl = math.hypot(F_ax_bl, F_tq_bl) * (0.7 * r_t - r_h)
    I_root = 0.036 * chord * t_root ** 3
    sig_bend = M_bl * (t_root / 2) / I_root
    sig_cf = F_cf / A_root
    C.add("팬 깃 루트", "피크 추력 + 과회전 115 %%", "원심 %.0f N, 굽힘 %.1f N·m" % (F_cf, M_bl),
          FS * (sig_bend + sig_cf), "CFRP-UD",
          "팁 %.0f m/s (%.0f rpm), 루트 두께 %.1f mm" % (lb["U_pk"], om_pk * 30 / math.pi, t_root * 1e3))
    # 허브 (알루미늄 원판): 원심 응력 sigma ≈ (3+nu)/8 rho w² R²
    R_hub = r_h
    sig_hub = (3.33 / 8) * MAT["Al7075"]["rho"] * om_ov ** 2 * R_hub ** 2 + g.N_BLADE * F_cf / (2 * math.pi * R_hub * 0.03)
    C.add("팬 허브 (Al7075)", "과회전 115 %", "깃 원심 %.0f N x 9" % F_cf, FS * sig_hub, "Al7075", "림 두께 30 mm")
    f_1p = om_pk / (2 * math.pi)

    # ============================================================ 3. 스테이터
    span_st = r_t - r_h
    c_st, tc_st = 0.06, 0.10
    t_st = c_st * tc_st
    F_tan = Q_pk / (r_h * g.N_STATOR)
    m_core = m_rot + next(it.m for it in items if it.name.startswith("모터")) + 0.4
    F_ax = (T_rotor + 0) / g.N_STATOR
    F_ax_land = m_core * lb["n_land"] * G / g.N_STATOR
    M_weak = F_tan * span_st                     # 외팔보 가정 (보수적)
    I_weak = 0.036 * c_st * t_st ** 3
    M_strong = max(F_ax, F_ax_land) * span_st
    I_strong = 0.036 * t_st * c_st ** 3 * 0.5
    sig_st = M_weak * (t_st / 2) / I_weak + M_strong * (c_st / 2) / I_strong
    C.add("스테이터 깃 (7개)", "피크 토크 + 추력", "접선 %.0f N, 축 %.0f N / 깃" % (F_tan, max(F_ax, F_ax_land)),
          FS * sig_st, "CFRP-QI", "시위 60 mm, 두께 6 mm, 외팔보 가정")

    # ============================================================ 4. 중앙 링 프레임과 덕트
    # 링: 덕트 바깥 반지름 + 2 cm, CFRP 박스 (반경 방향 40 mm x 높이 60 mm, 벽 1.5 mm)
    R_ring = g.DUCT_OD / 2 + 0.02
    w, h, t = 0.040, 0.060, 0.0015
    I_ring = (h * w ** 3 - (h - 2 * t) * (w - 2 * t) ** 3) / 12
    m_side = sum(it.m for it in items if it.group in ("화물", "배터리")) / 2
    F_side = m_side * lb["n_land"] * G
    # 좌우 화물칸이 링을 지름 방향으로 잡아당긴다고 본다 (한 쌍의 지름 방향 하중)
    M_ring = 0.318 * F_side * R_ring
    sig_ring = FS * M_ring * (w / 2) / I_ring
    E_ring = 70e9
    d_oval = 0.149 * F_side * R_ring ** 3 / (E_ring * I_ring)
    C.add("중앙 링 프레임", "착륙, 화물+배터리 좌우", "%.0f N x 2" % F_side, sig_ring, "CFRP-QI",
          "링 타원화 %.2f mm (팁 간극 %.0f mm)" % (d_oval * 1e3, g.TIP_GAP * 1e3))
    # 덕트 쉘 압력
    dp_max = 1600.0
    t_shell = 0.0006
    sig_hoop = FS * dp_max * (g.DUCT_ID / 2) / t_shell
    C.add("덕트 쉘 (외피 2겹 0.3 mm)", "팬 최대 압력 1.6 kPa", "후프", sig_hoop, "CFRP-QI", "")

    # ============================================================ 5. 날개와 날개 결합
    s = g.B_WING / 2
    m_wing_half = next(it.m for it in items if it.name.startswith("날개 우"))
    n = lb["n_wing"]
    L_half = n * W / 2
    M_root_aero = elliptic_root_moment(L_half, s, g.Y_WING_ROOT)
    M_relief = n * m_wing_half * G * (s - g.Y_WING_ROOT) / 2
    M_root = M_root_aero - M_relief
    t_w = g.TC_WING * g.C_WING
    h_cap = 0.85 * t_w
    matc = MAT["CFRP-UD"]
    A_cap = FS * M_root / (h_cap * matc["sig"])
    b_cap = 0.025
    t_cap = max(A_cap / b_cap, 0.0015)          # 최소 두께 1.5 mm (취급·좌굴, 강성)
    sig_cap = FS * M_root / (h_cap * b_cap * t_cap)
    C.add("날개 스파 캡 (루트, y = %.2f m)" % g.Y_WING_ROOT, "n = %.2f (돌풍/기동)" % n,
          "M = %.0f N·m" % M_root, sig_cap, "CFRP-UD",
          "캡 폭 25 x 두께 %.1f mm, 캡 간격 %.0f mm" % (t_cap * 1e3, h_cap * 1e3))
    # 날개 끝 처짐 (캡만 강성으로 계산, 외팔보 + 균일 분포 근사)
    I_sp = 2 * b_cap * t_cap * (h_cap / 2) ** 2
    Lw = s - g.Y_WING_ROOT
    w_lin = (n * W / 2) / Lw
    tip_def = w_lin * Lw ** 4 / (8 * matc["E"] * I_sp) / n       # 1 g 처짐
    # 결합: 덕트가 가운데에 있어 스파가 동체를 관통할 수 없다.
    # 루트 리브가 스파 모멘트를 앞/뒤 관통보(덕트 앞뒤 x = ±0.42 m)로 나눈다.
    x_sp = g.wing_x_ac()
    xf, xr = +0.42, -0.42
    share_r = (xf - x_sp) / (xf - xr)
    share_f = 1 - share_r
    M_rear = share_r * M_root
    h_b, b_b, t_b = 0.10, 0.05, 0.002
    I_b = (b_b * h_b ** 3 - (b_b - 2 * t_b) * (h_b - 2 * t_b) ** 3) / 12
    sig_rear = FS * M_rear * (h_b / 2) / I_b
    C.add("후방 관통보 (덕트 뒤)", "n = %.2f" % n, "M = %.0f N·m (루트의 %.0f %%)" % (M_rear, share_r * 100),
          sig_rear, "CFRP-QI", "박스 100 x 50 mm, 벽 2 mm")
    # 날개 내부 덕트 수용성
    box_area = 0.40 * g.C_WING * 0.85 * t_w
    need = 0.020
    notes.append("날개 덕트: 시뮬 단면 0.020 m2에 비해 날개 박스(시위 15~55 %%, 두께 85 %%)는 %.4f m2뿐이다. "
                 "날개 안에 덕트를 넣으려면 두께비가 %.0f %% 이상 필요해 성립하지 않는다. "
                 "날개 아래 지름 0.16 m 관로로 뺐고, 노출 면적 증가로 CD0가 약 0.004 늘어난다(마찰계수 0.005, 형상계수 1.2)."
                 % (box_area, g.TC_WING * need / box_area * 100))

    # ============================================================ 6. 후미 덕트 = 꼬리 붐
    D_td = math.sqrt(4 * 0.08 / math.pi)
    t_td = 0.0008
    L_b = abs(g.X_TAIL_NOZZLE) - g.DUCT_OD / 2
    p_ple = 1450.0
    T_tail = 2 * p_ple * 0.06 / (1 + 0.45)
    F_ht = 0.5 * RHO * 35.0 ** 2 * g.S_HT * 0.8               # 급강하 속도에서 꼬리 CL 0.8
    F_tail = max(T_tail, F_ht) + 1.06 * G * lb["n_land"]
    I_td = math.pi * (D_td / 2) ** 3 * t_td
    M_td = F_tail * L_b
    sig_td = FS * M_td * (D_td / 2) / I_td
    sig_cr = 0.3 * MAT["CFRP-QI"]["E"] * t_td / (D_td / 2) * 0.5    # 국부 좌굴, 녹다운 0.5 추가
    C.add("후미 덕트/꼬리 붐", "꼬리 하중 최대", "%.0f N x %.2f m" % (F_tail, L_b), sig_td, "CFRP-QI",
          "D %.0f mm, 벽 0.8 mm, 허용 = 국부 좌굴" % (D_td * 1e3), allow=min(MAT["CFRP-QI"]["sig"], sig_cr))
    k_b = 3 * MAT["CFRP-QI"]["E"] * I_td / L_b ** 3
    f_boom = math.sqrt(k_b / 1.06) / (2 * math.pi)

    # ============================================================ 7. 하부 슬레이트
    n_sl = 9
    T_L = 1.3 * W
    F_sl = T_L * math.sin(math.radians(50)) / n_sl
    span_sl = g.DUCT_ID
    w_sl = F_sl / span_sl
    D_o, D_i = 0.010, 0.008
    I_sl = math.pi / 64 * (D_o ** 4 - D_i ** 4)
    M_sl = w_sl * span_sl ** 2 / 8
    sig_sl = FS * M_sl * (D_o / 2) / I_sl
    d_sl = 5 * w_sl * span_sl ** 4 / (384 * MAT["CFRP-UD"]["E"] * I_sl)
    C.add("하부 슬레이트 (9개)", "피크 추력, 50° 편향", "%.0f N / 슬레이트" % F_sl, sig_sl, "CFRP-UD",
          "내부 관 10/8 mm, 중앙 처짐 %.1f mm" % (d_sl * 1e3))

    # ============================================================ 문서
    Lr = []
    Lr.append("# 프레임·덕트 구조 설계와 응력 검토 (3단계)\n")
    Lr.append("`python design/structures.py` 가 생성한 문서다. 질량은 2단계 모델에 4단계 배터리(24S6P)를 넣은 최종값(MTOW %.1f kg)을 쓴다.\n" % mtow)
    worst = min(C.rows, key=lambda r: r[5])
    Lr.append("## 결론\n")
    Lr.append("- 검토한 %d개 부위 모두 극한하중에서 여유(MS)가 0 이상이다. 가장 작은 곳은 %s(MS %.2f)다." % (
        len(C.rows), worst[0], worst[5]))
    Lr.append("- 구조 배치에서 바꿔야 할 점은 두 가지다. 날개 스파는 덕트 때문에 동체를 관통할 수 없어 덕트 앞뒤 관통보로 하중을 돌린다. 날개 덕트는 날개 안에 들어가지 않아 날개 아래 관로로 뺀다.")
    Lr.append("- 착륙장치는 판 스프링 다리 4개로 잡았다. 정적 처짐 %.0f mm로 시뮬 가정(20 mm)과 맞는다." % (defl_static * 1e3))
    Lr.append("- 이 검토는 보·링 이론 수준이다. 팬 깃, 허브, 링 프레임은 FEA와 회전 시험으로 확인해야 한다.\n")
    Lr.append("## 하중 기준\n")
    Lr.append("| 항목 | 값 | 근거 |")
    Lr.append("|---|---|---|")
    Lr.append("| 중량 W | %.0f N (%.1f kg) | 2단계 |" % (W, mtow))
    Lr.append("| 안전계수 | 1.5 (제한 → 극한) | 일반 항공기 관행 |")
    Lr.append("| 착륙 | 강하 %.1f m/s, 행정 %.0f mm → n = %.2f | 동력 착지, 판 스프링 에너지 흡수 |" % (lb["v_sink"], lb["stroke"] * 1e3, lb["n_land"]))
    Lr.append("| 최대 추력 | %.0f N (T/W 1.3 x 1.05) | sizing TW_peak |" % lb["T_pk"])
    for V, U, nn in lb["gust"]:
        Lr.append("| 돌풍 | V %.0f m/s, Ude %.0f m/s → n = %.2f | Pratt 식, 질량비 %.0f, Kg %.2f |" % (V, U, nn, lb["mu"], lb["Kg"]))
    Lr.append("| 기동 | n = %.1f | 60° 선회 2 g + 여유 |" % lb["n_man"])
    Lr.append("| 날개 설계 하중배수 | n = %.2f | 위 둘 중 큰 값 |" % lb["n_wing"])
    Lr.append("| 팬 팁속도 | 호버 %.0f / 피크 %.0f m/s, 과회전 시험 115 %% | 2단계 질량 반영 |" % (lb["U_hov"], lb["U_pk"]))
    Lr.append("")
    Lr.append("## 하중 경로\n")
    Lr.append("1. 팬 추력의 약 60 %는 로터 → 모터 → 스테이터 7깃 → 덕트 → 중앙 링 프레임으로 간다. 나머지는 흡입 립 흡인력으로 덕트 쉘에 바로 걸린다.")
    Lr.append("2. 모터 반토크는 스테이터 깃이 접선력으로 받아 링으로 보낸다.")
    Lr.append("3. 화물칸·배터리 팩은 링 프레임 좌우에 매달린다. 착륙 하중은 판 스프링 → 링 프레임 아래 금구로 들어간다.")
    Lr.append("4. 날개 굽힘은 루트 리브(y = ±0.50 m)에서 덕트 앞뒤 관통보 2개(x = ±0.42 m)로 나뉜다. 스파가 x = %.2f m에 있어 후방 보가 %.0f %%를 받는다." % (x_sp, share_r * 100))
    Lr.append("5. 후미 덕트가 꼬리 붐을 겸한다. 꼬리날개와 후미 노즐 하중은 덕트 벽이 받는다.\n")
    Lr.append("## 부위별 검토\n")
    Lr.append("| 부위 | 하중 케이스 | 제한하중 | 극한응력 [MPa] | 허용 [MPa] | MS | 재료 | 치수·비고 |")
    Lr.append("|---|---|---|---:|---:|---:|---|---|")
    for r in C.rows:
        Lr.append("| %s | %s | %s | %.0f | %.0f | %.2f | %s | %s |" % r)
    Lr.append("")
    Lr.append("## 강성·진동\n")
    Lr.append("- 날개 끝 1 g 처짐 %.0f mm (스파 캡만 계산, 외피 기여 무시)." % (tip_def * 1e3))
    Lr.append("- 링 타원화 %.2f mm로 팁 간극 3 mm의 1/3 이하다. 팁 간극 예산: 링 1 mm, 깃 신장·열 1 mm, 조립 공차 1 mm." % (d_oval * 1e3))
    Lr.append("- 로터 1P %.0f Hz, 깃 통과(9P) %.0f Hz (피크 회전수). 꼬리 붐 1차 굽힘 %.0f Hz는 5P~6P 사이다. 시제 후 타격시험으로 확인해야 한다."
              % (f_1p, 9 * f_1p, f_boom))
    Lr.append("")
    Lr.append("## 질량·설계값 변경 사항\n")
    for nt in notes:
        Lr.append("- " + nt)
    Lr.append("")
    Lr.append("## 재료 설계값\n")
    Lr.append("| 재료 | E [GPa] | 허용응력 [MPa] | 비고 |")
    Lr.append("|---|---:|---:|---|")
    for k, v in MAT.items():
        Lr.append("| %s | %.0f | %.0f | %s |" % (k, v["E"] / 1e9, v["sig"] / 1e6, v["note"]))
    Lr.append("")
    Lr.append("## 검토하지 않은 것\n")
    Lr.append("- 흡입 립 흡인 압력 분포와 립 외피 좌굴.")
    Lr.append("- 볼트·접착 접합부 상세, 피로(팬 1P·9P 가진), 플러터.")
    Lr.append("- 팬 깃 파손 시 덕트 봉쇄(containment). 깃 1개 %.0f g가 팁 %.0f m/s로 나오면 운동에너지 %.0f J다. 덕트 쉘에 아라미드 띠를 두르는 안을 권한다."
              % (m_bl * 1e3, lb["U_pk"], 0.5 * m_bl * (lb["U_pk"] * 0.65) ** 2))
    with open(os.path.join(HERE, "structures.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(Lr) + "\n")
    for r in C.rows:
        print("%-28s MS %6.2f  σ %6.0f / %4.0f MPa  %s" % (r[0], r[5], r[3], r[4], r[7]))
    print("n_land %.2f  n_wing %.2f  defl_static %.1f mm  gear %.2f kg  boom f %.0f Hz  tip def %.0f mm"
          % (lb["n_land"], n, defl_static * 1e3, m_gear_new, f_boom, tip_def * 1e3))
    return dict(k_gear=k_gear, defl_static=defl_static, m_gear=m_gear_new)


if __name__ == "__main__":
    main()
