# -*- coding: utf-8 -*-
"""설계 2단계: 부품별 질량 분해, 무게중심, 관성 모멘트.

실행:  python design/mass_budget.py          → design/mass_budget.md, design/out/mass_items.csv

각 부품은 (질량 근거, 위치, 형상)을 가진다. 위치는 design/geometry.py 좌표(팬 축 원점).
질량 근거 등급: A 사양서·물리, B 유사 제품·면적밀도 범위, C 추정.

MTOW 는 고정하지 않는다. 화물과 배터리를 정해 두고, 모터·ESC·배선처럼
최대 출력에 따라 커지는 부품을 반복 계산해 MTOW 를 수렴시킨다.
배터리 위치는 CG 가 목표점에 오도록 푼다(배터리 레일로 맞춘다는 뜻).
"""
import csv
import math
import os
import sys
from dataclasses import dataclass

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from design import geometry as g  # noqa: E402

sys.stdout.reconfigure(encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
G = 9.81

# ----------------------------------------------------------------- 기준값
M_PAYLOAD = 10.0
M_BATT = 16.8              # 4·5단계 결과: P45B 24S8P (192셀 13.4 kg / 셀 비율 0.80). 초안 9.0 kg, 1차 24S6P 12.6 kg
MTOW_REF = 35.0            # 시뮬 P_max 13 kW 가 대응하는 질량
P_SHAFT_PK_REF = 13000.0   # sizing 피크 축동력 (T/W 1.3)
Q_PK_REF = 38.0            # 피크 토크 N·m (팁 90 m/s 설계점, sizing 2절)

# 면적밀도 [kg/m2] (탄소/유리 샌드위치 또는 얇은 CFRP 외피, B 등급 범위의 중간값)
AD_DUCT = 1.6        # 덕트 쉘: 2겹 0.3 mm CFRP + 5 mm 코어 + 수지
AD_SHELL = 0.9       # 동체 외피 (비구조 페어링 위주)
AD_WING = 2.2        # 노출 날개 (스파·리브·외피 포함)
AD_TAIL = 1.3        # 꼬리날개
AD_DUCTWORK = 0.8    # 내부 덕트 (얇은 CFRP/아라미드)
AD_LOUVER_TOP = 1.2
AD_LOUVER_BOT = 2.0  # 하부 슬레이트는 제트 전량과 편향 하중을 받는다

KEEP_WING_LOADING = True  # 5단계: MTOW 가 늘면 날개 면적을 비례로 키워 실속 20 m/s 를 지킨다
M_GEAR_REF = (1.56, 40.4) # 3단계 structures.py 결과: 판 스프링 4개 1.56 kg @ MTOW 40.4 kg. 착지 에너지 ∝ 질량으로 비례
MOTOR_NM_PER_KG = 12.0   # 직결 아웃러너 토크 밀도. T-motor U15XXL: 61.7 N·m / 5.13 kg = 12.0 (사양표)
ESC_KW_PER_KG = 21.0     # 피크 전력 기준, 방열판 포함 (B)


@dataclass
class Item:
    name: str
    group: str
    m: float
    pos: tuple
    shape: tuple = ("point",)
    basis: str = ""
    grade: str = "C"


def own_inertia(it):
    """부품 자체 중심 관성 (Ixx, Iyy, Izz)."""
    m, s = it.m, it.shape
    k = s[0]
    if k == "point":
        return 0.0, 0.0, 0.0
    if k == "box":                       # (lx, ly, lz)
        lx, ly, lz = s[1:]
        return (m * (ly ** 2 + lz ** 2) / 12, m * (lx ** 2 + lz ** 2) / 12, m * (lx ** 2 + ly ** 2) / 12)
    if k == "ring_z":                    # 얇은 원통 껍질 (R, h), 축 = z
        R, h = s[1:]
        Izz = m * R ** 2
        Ixy = m * R ** 2 / 2 + m * h ** 2 / 12
        return Ixy, Ixy, Izz
    if k == "disk_z":                    # 원판 등가 (r_gyr) 축 = z
        rg = s[1]
        Izz = m * rg ** 2
        return Izz / 2, Izz / 2, Izz
    if k == "rod_y":                     # y 방향 막대 (L)
        L = s[1]
        I = m * L ** 2 / 12
        return I, 0.0, I
    if k == "rod_x":
        L = s[1]
        I = m * L ** 2 / 12
        return 0.0, I, I
    raise ValueError(k)


def fan_rotor_mass():
    """CFRP 9깃 로터. 깃을 일정 단면 막대로 보고 질량을 잡는다."""
    r_h = g.FAN_D / 2 * g.HUB_RATIO
    r_t = g.FAN_D / 2
    span = r_t - r_h
    chord = 0.075            # 가정 (솔리디티 약 0.9 @ 허브, 0.36 @ 팁)
    t_rel = 0.08             # 평균 두께비
    area = 0.68 * chord * chord * t_rel
    m_blade = 1550.0 * area * span * 1.15      # 루트 블록·코팅 15 %
    m_hub = 0.30                                # 알루미늄 허브 + 깃 고정부 (가정)
    I_bl = m_blade * (r_t ** 3 - r_h ** 3) / (3 * span)
    I = g.N_BLADE * I_bl + m_hub * (0.06 ** 2) / 2
    m = g.N_BLADE * m_blade + m_hub
    return m, I, m_blade


def build(mtow):
    """mtow 에 따라 출력 비례 부품을 정하고 부품 목록을 돌려준다 (배터리 x 는 나중에 푼다)."""
    s = mtow / MTOW_REF
    P_pk = P_SHAFT_PK_REF * s ** 1.5
    Q_pk = Q_PK_REF * s                 # 같은 팬에서 추력 ∝ m, 회전수 ∝ sqrt(m)
    P_el_pk = P_pk / (0.92 * 0.97)

    items = []

    def add(*a, **k):
        items.append(Item(*a, **k))

    # --- 추진: 팬, 모터, 스테이터
    m_rot, I_rot, m_bl = fan_rotor_mass()
    add("팬 로터 (9깃 CFRP + 허브)", "추진", m_rot, (0, 0, 0), ("disk_z", math.sqrt(I_rot / m_rot)),
        "깃 %.0f g x 9, 단면 적분" % (m_bl * 1000), "B")
    m_mot = Q_pk / MOTOR_NM_PER_KG
    add("모터 (직결 아웃러너)", "추진", m_mot, (0, 0, 0.05), ("disk_z", 0.06),
        "피크 토크 %.0f N·m / %.0f N·m/kg" % (Q_pk, MOTOR_NM_PER_KG), "B")
    add("스테이터 7깃 + 허브 페어링", "추진", 0.80, (0, 0, g.Z_STATOR), ("disk_z", 0.16),
        "깃 60 g x 7 + 페어링 0.38 kg", "C")
    m_esc = P_el_pk / 1000 / ESC_KW_PER_KG
    add("ESC (방열판 포함, 허브 페어링 안)", "전기", m_esc, (0, 0, 0.13), ("point",),
        "피크 %.1f kW / %.0f kW/kg" % (P_el_pk / 1000, ESC_KW_PER_KG), "B")

    # --- 덕트와 유로
    A_duct = math.pi * (g.DUCT_ID + 0.02) * g.DUCT_H
    add("덕트 쉘 + 흡입 립", "유로", AD_DUCT * A_duct + 0.35, (0, 0, -0.02),
        ("ring_z", g.DUCT_ID / 2 + 0.03, g.DUCT_H), "%.2f m2 x %.1f + 립 링 0.35" % (A_duct, AD_DUCT), "B")
    A_fan = math.pi / 4 * g.DUCT_ID ** 2
    add("상부 슬레이트 + 구동기 2", "유로", AD_LOUVER_TOP * A_fan + 0.15, (0, 0, g.DUCT_Z_TOP),
        ("disk_z", 0.21), "%.2f m2 x %.1f + 서보 0.15" % (A_fan, AD_LOUVER_TOP), "C")
    add("하부 편향 슬레이트 + 구동기 4", "유로", AD_LOUVER_BOT * A_fan + 0.35, (0, 0, g.DUCT_Z_EXIT),
        ("disk_z", 0.21), "%.2f m2 x %.1f + 서보 0.35" % (A_fan, AD_LOUVER_BOT), "C")
    L_tail_duct = g.X_TAIL_NOZZLE + 0.30 - 0.0
    D_td = math.sqrt(4 * 0.08 / math.pi)
    A_td = math.pi * D_td * abs(L_tail_duct)
    add("후미 덕트 = 꼬리 붐 (구조 겸용)", "유로", A_td * AD_DUCTWORK * 1.25, (-0.69, 0, 0.0),
        ("rod_x", abs(L_tail_duct)), "D %.2f m, %.2f m2, 붐 겸용 25 %% 보강" % (D_td, A_td), "C")
    add("후미 노즐 (가변 면적 + 좌우/상하 편향)", "유로", 0.35, (g.X_TAIL_NOZZLE, 0, 0), ("point",), "", "C")
    D_wd = math.sqrt(4 * 0.020 / math.pi)
    L_wd = g.Y_WING_NOZZLE - 0.36
    for sgn, side in ((-1, "좌"), (1, "우")):
        add("날개 덕트 %s" % side, "유로", math.pi * D_wd * L_wd * AD_DUCTWORK, (-0.18, sgn * (0.36 + L_wd / 2), -0.04),
            ("rod_y", L_wd), "D %.2f m x %.2f m" % (D_wd, L_wd), "C")
        add("날개 노즐 %s" % side, "유로", 0.20, (-0.30, sgn * g.Y_WING_NOZZLE, -0.04), ("point",), "", "C")
    add("전방 흡입구 + 덕트 + 개폐문", "유로", 0.40, (g.X_INTAKE, 0, -0.10), ("point",), "", "C")

    # --- 기체 구조
    S_exp = g.S_WING - 2 * g.Y_WING_ROOT * g.C_WING
    x_w = g.wing_x_ac() - 0.02
    for sgn, side in ((-1, "좌"), (1, "우")):
        yc = sgn * (g.Y_WING_ROOT + (g.B_WING / 2 - g.Y_WING_ROOT) / 2)
        add("날개 %s (노출부)" % side, "구조", AD_WING * S_exp / 2 + 0.10, (x_w, yc, g.Z_WING),
            ("rod_y", g.B_WING / 2 - g.Y_WING_ROOT),
            "%.2f m2 x %.1f + 보조익 서보 0.10" % (S_exp / 2, AD_WING), "B")
    add("중앙 프레임 (덕트 링 + 날개 결합부)", "구조", 0.95, (-0.05, 0, -0.06), ("ring_z", 0.40, 0.10),
        "알루미늄 결합 금구 + CFRP 링 (가정)", "C")
    A_shell = 2.3
    add("동체 외피·격벽", "구조", AD_SHELL * A_shell, (-0.05, 0, 0.02), ("box", 1.40, g.BODY_W, g.BODY_H),
        "%.1f m2 x %.1f" % (A_shell, AD_SHELL), "C")
    add("꼬리날개 (수평 0.12 + 수직 0.08 m2)", "구조", AD_TAIL * (g.S_HT + g.S_VT) + 0.10, (g.X_TAIL_AC, 0, -0.10),
        ("box", 0.25, 0.70, 0.30), "+ 서보 0.10", "B")
    add("착륙장치 (판 스프링 4 + 스키드)", "구조", 0.25 + M_GEAR_REF[0] * mtow / M_GEAR_REF[1], (-0.05, 0, g.Z_GROUND - 0.03),
        ("box", 0.95, 2 * g.GEAR_Y, 0.06), "3단계 판 스프링 설계 (초안 0.90)", "B")

    # --- 항전·배선
    add("항전 (FC, GNSS 2, 통신, 대기속도, 고도계)", "전기", 0.70, (0.48, 0, -0.02), ("point",), "", "B")
    m_hv = 2 * 1.2 * 0.16 * (P_el_pk / 14600.0)
    add("고전압 배선 (배터리→ESC 1.2 m 왕복)", "전기", m_hv, (-0.25, 0, 0.05), ("point",),
        "16 mm2 상당 0.16 kg/m, 전류 비례", "B")
    add("저전압 배선·서보 배선", "전기", 0.30, (-0.10, 0, 0.0), ("point",), "", "C")
    add("배전 (퓨즈, 접촉기, 커넥터, 전류센서)", "전기", 0.25, (-0.30, 0, 0.05), ("point",), "", "C")
    add("냉각 (ESC 방열 덕트)", "전기", 0.15, (0, 0, 0.13), ("point",), "", "C")

    struct = sum(it.m for it in items if it.group in ("구조", "유로"))
    add("체결재·접착제·도장 (구조+유로의 5 %)", "구조", 0.05 * struct, (-0.05, 0, 0.0), ("point",), "", "B")

    # --- 화물, 배터리
    for sgn, side in ((-1, "좌"), (1, "우")):
        add("화물 %s칸" % side, "화물", M_PAYLOAD / 2, (g.BAY_X, sgn * g.BAY_Y, g.BAY_Z),
            ("box",) + g.BAY_DIM, "고정 질량", "A")
    # 배터리: 덕트 중심에 둘 수 없으므로 두 팩으로 나눠 좌우 화물칸 바닥 아래에 둔다.
    for sgn, side in ((-1, "좌"), (1, "우")):
        add("배터리 팩 %s (화물칸 아래)" % side, "배터리", M_BATT / 2, (None, sgn * g.BAY_Y, g.Z_BATT),
            ("box", 0.32, 0.13, 0.09), "4단계에서 셀 구성", "C")
    return items, P_pk, Q_pk


def place_battery(items):
    """CG x 가 목표가 되도록 배터리 x 를 정한다."""
    bats = [it for it in items if it.group == "배터리"]
    others = [it for it in items if it.group != "배터리"]
    m_b = sum(it.m for it in bats)
    m_o = sum(it.m for it in others)
    mx_o = sum(it.m * it.pos[0] for it in others)
    x_b = (g.X_CG_TARGET * (m_o + m_b) - mx_o) / m_b
    for it in bats:
        it.pos = (x_b, it.pos[1], it.pos[2])
    return x_b


def mass_props(items, exclude=()):
    its = [it for it in items if it.group not in exclude]
    M = sum(it.m for it in its)
    cg = tuple(sum(it.m * it.pos[i] for it in its) / M for i in range(3))
    I = [0.0, 0.0, 0.0]
    Ixz = 0.0
    for it in its:
        dx, dy, dz = (it.pos[i] - cg[i] for i in range(3))
        o = own_inertia(it)
        I[0] += o[0] + it.m * (dy ** 2 + dz ** 2)
        I[1] += o[1] + it.m * (dx ** 2 + dz ** 2)
        I[2] += o[2] + it.m * (dx ** 2 + dy ** 2)
        Ixz += it.m * dx * dz
    return M, cg, I, Ixz


def solve(m_batt=None, m_payload=None):
    global M_BATT, M_PAYLOAD
    if m_batt is not None:
        M_BATT = m_batt
    if m_payload is not None:
        M_PAYLOAD = m_payload
    mtow = MTOW_REF
    for _ in range(40):
        if KEEP_WING_LOADING:
            g.set_wing(mtow * G / g.WS_REF)
        items, P_pk, Q_pk = build(mtow)
        for it in items:
            if it.pos[0] is None:
                it.pos = (0.0,) + it.pos[1:]
        new = sum(it.m for it in items)
        if abs(new - mtow) < 1e-4:
            break
        mtow = new
    x_b = place_battery(items)
    return dict(items=items, mtow=mtow, P_pk=P_pk, Q_pk=Q_pk, x_batt=x_b, S=g.S_WING, b=g.B_WING)


def report(res, path_md, path_csv):
    items, mtow = res["items"], res["mtow"]
    M, cg, I, Ixz = mass_props(items)
    M0, cg0, I0, _ = mass_props(items, exclude=("화물",))
    groups = {}
    for it in items:
        groups[it.group] = groups.get(it.group, 0.0) + it.m
    empty = sum(v for k, v in groups.items() if k not in ("화물", "배터리"))

    os.makedirs(os.path.dirname(path_csv), exist_ok=True)
    with open(path_csv, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["name", "group", "m_kg", "x", "y", "z", "grade", "basis"])
        for it in items:
            w.writerow([it.name, it.group, "%.3f" % it.m] + ["%.3f" % v for v in it.pos] + [it.grade, it.basis])

    L = []
    L.append("# 질량 분해와 무게중심 (2단계)\n")
    L.append("`python design/mass_budget.py` 가 생성한 문서다. 숫자를 고칠 때는 스크립트를 고친다.\n")
    L.append("좌표: 팬 축과 로터 면의 교점이 원점, x 전방, z 하방 [m]. 부품 목록 원본은 `design/out/mass_items.csv`.\n")
    L.append("## 결론\n")
    L.append("- 화물 %.0f kg, 배터리 %.1f kg를 싣고 부품을 합산하면 MTOW는 **%.1f kg**이다. 가정값 35 kg보다 %.1f kg(%.0f %%) 무겁다."
             % (M_PAYLOAD, M_BATT, mtow, mtow - MTOW_REF, (mtow / MTOW_REF - 1) * 100))
    L.append("- 자체중량(화물·배터리 제외)은 %.1f kg다. 35 kg에 화물 10 kg를 유지하려면 자체중량이 %.1f kg 이하여야 한다."
             % (empty, MTOW_REF - M_PAYLOAD - M_BATT))
    L.append("- 무거워진 만큼 피크 축동력은 %.1f kW, 피크 토크는 %.0f N·m로 커진다(모터·ESC·배선 질량에 반복 반영)."
             % (res["P_pk"] / 1000, res["Q_pk"]))
    L.append("- 화물칸을 덕트 좌우, CG 목표 x에 두었다. 화물을 내려도 CG x는 %.3f → %.3f m로 거의 그대로다."
             % (cg[0], cg0[0]))
    L.append("- 배터리를 제외한 부품의 무게중심이 이미 팬 축 근처라, 배터리도 팬 축 근처에 있어야 CG가 맞는다. 덕트 안에는 둘 수 없으므로 두 팩으로 나눠 좌우 화물칸 바닥 아래(z = %.2f m)에 넣었다."
             % g.Z_BATT)
    L.append("- CG를 팬 축 8 cm 뒤에 맞추는 팩 중심은 x = %.2f m다. 화물칸 길이(x = %.2f ~ %.2f m) 안이라 레일로 ±%.0f cm 조정할 수 있다."
             % (res["x_batt"], g.BAY_X - g.BAY_DIM[0] / 2, g.BAY_X + g.BAY_DIM[0] / 2, (g.BAY_DIM[0] - 0.32) / 2 * 100))
    L.append("")
    L.append("## 그룹별 합계\n")
    L.append("| 그룹 | 질량 [kg] | 비율 |")
    L.append("|---|---:|---:|")
    for k in ("추진", "유로", "구조", "전기", "배터리", "화물"):
        L.append("| %s | %.2f | %.0f %% |" % (k, groups.get(k, 0), groups.get(k, 0) / mtow * 100))
    L.append("| **합계** | **%.2f** | |" % mtow)
    L.append("")
    L.append("유로(덕트·슬레이트·내부 덕트·노즐)가 %.1f kg로 구조 전체에 맞먹는다. 단일 팬에 노즐 네 개를 다는 방식의 질량 대가다.\n"
             % groups["유로"])
    L.append("## 부품 목록\n")
    L.append("| 부품 | 그룹 | 질량 [kg] | x | y | z | 등급 | 근거 |")
    L.append("|---|---|---:|---:|---:|---:|:-:|---|")
    for it in items:
        L.append("| %s | %s | %.2f | %.2f | %.2f | %.2f | %s | %s |"
                 % (it.name, it.group, it.m, it.pos[0], it.pos[1], it.pos[2], it.grade, it.basis))
    L.append("")
    L.append("## 질량 특성\n")
    L.append("| 상태 | 질량 [kg] | CG x | CG z | Ixx | Iyy | Izz | Ixz |")
    L.append("|---|---:|---:|---:|---:|---:|---:|---:|")
    L.append("| 만재 | %.2f | %.3f | %.3f | %.2f | %.2f | %.2f | %.3f |" % (M, cg[0], cg[2], I[0], I[1], I[2], Ixz))
    L.append("| 화물 없음 | %.2f | %.3f | %.3f | %.2f | %.2f | %.2f | |" % (M0, cg0[0], cg0[2], I0[0], I0[1], I0[2]))
    L.append("| 기존 시뮬 가정 | 35.00 | -0.080 | - | 3.00 | 3.50 | 6.00 | 0 |")
    L.append("")
    L.append("관성은 부품을 점질량·막대·원통 껍질·상자로 보고 평행축 정리로 합했다. 단위 kg·m2.\n")
    m_rot, I_rot, _ = fan_rotor_mass()
    L.append("- 팬 로터 관성 %.3f kg·m2 (시뮬 가정 0.032).\n" % I_rot)
    L.append("## 시뮬레이터 좌표로 옮긴 주요 점 (CG 원점)\n")
    L.append("| 점 | 설계 좌표 | CG 기준 | 기존 시뮬 값 |")
    L.append("|---|---|---|---|")
    pts = [("하부 출구 중심", (0.0, 0.0, g.DUCT_Z_EXIT), "(0.08, 0, 0.08)"),
           ("상면 흡입 작용점", (0.0, 0.0, g.DUCT_Z_TOP), "(0.08, 0, -0.15)"),
           ("전방 흡입구", (g.X_INTAKE, 0.0, -0.10), "(0.55, 0, -0.02)"),
           ("후미 노즐", (g.X_TAIL_NOZZLE, 0.0, 0.0), "(-1.0, 0, 0)"),
           ("우측 날개 노즐", (-0.30, g.Y_WING_NOZZLE, -0.04), "(-0.15, 1.0, 0)")]
    for name, p, old in pts:
        L.append("| %s | %s | %s | %s |" % (name, tuple(round(v, 3) for v in p), g.to_sim(p, cg), old))
    L.append("")
    L.append("CG 높이가 기존 가정과 다르다. 하부 출구가 CG 아래 %.2f m, 상면 흡입이 CG 위 %.2f m다(기존 0.08 / 0.15)."
             % (g.DUCT_Z_EXIT - cg[2], cg[2] - g.DUCT_Z_TOP))
    L.append("상면 흡입 운동량 항력의 팔이 길어지므로 측풍 호버의 롤 교란이 커진다. 5단계에서 이 배치로 재검증한다.\n")
    L.append("## MTOW를 35 kg로 지키려면\n")
    for m_pl in (10.0, 8.0, 6.0):
        r = _quick(m_pl)
        L.append("- 화물 %.0f kg → MTOW %.1f kg" % (m_pl, r))
    g.set_wing(res["S"])
    L.append("")
    L.append("기본값: 화물 10 kg를 유지하고 MTOW를 위 결과로 올린다. 구동계(4단계)와 재검증(5단계)은 이 질량으로 한다.\n")
    L.append("## 질량을 줄일 후보 (큰 순서)\n")
    L.append("1. 날개 노즐과 날개 덕트(약 %.1f kg)를 없애고, 하부 슬레이트를 좌우로도 꺾어 롤 제어를 맡긴다. 롤 권한 부족 문제와 같이 풀 수 있다."
             % sum(it.m for it in items if it.name.startswith("날개 덕트") or it.name.startswith("날개 노즐")))
    L.append("2. 모터 토크를 줄이도록 팁속도를 올린다(110 m/s면 토크 약 20 % 감소, 소음 증가).")
    L.append("3. 동체 외피를 화물칸과 겸용 구조로 바꾼다.")
    with open(path_md, "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")
    return dict(M=M, cg=cg, I=I, Ixz=Ixz, cg0=cg0, I0=I0, M0=M0, groups=groups, empty=empty)


def _quick(m_payload):
    global M_PAYLOAD
    keep = M_PAYLOAD
    r = solve(m_payload=m_payload)
    M_PAYLOAD = keep
    return r["mtow"]


def vehicle_overrides(res, props):
    """시뮬 Vehicle 에 넣을 값."""
    cg = props["cg"]
    g.set_wing(res["S"])
    m_rot, I_rot, _ = fan_rotor_mass()
    sim = lambda p: g.to_sim(p, cg)  # noqa: E731
    return dict(
        m=round(props["M"], 2), Ixx=round(props["I"][0], 2), Iyy=round(props["I"][1], 2), Izz=round(props["I"][2], 2),
        I_fan=round(I_rot, 4),
        r_exit=sim((0.0, 0.0, g.DUCT_Z_EXIT)), r_top=sim((0.0, 0.0, g.DUCT_Z_TOP)),
        r_front=sim((g.X_INTAKE, 0.0, -0.10)), r_tail=sim((g.X_TAIL_NOZZLE, 0.0, 0.0)),
        r_wl=sim((-0.30, -g.Y_WING_NOZZLE, -0.04)), r_wr=sim((-0.30, g.Y_WING_NOZZLE, -0.04)),
        P_max=round(res["P_pk"], -1), S=round(g.S_WING, 3), b=round(g.B_WING, 3),
    )


def main():
    res = solve()
    props = report(res, os.path.join(HERE, "mass_budget.md"), os.path.join(HERE, "out", "mass_items.csv"))
    print("MTOW %.2f kg, 자체중량 %.2f kg, CG (%.3f, %.3f, %.3f), I = %s, 배터리 x = %.3f"
          % (props["M"], props["empty"], *props["cg"], [round(v, 2) for v in props["I"]], res["x_batt"]))
    for k, v in props["groups"].items():
        print("  %-4s %.2f" % (k, v))
    print(vehicle_overrides(res, props))


if __name__ == "__main__":
    main()
