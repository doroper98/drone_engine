# -*- coding: utf-8 -*-
"""설계 4단계: 전원·추진 계통 (배터리 팩, 모터, ESC, 배선, 냉각).

실행:  python design/powertrain.py   → design/powertrain.md

방법: 병렬 수가 다른 팩 후보마다 2단계 질량 모델로 MTOW 를 다시 수렴시키고,
시뮬레이터의 추진·공력 모델(check_model 의 트림 함수)로 호버·순항 전력을 구한다.
그 전력으로 셀 전류, 전압 강하, 발열, 항속을 계산해 팩을 고른다.

전원 방식: 배터리 전기 구동 (assumptions.md 9절). 엔진·하이브리드는 다루지 않는다.
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from design import vehicle_v1 as v1  # noqa: E402
import check_model as cm  # noqa: E402

sys.stdout.reconfigure(encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))

T_HOVER = 120.0          # 이착륙 호버 합계 [s] (sizing)
RESERVE = 0.10
USABLE = 0.85
CP_CELL = 1000.0         # 셀 비열 [J/kgK] (C, 원통형 Li-ion 범위 900~1100)
R_AGE = 1.3              # 노화·저온 저항 증가
OCV_END = 3.40           # 예비까지 쓴 착륙 직전 (SOC 약 15 %) 개방전압 (C)
OCV_FULL = 4.00          # 이륙 직후 개방전압 (C)
V_CUT = 2.80             # 피크 부하 중 셀 하한 (데이터시트 방전 종지 2.5 V보다 위)
TW_END_MIN = 1.25        # 착륙 직전 최소 추력/중량. 초안 1.15 → 5단계 바람 시뮬에서 24S6P(1.17)가 출력 포화를 보여 1.25로 올림
P_AVI = 60.0
ETA_ESC = 0.97
ETA_MOT = 0.92


def batt_limit(n_par, ocv, r_cell):
    """셀 전류 45 A, 부하 전압 V_CUT 두 조건 아래 팩이 낼 수 있는 최대 전력과 그때 전류·전압."""
    i = min(v1.CELL["I_cont"], (ocv - V_CUT) / r_cell)
    v = ocv - i * r_cell
    return v1.N_SER * n_par * i * v, i * n_par, v * v1.N_SER


def evaluate(n_par):
    veh, info = v1.make_vehicle(n_par)
    pk = info["pack"]
    el = veh.eta_motor * veh.eta_esc
    _, ph = cm.hover_trim(veh)
    P_hov_sh = ph.P_shaft
    P_hov = P_hov_sh / el + P_AVI
    _, pc, _, alpha = cm.cruise_trim(veh, 28.0)
    P_cr = pc.P_shaft / el + P_AVI
    P_mot_sh = veh.P_max                         # 모터 정격 (T/W 1.3 상당, 2단계)

    r_bol = v1.CELL["R_dc"]
    r_eol = r_bol * R_AGE
    tw = {}
    lim = {}
    for tag, ocv, rc in (("end_bol", OCV_END, r_bol), ("end_eol", OCV_END, r_eol), ("full_bol", OCV_FULL, r_bol)):
        P_b, I_b, V_b = batt_limit(n_par, ocv, rc)
        P_sh = min((P_b - P_AVI) * el, P_mot_sh)
        tw[tag] = (P_sh / P_hov_sh) ** (2.0 / 3.0)
        lim[tag] = (P_b, I_b, V_b, P_sh)

    V_nom = pk["V"]
    R = pk["R"]
    I_hov = (V_nom - math.sqrt(V_nom ** 2 - 4 * R * P_hov)) / (2 * R)
    I_cr = P_cr / V_nom
    E_use = pk["Wh"] * USABLE
    E_hov = P_hov * T_HOVER / 3600
    E_cr = E_use * (1 - RESERVE) - E_hov
    t_cr = E_cr / P_cr * 3600
    dT_hov = I_hov ** 2 * R * T_HOVER / (pk["m_cells"] * CP_CELL)
    dT_mis = (I_hov ** 2 * R * T_HOVER + I_cr ** 2 * R * t_cr) / (pk["m_cells"] * CP_CELL)
    ok = tw["end_bol"] >= TW_END_MIN and n_par % 2 == 0
    P_end, I_end, V_end, P_sh_end = lim["end_bol"]
    return dict(n_par=n_par, veh=veh, info=info, pk=pk, mtow=veh.m, P_hov=P_hov, P_hov_sh=P_hov_sh,
                P_cr=P_cr, alpha=math.degrees(alpha), P_mot_sh=P_mot_sh, P_max_sim=P_sh_end,
                P_pk_sh=P_sh_end, I_pk=I_end, V_pk=V_end, tw=tw, lim=lim,
                I_hov=I_hov, I_cr=I_cr, i_cell_hov=I_hov / n_par, i_cell_pk=I_end / n_par,
                C_hov=I_hov / pk["Ah"], C_pk=I_end / pk["Ah"],
                E_use=E_use, E_hov=E_hov, t_cr=t_cr, range_km=t_cr * 28.0 / 1000,
                dT_hov=dT_hov, dT_mis=dT_mis, Wh_kg=pk["Wh"] / pk["m"], ok=ok, R=R)


def CELL_I():
    return v1.CELL["I_cont"]


def motor_esc(r):
    """선택 팩에서 모터·ESC·배선 요구값."""
    veh = r["veh"]
    U_pk = 90.0 * math.sqrt(veh.m / 35.0 * 1.05 * 1.3)
    rpm_pk = U_pk / (math.pi * veh.fan_D) * 60
    U_hov = 90.0 * math.sqrt(veh.m / 35.0 * 1.05)
    rpm_hov = U_hov / (math.pi * veh.fan_D) * 60
    Q_pk = r["P_pk_sh"] / (rpm_pk * math.pi / 30)
    Q_hov = r["P_hov_sh"] / (rpm_hov * math.pi / 30)
    V_min = r["V_pk"]
    KV = rpm_pk / (0.85 * 0.95 * V_min)                         # 최대 듀티 95 %, 부하 회전수 85 %
    Kt = 60 / (2 * math.pi * KV)
    I_ph_pk = Q_pk / Kt
    m_mot = next(it.m for it in r["info"]["mass"]["items"] if it.name.startswith("모터"))
    # 모터 열: 손실 (1 - 0.92) 를 전부 열로, 열용량 450 J/kgK, 호버 120 s 단열
    Q_loss_hov = r["P_hov_sh"] * (1 / ETA_MOT - 1)
    dT_mot = Q_loss_hov * T_HOVER / (m_mot * 450.0)
    Q_esc_hov = r["P_hov_sh"] / ETA_MOT * (1 / ETA_ESC - 1)
    h_conv = 60.0                                              # 팬 후류 15 m/s 강제대류 (C)
    A_fin = Q_esc_hov / (h_conv * 40.0)
    # 배선: 배터리 → ESC 왕복 1.2 m x 2 (팩 2개가 좌우에서 각각 ESC 로)
    I_pack_hov = r["I_hov"] / 2
    sizes = [16, 25, 35]
    wire = []
    for A_mm2 in sizes:
        Rw = 1.72e-8 * 2.4 / (A_mm2 * 1e-6)
        wire.append((A_mm2, Rw * 1e3, I_pack_hov ** 2 * Rw * 2, r["I_pk"] / 2 / A_mm2))
    return dict(U_pk=U_pk, rpm_pk=rpm_pk, rpm_hov=rpm_hov, Q_pk=Q_pk, Q_hov=Q_hov, KV=KV, Kt=Kt,
                I_ph_pk=I_ph_pk, m_mot=m_mot, Q_loss_hov=Q_loss_hov, dT_mot=dT_mot,
                Q_esc_hov=Q_esc_hov, A_fin=A_fin, wire=wire)


def main():
    rows = [evaluate(n) for n in (4, 6, 8, 10)]
    ok = [r for r in rows if r["ok"]]
    best = min(ok, key=lambda r: r["mtow"])          # 조건을 만족하는 가장 가벼운 팩
    me = motor_esc(best)
    c = v1.CELL
    b = best

    L = []
    L.append("# 전원·추진 계통 설계 (4단계)\n")
    L.append("`python design/powertrain.py` 가 생성한 문서다. 전력은 시뮬레이터의 트림 해(check_model)로 구했다.\n")
    L.append("## 결론\n")
    L.append("- 이 기체의 전원 설계를 정하는 것은 에너지가 아니라 **착륙 직전 순간 출력**이다. 예비 에너지까지 쓴 착륙 호버(SOC 약 15 %%)에서 셀 전압이 떨어진 상태로 추력/중량을 최소 %.2f(목표 1.3) 내야 한다." % TW_END_MIN)
    L.append("- 이를 만족하는 가장 가벼운 팩은 **Molicel P45B 24S%dP** (%d셀, %.1f kg, %.0f Wh)다. 좌·우 화물칸 아래 24S%dP 두 팩으로 나눠 병렬 연결한다."
             % (b["n_par"], b["pk"]["cells"], b["pk"]["m"], b["pk"]["Wh"], b["n_par"] // 2))
    L.append("- 이 팩을 실으면 MTOW는 **%.1f kg**다. 호버 전기 %.1f kW, 순항(28 m/s) %.2f kW, 호버 120 s 후 순항 %.0f분·%.0f km(예비 10 %% 제외)."
             % (b["mtow"], b["P_hov"] / 1000, b["P_cr"] / 1000, b["t_cr"] / 60, b["range_km"]))
    L.append("- 착륙 직전 가용 추력/중량은 신품 %.2f, 노화(저항 +30 %%) %.2f다. 이륙 직후는 %.2f다. 노화 팩은 착륙 여유가 크게 줄어 저항 측정으로 교체 시점을 관리해야 한다."
             % (b["tw"]["end_bol"], b["tw"]["end_eol"], b["tw"]["full_bol"]))
    L.append("- 가정의 '9 kg, 200 Wh/kg 팩'은 성립하지 않는다. 고출력 셀 팩은 %.0f Wh/kg이고, 9 kg급(24S4P)은 착륙 직전 추력/중량이 %.2f로 호버 유지도 빠듯하다."
             % (b["Wh_kg"], rows[0]["tw"]["end_bol"]))
    alt = next((r for r in rows if r["ok"] and r["n_par"] > b["n_par"]), None)
    if alt:
        L.append("- 여유를 더 원하면 24S%dP(MTOW %.1f kg, 착륙 직전 T/W %.2f)다. 질량 대비 이득이 작아 택하지 않았다."
                 % (alt["n_par"], alt["mtow"], alt["tw"]["end_bol"]))
    L.append("- 기준 T/W %.2f는 5단계 결과로 정했다. 처음엔 1.15로 24S6P(T/W 1.17)를 골랐으나, 바람 속 호버 시뮬레이션에서 출력 한계에 1 s 이상 붙어 기준을 올렸다(revalidation.md)." % TW_END_MIN)
    L.append("- 시뮬레이터 축동력 한계 P_max는 모터 정격과 착륙 직전 배터리 한계 중 작은 값인 %.1f kW로 둔다(5단계)." % (b["P_max_sim"] / 1000))
    L.append("")
    L.append("## 셀\n")
    L.append("Molicel INR21700-P45B 데이터시트: 4.5 Ah, 3.6 V, 16.2 Wh, 최대 70 g, 연속 45 A(80 °C 차단), DC 저항 15 mΩ(SOC 50 %). "
             "출처: [IMR Batteries 게시 데이터시트](https://www.imrbatteries.com/content/molicel_p45b.pdf).\n")
    L.append("피크 조건: 셀 전류 45 A 이하, 부하 전압 %.1f V 이상. 착륙 직전 개방전압 %.2f V, 이륙 직후 %.2f V로 가정했다(셀 방전 곡선 미확인)."
             "\n" % (V_CUT, OCV_END, OCV_FULL))
    L.append("## 팩 후보 비교\n")
    L.append("각 후보마다 팩 질량을 넣어 MTOW를 다시 수렴시켰다. 모터·ESC·배선도 함께 커진다.\n")
    L.append("| 구성 | 팩 [kg] | 에너지 [Wh] | MTOW [kg] | 호버 [kW] | 순항 [kW] | 착륙 직전 T/W (신품 / 노화) | 이륙 T/W | 호버 셀 전류 [A] | 항속 [분 / km] | 판정 |")
    L.append("|---|---:|---:|---:|---:|---:|---|---:|---:|---|---|")
    for r in rows:
        verdict = "선택" if r is b else ("가능 (더 무거움)" if r["ok"] else "착륙 출력 부족")
        L.append("| 24S%dP | %.1f | %.0f | %.1f | %.1f | %.2f | %.2f / %.2f | %.2f | %.0f | %.0f / %.0f | %s |"
                 % (r["n_par"], r["pk"]["m"], r["pk"]["Wh"], r["mtow"], r["P_hov"] / 1000, r["P_cr"] / 1000,
                    r["tw"]["end_bol"], r["tw"]["end_eol"], r["tw"]["full_bol"], r["i_cell_hov"],
                    r["t_cr"] / 60, r["range_km"], verdict))
    L.append("")
    L.append("병렬 수를 늘리면 출력과 항속이 함께 늘지만, 팩 질량이 MTOW를 끌어올려 호버 전력도 커진다. 24S%dP의 MTOW는 원래 가정 35 kg보다 %.0f %% 무겁다.\n"
             % (b["n_par"], (b["mtow"] / 35 - 1) * 100))
    L.append("## 선택 팩 상세 (24S%dP)\n" % b["n_par"])
    L.append("| 항목 | 값 |")
    L.append("|---|---|")
    L.append("| 공칭 전압 / 용량 | %.1f V / %.1f Ah |" % (b["pk"]["V"], b["pk"]["Ah"]))
    L.append("| 팩 내부저항 (신품) | %.0f mΩ |" % (b["R"] * 1e3))
    L.append("| 전류 호버 / 순항 / 착륙 피크 | %.0f / %.0f / %.0f A |" % (b["I_hov"], b["I_cr"], b["I_pk"]))
    L.append("| C-rate 호버 / 피크 | %.1fC / %.1fC |" % (b["C_hov"], b["C_pk"]))
    L.append("| 셀당 전류 호버 / 착륙 피크 | %.1f / %.1f A |" % (b["i_cell_hov"], b["i_cell_pk"]))
    L.append("| 착륙 피크 시 팩 전압 | %.0f V |" % b["V_pk"])
    L.append("| 가용 에너지 / 호버 소비 | %.0f / %.0f Wh |" % (b["E_use"], b["E_hov"]))
    L.append("| 셀 온도 상승 호버 / 임무 전체 (단열) | %.0f / %.0f K |" % (b["dT_hov"], b["dT_mis"]))
    L.append("| 팩 비에너지 | %.0f Wh/kg |" % b["Wh_kg"])
    L.append("")
    L.append("임무 전체 단열 온도상승 %.0f K에 외기 25 °C를 더하면 %.0f °C로 데이터시트 방전 상한 60 °C 안이다. 외기 35 °C 이상에서는 상한을 넘으므로 이륙 전 팩 온도 제한(30 °C 이하)을 운용 조건으로 둔다.\n"
             % (b["dT_mis"], 25 + b["dT_mis"]))
    L.append("## 계통 구성\n")
    L.append("1. 배터리: 좌·우 팩(각 24S%dP)마다 BMS·주 접촉기·퓨즈를 두고 공통 고전압 버스에서 병렬로 묶는다. 한 팩만으로는 호버 전류가 셀 정격을 넘으므로, 팩 하나를 잃으면 수직 착륙이 아니라 날개 비행 상태의 활공 착륙만 가능하다." % (b["n_par"] // 2))
    L.append("2. 모터: 직결 외전형 1개. 팬 허브 안에서 스테이터 7깃이 지지한다.")
    L.append("3. ESC: 100 V급 소자, 연속 %.0f A·피크 %.0f A 이상(필요값의 1.25배). 허브 페어링 안에서 팬 후류로 냉각한다." % (b["I_hov"] * 1.25, b["I_pk"] * 1.25))
    L.append("4. 저전압: 고전압 → 12 V DC-DC(100 W) + 비행제어기 전용 백업 셀. 슬레이트·노즐·조종면 서보는 별도 7.4 V 버스.")
    L.append("5. 냉각: 배터리는 호버 120 s 상승분이 작아 자연 대류로 둔다. 모터·ESC는 팬 유로 안 강제 대류.\n")
    L.append("## 모터·ESC 요구값\n")
    L.append("| 항목 | 값 | 비고 |")
    L.append("|---|---|---|")
    L.append("| 팁속도 / 회전수 피크 | %.0f m/s / %.0f rpm | 호버 %.0f rpm |" % (me["U_pk"], me["rpm_pk"], me["rpm_hov"]))
    L.append("| 토크 호버 / 피크 | %.0f / %.0f N·m | |" % (me["Q_hov"], me["Q_pk"]))
    L.append("| KV | %.0f rpm/V | 착륙 피크 시 팩 전압 %.0f V, 듀티 95 %% |" % (me["KV"], b["V_pk"]))
    L.append("| 상전류 피크 | %.0f A | Kt %.2f N·m/A |" % (me["I_ph_pk"], me["Kt"]))
    L.append("| 모터 질량 | %.1f kg | 토크 밀도 12 N·m/kg |" % me["m_mot"])
    L.append("| 모터 손실 / 120 s 온도상승 | %.0f W / %.0f K | 효율 0.92 가정, 단열 |" % (me["Q_loss_hov"], me["dT_mot"]))
    L.append("| ESC 손실 / 필요 방열 면적 | %.0f W / %.2f m2 | h = 60 W/m2K, ΔT 40 K |" % (me["Q_esc_hov"], me["A_fin"]))
    L.append("")
    L.append("토크 밀도는 T-motor U15XXL KV29 사양(5.13 kg, 100 % 스로틀 61.7 N·m, 16.4 kW)에서 잡았다. "
             "출처: [T-motor 사양 페이지](https://uav-en.tmotor.com/2019/Manned_Aircraft_0618/272.html).\n")
    L.append("호버를 120 s보다 길게 쓰면 모터 온도가 먼저 한계에 닿는다. 단열 기준 120 s에 %.0f K 오른다.\n" % me["dT_mot"])
    L.append("## 배선\n")
    L.append("| 단면적 [mm2] | 왕복 저항 [mΩ] | 호버 손실 (팩 2개 합) [W] | 피크 전류밀도 [A/mm2] |")
    L.append("|---:|---:|---:|---:|")
    for A, Rw, loss, J in me["wire"]:
        L.append("| %d | %.2f | %.0f | %.1f |" % (A, Rw, loss, J))
    L.append("")
    L.append("25 mm2를 기본으로 한다.\n")
    L.append("## 질량을 줄이는 방향\n")
    L.append("- 화물을 줄이면 같은 팩에서 MTOW와 호버 전력이 함께 내려간다. 2단계 표의 화물별 MTOW를 참고한다.")
    L.append("- 팬 지름을 키우면 디스크 하중이 줄어 호버 전력이 지름에 거의 반비례해 준다. 0.6 → 0.7 m면 약 14 % 감소다. 덕트·프레임 질량 증가와 함께 다시 계산해야 한다.")
    L.append("- 착륙 직전 SOC 하한을 올리면(예비를 더 남기면) 착륙 출력이 늘지만 항속이 준다.\n")
    L.append("## 확인하지 못한 것\n")
    L.append("- 셀 개방전압-SOC 곡선, 저온 저항, 비열은 일반값을 썼다. 셀 방전 곡선과 펄스 저항 실측으로 바꿔야 한다.")
    L.append("- 모터 효율 0.92는 이 회전수·토크 영역의 실측이 없다.")
    L.append("- 팩 질량 중 셀 비율 0.80은 드론용 고출력 팩의 통상 범위(0.75~0.85) 중간값이다.")
    with open(os.path.join(HERE, "powertrain.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")
    for r in rows:
        print("24S%dP pack %.1f kg %4.0f Wh MTOW %.1f hov %.1f kW cr %.2f kW TW end %.2f/%.2f full %.2f "
              "cruise %.0f min %.0f km ok=%s Pmax %.1f" % (r["n_par"], r["pk"]["m"], r["pk"]["Wh"], r["mtow"], r["P_hov"] / 1000,
                                                r["P_cr"] / 1000, r["tw"]["end_bol"], r["tw"]["end_eol"], r["tw"]["full_bol"],
                                                r["t_cr"] / 60, r["range_km"], r["ok"], r["P_max_sim"] / 1000))
    print("best", best["n_par"], {k: round(v, 2) for k, v in me.items() if isinstance(v, float)})
    return best


if __name__ == "__main__":
    main()
