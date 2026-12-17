# -*- coding: utf-8 -*-
"""호버·이착륙 바람 한계 스윕.

이륙 -> 10 m 호버 10 초 -> 착륙을 바람 방향과 세기를 바꿔 가며 반복한다.
기수 고정(정풍 / 측풍 / 배풍)과 풍향 정렬(기수를 바람 쪽으로 돌림)을 비교한다.

    python run_envelope.py
"""
import csv
import math
import os
import sys

from sim.vehicle import Vehicle
from sim.controller import Controller
from sim.dynamics import Sim
from sim.environment import Wind

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "results")
PLAN = dict(heading=0.0, t_start=1.0, h_hover=10.0, climb=1.5, t_hover=10.0, t_hover_end=5.0,
            V_cruise=28.0, legs=[])

# 이름, 공기 이동 방향 단위벡터 (북, 동), 풍향 정렬 여부
CASES = [
    ("정풍 · 기수 고정", (-1.0, 0.0), False),
    ("측풍 · 기수 고정", (0.0, 1.0), False),
    ("배풍 · 기수 고정", (1.0, 0.0), False),
    ("측풍 · 풍향 정렬", (0.0, 1.0), True),
]
SPEEDS = [4.0, 8.0, 12.0]


# 설계 변형: (기체 파라미터 변경, 제어기 상수 변경)
VARIANTS = {
    "기준": ({}, {}),
    "날개 노즐 1.5배": (dict(A_W_max=0.024, A_duct_W=0.030), dict(A_W_NOM=0.012)),
    "흡입면 낮춤 (CG 위 6 cm)": (dict(r_top=(0.08, 0.0, -0.06)), {}),
    "둘 다": (dict(A_W_max=0.024, A_duct_W=0.030, r_top=(0.08, 0.0, -0.06)), dict(A_W_NOM=0.012)),
}


def run(direction, W, vane, variant="기준"):
    veh_kw, ctrl_kw = VARIANTS[variant]
    veh = Vehicle(**veh_kw)
    plan = dict(PLAN, weathervane=vane)
    ctrl = Controller(veh, plan)
    for k, val in ctrl_kw.items():
        setattr(ctrl, k, val)
    wind = Wind(steady=(direction[0] * W, direction[1] * W, 0.0), sigma=0.15 * W, seed=11)
    sim = Sim(veh, ctrl, wind)
    log = sim.run(90.0)
    dt = log["t"][1] - log["t"][0]
    air = [i for i in range(len(log["t"])) if log["h"][i] > 0.3]
    hov = [i for i in air if log["mode"][i] == "HOVER"]
    r = dict(W=W, done=(ctrl.mode == "DONE" and not ctrl.failed), fail=ctrl.failed or "")
    if not air:
        return r
    r["phi"] = max(abs(log["phi"][i]) for i in air)
    r["theta"] = max(abs(log["theta"][i]) for i in air)
    r["P_max"] = max(log["P_shaft"][i] for i in air) / 1000.0
    r["t_Pmax"] = sum(1 for i in air if log["P_shaft"][i] > 0.99 * veh.P_max) * dt
    r["P_hov"] = (sum(log["P_el"][i] for i in hov) / len(hov) / 1000.0) if hov else float("nan")
    r["pos"] = max(math.hypot(log["pn"][i], log["pe"][i]) for i in air)
    for ax in ("roll", "pitch", "yaw"):
        r["t_" + ax] = sum(1 for i in air if log["unmet_" + ax][i] > 2.0) * dt
    land = [i for i in air if log["mode"][i] == "LAND"]
    r["sink"] = -log["vz"][land[-1]] if land else float("nan")
    return r


def verdict(r):
    if not r["done"]:
        return "실패"
    short = max(r["t_roll"], r["t_pitch"], r["t_yaw"])
    if r["pos"] < 2.0 and short < 1.0 and r["t_Pmax"] < 1.0:
        return "양호"
    if r["pos"] < 6.0 and short < 5.0:
        return "한계"
    return "권한 부족"


HEAD = "  풍속   판정       위치이탈  최대롤  최대피치  호버전력  최대축동력  권한부족 시간 (롤/피치/요)  접지강하"


def show(r):
    if "pos" not in r:
        print("  %4.0f   %s  %s" % (r["W"], r["verdict"], r["fail"]))
        return
    print("  %4.0f   %-8s %6.1f m  %5.1f°  %6.1f°  %6.1f kW  %7.1f kW   %4.1f / %4.1f / %4.1f s        %4.2f m/s  %s"
          % (r["W"], r["verdict"], r["pos"], r["phi"], r["theta"], r["P_hov"], r["P_max"],
             r["t_roll"], r["t_pitch"], r["t_yaw"], r["sink"], r["fail"]))
    sys.stdout.flush()


def main():
    os.makedirs(OUT, exist_ok=True)
    rows = []
    only_variants = "variants" in sys.argv[1:]
    if not only_variants:
        for name, direction, vane in CASES:
            print("\n[%s]" % name)
            print(HEAD)
            for W in SPEEDS:
                r = run(direction, W, vane)
                r["case"], r["variant"], r["verdict"] = name, "기준", verdict(r)
                rows.append(r)
                show(r)
    # 설계 변형 비교: 가장 어려운 측풍 조건만
    for variant in VARIANTS:
        if variant == "기준" and not only_variants:
            continue
        for name, direction, vane, speeds in (("측풍 · 기수 고정", (0.0, 1.0), False, [8.0]),
                                              ("측풍 · 풍향 정렬", (0.0, 1.0), True, [8.0, 12.0])):
            print("\n[%s | 설계 변형: %s]" % (name, variant))
            print(HEAD)
            for W in speeds:
                r = run(direction, W, vane, variant)
                r["case"], r["variant"], r["verdict"] = name, variant, verdict(r)
                rows.append(r)
                show(r)
    keys = ["case", "variant", "W", "verdict", "done", "pos", "phi", "theta", "P_hov", "P_max",
            "t_Pmax", "t_roll", "t_pitch", "t_yaw", "sink", "fail"]
    with open(os.path.join(OUT, "envelope.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print("\nCSV: %s" % os.path.join(OUT, "envelope.csv"))


if __name__ == "__main__":
    main()
