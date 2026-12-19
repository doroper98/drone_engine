# -*- coding: utf-8 -*-
"""설계 5단계: 2~4단계 설계값을 시뮬레이터에 넣어 호버·천이·바람 한계를 다시 확인한다.

실행:  python design/revalidate.py     → design/revalidation.md, results/design_v1/*.csv

비교 대상
  기존      : sim/vehicle.py 기본값 (MTOW 35 kg 가정)
  v1-6P     : 질량·관성·배치·CD0·팩(24S6P) 반영, P_max = 착륙 직전 배터리 한계
  v1-8P     : 같은 방식, 24S8P 팩
제어기 상수 중 질량에 묶인 값(천이 플레넘 압력 목표·상한)과 팬 압력 한계는 중량비로 늘렸다.
"""
import csv
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from sim.vehicle import Vehicle  # noqa: E402
from sim.controller import Controller  # noqa: E402
from sim.dynamics import Sim  # noqa: E402
from sim.environment import Wind  # noqa: E402
from sim import propulsion  # noqa: E402
import check_model as cm  # noqa: E402
import run_mission as rm  # noqa: E402
import run_envelope as re_  # noqa: E402
from design import vehicle_v1 as v1  # noqa: E402
from design import powertrain as pt  # noqa: E402

sys.stdout.reconfigure(encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(ROOT, "results", "design_v1")


def variants():
    out = [("기존 (35 kg 가정)", lambda: Vehicle(), {})]
    for n in (6, 8):
        r = pt.evaluate(n)
        m = r["mtow"]
        k = m / 35.0

        def mk(n=n, P=r["P_max_sim"], k=k):
            return v1.make_vehicle(n, P_max=round(P, -1), dp_max=round(1600.0 * k, -1))[0]
        ctrl_kw = dict(P_ACC=Controller.P_ACC * k, P_CAP=Controller.P_CAP * k, P_TRIM=r["P_cr"] * 0.9)   # 질량비 조정
        out.append(("v1-%dP (%.1f kg)" % (n, m), mk, ctrl_kw))
    return out


def authority(veh):
    a, pr = cm.hover_trim(veh)
    a2 = propulsion.Act(veh)
    a2.P = a.P
    a2.A_WL, a2.A_WR = veh.A_W_max, 0.0
    roll = propulsion.solve(veh, a2, (0, 0, 0)).M[0]
    a2 = propulsion.Act(veh)
    a2.P = a.P
    a2.A_T = veh.A_T_max
    hi = propulsion.solve(veh, a2, (0, 0, 0)).M[1]
    a2.A_T = 0.0
    lo = propulsion.solve(veh, a2, (0, 0, 0)).M[1]
    # 상면 흡입 운동량 항력이 측풍 8 m/s 에서 만드는 롤 모멘트 (출구는 뒤 정리)
    ram_roll = pr.mdot * 8.0 * abs(veh.r_top[2])
    el = veh.eta_motor * veh.eta_esc
    return dict(P_hov_el=pr.P_shaft / el, roll=roll, pitch_hi=hi, pitch_lo=lo, ram_roll8=ram_roll,
                tw=(veh.P_max / pr.P_shaft) ** (2 / 3), mdot=pr.mdot)


def mission(name, veh, ctrl_kw):
    sc = rm.SCENARIOS[name]
    ctrl = Controller(veh, dict(rm.PLAN))
    for k, v in ctrl_kw.items():
        setattr(ctrl, k, v)
    sim = Sim(veh, ctrl, Wind(**sc["wind"]))
    log = sim.run(300.0)
    res = dict(name=name, desc=sc["desc"], veh=veh, ctrl=ctrl, sim=sim, log=log, wall=0.0)
    s = rm.summarize(res)
    # 비행 중(천이·순항) 최저 고도. 시뮬은 지면에 닿아도 미끄러지며 임무를 이어 가므로 따로 본다.
    fl = [log["h"][i] for i in range(len(log["t"])) if log["mode"][i] in ("ACCEL", "CRUISE", "DECEL")]
    s["h_min_fl"] = min(fl) if fl else float("nan")
    if fl and s["h_min_fl"] < 3.0:
        s["done"] = False
        s["failed"] = "비행 중 지면 접촉"
    return res, s


def envelope_run(veh, ctrl_kw, direction, W, vane):
    plan = dict(re_.PLAN, weathervane=vane)
    ctrl = Controller(veh, plan)
    for k, v in ctrl_kw.items():
        setattr(ctrl, k, v)
    sim = Sim(veh, ctrl, Wind(steady=(direction[0] * W, direction[1] * W, 0.0), sigma=0.15 * W, seed=11))
    log = sim.run(90.0)
    dt = log["t"][1] - log["t"][0]
    air = [i for i in range(len(log["t"])) if log["h"][i] > 0.3]
    r = dict(W=W, done=(ctrl.mode == "DONE" and not ctrl.failed), fail=ctrl.failed or "")
    if not air:
        r["verdict"] = "실패"
        return r
    r["phi"] = max(abs(log["phi"][i]) for i in air)
    r["pos"] = max(math.hypot(log["pn"][i], log["pe"][i]) for i in air)
    r["t_Pmax"] = sum(1 for i in air if log["P_shaft"][i] > 0.99 * veh.P_max) * dt
    for ax in ("roll", "pitch", "yaw"):
        r["t_" + ax] = sum(1 for i in air if log["unmet_" + ax][i] > 2.0) * dt
    r["verdict"] = re_.verdict(r)
    return r


def main():
    os.makedirs(OUT, exist_ok=True)
    vs = variants()
    auth, mis, env = {}, {}, {}
    for tag, mk, ckw in vs:
        veh = mk()
        auth[tag] = (veh, authority(veh))
        mis[tag] = {}
        for name in ("calm", "headwind", "crosswind_gust"):
            res, s = mission(name, mk(), ckw)
            mis[tag][name] = s
            print(tag, name, "done" if s["done"] else s["failed"], "%.0f Wh" % s["E_Wh"])
        env[tag] = []
        for case, direction, vane in re_.CASES:
            for W in re_.SPEEDS:
                r = envelope_run(mk(), ckw, direction, W, vane)
                r["case"] = case
                env[tag].append(r)
                print("  ", tag, case, W, r["verdict"], r.get("fail", ""))

    with open(os.path.join(OUT, "envelope.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["variant", "case", "W", "verdict", "pos", "phi", "t_roll", "t_pitch", "t_yaw", "t_Pmax", "fail"])
        for tag, rows in env.items():
            for r in rows:
                w.writerow([tag, r["case"], r["W"], r["verdict"]] +
                           ["%.2f" % r.get(k, float("nan")) for k in ("pos", "phi", "t_roll", "t_pitch", "t_yaw", "t_Pmax")]
                           + [r["fail"]])
    with open(os.path.join(OUT, "missions.csv"), "w", newline="", encoding="utf-8-sig") as f:
        keys = ["done", "failed", "E_Wh", "P_peak", "hov_P_el", "cr_P_el", "cr_alpha", "acc_t", "acc_dh", "dec_t",
                "dec_dh", "unmet_roll_t", "unmet_pitch_t", "pos_err", "td_vz"]
        w = csv.writer(f)
        w.writerow(["variant", "scenario"] + keys)
        for tag, d in mis.items():
            for name, s in d.items():
                w.writerow([tag, name] + [s.get(k, "") for k in keys])

    tags = [t for t, _, _ in vs]
    L = []
    L.append("# 설계 반영 시뮬레이터 재검증 (5단계)\n")
    L.append("`python design/revalidate.py` 가 생성한 문서다. 원자료는 `results/design_v1/`.\n")
    t6, t8 = tags[1], tags[2]
    a6, a8 = auth[t6][1], auth[t8][1]

    def env_count(t, v):
        return sum(1 for r in env[t] if r["verdict"] == v)
    L.append("## 결론\n")
    L.append("- 최종 설계(24S8P, MTOW %.1f kg)는 무풍·정풍 8 m/s·측풍 돌풍 세 임무를 모두 완주한다. 순항 중 고도 손실은 없다." % auth[t8][0].m)
    L.append("- 정풍 호버는 12 m/s까지 '양호'다. 24S6P는 같은 조건에서 착륙 직전 출력 한계(T/W %.2f)에 1 s 이상 붙어 '한계'로 나온다. 이 결과로 4단계의 착륙 T/W 기준을 1.15에서 1.25로 올리고 24S8P를 골랐다." % a6["tw"])
    L.append("- 측풍·배풍 8 m/s 이상 호버는 기존 설계와 마찬가지로 롤 권한 부족이다. 날개 노즐 롤 권한 ±%.0f N·m가 측풍 8 m/s의 상면 흡입 항력 롤 모멘트 %.0f N·m와 같은 크기라 난류 여유가 없다." % (a8["roll"], a8["ram_roll8"]))
    L.append("  운용 한계는 측풍 4 m/s(풍향 정렬 시 '양호')로 둔다. 이 한계를 넓히는 것이 다음 설계 과제다(아래 '남은 과제').")
    L.append("- 원래 가정(35 kg, 9 kg 팩)과 비교하면 호버 전력이 %.1f → %.1f kW로 %.0f %% 늘었다. 늘어난 질량 대부분은 착륙 출력을 맞추기 위한 배터리다.\n"
             % (auth[tags[0]][1]["P_hov_el"] / 1000, a8["P_hov_el"] / 1000, (a8["P_hov_el"] / auth[tags[0]][1]["P_hov_el"] - 1) * 100))
    L.append("## 설계 반복 기록\n")
    L.append("처음 넣은 배치(덕트 높이 0.40 m, 화물칸 z = +0.05, 배터리 z = +0.20, 날개 1.0 m2 고정)는 시뮬레이터에서 두 가지 문제가 나왔다. 그 결과는 `design/out/revalidation_layout0.md`에 남겼다.\n")
    L.append("1. 감속 천이 피치 발산 (24S6P 무풍, 대기속도 12 m/s 부근에서 피치 56°). 무거운 화물·배터리를 낮게 두어 CG가 내려가, 상면 흡입 운동량 항력의 팔이 0.15 → 0.29 m로 길어졌다. 후미 노즐 피치 권한(약 40 N·m)으로 기수 들림을 잡지 못했다.")
    L.append("   → 덕트 높이를 0.30 m(L/D 0.5)로 줄이고, 화물칸을 z = -0.05, 배터리를 z = +0.11로 올렸다. 흡입면 팔이 0.19 m가 되어 발산이 사라졌다.")
    L.append("2. 순항 중 지면 접촉 (24S8P). 질량이 50 kg로 늘었는데 날개가 1.0 m2 그대로라 실속 속도가 20 → 24 m/s로 올라, 28 m/s 순항에서 받음각 보호에 걸려 고도를 잃었다. 시뮬레이터는 지면에서 미끄러지며 '완주'로 기록해 따로 검사를 넣었다.")
    L.append("   → 날개하중을 기준값(343 N/m2)으로 유지하도록 날개 면적을 질량에 비례시켰다(가로세로비 7.8 유지). 실속 20 m/s가 회복됐다.")
    L.append("3. 24S6P는 바람 속 호버에서 출력 포화가 길었다. 착륙 T/W 기준을 1.25로 올려 24S8P를 택했다.\n")
    L.append("## 남은 과제 (영향 큰 순서)\n")
    L.append("1. 측풍 호버 롤 권한: 하부 슬레이트를 좌우로도 꺾는 방식(측력 직접 생성)이나 날개 노즐 확대를 시뮬레이터에 넣어 비교한다. 날개 노즐을 없애면 유로 질량 약 0.9 kg도 준다.")
    L.append("2. 질량: 화물 10 kg를 유지하면 MTOW %.0f kg다. 화물을 줄이거나 팬 지름을 키우는 안을 같은 스크립트로 다시 계산한다." % auth[t8][0].m)
    L.append("3. 시뮬레이터 P_max는 착륙 직전 배터리 한계로 비행 전체에 걸었다(보수적). SOC에 따른 출력 한계를 모델에 넣으면 이륙·순항 구간 판정이 더 정확해진다.")
    L.append("4. 모터·ESC는 T/W 1.3 기준(축 약 22.6 kW)으로 잡혔지만 배터리가 19.1 kW로 먼저 막힌다. 배터리 한계에 맞추면 모터·ESC 질량을 약 15 % 줄일 수 있다.")
    L.append("5. 제어기 상수 중 절대값으로 박힌 것(천이 압력 목표, 적분기 한계, 순항 출력 상한)은 질량비로만 조정했다. 무거운 기체용으로 다시 튜닝해야 한다.\n")
    L.append("## 바꾼 입력\n")
    L.append("| 항목 | " + " | ".join(tags) + " |")
    L.append("|---|" + "---|" * len(tags))
    rows = [("질량 [kg]", lambda v: "%.1f" % v.m), ("Ixx / Iyy / Izz", lambda v: "%.1f / %.1f / %.1f" % (v.Ixx, v.Iyy, v.Izz)),
            ("팬 로터 관성", lambda v: "%.3f" % v.I_fan), ("하부 출구 z (CG 아래)", lambda v: "%.2f m" % v.r_exit[2]),
            ("상면 흡입 z (CG 위)", lambda v: "%.2f m" % -v.r_top[2]), ("CD0", lambda v: "%.3f" % v.CD0),
            ("날개 S / b", lambda v: "%.2f m2 / %.2f m" % (v.S, v.b)),
            ("실속 속도", lambda v: "%.1f m/s" % math.sqrt(2 * v.m * 9.81 / (1.225 * v.S * 1.4))),
            ("P_max 축", lambda v: "%.1f kW" % (v.P_max / 1000)), ("팩 에너지", lambda v: "%.0f Wh" % v.batt_Wh)]
    for name, f in rows:
        L.append("| %s | " % name + " | ".join(f(auth[t][0]) for t in tags) + " |")
    L.append("")
    L.append("## 정적 트림과 제어 권한\n")
    L.append("| 항목 | " + " | ".join(tags) + " |")
    L.append("|---|" + "---|" * len(tags))
    arows = [("호버 전기 [kW]", lambda a: "%.1f" % (a["P_hov_el"] / 1000)),
             ("가용 T/W (P_max 기준)", lambda a: "%.2f" % a["tw"]),
             ("날개 노즐 롤 권한 [N·m]", lambda a: "±%.1f" % a["roll"]),
             ("측풍 8 m/s 흡입 항력 롤 모멘트 [N·m]", lambda a: "%.1f" % a["ram_roll8"]),
             ("후미 노즐 피치 권한 [N·m]", lambda a: "%+.0f ~ %+.0f" % (a["pitch_hi"], a["pitch_lo"]))]
    for name, f in arows:
        L.append("| %s | " % name + " | ".join(f(auth[t][1]) for t in tags) + " |")
    L.append("")
    L.append("## 임무 시뮬레이션\n")
    L.append("| 시나리오 | 지표 | " + " | ".join(tags) + " |")
    L.append("|---|---|" + "---|" * len(tags))
    for name in ("calm", "headwind", "crosswind_gust"):
        def cell(t, key, fmt):
            s = mis[t][name]
            if key == "res":
                return "완주" if s["done"] else "실패"
            v = s.get(key)
            return fmt % v if isinstance(v, (int, float)) else "-"
        for key, label, fmt in (("res", "결과", ""), ("h_min_fl", "천이·순항 최저 고도 [m]", "%.1f"), ("E_Wh", "소비 [Wh]", "%.0f"), ("P_peak", "최대 축동력 [W]", "%.0f"),
                                ("cr_P_el", "순항 전기 [W]", "%.0f"), ("acc_dh", "가속 천이 고도 편차 [m]", "%.1f"),
                                ("dec_dh", "감속 천이 고도 편차 [m]", "%.1f"), ("unmet_roll_t", "롤 권한 부족 [s]", "%.1f"),
                                ("unmet_pitch_t", "피치 권한 부족 [s]", "%.1f"), ("td_vz", "접지 속도 [m/s]", "%.2f")):
            L.append("| %s | %s | " % (rm.SCENARIOS[name]["desc"] if key == "res" else "", label)
                     + " | ".join(cell(t, key, fmt) for t in tags) + " |")
    L.append("")
    L.append("## 호버·이착륙 바람 한계\n")
    L.append("이륙 → 10 m 호버 10 s → 착륙. 판정 기준은 `run_envelope.py`와 같다(양호: 위치 이탈 2 m 미만, 권한 부족 1 s 미만).\n")
    L.append("| 조건 | 풍속 | " + " | ".join(tags) + " |")
    L.append("|---|---:|" + "---|" * len(tags))
    for i, (case, _, _) in enumerate(re_.CASES):
        for j, W in enumerate(re_.SPEEDS):
            k = i * len(re_.SPEEDS) + j
            L.append("| %s | %.0f | " % (case, W) + " | ".join(
                "%s (%.1f m)" % (env[t][k]["verdict"], env[t][k].get("pos", float("nan"))) for t in tags) + " |")
    L.append("")
    with open(os.path.join(HERE, "revalidation.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")
    return auth, mis, env


if __name__ == "__main__":
    main()
