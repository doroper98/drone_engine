# -*- coding: utf-8 -*-
"""임무 시뮬레이션 실행기.

실행:  python run_mission.py            (전체 시나리오)
       python run_mission.py calm       (이름으로 하나만)
결과:  results/<시나리오>.csv, results/<시나리오>.png, 터미널 요약표
"""
import csv
import math
import os
import sys
import time

from sim.vehicle import Vehicle, G
from sim.controller import Controller
from sim.dynamics import Sim
from sim.environment import Wind

sys.stdout.reconfigure(encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results")

# 임무: 이륙 -> 호버 -> 가속 천이 -> 순항(직진, 90도 선회, 직진) -> 감속 천이 -> 호버 -> 착륙
PLAN = dict(
    heading=0.0, t_start=1.0, h_hover=20.0, climb=1.5, t_hover=5.0, t_hover_end=5.0,
    V_cruise=28.0,
    legs=[dict(T=15.0, heading=0.0, h=20.0),
          dict(T=20.0, heading=90.0, h=40.0),
          dict(T=10.0, heading=90.0, h=40.0)],
)

SCENARIOS = {
    "calm": dict(desc="무풍", wind=dict()),
    "headwind": dict(desc="정풍 8 m/s + 난류 1.5 m/s",
                     wind=dict(steady=(-8.0, 0.0, 0.0), sigma=1.5, seed=3)),
    "crosswind_gust": dict(
        desc="측풍 4 m/s + 난류 1.0 m/s + 천이 중 돌풍 6 m/s",
        wind=dict(steady=(0.0, 4.0, 0.0), sigma=1.0, seed=7,
                  gusts=[dict(vec=(-4.0, 4.0, 2.0), dur=3.0, mode="ACCEL", delay=4.0),
                         dict(vec=(0.0, -6.0, 0.0), dur=3.0, mode="DECEL", delay=5.0)])),
}


def run(name, plan=None, veh=None, t_max=260.0):
    sc = SCENARIOS[name]
    veh = veh or Vehicle()
    ctrl = Controller(veh, dict(plan or PLAN))
    sim = Sim(veh, ctrl, Wind(**sc["wind"]))
    t0 = time.time()
    log = sim.run(t_max)
    return dict(name=name, desc=sc["desc"], veh=veh, ctrl=ctrl, sim=sim, log=log,
                wall=time.time() - t0)


def _phase(log, ctrl, mode, nth=0):
    """n번째로 나타난 mode 구간의 인덱스 범위."""
    spans, start = [], None
    for i, m in enumerate(log["mode"]):
        if m == mode and start is None:
            start = i
        elif m != mode and start is not None:
            spans.append((start, i))
            start = None
    if start is not None:
        spans.append((start, len(log["mode"])))
    return spans[nth] if nth < len(spans) else None


def summarize(res):
    log, ctrl, veh = res["log"], res["ctrl"], res["veh"]
    s = dict(name=res["name"], done=(ctrl.mode == "DONE"), failed=ctrl.failed,
             t_total=log["t"][-1], E_Wh=log["E_Wh"][-1], P_peak=max(log["P_shaft"]))

    def stats(span, key):
        vals = log[key][span[0]:span[1]]
        return min(vals), max(vals), sum(vals) / len(vals)

    for mode, tag in (("ACCEL", "acc"), ("DECEL", "dec")):
        sp = _phase(log, ctrl, mode)
        if sp is None:
            continue
        i0, i1 = sp[0], sp[1] - 1
        s[tag + "_t"] = log["t"][i1] - log["t"][i0]
        s[tag + "_dist"] = math.hypot(log["pn"][i1] - log["pn"][i0], log["pe"][i1] - log["pe"][i0])
        hmin, hmax, _ = stats(sp, "h")
        href = log["h_cmd"][i0]
        s[tag + "_dh"] = max(hmax - href, href - hmin)
        s[tag + "_P"] = stats(sp, "P_shaft")[1]
        s[tag + "_E"] = log["E_Wh"][i1] - log["E_Wh"][i0]
        err = [abs(a - b) for a, b in zip(log["theta"][sp[0]:sp[1]], log["th_d"][sp[0]:sp[1]])]
        s[tag + "_th_err"] = max(err)
        s[tag + "_AT"] = stats(sp, "A_T")[1]
        s[tag + "_de"] = max(abs(x) for x in log["de"][sp[0]:sp[1]])
    sp = _phase(log, ctrl, "HOVER")
    if sp:
        s["hov_P_el"] = stats(sp, "P_el")[2]
        s["hov_AT"] = stats(sp, "A_T")[1]
        s["hov_roll_jet"] = max(max(log["A_WL"][sp[0]:sp[1]]), max(log["A_WR"][sp[0]:sp[1]]))
    sp = _phase(log, ctrl, "CRUISE")
    if sp:
        # 정상 수평 직선 비행 샘플만 골라 평균 (선회, 상승, 감속 구간 제외)
        V_c = res["ctrl"].plan["V_cruise"]
        idx = [i for i in range(sp[0], sp[1])
               if abs(log["Va"][i] - V_c) < 0.7 and abs(log["vz"][i]) < 0.3 and abs(log["phi"][i]) < 3.0]
        if idx:
            for key, tag in (("P_el", "cr_P_el"), ("Va", "cr_Va"), ("alpha", "cr_alpha"), ("mdot", "cr_mdot")):
                s[tag] = sum(log[key][i] for i in idx) / len(idx)
        s["cr_phi_max"] = max(abs(x) for x in log["phi"][sp[0]:sp[1]])
        # 순항 전환 직후 8초간의 고도 흔들림
        t0 = log["t"][sp[0]]
        s["cr_dh"] = max(abs(log["h"][i] - log["h_cmd"][i]) for i in range(sp[0], sp[1])
                         if log["t"][i] - t0 < 8.0)
    # 제어 권한 부족: 조종면 + 분사로 채우지 못한 모멘트 요구 (지상 제외)
    air = [i for i in range(len(log["t"])) if log["h"][i] > 0.3]
    if air:
        dt_log = log["t"][1] - log["t"][0]
        for ax in ("roll", "pitch", "yaw"):
            vals = [log["unmet_" + ax][i] for i in air]
            s["unmet_" + ax] = max(vals)
            s["unmet_" + ax + "_t"] = sum(1 for x in vals if x > 2.0) * dt_log
        first = [i for i in air if log["mode"][i] == "TAKEOFF"
                 or (log["mode"][i] == "HOVER" and log["t"][i] < log["t"][air[0]] + 40)]
        s["pos_err"] = max(math.hypot(log["pn"][i] - log["pn"][first[0]],
                                      log["pe"][i] - log["pe"][first[0]]) for i in first)
    sp = _phase(log, ctrl, "LAND")
    if sp:
        # 접지 직전 강하율
        idx = next((i for i in range(sp[0], sp[1]) if log["h"][i] <= 0.0), sp[1] - 1)
        s["td_vz"] = log["vz"][max(idx - 1, sp[0])]
    s["phi_max"] = max(abs(x) for x in log["phi"])
    s["th_max"] = max(log["theta"])
    s["th_min"] = min(log["theta"])
    s["alpha_max_fast"] = max((a for a, u in zip(log["alpha"], log["u_air"]) if u > 15.0),
                              default=float("nan"))
    return s


def print_summary(res, s):
    print("\n" + "=" * 78)
    print(f"시나리오 [{res['name']}]  {res['desc']}")
    print("=" * 78)
    status = "임무 완료" if s["done"] else ("실패: " + (s["failed"] or "시간 초과, 모드=" + res["ctrl"].mode))
    print(f"  결과            {status}   (비행 {s['t_total']:.0f} s, 계산 {res['wall']:.1f} s)")
    print("  모드 전환       " + "  ".join(f"{m}@{t:.0f}s" for t, m in res["ctrl"].events))
    if "acc_t" in s:
        print(f"  가속 천이       {s['acc_t']:.1f} s, {s['acc_dist']:.0f} m, 고도 편차 {s['acc_dh']:.1f} m, "
              f"최대 축동력 {s['acc_P'] / 1000:.1f} kW, {s['acc_E']:.0f} Wh")
        print(f"                  피치 오차 최대 {s['acc_th_err']:.1f}°, 후미 노즐 최대 개도 {s['acc_AT'] * 100:.0f} %, "
              f"엘리베이터 최대 {s['acc_de']:.0f}°")
    if "dec_t" in s:
        print(f"  감속 천이       {s['dec_t']:.1f} s, {s['dec_dist']:.0f} m, 고도 편차 {s['dec_dh']:.1f} m, "
              f"최대 축동력 {s['dec_P'] / 1000:.1f} kW, {s['dec_E']:.0f} Wh")
        print(f"                  피치 오차 최대 {s['dec_th_err']:.1f}°, 후미 노즐 최대 개도 {s['dec_AT'] * 100:.0f} %, "
              f"엘리베이터 최대 {s['dec_de']:.0f}°")
    if "hov_P_el" in s:
        print(f"  호버            전기 {s['hov_P_el'] / 1000:.1f} kW, 후미 노즐 최대 {s['hov_AT'] * 100:.0f} %, "
              f"날개 노즐 최대 {s['hov_roll_jet'] * 100:.0f} %")
    if "cr_P_el" in s:
        print(f"  순항 (정상구간) {s['cr_Va']:.1f} m/s, 받음각 {s['cr_alpha']:.1f}°, 유량 {s['cr_mdot']:.2f} kg/s, "
              f"전기 {s['cr_P_el'] / 1000:.2f} kW, 선회 최대 뱅크 {s['cr_phi_max']:.0f}°, "
              f"전환 직후 고도 흔들림 {s['cr_dh']:.1f} m")
    if "unmet_pitch" in s:
        print("  제어 권한 부족  " + ", ".join(
            f"{k} 최대 {s['unmet_' + ax]:.0f} N·m ({s['unmet_' + ax + '_t']:.1f} s)"
            for k, ax in (("롤", "roll"), ("피치", "pitch"), ("요", "yaw")))
            + "  ← 채우지 못한 모멘트 요구와 2 N·m 초과 지속시간")
        print(f"  이륙·첫 호버 위치 이탈 최대 {s['pos_err']:.1f} m")
    if "td_vz" in s:
        print(f"  접지 강하율     {-s['td_vz']:.2f} m/s")
    print(f"  전체            최대 축동력 {s['P_peak'] / 1000:.1f} kW, 소비 {s['E_Wh']:.0f} Wh, "
          f"최대 뱅크 {s['phi_max']:.0f}°, 피치 {s['th_min']:.0f}°~{s['th_max']:.0f}°, "
          f"고속 구간 최대 받음각 {s['alpha_max_fast']:.1f}°")


def save_csv(res):
    os.makedirs(OUT, exist_ok=True)
    log = res["log"]
    keys = list(log.keys())
    path = os.path.join(OUT, res["name"] + ".csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(keys)
        for i in range(len(log["t"])):
            w.writerow([log[k][i] if isinstance(log[k][i], str) else f"{log[k][i]:.5g}" for k in keys])
    return path


def plot(res):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.family"] = "Malgun Gothic"
    plt.rcParams["axes.unicode_minus"] = False

    log, ctrl, veh = res["log"], res["ctrl"], res["veh"]
    t = log["t"]
    fig, axs = plt.subplots(4, 2, figsize=(15, 15), sharex=True)
    fig.suptitle(f"단일 리프트팬 VTOL 임무 시뮬레이션 — {res['desc']}", fontsize=15)
    shade = {"ACCEL": "#f4c7a1", "DECEL": "#a9d3ee", "CRUISE": "#e6efe0"}
    ev = ctrl.events + [(t[-1], "END")]
    for ax in axs.flat:
        for (t0, m), (t1, _) in zip(ev[:-1], ev[1:]):
            if m in shade:
                ax.axvspan(t0, t1, color=shade[m], alpha=0.45, lw=0)
        ax.grid(alpha=0.3)

    ax = axs[0, 0]
    ax.plot(t, log["h"], label="고도")
    ax.plot(t, log["h_cmd"], "k--", lw=0.8, label="고도 명령")
    ax.set_ylabel("m"); ax.set_title("고도"); ax.legend(loc="upper left")

    ax = axs[0, 1]
    ax.plot(t, log["Va"], label="대기속도")
    ax.plot(t, [math.hypot(a, b) for a, b in zip(log["vn"], log["ve"])], label="대지속도")
    ax.set_ylabel("m/s"); ax.set_title("속도"); ax.legend(loc="upper left")

    ax = axs[1, 0]
    ax.plot(t, log["theta"], label="피치")
    ax.plot(t, log["th_d"], "k--", lw=0.8, label="피치 명령")
    ax.plot(t, log["phi"], label="롤")
    ax.plot(t, [a if u > 5 else float("nan") for a, u in zip(log["alpha"], log["u_air"])],
            label="받음각 (5 m/s 이상)")
    ax.set_ylabel("deg"); ax.set_title("자세"); ax.legend(loc="upper left")

    ax = axs[1, 1]
    ax.plot(t, [p / 1000 for p in log["P_shaft"]], label="축동력")
    ax.axhline(veh.P_max / 1000, color="r", ls=":", lw=0.8, label="모터 한계")
    ax.set_ylabel("kW"); ax.set_title("팬 축동력"); ax.legend(loc="upper right")

    ax = axs[2, 0]
    ax.stackplot(t, log["lift_wing"], log["lift_fan"], log["lift_jets"],
                 labels=["날개", "하부 슬레이트 제트", "후미·날개 노즐"],
                 colors=["#7fb069", "#e07a5f", "#8d99ae"], alpha=0.85)
    ax.axhline(1.0, color="k", lw=0.6)
    ax.set_ylim(-0.1, 1.6)
    ax.set_ylabel("무게 대비"); ax.set_title("양력 분담"); ax.legend(loc="upper left")

    ax = axs[2, 1]
    ax.plot(t, log["mdot"], label="유량 [kg/s]")
    ax.plot(t, [p / 100 for p in log["p0"]], label="플레넘 압력 [hPa]")
    ax.plot(t, [d / 10 for d in log["ram_drag"]], label="흡입 운동량 항력 [x10 N]")
    ax.set_title("팬 유동"); ax.legend(loc="upper left")

    ax = axs[3, 0]
    ax.plot(t, [100 * a for a in log["A_L"]], label="하부 슬레이트 개도 [%]")
    ax.plot(t, log["th_L"], label="슬레이트 편향 [deg]")
    ax.plot(t, log["gam_T"], label="후미 노즐 방향 [deg, 90=하방]")
    ax.plot(t, log["gam_W"], label="날개 노즐 방향 [deg]")
    ax.plot(t, [100 * a for a in log["s_front"]], ":", label="전방 흡입구 [%]")
    ax.set_xlabel("시간 [s]"); ax.set_title("유로 형상"); ax.legend(loc="upper left", fontsize=8)

    ax = axs[3, 1]
    ax.plot(t, [100 * a for a in log["A_T"]], label="후미 노즐 개도 [%] (피치)")
    ax.plot(t, [100 * (a - b) for a, b in zip(log["A_WL"], log["A_WR"])], label="날개 노즐 좌우차 [%] (롤)")
    ax.plot(t, log["de"], label="엘리베이터 [deg]")
    ax.plot(t, log["da"], label="에일러론 [deg]")
    ax.plot(t, log["dr"], label="러더 [deg]")
    ax.set_xlabel("시간 [s]"); ax.set_title("제어 입력"); ax.legend(loc="upper left", fontsize=8)

    fig.tight_layout(rect=(0, 0, 1, 0.97))
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, res["name"] + ".png")
    fig.savefig(path, dpi=80)
    plt.close(fig)
    return path


def main():
    names = sys.argv[1:] or list(SCENARIOS)
    for name in names:
        res = run(name)
        s = summarize(res)
        print_summary(res, s)
        save_csv(res)
        plot(res)
    print(f"\n그래프와 CSV: {OUT}")


if __name__ == "__main__":
    main()
