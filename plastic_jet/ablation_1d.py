# -*- coding: utf-8 -*-
"""
삭마 라이너 1D 과도 열전도 + 열분해 전선 솔버 — plastic_jet_v0 의 가정 1 검증

실행:  python ablation_1d.py            (전체: 검증 -> 4개 부위 -> v0 두께 점검 -> 민감도)
       python ablation_1d.py quick      (민감도 생략)
결과:  터미널 표 + results_ablation/*.csv (+ matplotlib 이 있으면 .png)

검증 대상 (plastic_jet_v0.py)
  탄화 깊이 = q * t / (rho * H_eff),  H_eff = cp*(T_char-300) + dH_pyro = 1.8 MJ/kg  [가정 1]
  q = h*(Tg - T_char) + q_rad (T_char 900 K 고정). 깊이가 시간에 비례(일정 속도)한다고 본다.

이 솔버의 모델 (CMA 계열 탄화 삭마재 1D, 고정 격자, 표면 후퇴 없음)
  에너지:  rho*cp*dT/dt = d/dx(k dT/dx) + m_g*cp_g*dT/dx - Q_p*r
           m_g = 그 깊이보다 안쪽에서 생긴 열분해 가스가 표면 쪽으로 빠져나가는 질량유속 (투과 냉각)
  열분해:  d(rho)/dt = -A*exp(-E/RT)*(rho - rho_c)  (1단 1차 반응)
  성질:    k, cp 는 탄화도 beta = (rho_v - rho)/(rho_v - rho_c) 로 선형 보간
  표면:    q_s = h_b*(Tg - Ts) + eps_g*sigma*(Tg^4 - Ts^4),  h_b 는 가스 분출(blowing)로 줄어든 h
  뒷면:    외기로 h_back 대류 (구조 셸은 무시)
  수치:    유한체적, 시간 후방 오일러(암시적), 열분해는 셀별 정확해 지수 갱신, 3중대각 Thomas 풀이

다루지 않는 것 (결과 해석 시 주의)
  - 표면 후퇴: 탄소 탄화층의 산화(연소기는 공기 과잉), 실리카 용융 흐름(~1900 K 이상), 기계적 박리
  - 2D 효과, 압력 변화, 다단 반응, 열분해 가스와 탄화층의 국소 비평형

물성 꼬리표는 plastic_jet_v0 과 같다: [원문] / [검색] / [가정]
"""
import csv
import math
import os
import sys

import numpy as np

sys.stdout.reconfigure(encoding="utf-8")
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "results_ablation")
sys.path.insert(0, HERE)
import plastic_jet_v0 as v0  # noqa: E402  (부위별 가스온도/열전달계수와 v0 식을 그대로 가져온다)

SIGMA = 5.67e-8
RU = 8.314


def A_from_tga_peak(T_peak, E, beta_K_per_s):
    """1차 반응의 TGA 최대 분해속도 온도(Kissinger 조건)로 빈도인자 A 를 맞춘다."""
    return E * beta_K_per_s / (RU * T_peak ** 2) * math.exp(E / (RU * T_peak))


# ------------------------------------------------------------------ 삭마재 물성 (실리카 섬유/페놀릭)
RHO_V = v0.ABLATOR["rho"]       # 1640 kg/m3 [검색] Elwan 외 2018
W_RESIN = 0.35                  # 수지 질량분율 [검색] 같은 논문 섬유 65 wt.% (시험 전)
Y_CHAR = 0.55                   # 페놀릭 수지 탄화 수율 [가정] (문헌 범위 0.5~0.6 으로 기억, 원문 미확인)

BASE = dict(
    rho_v=RHO_V,
    rho_c=RHO_V * (1 - W_RESIN * (1 - Y_CHAR)),   # 1382 kg/m3. 빠져나가는 가스 = 원재료 질량의 15.75 %
    k_v=0.55,        # W/mK, 원재료 [가정]
    k_c=0.90,        # W/mK, 탄화층(다공 + 고온 복사) [가정]
    cp_v=1300.0,     # J/kgK, v0 와 같은 값 [가정]
    cp_c=1400.0,     # J/kgK [가정]
    cp_g=2500.0,     # J/kgK, 열분해 가스(수소/메탄/페놀 혼합) [가정]
    Q_p=1.0e6,       # J/kg-가스, 열분해 흡열 [가정]. v0 의 dH_pyro 1.0 MJ/kg-복합재 는 가스 기준 6.3 MJ/kg 에 해당
    E=1.4e5,         # J/mol, 활성화 에너지 [가정]
    T_peak=823.0,    # K, 10 K/분 TGA 최대 분해속도 온도 550 C [가정]
    blowing=True,    # 가스 분출에 의한 h 감소 (h/h0 = ln(1+2*lam*B)/(2*lam*B), lam 0.5)
    lam=0.5,
    h_back=30.0,     # W/m2K, 뒷면 외기 (v0 의 h_ext)
    T_init=300.0,
    T_amb=300.0,
)

T_SILICA_MELT = 1900.0   # K, 실리카 섬유 연화/용융 흐름이 시작될 수 있는 대략 온도 [가정] -> 넘으면 표면 후퇴 무시가 깨진다


# ------------------------------------------------------------------ 부위별 조건: v0 에서 그대로 가져온다
def cases_from_v0():
    A = v0.ASSUME
    c = v0.turbojet(A["PR_hyb"], A["T04_hyb"])
    walls = {n: (Tg, h, qr) for n, Tg, h, qr in v0.hot_walls_turbojet(c, 100.0 / c["Fs"])}
    Tg, h, qr = walls["연소기 라이너"]
    out = [dict(key="tj_comb", name="A 터보제트 연소기 라이너", Tg=Tg, h=h, eps=A["eps_flame"])]
    Tg, h, _ = walls["배기 노즐"]
    out.append(dict(key="tj_nozzle", name="A 터보제트 배기 노즐", Tg=Tg, h=h, eps=0.0))
    e = v0.emj_system(100.0, A["PR_emj_fan"], A["eta_fan"], A["k_cold_fan"])
    q_rad = A["eps_flame"] * SIGMA * A["T04_emj"] ** 4
    h_b = (e["q"] - q_rad) / (A["T04_emj"] - v0.ABLATOR["T_char"])
    out.append(dict(key="emj_comb", name="B 모터제트 연소기 (팬 PR1.1)", Tg=A["T04_emj"], h=h_b, eps=A["eps_flame"]))
    pj = v0.pulsejet_system(30.0)
    out.append(dict(key="pulsejet", name="C 펄스제트 관 벽", Tg=A["pj_T_gas"], h=pj["h_in"], eps=0.0))
    for cs in out:
        cs["q_v0"] = cs["h"] * (cs["Tg"] - v0.ABLATOR["T_char"]) + cs["eps"] * SIGMA * cs["Tg"] ** 4
    return out


# ------------------------------------------------------------------ 솔버
def thomas(a, b, c, d):
    """3중대각 풀이. a[0], c[-1] 은 쓰지 않는다."""
    n = len(d)
    cp = np.empty(n)
    dp = np.empty(n)
    cp[0] = c[0] / b[0]
    dp[0] = d[0] / b[0]
    for i in range(1, n):
        m = b[i] - a[i] * cp[i - 1]
        cp[i] = c[i] / m
        dp[i] = (d[i] - a[i] * dp[i - 1]) / m
    x = np.empty(n)
    x[-1] = dp[-1]
    for i in range(n - 2, -1, -1):
        x[i] = dp[i] - cp[i] * x[i + 1]
    return x


def front_depth(xc, beta, level=0.5):
    """표면에서부터 탄화도가 level 아래로 처음 떨어지는 깊이 [m] (셀 중심 선형 보간)."""
    if beta[0] < level:
        return 0.0
    idx = np.nonzero(beta < level)[0]
    if len(idx) == 0:
        return xc[-1]
    j = idx[0]
    b0, b1 = beta[j - 1], beta[j]
    return xc[j - 1] + (b0 - level) / (b0 - b1) * (xc[j] - xc[j - 1])


def run(Tg, h, eps, L, t_end, P=None, dx=1.0e-4, dt=0.02, t_out=(30, 60, 120, 300),
        pyrolysis=True, const_props=False):
    """한 부위·한 벽 두께를 t_end 까지 계산. 출력 시각마다 상태를 돌려준다."""
    P = dict(BASE, **(P or {}))
    N = max(20, int(round(L / dx)))
    dx = L / N
    xc = (np.arange(N) + 0.5) * dx
    T = np.full(N, P["T_init"])
    rho = np.full(N, P["rho_v"])
    A_k = A_from_tga_peak(P["T_peak"], P["E"], 10.0 / 60.0)
    drho = P["rho_v"] - P["rho_c"]
    t = 0.0
    nsteps = int(round(t_end / dt))
    outs = {}
    t_targets = sorted(tt for tt in t_out if tt <= t_end + 1e-9)
    Ts_max = P["T_init"]
    E_in = 0.0
    t_front_back = None      # 탄화 전선(beta 0.5)이 뒷면에 닿은 시각
    t_onset_back = None      # 열분해 시작(beta 0.02)이 뒷면에 닿은 시각
    for n in range(1, nsteps + 1):
        # 1) 열분해: 지난 온도로 셀별 정확해
        if pyrolysis:
            kr = A_k * np.exp(-P["E"] / (RU * T))
            rho_new = P["rho_c"] + (rho - P["rho_c"]) * np.exp(-kr * dt)
            r = (rho - rho_new) / dt                    # kg/m3s, 가스 생성률
            rho = rho_new
        else:
            r = np.zeros(N)
        beta = (P["rho_v"] - rho) / drho
        if const_props:
            k = np.full(N, P["k_v"])
            cp = np.full(N, P["cp_v"])
        else:
            k = P["k_v"] * (1 - beta) + P["k_c"] * beta
            cp = P["cp_v"] * (1 - beta) + P["cp_c"] * beta
        # 2) 가스 질량유속: 면 i+1/2 를 지나 표면 쪽으로 가는 양 = 그 안쪽 생성량 합
        gen = r * dx
        m_in = np.concatenate((np.cumsum(gen[::-1])[::-1][1:], [0.0]))   # 면 i+1/2
        m_surf = gen.sum()
        # 3) 표면 열전달계수 (blowing)
        hb = h
        if P["blowing"] and m_surf > 0:
            B = m_surf * P["cp_g"] / h
            x2 = 2 * P["lam"] * B
            hb = h * (math.log1p(x2) / x2 if x2 > 1e-9 else 1.0)
        # 4) 에너지: 암시적
        cap = rho * cp * dx / dt
        kf = 2 * k[:-1] * k[1:] / (k[:-1] + k[1:])
        G = kf / dx                                     # 면 i+1/2 (i = 0..N-2)
        M = m_in[:-1] * P["cp_g"]                      # 면 i+1/2 의 가스 열용량 유속
        a = np.zeros(N)
        b = cap.copy()
        c = np.zeros(N)
        d = cap * T - P["Q_p"] * r * dx
        a[1:] = -G
        b[1:] += G
        b[:-1] += G + M
        c[:-1] = -G - M
        Tn0 = T[0]
        b[0] += hb + 4 * eps * SIGMA * Tn0 ** 3
        d[0] += hb * Tg + eps * SIGMA * (Tg ** 4 + 3 * Tn0 ** 4)
        b[-1] += P["h_back"]
        d[-1] += P["h_back"] * P["T_amb"]
        T = thomas(a, b, c, d)
        t += dt
        q_s = hb * (Tg - T[0]) + eps * SIGMA * (Tg ** 4 - T[0] ** 4)
        E_in += q_s * dt
        Ts_max = max(Ts_max, T[0])
        if t_front_back is None and beta[-1] >= 0.5:
            t_front_back = t
        if t_onset_back is None and beta[-1] >= 0.02:
            t_onset_back = t
        while t_targets and t >= t_targets[0] - 1e-9:
            tt = t_targets.pop(0)
            outs[tt] = dict(t=tt, Ts=T[0], Tback=T[-1], q_s=q_s, hb=hb, m_surf=m_surf,
                            front=front_depth(xc, beta, 0.5), onset=front_depth(xc, beta, 0.02),
                            E_in=E_in, T=T.copy(), beta=beta.copy())
    return dict(xc=xc, outs=outs, Ts_max=Ts_max, t_front_back=t_front_back,
                t_onset_back=t_onset_back, T_end=T, beta_end=beta, A_k=A_k)


# ------------------------------------------------------------------ 0. 수치 검증
def verify():
    print("=" * 92)
    print("0. 수치 검증")
    print("=" * 92)
    # (a) 열분해 없음, 상수 물성, 대류 경계: 반무한체 해석해와 비교
    Tg, h, kk, rho, cpv = 2000.0, 349.0, BASE["k_v"], BASE["rho_v"], BASE["cp_v"]
    al = kk / (rho * cpv)
    res = run(Tg, h, 0.0, 0.04, 60.0, P=dict(h_back=0.0), pyrolysis=False, const_props=True, t_out=(60,))
    o = res["outs"][60]
    print("  (a) 열분해 끔, 상수 물성, Tg 2000 K, h 349: 반무한체 해석해 대비 (60 s)")
    for x in (0.0, 0.002, 0.005):
        s = 2 * math.sqrt(al * 60.0)
        bb = h * math.sqrt(al * 60.0) / kk
        theta = math.erfc(x / s) - math.exp(h * x / kk + bb ** 2) * math.erfc(x / s + bb)
        Ta = 300.0 + (Tg - 300.0) * theta
        Tn = float(np.interp(x, res["xc"], o["T"])) if x > 0 else o["T"][0]
        print(f"      x = {x * 1000:3.0f} mm   해석해 {Ta:7.1f} K   솔버 {Tn:7.1f} K   차이 {Tn - Ta:+5.1f} K")
    print("      * x = 0 은 솔버 첫 셀 중심(0.05 mm) 값. 반 셀만큼의 차이가 남는다.")
    # (b) 격자/시간 수렴: 연소기 라이너 기준 120 s 탄화 깊이
    cs = cases_from_v0()[0]
    r1 = run(cs["Tg"], cs["h"], cs["eps"], 0.04, 120.0, t_out=(120,))
    r2 = run(cs["Tg"], cs["h"], cs["eps"], 0.04, 120.0, dx=0.5e-4, dt=0.01, t_out=(120,))
    f1, f2 = r1["outs"][120]["front"], r2["outs"][120]["front"]
    print(f"  (b) 연소기 라이너 120 s 탄화 깊이: dx 0.1 mm/dt 0.02 s -> {f1 * 1000:.3f} mm,"
          f"  dx 0.05 mm/dt 0.01 s -> {f2 * 1000:.3f} mm  (차이 {abs(f1 - f2) / f2 * 100:.1f} %)")
    return dict(front_coarse=f1, front_fine=f2)


# ------------------------------------------------------------------ 1. 부위별 탄화 전선 (두꺼운 벽)
def compare_cases(cases, L=0.04, t_end=300.0):
    print()
    print("=" * 92)
    print("1. 탄화 전선 깊이: 솔버 vs v0 식 (벽 40 mm 로 충분히 두껍게, 표면 후퇴 없음)")
    print("=" * 92)
    H = v0.ABLATOR["H_eff"]
    rows = []
    print(f"  v0: 깊이 = q_v0 * t / (rho {RHO_V:.0f} * H_eff {H / 1e6:.1f} MJ/kg).  솔버: 탄화도 0.5 전선.")
    print("  부위                         Tg    h      q_v0    |  30 s       60 s       120 s      300 s    | 120s 표면  최고 표면 | H_eff 환산")
    print("                               [K]  [W/m2K] [MW/m2] | 솔버/v0 [mm]                             |   [K]       [K]     | [MJ/kg] @120s")
    for cs in cases:
        res = run(cs["Tg"], cs["h"], cs["eps"], L, t_end)
        cs["res_thick"] = res
        cells = []
        for tt in (30, 60, 120, 300):
            o = res["outs"][tt]
            dv0 = v0.char_depth(cs["q_v0"], tt)
            cells.append(f"{o['front'] * 1000:4.1f}/{dv0 * 1000:4.1f}")
            rows.append(dict(case=cs["key"], t_s=tt, front_mm=o["front"] * 1000, onset_mm=o["onset"] * 1000,
                             v0_mm=dv0 * 1000, Ts_K=o["Ts"], q_s_MWm2=o["q_s"] / 1e6, h_blow=o["hb"],
                             m_gas_gm2s=o["m_surf"] * 1000))
        o120 = res["outs"][120]
        H_eq = cs["q_v0"] * 120.0 / (RHO_V * o120["front"]) if o120["front"] > 0 else float("inf")
        cs["H_eq"] = H_eq
        flag = "  <- 실리카 용융 영역" if res["Ts_max"] > T_SILICA_MELT else ""
        print(f"  {cs['name']:<27s} {cs['Tg']:5.0f} {cs['h']:5.0f}  {cs['q_v0'] / 1e6:5.2f}   | "
              + "  ".join(cells)
              + f" |  {o120['Ts']:5.0f}     {res['Ts_max']:5.0f}   |  {H_eq / 1e6:5.1f}{flag}")
    print("  * H_eff 환산 = v0 식이 솔버의 120 s 깊이를 내려면 필요한 흡열값 (v0 는 1.8 MJ/kg 로 둠).")
    # 성장 법칙: depth ~ t^n 의 n (60 -> 300 s)
    print("  탄화 깊이 성장 지수 n (깊이 ~ t^n, 60 -> 300 s). v0 식은 n = 1 (일정 속도):")
    for cs in cases:
        o = cs["res_thick"]["outs"]
        nexp = math.log(o[300]["front"] / o[60]["front"]) / math.log(5.0)
        rate = (o[300]["front"] - o[120]["front"]) / 180.0 * 60 * 1000
        print(f"      {cs['name']:<27s} n = {nexp:4.2f}   120~300 s 평균 속도 {rate:4.1f} mm/분"
              f"   (v0 {v0.char_depth(cs['q_v0'], 60) * 1000:4.1f} mm/분)")
    return rows


# ------------------------------------------------------------------ 2. v0 가 정한 두께로 120 s 를 버티는가
def check_v0_thickness(cases):
    print()
    print("=" * 92)
    print("2. v0 가 정한 벽 두께(120 s 탄화 깊이 + 건전층 2 mm)로 실제 벽을 계산")
    print("=" * 92)
    print("  부위                        v0 두께   120 s 후 건전층   뒷면 온도   탄화 전선 뒷면 도달   열분해 시작 뒷면 도달")
    print("                               [mm]    (탄화도<0.5)[mm]   [C]          [s]                   [s]")
    rows = []
    margin = v0.ASSUME["margin_abl"]
    for cs in cases:
        L = v0.char_depth(cs["q_v0"], 120.0) + margin
        res = run(cs["Tg"], cs["h"], cs["eps"], L, 600.0, t_out=(120, 300, 600))
        o = res["outs"][120]
        sound = L - o["front"]
        tfb = res["t_front_back"]
        tob = res["t_onset_back"]
        print(f"  {cs['name']:<27s} {L * 1000:5.1f}      {sound * 1000:5.1f}          {o['Tback'] - 273.15:5.0f}"
              f"          {('> 600' if tfb is None else f'{tfb:5.0f}'):>6s}                {('> 600' if tob is None else f'{tob:5.0f}'):>6s}")
        rows.append(dict(case=cs["key"], L_mm=L * 1000, sound_120s_mm=sound * 1000, Tback_120s_C=o["Tback"] - 273.15,
                         t_front_back_s=tfb if tfb is not None else "", t_onset_back_s=tob if tob is not None else ""))
    print("  * 뒷면 온도는 구조 셸(CF/에폭시) 쪽 온도. 에폭시 Tg 는 보통 120~180 C [가정].")
    return rows


T_SHELL_LIM = 150.0 + 273.15   # K, 뒷면(구조 셸 접합면) 허용 온도 [가정]


def thickness_for_back_temp(cases, t_run=120.0, T_lim=T_SHELL_LIM):
    print()
    print("=" * 92)
    print(f"2b. {t_run:.0f} s 동안 뒷면을 {T_lim - 273.15:.0f} C 이하로 두는 최소 벽 두께 (이분법, 0.1 mm)")
    print("=" * 92)
    print("  부위                        필요 두께   v0 두께   그때 탄화 깊이   v0 대비")
    print("                               [mm]       [mm]       [mm]")
    rows = []
    for cs in cases:
        lo, hi = 1.0e-3, 0.04
        best = None
        while hi - lo > 1.0e-4:
            mid = 0.5 * (lo + hi)
            res = run(cs["Tg"], cs["h"], cs["eps"], mid, t_run, t_out=(t_run,))
            o = res["outs"][t_run]
            if o["Tback"] <= T_lim:
                hi, best = mid, o
            else:
                lo = mid
        Lv0 = v0.char_depth(cs["q_v0"], t_run) + v0.ASSUME["margin_abl"]
        if best is None:
            print(f"  {cs['name']:<27s} > 40 mm")
            continue
        print(f"  {cs['name']:<27s} {hi * 1000:6.1f}     {Lv0 * 1000:6.1f}      {best['front'] * 1000:5.1f}        x{hi / Lv0:4.2f}")
        rows.append(dict(case=cs["key"], L_req_mm=hi * 1000, L_v0_mm=Lv0 * 1000, front_mm=best["front"] * 1000))
    return rows


# ------------------------------------------------------------------ 3. 민감도
SENS = [
    ("기준", {}),
    ("열분해 흡열 0.3 MJ/kg-가스", dict(Q_p=0.3e6)),
    ("열분해 흡열 3.0 MJ/kg-가스", dict(Q_p=3.0e6)),
    ("v0 와 같은 흡열 (6.3 MJ/kg-가스)", dict(Q_p=1.0e6 / (W_RESIN * (1 - Y_CHAR)))),
    ("탄화층 k 0.5", dict(k_c=0.5)),
    ("탄화층 k 1.5", dict(k_c=1.5)),
    ("원재료 k 0.35", dict(k_v=0.35)),
    ("TGA 피크 450 C", dict(T_peak=723.0)),
    ("TGA 피크 650 C", dict(T_peak=923.0)),
    ("blowing 효과 끔", dict(blowing=False)),
    ("가스 cp 1500", dict(cp_g=1500.0)),
    ("가스 cp 4000", dict(cp_g=4000.0)),
]


def sensitivity(cases, keys=("tj_comb", "emj_comb", "pulsejet")):
    print()
    print("=" * 92)
    print("3. 민감도: 120 s 탄화 깊이 [mm] (벽 40 mm)")
    print("=" * 92)
    sel = [c for c in cases if c["key"] in keys]
    print("  변수                              " + "".join(f"{c['name'][:14]:>16s}" for c in sel))
    rows = []
    for label, P in SENS:
        vals = []
        for cs in sel:
            res = run(cs["Tg"], cs["h"], cs["eps"], 0.04, 120.0, P=P, t_out=(120,))
            f = res["outs"][120]["front"]
            vals.append(f)
            rows.append(dict(variant=label, case=cs["key"], front_120s_mm=f * 1000, Ts_max_K=res["Ts_max"]))
        print(f"  {label:<33s}" + "".join(f"{v * 1000:16.1f}" for v in vals))
    print("  " + "v0 식 (1.8 MJ/kg)".ljust(33) + "".join(f"{v0.char_depth(c['q_v0'], 120) * 1000:16.1f}" for c in sel))
    return rows


def write_csv(name, rows):
    if not rows:
        return
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def plot(cases):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("  (matplotlib 없음: 그림 생략)")
        return
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.6))
    ts = np.array([30, 60, 120, 300])
    for i, cs in enumerate(cases):
        col = f"C{i}"
        o = cs["res_thick"]["outs"]
        axs[0].plot(ts, [o[t]["front"] * 1000 for t in ts], "o-", color=col, label=cs["key"] + " solver")
        axs[0].plot(ts, [v0.char_depth(cs["q_v0"], t) * 1000 for t in ts], "--", color=col, label=cs["key"] + " v0")
        o120 = o[120]
        axs[1].plot(cs["res_thick"]["xc"] * 1000, o120["T"] - 273.15, color=col, label=cs["key"])
        axs[1].axvline(o120["front"] * 1000, color=col, lw=0.8, ls=":")
    axs[0].set_xlabel("t [s]")
    axs[0].set_ylabel("char front (beta=0.5) [mm]")
    axs[0].set_ylim(0, 40)
    axs[0].grid(alpha=0.3)
    axs[0].legend(fontsize=7, ncol=2)
    axs[1].set_xlabel("depth [mm]")
    axs[1].set_ylabel("T at 120 s [C]  (dotted: char front)")
    axs[1].set_xlim(0, 30)
    axs[1].grid(alpha=0.3)
    axs[1].legend(fontsize=7)
    fig.tight_layout()
    os.makedirs(OUT, exist_ok=True)
    fig.savefig(os.path.join(OUT, "char_front.png"), dpi=130)
    print(f"  그림: {os.path.join('results_ablation', 'char_front.png')}")


def main():
    quick = len(sys.argv) > 1 and sys.argv[1] == "quick"
    print("삭마재 기준 물성: rho_v %.0f, rho_c %.0f kg/m3, k %.2f/%.2f, cp %.0f/%.0f, 가스 cp %.0f, Q_p %.1f MJ/kg-가스,"
          % (BASE["rho_v"], BASE["rho_c"], BASE["k_v"], BASE["k_c"], BASE["cp_v"], BASE["cp_c"], BASE["cp_g"], BASE["Q_p"] / 1e6))
    print("  반응: E %.0f kJ/mol, A %.2e 1/s (10 K/분 TGA 피크 %.0f C 로 맞춤)"
          % (BASE["E"] / 1e3, A_from_tga_peak(BASE["T_peak"], BASE["E"], 10 / 60), BASE["T_peak"] - 273.15))
    verify()
    cases = cases_from_v0()
    write_csv("char_front.csv", compare_cases(cases))
    write_csv("v0_thickness.csv", check_v0_thickness(cases))
    write_csv("thickness_required.csv", thickness_for_back_temp(cases))
    if not quick:
        write_csv("sensitivity.csv", sensitivity(cases))
    plot(cases)


if __name__ == "__main__":
    main()
