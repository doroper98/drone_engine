# -*- coding: utf-8 -*-
"""
1회용 플라스틱 제트엔진 — 0차(유효숫자 1자리) 성립성 검증

실행:  python plastic_jet_v0.py

가정값은 ASSUME, 재료 물성은 MATERIALS / ABLATOR, 비교 기준 엔진은 REF 한 곳에 모여 있다.
값을 바꿔 다시 돌리면 된다.

물성 꼬리표
  [원문]  데이터시트 PDF 를 직접 열어 읽은 값
  [검색]  검색 요약으로 확인한 값 (원문 표는 직접 못 읽음)
  [가정]  출처를 확인하지 못해 추정한 값 -> 결론이 여기에 걸리면 본문에 표시

모델 수준: 정상 1차원 사이클(비열 2구간 일정) + 원판 원심응력 + 관내 대류(Dittus-Boelter)
          + 에너지 평형식 탄화 깊이.  유효숫자 1자리 신뢰.
"""
import math
import sys

sys.stdout.reconfigure(encoding="utf-8")

SIGMA = 5.67e-8

ASSUME = dict(
    # ---------------- 기준안 (사용자 미지정 -> 가정) ----------------
    F_design=100.0,                 # N. 실측 제원이 공개된 JetCat P100 급 -> 모델 검증 가능
    F_cases=(30.0, 100.0, 340.0),   # N. 드론 순항(32 N) / 기준 / 드론 호버(340 N)
    t_run_s=120.0,                  # s. 1회용 작동시간 목표
    # ---------------- 대기, 가스 ----------------
    T0=288.15, p0=101325.0, R=287.0,
    cp_a=1005.0, gam_a=1.40,        # 공기
    cp_g=1150.0, gam_g=1.33,        # 연소가스
    LHV=43.0e6,                     # J/kg, 등유
    # ---------------- 부품 효율 (마이크로 터보기계 수준) ----------------
    pi_d=0.99,       # 흡입구 전압회복 (정지, 벨마우스)
    eta_c=0.74,      # 원심 압축기 단열효율
    eta_fan=0.80,    # 축류 팬(EDF) 단열효율
    eta_t=0.80,      # 터빈 단열효율
    eta_m=0.98,      # 축 기계효율
    eta_b_tj=0.85,   # 터보제트 유효 연소효율 (베어링 윤활용 연료 바이패스 포함, JetCat SFC 로 보정)
    eta_b=0.90,      # 터빈 없는 엔진의 연소효율
    pi_b=0.94,       # 터보제트 연소기 전압비
    eta_n=0.95,      # 노즐 효율
    slip=0.90,       # 원심 압축기: 일 = slip * U_tip^2
    psi_fan=0.45,    # 축류 팬:     일 = psi  * U_tip^2
    # ---------------- 터보제트 설계점 ----------------
    PR_ref=2.9, T04_ref=1150.0,     # 금속 기준 엔진 (JetCat P100-RX 재현용. PR 2.9 는 [가정])
    PR_hyb=2.2, T04_hyb=1150.0,     # 플라스틱 냉간부 하이브리드
    Dt_over_Dc=1.0,                 # 터빈/압축기 지름비
    # ---------------- 로터 응력 ----------------
    K_disk=0.50,     # sigma = K*rho*U^2.  균일 원판: 솔리드 0.41, 중심 구멍 0.83. 프로파일 허브 ~0.5 [가정]
    K_solid=0.41,    # 관통 구멍 없는 허브(스터브 축 일체형)
    K_blade=0.15,    # 축류 터빈 블레이드 뿌리: 허브비 0.7, 테이퍼 0.6
    SF_rotor=2.0,    # 요구 안전율 (속도 여유 41 %). 고분자 편차/크리프 감안
    # ---------------- 전동 모터제트 (팬/압축기 + 연소기, 터빈 없음) ----------------
    T04_emj=1300.0,  # K, 연소기 출구
    M_burner=0.08,   # 연소기 기준 마하수
    K_fh=2.0,        # 화염유지기 냉간 손실 (동압 배수)
    PR_emj_fan=1.10, # EDF 형
    PR_emj_cf=2.00,  # 전동 원심 압축기 형
    LD_burner=3.0,   # 연소기+노즐 길이/지름
    motor_kw_per_kg=4.0,   # 모터+ESC [가정]
    batt_kw_per_kg=3.0,    # 고방전 LiPo 출력밀도 [가정]
    batt_wh_per_kg=150.0,  # 고방전 LiPo 에너지밀도 [가정]
    batt_usable=0.85,
    eta_el=0.89,           # 모터*ESC
    k_cold_fan=0.6,        # 팬+덕트 질량 kg/(kg/s) [가정]
    k_cold_cf=0.8,         # 원심 압축기+디퓨저 질량 kg/(kg/s) [가정]
    # ---------------- 열전달 ----------------
    T_pz=2000.0,     # K, 터보제트 연소기 1차 영역 가스온도 [가정]
    eps_flame=0.15,  # 소형 화염 방사율 [가정]
    enh_comb=2.0,    # 연소기 난류/선회에 의한 대류 증폭 [가정]
    M_ref_comb=0.06, # 터보제트 연소기 기준 마하수
    Dh_ngv=0.008,    # m, NGV 유로 수력지름 (100 N 급)
    T_liner=1100.0,  # K, 금속 라이너 온도 [가정]
    eps_liner=0.7,
    h_annulus=200.0, # W/m2K, 라이너-외통 사이 압축공기 [가정, 계산상 200~350]
    h_ext=30.0,      # W/m2K, 외통 바깥
    margin_abl=0.002,  # m, 탄화층 뒤에 남겨야 할 건전층
    # ---------------- 펄스제트 (밸브리스) ----------------
    pj_tsfc=0.8,           # kg/N/h. 실측 0.574(프로판) ~ >1.0(가솔린) [검색] 의 중간
    pj_thrust_per_area=20e3,   # N/m2, 연소실 단면적당 추력 [가정]
    pj_L_over_D=18.0,      # 전체 길이/연소실 지름 [가정]
    pj_T_gas=1500.0,       # K, 평균 가스온도 (문헌 모델값 1500 +-500 K [검색])
    pj_T_wall_steel=1100.0,    # K, 강철 벽 적열 온도 [가정] -> 내부 열전달계수 역산용
    pj_eps=0.8,
    pj_p_peak=2.0e5,       # Pa abs, 피크 연소실 압력 (압력비 1.5~2.5 [검색])
    # ---------------- 램제트 ----------------
    T04_ram=1500.0, M_burner_ram=0.05,
    # ---------------- 질량 ----------------
    tj_g_per_N=10.0,       # 금속 마이크로 터보제트 건조질량. P500-PRO 4900 g/500 N, P400 4140 g/425 N [원문/검색]
    rho_shell=1550.0, t_shell=0.0015,   # 삭마 라이너 바깥 CF/에폭시 구조 셸
    # ---------------- 드론 대입 (배경 수치) ----------------
    drone_T_cruise=32.0, drone_V=28.0, drone_t_cruise_s=1200.0,
    drone_T_hover=340.0 * 1.05, drone_t_hover_s=120.0,
    drone_P_cruise_el=2500.0,   # W (0차 사이징 결과 2~3 kW)
    drone_batt_wh_per_kg=200.0,
)

# 금속 기준 엔진을 플라스틱 냉간부로 바꿀 때의 부품별 질량 (기준 엔진 = 1.00)
#   (부품, 기준 질량비[가정], 치환 후 질량배수[가정], 플라스틱 여부, 하이브리드 재료)
TJ_PARTS = [
    ("흡입구 + 압축기 커버",   0.10, 0.7, True,  "PEEK-CF / PEI"),
    ("압축기 휠",              0.04, 0.5, True,  "PEEK-CF30"),
    ("디퓨저",                 0.10, 0.7, True,  "PEEK-CF / PEI"),
    ("외통 (복사 차폐박 포함)", 0.10, 1.1, True,  "PEEK-CF + Al 박"),
    ("배기 노즐",              0.06, 1.5, True,  "페놀릭 삭마 복합재"),
    ("축 + 베어링 + 축터널",   0.14, 1.0, False, "강/세라믹 볼"),
    ("연소기 라이너 + 연료링", 0.08, 1.0, False, "스테인리스 박판"),
    ("노즐 가이드 베인(NGV)",  0.08, 1.0, False, "니켈합금/세라믹"),
    ("터빈 휠",                0.08, 1.0, False, "니켈합금(인코넬 713C 급)"),
    ("시동모터/센서/체결류",   0.12, 1.0, False, "혼합"),
    ("연료펌프/밸브/ECU",      0.10, 1.0, False, "혼합"),
]

# ------------------------------------------------------------------ 재료
# S_T: (온도 C, 인장강도 MPa) 표.  없으면 S23 에서 T_soft 까지 직선 감소 [가정].
MATERIALS = [
    dict(name="PEEK-CF30 사출", rho=1400, S_T=[(23, 265), (125, 160), (175, 85), (275, 50)],
         T_max=336, k=0.95, cp=1300, plastic=True,
         note="[원문] Victrex 450CA30 TDS 2014-07: 강도 4점, 밀도 1.40, HDT(1.8MPa) 336 C, Tg 143 C, Tm 343 C, k 0.95. cp 는 [가정]"),
    dict(name="PEEK-CF30 압출봉 가공", rho=1400, S_T=[(23, 131), (125, 79), (175, 42), (275, 25)],
         T_max=336, k=0.95, cp=1300, plastic=True,
         note="[검색] Drake 압출재 UTS 131 MPa(ASTM D638). 온도 곡선은 사출재 비율 적용 [가정]"),
    dict(name="PEEK 무충전", rho=1300, S_T=[(23, 98), (125, 59), (175, 31), (275, 18)],
         T_max=275, k=0.25, cp=1300, plastic=True,
         note="[검색] Victrex 450G: 항복 98 MPa, 밀도 1.30, Tm 343 C. 온도 곡선은 CF30 사출재 비율 적용 [가정]. k, cp [가정]"),
    dict(name="PEI Ultem1000 사출", rho=1270, S23=105, T_soft=217, k=0.24, cp=1250, plastic=True,
         note="[원문] SABIC ULTEM 1000: 항복 105 MPa, 밀도 1.27, Tg 217 C, HDT(1.8MPa) 190 C, k 0.24, RTI 170 C. cp [가정]"),
    dict(name="PEI Ultem9085 FDM(ZX)", rho=1340, S23=58, T_soft=186, k=0.24, cp=1250, plastic=True,
         note="[검색] Stratasys: 인장 XZ 77 / ZX 58 MPa, 밀도 1.34(Materialise). Tg 186 C 는 [가정]"),
    dict(name="고온 SLA 레진", rho=1200, S23=51, T_soft=238, k=0.2, cp=1300, plastic=True,
         note="[원문] Formlabs High Temp Rev02: UTS 51 MPa, 신율 2.4 %, HDT 101 C(1.8MPa)/238 C(0.45MPa). 밀도, k, cp [가정]"),
    dict(name="PA12 MJF/SLS", rho=1020, S23=48, T_soft=175, k=0.25, cp=1700, plastic=True,
         note="[검색] HP 3D HR PA12: 인장 45~55 MPa, 밀도 1.02. 연화점 175 C, k, cp [가정]"),
    dict(name="Al 7075-T6 (비교)", rho=2810, S_T=[(23, 503), (130, 503), (200, 250)], T_max=200, plastic=False,
         note="[검색] 항복 503 / UTS 572 MPa, 밀도 2.81. 130 C 이상 강도 저하(정성) -> 200 C 값은 [가정]"),
    dict(name="인코넬 713C (비교)", rho=7900, S_T=[(23, 690), (760, 530), (980, 150)], T_max=980, plastic=False,
         note="[검색] 상온 최소 항복 100 ksi(690 MPa), 760 C/530 MPa 크리프 파단 시험조건, 밀도 7.9. 980 C 값은 [가정]"),
]

# 삭마(탄화) 복합재: 실리카 섬유/페놀릭
ABLATOR = dict(
    rho=1640.0,          # [검색] Elwan 외, J. Aerosp. Technol. Manag. 10 (2018): 1.64 g/cm3
    lar_torch=(0.098e-3, 0.178e-3),   # m/s [검색] 같은 논문: 산소아세틸렌 8.2 MW/m2, 30 s, 섬유 65 -> 40 wt.%
    q_torch=8.2e6,       # W/m2 [검색]
    cp=1300.0,           # [가정]
    T_char=900.0,        # K, 탄화가 진행되는 표면/전선 온도 [가정]
    dH_pyro=1.0e6,       # J/kg, 열분해 흡열 [가정]
)
ABLATOR["H_eff"] = ABLATOR["cp"] * (ABLATOR["T_char"] - 300.0) + ABLATOR["dH_pyro"]   # 보수적 (내부 유동: 재복사 이득 없음)
ABLATOR["Q_torch"] = ABLATOR["q_torch"] / (ABLATOR["rho"] * ABLATOR["lar_torch"][1])   # 낙관적 (고열유속 토치 실측)

# 비교 기준 엔진 (모델 검증용)
REF = dict(
    P100=dict(F=100.0, rpm=154000, EGT_max_C=720, sfc=0.187, P_exh=21.7e3),   # [검색] JetCat/판매처 표
    P500=dict(F=500.0, rpm=80000, EGT_max_C=750, sfc=0.151, mdot=0.90, mass=4.9, D=0.175),   # [원문] JetCat P500-PRO V1.1
    P400=dict(F=425.0, PR=3.8, mass=4.14),                                    # [검색] Wikipedia JetCat P400
)

SOURCES = [
    "Victrex PEEK 450CA30 TDS (2014-07)  https://drakeplastics.com/wp-content/uploads/2016/01/Victrex_TDS_450CA30.pdf",
    "Victrex 450CA30 압출재 (Drake)      https://drakeplastics.com/wp-content/uploads/2016/01/Data-sheet-PEEK-Extruded-450CA30.pdf",
    "Victrex PEEK 450G (MIC)             https://www.victrex.com/-/media/ul-datasheet/victrex-450g-mic-peek-polymer.pdf",
    "SABIC ULTEM Resin 1000              https://www.protolabs.com/media/cpkl05ij/ultem-1000-natural.pdf",
    "Stratasys ULTEM 9085 FDM            https://www.stratasys.com/contentassets/898e7825e3e7492ab8c0370499521596/mds_fdm_ultem9085_0422a.pdf",
    "Formlabs High Temp Resin (Rev 02)   https://formlabs-media.formlabs.com/datasheets/High_Temp_Technical.pdf",
    "HP 3D HR PA12 (재배포본)            https://www.matterhackers.com/r/uEHqbj",
    "실리카/페놀릭 삭마 (JATM 2018)      https://www.redalyc.org/journal/3094/309456744031/html/",
    "JetCat P500-PRO datasheet V1.1      https://www.jetcat.de/jetcat/anleitungen/DataSheet-P500-PRO-Versions.pdf",
    "JetCat P100-RX                      https://www.jetcat.de/en/productdetails/produkte/jetcat/produkte/RC%20ENGINES/Engines/p100_rx",
    "JetCat P400 (Wikipedia)             https://en.wikipedia.org/wiki/JetCat_P400",
    "밸브리스 펄스제트 TSFC (UBI 학위논문) https://ubibliorum.ubi.pt/bitstreams/50e91576-4326-40c2-9f65-b00927c6e9b0/download",
    "CF/PEEK 임펠러 500 m/s 파손 (제조사) https://www.gtweed.com/wp-content/uploads/Xycomp-composite-Impeller-1.pdf",
    "3D 프린팅 원심 압축기 파손시험 (AFIT) https://apps.dtic.mil/sti/pdfs/AD1099129.pdf",
    "인코넬 713C 크리프 (Superalloys 1984) https://tms.org/superalloys/10.7449/1984/Superalloys_1984_53_61.pdf",
    "Al 7075-T6                          https://en.wikipedia.org/wiki/7075_aluminium_alloy",
    "PMMA 고체연료 램제트 (Korting 1986) https://www.osti.gov/biblio/5927908",
]


# ====================================================================== 사이클
def comp(PR, eta):
    """압축기/팬. 출구 전온도 [K], 비일 [J/kg]."""
    A = ASSUME
    e = (A["gam_a"] - 1) / A["gam_a"]
    T02 = A["T0"] * (1 + (PR ** e - 1) / eta)
    return T02, A["cp_a"] * (T02 - A["T0"])


def fuel_air(T_in, T_out, eta_b):
    A = ASSUME
    return (A["cp_g"] * T_out - A["cp_a"] * T_in) / (eta_b * A["LHV"] - A["cp_g"] * T_out)


def nozzle(Tt, pt, cp, gam):
    """수축 노즐 -> (유효 분출속도 [m/s], 출구 질량유속 rho*V [kg/m2s]). 유동 불가면 (0, 0)."""
    A = ASSUME
    npr = pt / A["p0"]
    if npr <= 1.0:
        return 0.0, 0.0
    Rg = cp * (gam - 1) / gam
    crit = ((gam + 1) / 2) ** (gam / (gam - 1))
    if npr < crit:
        V = math.sqrt(2 * cp * A["eta_n"] * Tt * (1 - npr ** (-(gam - 1) / gam)))
        T9 = Tt - V * V / (2 * cp)
        return V, A["p0"] / (Rg * T9) * V
    T9 = Tt * 2 / (gam + 1)
    V = math.sqrt(gam * Rg * T9)
    p9 = pt / crit
    rho9 = p9 / (Rg * T9)
    return V + (p9 - A["p0"]) / (rho9 * V), rho9 * V


def turbojet(PR, T04):
    """단축 터보제트, 정지 해수면. 비추력 Fs [N/(kg/s)], tsfc [kg/N/s]."""
    A = ASSUME
    T02, w_c = comp(PR, A["eta_c"])
    p02 = A["p0"] * A["pi_d"] * PR
    f = fuel_air(T02, T04, A["eta_b_tj"])
    p04 = p02 * A["pi_b"]
    dT = w_c / (A["eta_m"] * (1 + f) * A["cp_g"])
    T05 = T04 - dT
    T05s = T04 - dT / A["eta_t"]
    p05 = p04 * (T05s / T04) ** (A["gam_g"] / (A["gam_g"] - 1)) if T05s > 0 else 0.0
    Ve, G9 = nozzle(T05, p05, A["cp_g"], A["gam_g"])
    Fs = (1 + f) * Ve
    return dict(PR=PR, T02=T02, w_c=w_c, p02=p02, f=f, T04=T04, p04=p04, T05=T05, p05=p05,
                Ve=Ve, G9=G9, Fs=Fs, tsfc=(f / Fs if Fs > 0 else float("inf")),
                U_c=math.sqrt(w_c / A["slip"]))


def min_tit(PR):
    """추력 0 에서 겨우 자립하는 최소 터빈입구온도 [K] (터빈이 팽창을 전부 써버리는 점)."""
    lo, hi = 400.0, 2500.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if turbojet(PR, mid)["p05"] > ASSUME["p0"]:
            hi = mid
        else:
            lo = mid
    return hi


def motorjet(PR, T04, eta, M_b):
    """전동 팬/압축기 + 연소기 + 노즐 (터빈 없음). 냉간(연소 안 함)과 열간 비교."""
    A = ASSUME
    T02, w = comp(PR, eta)
    p02 = A["p0"] * A["pi_d"] * PR
    Vc, _ = nozzle(T02, p02, A["cp_a"], A["gam_a"])
    tau = T04 / T02
    loss = A["gam_a"] / 2 * M_b ** 2 * (A["K_fh"] + tau - 1)    # 화염유지기 + 가열(Rayleigh) 전압손실
    p04 = p02 * (1 - loss)
    f = fuel_air(T02, T04, A["eta_b"])
    Vh, G9 = nozzle(T04, p04, A["cp_g"], A["gam_g"])
    Fs_h = (1 + f) * Vh
    rho2 = p02 / (A["R"] * T02)
    G_b = rho2 * M_b * math.sqrt(A["gam_a"] * A["R"] * T02)
    return dict(PR=PR, T02=T02, w=w, p02=p02, loss=loss, p04=p04, f=f, T04=T04,
                Fs_c=Vc, Fs_h=Fs_h, G9=G9, G_b=G_b,
                tsfc=(f / Fs_h if Fs_h > 0 else float("inf")),
                U=math.sqrt(w / (A["psi_fan"] if PR <= 1.35 else A["slip"])))


def ramjet(M0, T04, M_b):
    A = ASSUME
    V0 = M0 * math.sqrt(A["gam_a"] * A["R"] * A["T0"])
    Tt = A["T0"] * (1 + 0.2 * M0 ** 2)
    pt = A["p0"] * A["pi_d"] * (Tt / A["T0"]) ** 3.5
    tau = T04 / Tt
    p04 = pt * (1 - A["gam_a"] / 2 * M_b ** 2 * (A["K_fh"] + tau - 1))
    f = fuel_air(Tt, T04, A["eta_b"])
    Vh, _ = nozzle(T04, p04, A["cp_g"], A["gam_g"])
    Fs = (1 + f) * Vh - V0 if Vh > 0 else 0.0
    return dict(V0=V0, pr_ram=pt / A["p0"], p04=p04, f=f, Fs=Fs,
                tsfc=(f / Fs if Fs > 0 else float("inf")))


# ====================================================================== 재료/열
def strength(m, T_C):
    """온도 T_C [C] 에서의 인장강도 [MPa]."""
    if "S_T" in m:
        pts = m["S_T"]
        if T_C <= pts[0][0]:
            return float(pts[0][1])
        for (t1, s1), (t2, s2) in zip(pts, pts[1:]):
            if T_C <= t2:
                return s1 + (s2 - s1) * (T_C - t1) / (t2 - t1)
        return float(pts[-1][1]) if T_C <= m["T_max"] else 0.0
    return max(0.0, m["S23"] * (1 - (T_C - 23.0) / (m["T_soft"] - 23.0)))


def rotor_sf(m, U, T_C, K):
    sig = K * m["rho"] * U * U / 1e6
    return strength(m, T_C) / sig, sig


def pr_max(m, K):
    """압축기 휠 안전율 >= SF_rotor 를 만족하는 최대 압력비 (휠 전체를 출구온도로 본 보수적 판정)."""
    best = 1.0
    PR = 1.05
    while PR <= 6.0:
        T02, w = comp(PR, ASSUME["eta_c"])
        sf, _ = rotor_sf(m, math.sqrt(w / ASSUME["slip"]), T02 - 273.15, K)
        if sf >= ASSUME["SF_rotor"]:
            best = PR
        PR += 0.01
    return best


def h_conv(G, D, T, cp, enh=1.0):
    """관내 난류 대류 열전달계수 [W/m2K]. G = 질량유속 [kg/m2s], D = 수력지름 [m]."""
    mu = 1.716e-5 * (T / 273.15) ** 0.7
    Pr = 0.70
    k = mu * cp / Pr
    Re = G * D / mu
    return enh * 0.023 * Re ** 0.8 * Pr ** 0.4 * k / D


def t_to_limit(q, m, T_start_C, T_lim_C):
    """반무한체 표면에 일정 열유속 q 가 걸릴 때 표면이 T_lim 에 닿는 시간 [s]."""
    alpha = m["k"] / (m["rho"] * m["cp"])
    return math.pi / alpha * (m["k"] * (T_lim_C - T_start_C) / (2 * q)) ** 2


def char_depth(q, t):
    """탄화 전선 깊이 [m]: 들어온 열을 전부 가열+열분해로 흡수 (보수적)."""
    return q * t / (ABLATOR["rho"] * ABLATOR["H_eff"])


def liner_life(q, thick):
    """두께 thick 삭마 라이너 수명 [s]: (보수적, 낙관적)."""
    return (thick * ABLATOR["rho"] * ABLATOR["H_eff"] / q,
            thick * ABLATOR["rho"] * ABLATOR["Q_torch"] / q)


def case_temp(T_air, alpha_c):
    """외통 평형온도 [K]: 고온 라이너의 복사 입열 = 환형 공기 + 외기 냉각."""
    A = ASSUME
    Fv = 1 / (1 / A["eps_liner"] + 1 / alpha_c - 1)
    lo, hi = T_air, A["T_liner"]
    for _ in range(60):
        Tc = 0.5 * (lo + hi)
        net = (SIGMA * Fv * (A["T_liner"] ** 4 - Tc ** 4)
               - A["h_annulus"] * (Tc - T_air) - A["h_ext"] * (Tc - A["T0"]))
        if net > 0:
            lo = Tc
        else:
            hi = Tc
    return Tc


def hot_walls_turbojet(c, mdot):
    """터보제트 고온 정지부별 (이름, 가스온도 K, 열전달계수, 복사 열유속)."""
    A = ASSUME
    rho3 = c["p02"] / (A["R"] * c["T02"])
    G_b = rho3 * A["M_ref_comb"] * math.sqrt(A["gam_a"] * A["R"] * c["T02"])
    D_b = math.sqrt(4 * mdot / (math.pi * G_b))
    q_rad = A["eps_flame"] * SIGMA * A["T_pz"] ** 4
    g = A["gam_g"]
    Rg = A["cp_g"] * (g - 1) / g
    mfp = math.sqrt(g / Rg) * (2 / (g + 1)) ** ((g + 1) / (2 * (g - 1)))
    G_ngv = 0.9 * mfp * c["p04"] / math.sqrt(c["T04"])
    D9 = math.sqrt(4 * mdot / (math.pi * c["G9"]))
    return [
        ("연소기 라이너", A["T_pz"], h_conv(G_b, D_b, A["T_pz"], A["cp_g"], A["enh_comb"]), q_rad),
        ("NGV (터빈 정익)", c["T04"], h_conv(G_ngv, A["Dh_ngv"], c["T04"], A["cp_g"]), 0.0),
        ("배기 노즐", c["T05"], h_conv(c["G9"], D9, c["T05"], A["cp_g"]), 0.0),
    ]


def emj_system(F, PR, eta, k_cold):
    """전동 모터제트를 추력 F, 작동시간 t_run 으로 사이징."""
    A = ASSUME
    e = motorjet(PR, A["T04_emj"], eta, A["M_burner"])
    mdot = F / e["Fs_h"]
    P_shaft = mdot * e["w"]
    P_el = P_shaft / A["eta_el"]
    D_b = math.sqrt(4 * mdot / (math.pi * e["G_b"]))
    L_b = A["LD_burner"] * D_b
    h = h_conv(e["G_b"], D_b, A["T04_emj"], A["cp_g"], A["enh_comb"])
    q = h * (A["T04_emj"] - ABLATOR["T_char"]) + A["eps_flame"] * SIGMA * A["T04_emj"] ** 4
    t_lin = char_depth(q, A["t_run_s"]) + A["margin_abl"]
    area = math.pi * D_b * L_b
    m_liner = area * t_lin * ABLATOR["rho"]
    m_shell = area * A["t_shell"] * A["rho_shell"]
    m_cold = k_cold * mdot
    m_motor = P_shaft / 1000 / A["motor_kw_per_kg"]
    m_batt = max(P_el / 1000 / A["batt_kw_per_kg"],
                 P_el * A["t_run_s"] / 3600 / (A["batt_wh_per_kg"] * A["batt_usable"]))
    m_fuel = e["f"] * mdot * A["t_run_s"]
    return dict(e=e, mdot=mdot, P_shaft=P_shaft, P_el=P_el, D_b=D_b, L_b=L_b, q=q, t_lin=t_lin,
                m_liner=m_liner, m_shell=m_shell, m_cold=m_cold, m_motor=m_motor, m_batt=m_batt,
                m_fuel=m_fuel, fuel_rate=e["f"] * mdot,
                m_engine=m_liner + m_shell + m_cold + m_motor,
                m_plastic=m_liner + m_shell + m_cold)


def pulsejet_system(F):
    """밸브리스 펄스제트 (삭마 복합재 관). 경험식 기반."""
    A = ASSUME
    D_c = math.sqrt(4 * F / A["pj_thrust_per_area"] / math.pi)
    L = A["pj_L_over_D"] * D_c
    area = math.pi * 0.75 * D_c * L            # 테일파이프가 가늘어 평균 지름 0.75 D
    q_steel = (A["pj_eps"] * SIGMA * (A["pj_T_wall_steel"] ** 4 - A["T0"] ** 4)
               + A["h_ext"] * (A["pj_T_wall_steel"] - A["T0"]))
    h_in = q_steel / (A["pj_T_gas"] - A["pj_T_wall_steel"])
    q = h_in * (A["pj_T_gas"] - ABLATOR["T_char"])
    t_lin = char_depth(q, A["t_run_s"]) + A["margin_abl"]
    m_liner = area * t_lin * ABLATOR["rho"]
    m_shell = area * 0.001 * A["rho_shell"]
    fuel_rate = A["pj_tsfc"] * F / 3600
    hoop = (A["pj_p_peak"] - A["p0"]) * (D_c / 2) / A["margin_abl"] / 1e6
    return dict(D_c=D_c, L=L, area=area, h_in=h_in, q=q, t_lin=t_lin, m_liner=m_liner,
                m_shell=m_shell, m_engine=m_liner + m_shell, fuel_rate=fuel_rate,
                m_fuel=fuel_rate * A["t_run_s"], hoop=hoop,
                m_steel=area * 0.0005 * 7900)


# ====================================================================== 출력
def line(title):
    print("\n" + "=" * 92)
    print(title)
    print("=" * 92)


def C(T):
    return T - 273.15


def main():
    A = ASSUME
    plastics = [m for m in MATERIALS if m["plastic"]]
    by_name = {m["name"]: m for m in MATERIALS}
    cf30 = by_name["PEEK-CF30 사출"]
    inco = by_name["인코넬 713C (비교)"]

    # ------------------------------------------------------------ 0. 기준안
    line("0. 기준안 (사용자 미지정 -> 가정)")
    print(f"  추력급 {A['F_design']:.0f} N (비교: {', '.join('%.0f' % x for x in A['F_cases'])} N),"
          f" 작동시간 {A['t_run_s']:.0f} s, 정지 해수면, 등유")
    print("  부품의 온도/응력은 사이클(압력비, 터빈입구온도)이 정하고 크기와는 거의 무관하다.")
    print("  -> '어느 부품이 플라스틱으로 되는가'는 추력급 가정에 따라 갈리지 않는다. 추력은 공기유량에 비례.")

    # ------------------------------------------------------------ 1. 모델 검증
    line("1. 사이클 모델 검증 (금속 마이크로 터보제트 실측 제원과 비교)")
    r = turbojet(A["PR_ref"], A["T04_ref"])
    p100 = REF["P100"]
    V_p100 = 2 * p100["P_exh"] / p100["F"]
    print("                              모델(PR %.1f, TIT %.0f K)    JetCat P100-RX" % (A["PR_ref"], A["T04_ref"]))
    print(f"  비추력 (분출속도) [m/s]            {r['Fs']:5.0f}                 {V_p100:5.0f}   (배기동력 21.7 kW, 100 N 에서 역산)")
    print(f"  연료소모율 [kg/N/h]                {r['tsfc'] * 3600:5.3f}                 {p100['sfc']:5.3f}")
    print(f"  배기온도 EGT [C]                   {C(r['T05']):5.0f}                 <= {p100['EGT_max_C']}")
    D_c = r["U_c"] * 60 / (math.pi * p100["rpm"])
    print(f"  압축기 팁속도 {r['U_c']:.0f} m/s -> {p100['rpm']} rpm 이면 휠 지름 {D_c * 1000:.0f} mm")
    r4 = turbojet(REF["P400"]["PR"], A["T04_ref"])
    print(f"  [대형] 모델 PR {REF['P400']['PR']}: 비추력 {r4['Fs']:.0f} m/s, {r4['tsfc'] * 3600:.3f} kg/N/h, EGT {C(r4['T05']):.0f} C"
          f"   <->  P500-PRO: {REF['P500']['F'] / REF['P500']['mdot']:.0f} m/s, {REF['P500']['sfc']:.3f} kg/N/h, EGT <= {REF['P500']['EGT_max_C']} C")
    print("  -> 1자리 수준에서 일치. 이 모델로 온도/응력을 뽑는다.")

    # ------------------------------------------------------------ 2. 터보제트 스윕
    line("2. 터보제트: 압력비별 부위 온도/압력 (TIT %.0f K = %.0f C)" % (A["T04_hyb"], C(A["T04_hyb"])))
    print("   PR   압축기출구   팁속도   연소기압력  터빈입구  터빈출구   비추력    연료소모    자립 최소 TIT")
    print("         [C]        [m/s]     [bar]      [C]       [C]     [N/(kg/s)] [kg/N/h]      [C]")
    for PR in (1.5, 2.0, 2.2, 2.5, 2.9, 3.5, 4.0):
        c = turbojet(PR, A["T04_hyb"])
        print(f"  {PR:4.1f}    {C(c['T02']):5.0f}       {c['U_c']:5.0f}     {c['p04'] / 1e5:5.2f}     {C(c['T04']):5.0f}     {C(c['T05']):5.0f}"
              f"      {c['Fs']:5.0f}     {c['tsfc'] * 3600:5.2f}        {C(min_tit(PR)):5.0f}")
    print("  * 자립 최소 TIT: 추력이 0 이 되는 한계. 어떤 압력비에서도 고분자 융점(PEEK 343 C)보다 높다.")

    # ------------------------------------------------------------ 3. 압축기 휠
    line("3. 압축기 휠: 원심응력 vs 재료 강도 (sigma = K*rho*U^2, 요구 안전율 %.1f)" % A["SF_rotor"])
    ch = turbojet(A["PR_hyb"], A["T04_hyb"])
    cr = turbojet(A["PR_ref"], A["T04_ref"])
    print(f"  판정 온도 = 압축기 출구온도(휠 전체가 그 온도라고 본 보수적 가정).  K = {A['K_disk']} (관통 구멍 허브) / {A['K_solid']} (구멍 없는 허브)")
    print(f"  {'재료':<22s} 밀도    PR {A['PR_hyb']} ({C(ch['T02']):.0f} C, {ch['U_c']:.0f} m/s)     PR {A['PR_ref']} ({C(cr['T02']):.0f} C, {cr['U_c']:.0f} m/s)    허용 최대 PR")
    print(f"  {'':<22s}[kg/m3]  응력/강도 MPa  안전율      응력/강도 MPa  안전율     K={A['K_disk']} / K={A['K_solid']}")
    prmax = {}
    for m in MATERIALS:
        if m is inco:
            continue        # 터빈용 비교 재료 (4절)
        sf1, s1 = rotor_sf(m, ch["U_c"], C(ch["T02"]), A["K_disk"])
        sf2, s2 = rotor_sf(m, cr["U_c"], C(cr["T02"]), A["K_disk"])
        prmax[m["name"]] = (pr_max(m, A["K_disk"]), pr_max(m, A["K_solid"]))
        print(f"  {m['name']:<22s} {m['rho']:5.0f}    {s1:4.0f} / {strength(m, C(ch['T02'])):4.0f}     {sf1:4.1f}"
              f"         {s2:4.0f} / {strength(m, C(cr['T02'])):4.0f}     {sf2:4.1f}        {prmax[m['name']][0]:4.2f} / {prmax[m['name']][1]:4.2f}")
    print("  주의: 강도는 사출 시편(섬유가 인장 방향으로 정렬) 값이다. 실제 휠은 섬유 배향이 흩어져 30~50 % 낮을 수 있다")
    print("        -> 이 표의 '가능'은 FEA + 스핀 시험으로 확인해야 하는 후보라는 뜻이다.")
    print("  참고: 연속섬유 CF/PEEK 임펠러가 팁속도 500 m/s 에서 파손됐다는 제조사 자료가 있다(검증 안 된 수치).")
    print("        3D 프린팅 원심 압축기(Ultem 9085, Onyx+CF)를 파손까지 돌린 AFIT 시험도 있다(회전수는 미확인).")

    # ------------------------------------------------------------ 4. 터빈
    line("4. 터빈 휠: 고분자로 가능한가")
    for tag, c in (("금속 기준 PR %.1f" % A["PR_ref"], cr), ("하이브리드 PR %.1f" % A["PR_hyb"], ch)):
        U_t = c["U_c"] * A["Dt_over_Dc"]
        T_bl = 0.5 * (c["T04"] + c["T05"])
        s_disk = A["K_disk"] * inco["rho"] * U_t ** 2 / 1e6
        s_bl = A["K_blade"] * inco["rho"] * U_t ** 2 / 1e6
        s_bl_poly = A["K_blade"] * cf30["rho"] * U_t ** 2 / 1e6
        print(f"  {tag}: 팁속도 {U_t:.0f} m/s, 블레이드 온도 ~{C(T_bl):.0f} C")
        print(f"     인코넬 713C: 디스크 {s_disk:.0f} MPa, 블레이드 뿌리 {s_bl:.0f} MPa  vs 강도 {strength(inco, C(T_bl)):.0f} MPa @ {C(T_bl):.0f} C"
              f"  -> 안전율 {strength(inco, C(T_bl)) / s_bl:.1f} (블레이드)")
        print(f"     PEEK-CF30  : 블레이드 뿌리 {s_bl_poly:.0f} MPa  vs 강도 {strength(cf30, C(T_bl)):.0f} MPa @ {C(T_bl):.0f} C (융점 343 C 초과 -> 0)")
    print("  -> 응력이 아니라 온도에서 막힌다. 자립 최소 TIT(2절)조차 융점 위라서 '차가운 터빈'도 불가.")
    print("     터빈 휠은 금속(또는 질화규소) 필수. 플라스틱 엔진을 원하면 터빈을 없애는 쪽이 길이다.")

    # ------------------------------------------------------------ 5. 고온 정지부
    line("5. 고온 정지부: 가스에 직접 닿는 벽 (%.0f N 급 하이브리드 터보제트, PR %.1f)" % (A["F_design"], A["PR_hyb"]))
    mdot_h = A["F_design"] / ch["Fs"]
    print(f"  삭마재: 실리카/페놀릭 rho {ABLATOR['rho']:.0f}.  보수적 흡열 {ABLATOR['H_eff'] / 1e6:.1f} MJ/kg [가정],"
          f" 낙관적 {ABLATOR['Q_torch'] / 1e6:.0f} MJ/kg (8.2 MW/m2 토치 실측 {ABLATOR['lar_torch'][1] * 1e3:.2f} mm/s 에서 역산)")
    print("  부위              가스온도  열전달계수  열유속     맨 PEEK-CF 표면이   탄화 깊이     5 mm 삭마 벽: 탄화 관통 / 표면 침식")
    print("                     [C]     [W/m2K]   [MW/m2]   336 C 닿는 시간     (%3.0f s 후)    (보수적)   (토치 실측 비례환산)" % A["t_run_s"])
    walls = hot_walls_turbojet(ch, mdot_h)
    wall_q = {}
    for name, Tg, h, q_rad in walls:
        q = h * (Tg - ABLATOR["T_char"]) + q_rad
        q_cold = h * (Tg - 500.0) + q_rad
        wall_q[name] = q
        lo, hi = liner_life(q, 0.005)
        print(f"  {name:<16s} {C(Tg):5.0f}     {h:5.0f}      {q / 1e6:4.2f}        {t_to_limit(q_cold, cf30, C(ch['T02']), 336):5.1f} s"
              f"          {char_depth(q, A['t_run_s']) * 1000:5.1f} mm       {lo:4.0f} s   /   {hi / 60:3.0f} 분")
    t_vane = liner_life(wall_q["NGV (터빈 정익)"], 0.0005)[0]
    print("  -> 가스에 닿는 고분자 표면은 1초 안팎에 한계온도를 넘는다. 즉 고온부의 '플라스틱'은 전부 삭마(소모) 모드.")
    print("     수명을 정하는 것은 탄화 전선이 벽 뒷면에 닿는 시간(보수적 열). 표면 치수는 그보다 훨씬 오래 유지된다.")
    print(f"     NGV 는 두께 1 mm 급 날개가 양면에서 가열된다 -> 탄화 관통 ~{t_vane:.0f} s -> 금속/세라믹 필수.")
    print("     연소기 라이너도 30초 급이라 금속 박판이 현실적. 배기 노즐은 두께 5~10 mm 삭마재로 분 단위 가능.")
    print("\n  외통(케이스): 가스가 아니라 압축기 출구 공기에 닿지만, 안쪽 금속 라이너(%.0f C)의 복사를 받는다." % C(A["T_liner"]))
    for tag, c in (("PR %.1f" % A["PR_hyb"], ch), ("PR %.1f" % A["PR_ref"], cr)):
        Tb = case_temp(c["T02"], 0.9)
        Ts = case_temp(c["T02"], 0.1)
        print(f"     {tag}: 공기 {C(c['T02']):.0f} C.  외통 평형온도  맨 고분자(흡수율 0.9) {C(Tb):.0f} C  /  Al 박 차폐(0.1) {C(Ts):.0f} C")
    print("     한계: PEEK-CF30 HDT 336 C, PEI 190 C, 고온 SLA 레진 101 C(1.8 MPa).  -> 복사 차폐박이 있어야 플라스틱 외통이 선다.")
    hoop = (ch["p02"] - A["p0"]) * 0.055 / 0.002 / 1e6
    print(f"     내압 후프응력 (지름 110 mm, 두께 2 mm): {hoop:.0f} MPa -> 강도 문제는 없다.")

    # ------------------------------------------------------------ 6. 전동 모터제트
    line("6. 전동 모터제트: 팬/압축기를 모터로 돌리고 연소기만 붙인다 (터빈 없음, 연소기 출구 %.0f K)" % A["T04_emj"])
    print("   PR   형식   팁속도  로터안전율   냉간추력   열간추력  증강비  연소기손실   축동력    연료소모   추가추력의")
    print("               [m/s]  (PEEK-CF30)  [N/(kg/s)] [N/(kg/s)]        (승압 대비)  [W/N]    [kg/N/h]   비추력 [s]")
    for PR in (1.005, 1.02, 1.05, 1.10, 1.20, 1.30, 1.50, 2.00, 2.50):
        eta = A["eta_fan"] if PR <= 1.35 else A["eta_c"]
        e = motorjet(PR, A["T04_emj"], eta, A["M_burner"])
        sf, _ = rotor_sf(cf30, e["U"], C(e["T02"]), A["K_disk"])
        kind = "팬  " if PR <= 1.35 else "원심"
        if e["Fs_h"] <= 0:
            print(f"  {PR:5.3f}  {kind}  {e['U']:5.0f}     {min(sf, 99):5.1f}       {e['Fs_c']:5.0f}      유동 불가 (연소 손실 {e['loss'] * 100:.1f} % > 팬 승압 {(PR - 1) * 100:.1f} %)")
            continue
        aug = e["Fs_h"] / e["Fs_c"]
        isp_add = (e["Fs_h"] - e["Fs_c"]) / (e["f"] * 9.81) if aug > 1 else 0.0
        print(f"  {PR:5.3f}  {kind}  {e['U']:5.0f}     {min(sf, 99):5.1f}       {e['Fs_c']:5.0f}      {e['Fs_h']:5.0f}     {aug:4.2f}"
              f"     {e['loss'] / (PR - 1) * 100:4.0f} %      {e['w'] / e['Fs_h']:5.0f}     {e['tsfc'] * 3600:5.2f}      {isp_add:5.0f}")
    print("  * PR 1.005 는 드론의 지름 0.6 m 리프트팬(승압 ~500 Pa)에 해당: 그 팬 뒤에서는 연소기를 쓸 수 없다.")
    print("  * 팬형(PR ~1.1)은 추력이 ~2배가 되지만 추가 추력의 비추력이 로켓(200~250 s)을 조금 넘는 수준.")
    print("  * 원심형(PR 2)은 연료소모가 터보제트 수준이지만 추력 1 N 당 축동력 ~100 W 이상이 든다.")

    # ------------------------------------------------------------ 7. 펄스제트, 램제트
    line("7. 터빈도 모터도 없는 형식: 펄스제트, 램제트")
    pj = pulsejet_system(30.0)
    print("  [펄스제트, 밸브리스, 30 N 급]  회전체 없음. 관 전체가 고온부.")
    print(f"     연소실 지름 {pj['D_c'] * 1000:.0f} mm, 전체 길이 {pj['L']:.2f} m (추력/단면적 {A['pj_thrust_per_area'] / 1e3:.0f} kPa [가정])")
    print(f"     강철 벽이 {C(A['pj_T_wall_steel']):.0f} C 로 달아오르는 조건에서 역산한 내부 열전달계수 {pj['h_in']:.0f} W/m2K")
    print(f"     탄화 중인 삭마 벽의 열유속 {pj['q'] / 1e6:.2f} MW/m2 -> 탄화 속도 {char_depth(pj['q'], 60) * 1000:.1f} mm/분")
    for t in (30, 120, 300):
        d = char_depth(pj["q"], t) + A["margin_abl"]
        print(f"        {t:3d} s 작동: 벽 두께 {d * 1000:4.1f} mm, 관 질량 {pj['area'] * d * ABLATOR['rho'] + pj['m_shell']:.1f} kg"
              f"   (강철 0.5 mm 관이면 {pj['m_steel']:.1f} kg)")
    print(f"     피크 압력 {A['pj_p_peak'] / 1e5:.1f} bar 에서 후프응력 {pj['hoop']:.1f} MPa (건전층 2 mm 기준) -> 강도 여유 큼")
    print(f"     연료소모 {A['pj_tsfc']:.1f} kg/N/h (터보제트의 ~4배).  소음 매우 큼, 추력 조절 거의 불가.")
    print("\n  [램제트]  정지 추력 0. 비행속도가 만드는 램 압력으로만 작동.")
    print("     비행속도         램 압력비   비추력 [N/(kg/s)]   연료소모 [kg/N/h]")
    for M0 in (0.082, 0.3, 0.5, 0.8):
        rj = ramjet(M0, A["T04_ram"], A["M_burner_ram"])
        tag = f"{rj['Fs']:6.0f}              {rj['tsfc'] * 3600:5.2f}" if rj["Fs"] > 0 else "추력 없음 (연소 손실 > 램 압력)"
        print(f"     M {M0:5.3f} ({rj['V0']:3.0f} m/s)   {rj['pr_ram']:6.4f}      {tag}")
    print("     -> 드론 순항속도(28 m/s)에서는 성립하지 않는다. 고속 부스터가 있는 별도 기체에서만 의미.")
    print("     참고: 고체연료 램제트는 PMMA/PE 관의 안벽 자체를 연료로 태운다(연소효율 70~76 % 보고 [검색]).")
    print("           '플라스틱이 탄다'는 약점을 설계로 쓰는 형식. 정지/저속에서 쓰려면 전동 압축기와 묶어야 하며 이 조합은 미검증.")

    # ------------------------------------------------------------ 8. 종합
    line("8. 종합: 구성별 추력 / 연료 / 질량 / 작동시간 (작동시간 %.0f s 로 사이징)" % A["t_run_s"])
    m_ref = sum(p[1] for p in TJ_PARTS)
    m_hyb = sum(p[1] * p[2] for p in TJ_PARTS)
    m_pl = sum(p[1] * p[2] for p in TJ_PARTS if p[3])
    sf_h, _ = rotor_sf(cf30, ch["U_c"], C(ch["T02"]), A["K_disk"])
    print("  구성                         추력   공기유량  연료     전력    엔진질량  배터리  연료(%3.0fs)  플라스틱" % A["t_run_s"])
    print("                               [N]    [kg/s]   [g/s]    [kW]    [kg]      [kg]    [kg]         질량비")
    for F in A["F_cases"]:
        md = F / ch["Fs"]
        fr = ch["tsfc"] * F
        m_eng = A["tj_g_per_N"] / 1000 * F * m_hyb / m_ref
        print(f"  A 하이브리드 터보제트 PR{A['PR_hyb']:.1f}   {F:4.0f}    {md:5.2f}   {fr * 1000:5.1f}     -      {m_eng:5.1f}      -      {fr * A['t_run_s']:5.2f}        {m_pl / m_hyb * 100:3.0f} %")
        for tag, PR, eta, kc in (("B1 전동 모터제트 팬 PR%.2f " % A["PR_emj_fan"], A["PR_emj_fan"], A["eta_fan"], A["k_cold_fan"]),
                                 ("B2 전동 모터제트 원심 PR%.1f" % A["PR_emj_cf"], A["PR_emj_cf"], A["eta_c"], A["k_cold_cf"])):
            s = emj_system(F, PR, eta, kc)
            print(f"  {tag}   {F:4.0f}    {s['mdot']:5.2f}   {s['fuel_rate'] * 1000:5.1f}   {s['P_el'] / 1000:5.1f}    {s['m_engine']:5.1f}    {s['m_batt']:5.1f}    {s['m_fuel']:5.2f}"
                  f"        {s['m_plastic'] / s['m_engine'] * 100:3.0f} %")
        p = pulsejet_system(F)
        print(f"  C 삭마재 펄스제트            {F:4.0f}      -     {p['fuel_rate'] * 1000:5.1f}     -      {p['m_engine']:5.1f}      -      {p['m_fuel']:5.2f}        ~100 %")
        print()
    s1 = emj_system(A["F_design"], A["PR_emj_fan"], A["eta_fan"], A["k_cold_fan"])
    p1 = pulsejet_system(A["F_design"])
    noz_q = wall_q["배기 노즐"]
    print("  작동시간을 정하는 것 / 꼭 필요한 비플라스틱 부품")
    print(f"   A: 압축기 휠 안전율 {sf_h:.1f} (PEEK-CF30 사출, {C(ch['T02']):.0f} C, 크리프는 미평가) + 삭마 노즐 탄화"
          f" {char_depth(noz_q, 600) * 1000:.0f} mm/10분 -> 수 분~수십 분 (연료가 먼저 끝남)")
    print("      비플라스틱: 터빈 휠, NGV, 연소기 라이너, 축, 베어링, 복사 차폐박 (+점화기/연료관). 질량의 ~%.0f %%" % ((1 - m_pl / m_hyb) * 100))
    print(f"   B: 연소기/노즐 삭마 라이너 탄화 {char_depth(s1['q'], 60) * 1000:.1f} mm/분 (열유속 {s1['q'] / 1e6:.2f} MW/m2) -> 두께만큼 버팀."
          f" {A['t_run_s']:.0f} s 에 {s1['t_lin'] * 1000:.0f} mm 필요")
    print("      비플라스틱: 모터(구리/자석), 축/베어링, 화염유지기, 연료 노즐, 점화기. 배터리가 질량을 지배")
    print(f"   C: 관 벽 탄화 {char_depth(p1['q'], 60) * 1000:.1f} mm/분 -> {A['t_run_s']:.0f} s 에 {p1['t_lin'] * 1000:.0f} mm."
          " 벽이 깎이며 공명이 틀어지는 시점은 미검증")
    print("      비플라스틱: 점화 플러그, 연료 노즐뿐")
    print(f"\n  [참고] 금속 마이크로 터보제트: {A['tj_g_per_N']:.0f} g/N.  하이브리드는 질량이 거의 같다(x{m_hyb / m_ref:.2f}):"
          " 얇은 강판 외통을 두꺼운 플라스틱이 대체하기 때문.  이득은 무게가 아니라 제작비/제작성.")
    print("  [표의 질량 배분, 배터리/모터 밀도, 펄스제트 크기는 가정값. 1자리만 믿을 것]")

    # ------------------------------------------------------------ 9. 드론 대입
    line("9. 배경 드론(35 kg, 순항 28 m/s)에 대입하면 (참고)")
    Tc, tc = A["drone_T_cruise"], A["drone_t_cruise_s"]
    Th, th = A["drone_T_hover"], A["drone_t_hover_s"]
    fuel_c = ch["tsfc"] * Tc * tc
    batt_c = A["drone_P_cruise_el"] * tc / 3600 / (A["drone_batt_wh_per_kg"] * A["batt_usable"])
    eta_jet = Tc * A["drone_V"] / (ch["tsfc"] * Tc * A["LHV"])
    print(f"  순항 {Tc:.0f} N x {tc / 60:.0f} 분:  하이브리드 터보제트 연료 {fuel_c:.1f} kg + 엔진 {A['tj_g_per_N'] * Tc / 1000:.1f} kg"
          f"   <->  전기 {A['drone_P_cruise_el'] / 1000:.1f} kW 면 배터리 {batt_c:.1f} kg")
    print(f"     제트의 종합효율은 {eta_jet * 100:.1f} % 뿐이지만 등유 에너지밀도가 배터리의 ~70배라 질량은 비슷하거나 가볍다.")
    print(f"     단, 분출속도 {ch['Ve']:.0f} m/s 는 28 m/s 비행에 맞지 않고(추진효율 {2 * A['drone_V'] / (ch['Ve'] + A['drone_V']) * 100:.0f} %), 30 N 급은 부품효율이 더 나쁘다.")
    fuel_h = ch["tsfc"] * Th * th
    print(f"  호버 {Th:.0f} N x {th / 60:.0f} 분:  연료 {fuel_h:.1f} kg + 엔진 {A['tj_g_per_N'] * Th / 1000:.1f} kg.  배기 {C(ch['T05']):.0f} C / {ch['Ve']:.0f} m/s 가 지면을 때리고,"
          " 추력 응답이 초 단위라 자세제어용으로는 부적합.")
    e_lift = motorjet(1.005, A["T04_emj"], A["eta_fan"], A["M_burner"])
    print(f"  리프트팬 뒤 애프터버너: 팬 승압 0.5 % < 연소 손실 {e_lift['loss'] * 100:.1f} % -> 불가 (6절).")

    # ------------------------------------------------------------ 10. 판정
    line("10. 판정")
    print("  부품                 조건                                     플라스틱 가능 여부")
    print("  흡입구               상온, 무부하                             가능 (PA12 포함 아무 재료), 수명 제한 없음")
    print(f"  압축기 휠            {C(ch['T02']):.0f} C, {ch['U_c']:.0f} m/s (PR {A['PR_hyb']})              PEEK-CF30 사출재로 가능: PR <= {prmax['PEEK-CF30 사출'][0]:.1f} (구멍 없는 허브면 {prmax['PEEK-CF30 사출'][1]:.1f})")
    print(f"                                                                그 외(압출봉 가공, 프린팅, 무충전)는 PR <= {min(prmax[m['name']][0] for m in plastics if 'CF30 사출' not in m['name']):.1f}~"
          f"{max(prmax[m['name']][0] for m in plastics if 'CF30 사출' not in m['name']):.1f}")
    print(f"  디퓨저/압축기 커버   {C(ch['T02']):.0f} C 공기, {ch['p02'] / 1e5:.1f} bar                     가능 (PEEK-CF, PEI), 연속")
    print("  외통                 공기 + 라이너 복사                       가능, 단 Al 박 복사 차폐 필수 (5절)")
    print("  배기 노즐            %3.0f C 가스                               삭마재로 분 단위 가능 (소모품)" % C(ch["T05"]))
    print("  연소기 라이너        ~%4.0f C 화염                             삭마재 5 mm 로 ~%.0f 초 -> 금속 박판 필요" % (C(A["T_pz"]), liner_life(wall_q["연소기 라이너"], 0.005)[0]))
    print("  NGV                  %3.0f C, 얇은 날개                         불가 (수 초) -> 금속/세라믹" % C(ch["T04"]))
    print("  터빈 휠              ~%3.0f C + 원심응력                        불가 -> 금속/세라믹 필수" % C(0.5 * (ch["T04"] + ch["T05"])))
    print("  축, 베어링           10만 rpm 급                              불가 -> 강/세라믹")

    line("출처")
    for s in SOURCES:
        print("  " + s)
    print("\n  재료별 메모")
    for m in MATERIALS:
        print(f"  - {m['name']}: {m['note']}")


if __name__ == "__main__":
    main()
