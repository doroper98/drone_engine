# -*- coding: utf-8 -*-
"""설계 결과(2~4단계)를 시뮬레이터 Vehicle 로 묶는다.

    from design.vehicle_v1 import make_vehicle
    veh, info = make_vehicle()          # 4단계 기본 팩
    veh, info = make_vehicle(n_par=4)   # 다른 병렬 수
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from sim.vehicle import Vehicle  # noqa: E402
from design import mass_budget as mb  # noqa: E402

# 셀: Molicel INR21700-P45B 데이터시트 (4.5 Ah, 3.6 V, 16.2 Wh, 70 g, 45 A 연속, DC 15 mΩ @50 % SOC)
CELL = dict(name="Molicel P45B", Ah=4.5, V=3.6, Wh=16.2, m=0.070, I_cont=45.0, R_dc=0.015)
N_SER = 24
CELL_MASS_FRAC = 0.80        # 팩 질량 중 셀 비율 (BMS, 버스바, 케이스, 방열 패드, 난연 격벽)
N_PAR_DEFAULT = 8            # 4·5단계 선택 (powertrain.md, revalidation.md)
DCD0_WING_DUCT = 0.004       # 3단계: 날개 아래 덕트 관로의 항력 증가


def pack(n_par):
    n = N_SER * n_par
    m_cells = n * CELL["m"]
    return dict(n_par=n_par, cells=n, m_cells=m_cells, m=m_cells / CELL_MASS_FRAC,
                Wh=n * CELL["Wh"], Ah=n_par * CELL["Ah"], V=N_SER * CELL["V"],
                R=N_SER * CELL["R_dc"] / n_par)


def make_vehicle(n_par=N_PAR_DEFAULT, m_payload=10.0, **extra):
    pk = pack(n_par)
    res = mb.solve(m_batt=pk["m"], m_payload=m_payload)
    props = mb.mass_props(res["items"])
    M, cg, I, _ = props
    ov = mb.vehicle_overrides(res, dict(M=M, cg=cg, I=I))
    ov.update(CD0=Vehicle.CD0 + DCD0_WING_DUCT, batt_Wh=round(pk["Wh"], 0),
              mdot_ref=round(10.7 * (M / 35.0) ** 0.5, 2))
    ov.update(extra)
    veh = Vehicle(**ov)
    return veh, dict(pack=pk, mass=res, overrides=ov, cg=cg)
