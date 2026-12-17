# -*- coding: utf-8 -*-
"""비행 제어기 + 임무 상태기계.

모드:  GROUND -> TAKEOFF -> HOVER -> ACCEL -> CRUISE -> DECEL -> HOVER -> LAND -> DONE

양력 모드(TAKEOFF/HOVER/ACCEL/DECEL/LAND)의 핵심 아이디어
  - 하부 슬레이트 제트가 내야 할 힘 벡터(전방, 상방)를 먼저 구한다.
    (필요 가속도) x 질량 - (날개, 흡입 항력, 다른 노즐이 이미 내는 힘)
  - 그 벡터의 방향 = 슬레이트 편향각 th_L, 크기 = 슬레이트 추력 T_L.
  - 팬 출력은 플레넘 압력을 맞추고, 슬레이트 개도 A_L 이 T_L 을 맞춘다.
    호버에서는 A_L 이 완전 개방이라 압력(=출력)이 곧 양력이고,
    가속 천이에서는 압력을 일부러 높게 유지해 후방 노즐 추력을 얻고 A_L 을 줄여 간다.
    날개가 무게를 다 받으면 A_L 이 저절로 0 이 되고 순항으로 넘어간다.
자세 제어: 조종면을 먼저 쓰고, 모자란 모멘트를 분사 노즐(후미/날개)에 배분한다.
"""
import math

from .vehicle import G, D2R
from .mathutil import clamp, ramp, wrap_pi, cross
from . import propulsion, aero

HALF_PI = math.pi / 2


class Controller:
    # ---- 천이 스케줄 ----
    V_A, V_B = 6.0, 20.0        # 천이 변수 lam 이 0 -> 1 로 가는 대기속도 구간
    V_CONV = 26.5               # 이 속도면 무조건 순항 전환
    TH_TR = 6.0 * D2R           # 천이 중 피치 자세 (실속 12.5도에 돌풍 여유를 둔 값)
    ALPHA_LIM = 10.0 * D2R      # 받음각 보호 한계
    P_ACC = 1100.0              # 가속 천이 시 플레넘 압력 목표 [Pa]
    P_CAP = 1450.0
    A_ACC, A_DEC = 1.5, 3.0     # 목표 가속/감속 [m/s2]
    # ---- 노즐 기준 개도 ----
    A_T_NOM = 0.020
    A_W_NOM = 0.008
    A_W_CRUISE = 0.004
    P_TRIM = 2400.0             # 순항 출력 초기 추정 [W]

    def __init__(self, veh, plan):
        self.veh, self.plan = veh, plan
        self.mode = "GROUND"
        self.t_mode = 0.0
        self.mode_times = {"GROUND": 0.0}
        self.events = [(0.0, "GROUND")]
        self.failed = None
        self.dbg = {}
        self.hold_n = self.hold_e = 0.0
        self.psi_cmd = math.radians(plan["heading"])
        self.h_cmd = 0.0
        self.vz_cmd = 0.0
        self.phi_cmd = 0.0
        self.i_vz = self.i_p = self.i_ph = self.i_th = self.i_r = self.i_V = self.i_h = 0.0
        self.th_ff = 4.5 * D2R
        self.p_f = 0.0
        self.A_L_cmd = veh.A_f
        self.timer = 0.0
        self.leg = 0
        self.t_leg = 0.0
        self.decel_pending = False
        self.landing = False
        self.airplane_lat = False

    # ------------------------------------------------------------------ 모드 전환
    def _enter(self, mode, t, s):
        self.mode, self.t_mode, self.timer = mode, 0.0, 0.0
        self.mode_times[mode] = t
        self.events.append((t, mode))
        if mode == "TAKEOFF":
            self.hold_n, self.hold_e = s["pn"], s["pe"]
            self.h_cmd = self.plan["h_hover"]
        elif mode == "HOVER" and self.landing:
            self.hold_n, self.hold_e = s["pn"], s["pe"]
        elif mode == "ACCEL":
            self.hold_n, self.hold_e = s["pn"], s["pe"]
        elif mode == "CRUISE":
            eV = self.plan["V_cruise"] - s["Va"]
            self.i_V = clamp(s["prop"].P_shaft - self.P_TRIM - 900.0 * eV, -5000.0, 8000.0)
            self.th_ff, self.i_h = s["theta"], 0.0
            self.vz_cmd, self.phi_cmd = -s["vd"], s["phi"]
            self.leg, self.t_leg = 0, 0.0
        elif mode == "DECEL":
            self.hold_n, self.hold_e = s["pn"], s["pe"]
            self.psi_cmd = math.radians(self.plan["legs"][-1]["heading"])
            self.i_vz, self.i_p = 0.0, 0.0
            self.vz_cmd = -s["vd"]
            self.landing = True

    def _transitions(self, t, s, dt):
        m, pl = self.mode, self.plan
        self.t_mode += dt
        u_air = s["vr"][0]
        if m == "GROUND":
            if t >= pl.get("t_start", 1.0):
                self._enter("TAKEOFF", t, s)
        elif m == "TAKEOFF":
            if abs(pl["h_hover"] - s["h"]) < 0.5 and abs(s["vd"]) < 0.4:
                self._enter("HOVER", t, s)
        elif m == "HOVER":
            if self.t_mode >= (pl["t_hover_end"] if self.landing else pl["t_hover"]):
                if not pl["legs"]:                 # 순항 구간이 없으면 호버 후 바로 착륙
                    self.landing = True
                self._enter("LAND" if self.landing else "ACCEL", t, s)
        elif m == "ACCEL":
            wingborne = self.A_L_cmd < 0.05 * self.veh.A_f and u_air > 22.0
            self.timer = self.timer + dt if wingborne else 0.0
            if u_air >= self.V_CONV or self.timer > 0.4:
                self._enter("CRUISE", t, s)
        elif m == "CRUISE":
            self.t_leg += dt
            legs = pl["legs"]
            if not self.decel_pending and self.t_leg >= legs[self.leg]["T"]:
                if self.leg + 1 < len(legs):
                    self.leg, self.t_leg = self.leg + 1, 0.0
                else:
                    self.decel_pending = True
            if self.decel_pending and s["Va"] <= self.V_CONV - 0.5:
                self._enter("DECEL", t, s)
        elif m == "DECEL":
            if math.hypot(s["vn"], s["ve"]) < 1.0:
                self._enter("HOVER", t, s)
        elif m == "LAND":
            self.timer = self.timer + dt if s["on_ground"] else 0.0
            if self.timer > 0.5:
                self._enter("DONE", t, s)

    # ------------------------------------------------------------------ 진입점
    def update(self, t, s, dt):
        self._transitions(t, s, dt)
        if self.mode in ("GROUND", "DONE"):
            return self._idle()
        if self.mode == "CRUISE":
            return self._cruise(s, dt)
        return self._lift(s, dt)

    def _idle(self):
        return dict(P=0.0, A_L=self.veh.A_f, th_L=0.0, A_T=self.A_T_NOM, gam_T=HALF_PI,
                    del_T=0.0, A_WL=self.A_W_NOM, A_WR=self.A_W_NOM, gam_W=HALF_PI,
                    s_front=0.0, de=0.0, da=0.0, dr=0.0)

    # ------------------------------------------------------------------ 자세 루프
    def _known_moments(self, s, airplane):
        """모델로 미리 아는 외란 모멘트: 슬레이트 제트, 흡입 운동량 항력, 팬 반토크, 정적 공력.
        자세 루프에서 앞먹임으로 상쇄한다 (현재는 모델 오차 없음을 가정)."""
        v, a, pr = self.veh, s["act"], s["prop"]
        sf = a.s_front
        r_in = tuple((1 - sf) * v.r_top[i] + sf * v.r_front[i] for i in range(3))
        m1, m2 = cross(v.r_exit, pr.F_L), cross(r_in, pr.F_ram)
        ae0 = aero.forces(v, s["vr"], (0.0, 0.0, 0.0), 0.0, 0.0, 0.0, a.A_L / v.A_f, 1 - sf)
        Mz = m1[2] + m2[2] - v.fan_dir * v.torque_residual * pr.P_shaft / max(s["fan_om"], 50.0)
        if not airplane:                   # 방위 유지 때만 풍향 안정 모멘트를 상쇄
            Mz += ae0.M[2]
        return m1[0] + m2[0] + ae0.M[0], m1[1] + m2[1] + ae0.M[1], Mz

    def _attitude(self, s, phi_d, th_d, airplane, dt):
        v = self.veh
        phi, th = s["phi"], s["theta"]
        p, q, r = s["p"], s["q"], s["r"]
        sph, cph = math.sin(phi), math.cos(phi)
        phi_dot = p + math.tan(th) * (q * sph + r * cph)
        th_dot = q * cph - r * sph
        e_ph, e_th = phi_d - phi, th_d - th
        free = not s["on_ground"]
        if free:
            self.i_ph = clamp(self.i_ph + v.Ixx * 40.0 * e_ph * dt, -15.0, 15.0)
            self.i_th = clamp(self.i_th + v.Iyy * 60.0 * e_th * dt, -45.0, 45.0)
        # 고유진동수 8 rad/s, 감쇠비 0.8
        L = v.Ixx * (64.0 * e_ph - 12.8 * phi_dot) + self.i_ph
        M = v.Iyy * (64.0 * e_th - 12.8 * th_dot) + self.i_th
        if airplane:                       # 선회 조화: 옆미끄럼 0, 요율 = g tan(phi) / V
            r_c = G * math.tan(phi) / max(s["Va"], 10.0)
            N = v.Izz * (4.0 * (r_c - r) + 3.0 * s["beta"])
        else:                              # 기수 방위 유지
            e_ps = wrap_pi(self.psi_cmd - s["psi"])
            r_c = clamp(1.5 * e_ps, -0.6, 0.6)
            if free:
                self.i_r = clamp(self.i_r + v.Izz * 2.0 * e_ps * dt, -8.0, 8.0)
            N = v.Izz * 4.0 * (r_c - r) + self.i_r
        dL, dM, dN = self._known_moments(s, airplane)
        self.dbg["phi_d"], self.dbg["th_d"] = phi_d, th_d
        return L - dL, M - dM, N - dN

    # ------------------------------------------------------------------ 모멘트 배분
    def _allocate(self, s, L, M, N, jets, swivel=False, A_T_s=0.0, A_W0=0.0):
        v, a, pr, qbar = self.veh, s["act"], s["prop"], s["qbar"]
        dmax = 0.8 * v.d_surf_max
        eff = aero.control_eff(v, s["alpha"])
        de = da = dr = 0.0
        if jets:                           # 날개 노즐이 이미 내는 기수 내림 모멘트는 요구에서 뺀다
            M -= v.r_wl[0] * (pr.TWL + pr.TWR) * math.sin(a.gam_W)
        # 조종면 우선. 동압이 낮을 때는 몫을 줄여 헛되이 끝까지 꺾이지 않게 한다.
        k_s = ramp(qbar * eff, 40.0, 150.0) if jets else 1.0
        if qbar * eff > 15.0:
            qSb, qSc = qbar * v.S * v.b * eff, qbar * v.S * v.c * eff
            da = clamp(k_s * L / (qSb * v.Clda), -dmax, dmax); L -= da * qSb * v.Clda
            de = clamp(k_s * M / (qSc * v.Cmde), -dmax, dmax); M -= de * qSc * v.Cmde
            dr = clamp(k_s * N / (qSb * v.Cndr), -dmax, dmax); N -= dr * qSb * v.Cndr
        out = dict(de=de, da=da, dr=dr)
        if not jets:
            self.dbg["unmet"] = (abs(L), abs(M), abs(N))
            return out
        lT, yW = -v.r_tail[0], v.r_wr[1]
        tT, tW = pr.tT, 0.5 * (pr.tWL + pr.tWR)
        # 피치: 후미 노즐의 하방 분사력 (꼬리를 들어 기수를 내린다).
        if tT > 20.0:
            F_dem = -M / lT
            A_T = clamp(max(A_T_s, F_dem / tT), 0.0, v.A_T_max)
            gam_T = HALF_PI
            if swivel:
                gam_T = math.asin(clamp(F_dem / (tT * max(A_T, 1e-4)), 0.0, 1.0))
                # 면적은 실제 노즐 각도를 따라가며 연다. 각도보다 먼저 열리면 꼬리가 들린다.
                A_T = min(A_T, (max(F_dem, 0.0) + 2.0 / lT) / (tT * max(math.sin(a.gam_T), 1e-3)))
            unmet_M = abs(F_dem - tT * A_T * math.sin(gam_T)) * lT
        else:
            A_T, gam_T = max(A_T_s, self.A_T_NOM), HALF_PI
            unmet_M = abs(M)
        # 롤: 좌우 날개 노즐 개도 차
        sg = math.sin(a.gam_W)
        dA = L / (2 * yW * tW * sg) if (tW > 20.0 and sg > 0.25) else 0.0
        A_WL = clamp(A_W0 + dA, 0.0, v.A_W_max)
        A_WR = clamp(A_W0 - dA, 0.0, v.A_W_max)
        unmet_L = abs(L - yW * tW * sg * (A_WL - A_WR))
        # 요: 후미 노즐 좌우 편향
        T_T = tT * a.A_T
        sd = math.sin(v.del_T_max)
        del_T = math.asin(clamp(N / (lT * T_T), -sd, sd)) if T_T > 1.0 else 0.0
        unmet_N = abs(N - lT * T_T * math.sin(del_T))
        # 조종면과 분사로도 채우지 못한 모멘트 요구 [N m] (롤, 피치, 요)
        self.dbg["unmet"] = (unmet_L, unmet_M, unmet_N)
        out.update(A_T=A_T, gam_T=gam_T, del_T=del_T, A_WL=A_WL, A_WR=A_WR)
        return out

    # ------------------------------------------------------------------ 양력 모드
    def _lift(self, s, dt):
        v, a, pr, mode = self.veh, s["act"], s["prop"], self.mode
        phi, th = s["phi"], s["theta"]
        sph, cph, sth, cth = math.sin(phi), math.cos(phi), math.sin(th), math.cos(th)
        u_air = max(0.0, s["vr"][0])
        lam = ramp(u_air, self.V_A, self.V_B)
        accel = mode == "ACCEL"
        on_g = s["on_ground"]

        # 경로 좌표계 (psi_cmd 방향 = 전방)
        cpc, spc = math.cos(self.psi_cmd), math.sin(self.psi_cmd)
        dn, de_ = self.hold_n - s["pn"], self.hold_e - s["pe"]
        ex, ey = dn * cpc + de_ * spc, -dn * spc + de_ * cpc
        vx, vy = s["vn"] * cpc + s["ve"] * spc, -s["vn"] * spc + s["ve"] * cpc
        h, vz = s["h"], -s["vd"]

        # --- 수직: 고도 -> 상승률 -> 상방 가속도
        if mode == "TAKEOFF":
            vz_t = clamp(1.0 * (self.h_cmd - h), -1.0, self.plan.get("climb", 1.5))
        elif mode == "LAND":
            vz_t = -1.0 if h > 3.0 else (-0.4 if h > 0.8 else -0.25)
        else:
            vz_t = clamp(1.0 * (self.h_cmd - h), -1.5, 1.5)
        self.vz_cmd += clamp(vz_t - self.vz_cmd, -1.5 * dt, 1.5 * dt)
        e_vz = self.vz_cmd - vz
        if not on_g:
            self.i_vz = clamp(self.i_vz + 1.0 * e_vz * dt, -2.0, 2.0)
        a_up = clamp(2.0 * e_vz + self.i_vz, -3.0, 2.0)

        # --- 전후: 목표 가속도
        if accel:
            a_f = self.A_ACC
        elif mode == "DECEL":
            a_f = clamp(0.6 * (0.0 - vx), -self.A_DEC, 1.0)
        else:
            a_f = clamp(1.2 * (clamp(0.5 * ex, -3.0, 3.0) - vx), -2.0, 2.0)

        # --- 좌우: 횡오차 -> 뱅크각
        was_airplane = self.airplane_lat
        if u_air > 13.0:
            self.airplane_lat = True
        elif u_air < 11.0:
            self.airplane_lat = False
        if was_airplane and not self.airplane_lat:     # 방위 유지로 돌아올 때는 지금 기수가 기준
            self.psi_cmd, self.i_r = s["psi"], 0.0
        phi_lim = (10.0 if self.airplane_lat else 20.0) * D2R
        if mode == "DECEL":
            ey = 0.0                       # 감속 중에는 횡속도만 죽인다
        phi_d = clamp(1.2 * (clamp(0.5 * ey, -3.0, 3.0) - vy) / G, -phi_lim, phi_lim)
        th_d = self.TH_TR * ramp(u_air, 3.0, 10.0)
        if u_air > 8.0:                    # 돌풍으로 받음각이 커지면 기수를 낮춘다
            th_d = min(th_d, th - s["alpha"] + self.ALPHA_LIM)

        # --- 저속에서는 기수를 상대풍 쪽으로 돌린다 (측풍을 정풍으로 바꿔 롤 부담을 없앰)
        if (self.plan.get("weathervane", True) and not self.airplane_lat and not on_g
                and mode in ("TAKEOFF", "HOVER", "LAND", "DECEL")):
            vr = s["vr"]
            if math.hypot(vr[0], vr[1]) > 3.0:
                self.psi_cmd = wrap_pi(self.psi_cmd + clamp(0.5 * math.atan2(vr[1], vr[0]), -0.3, 0.3) * dt)

        # --- 하부 슬레이트가 내야 할 힘 (전방, 상방)
        def up(F):
            return F[0] * sth - F[1] * sph * cth - F[2] * cph * cth

        def fwd(F):
            return F[0] * cth + F[1] * sph * sth + F[2] * cph * sth

        others = (s["F_aero"], pr.F_ram, pr.F_T, pr.F_W)
        Fz = max(0.0, v.m * (G + a_up) - sum(up(F) for F in others))
        Fx = v.m * a_f - sum(fwd(F) for F in others)
        th_L = clamp(th + math.atan2(Fx, max(Fz, 20.0)), v.th_L_min, v.th_L_max)
        # 지면 근처에서는 흡착으로 잃는 만큼 미리 더 낸다 (전파고도계 필요)
        k_sd = 1.0 - propulsion.suckdown_frac(v, h, a.A_L)
        T_L = Fz / (max(0.35, math.cos(th_L - th) * cph) * k_sd)

        # --- 압력 목표와 슬레이트 개도
        K_L = v.K_L0 + v.K_Lv * math.sin(th_L) ** 2
        p_need = T_L * (1 + K_L) / (2 * v.A_f)
        # 가속: 일찍 고압으로 올려 후방 노즐 추력을 얻는다.
        # 감속: 고속에서는 압력을 높여 유량(=흡입 항력)이 과하지 않게 한다.
        if accel:
            p_sched = self.P_ACC * ramp(lam, 0.10, 0.45)
        elif mode == "DECEL":
            p_sched = 300.0 + 600.0 * ramp(u_air, 8.0, 20.0)
        else:
            p_sched = 0.0
        p_min = 300.0 if mode in ("ACCEL", "DECEL") else 150.0
        p_tgt = min(max(p_need, p_sched, p_min), self.P_CAP)
        self.p_f += (pr.p - self.p_f) * min(1.0, dt / 0.05)
        p_use = max(0.5 * (self.p_f + p_tgt), 30.0)
        A_L = clamp(T_L * (1 + K_L) / (2 * p_use), 0.0, v.A_f)
        self.A_L_cmd = A_L

        P_ff = propulsion.power_for_pressure(v, a, s["vr"], p_tgt)
        e_p = p_tgt - pr.p
        if not on_g:
            self.i_p = clamp(self.i_p + 30.0 * e_p * dt, -3000.0, 3000.0)
        P_cmd = clamp(P_ff + 8.0 * e_p + self.i_p, 0.0, v.P_max)

        # --- 노즐 스케줄: 가속 천이에서만 후방으로 돌린다
        f_sw = ramp(lam, 0.20, 0.45) if accel else 0.0
        gam_W = HALF_PI * (1 - f_sw)
        A_W0 = self.A_W_NOM + (v.A_W_max - self.A_W_NOM) * f_sw
        A_T_s = (self.A_T_NOM + 0.025 * f_sw) if f_sw > 0 else 0.0

        L, M, N = self._attitude(s, phi_d, th_d, self.airplane_lat, dt)
        al = self._allocate(s, L, M, N, True, swivel=f_sw > 0, A_T_s=A_T_s, A_W0=A_W0)
        cmd = dict(P=P_cmd, A_L=A_L, th_L=th_L, gam_W=gam_W, s_front=0.0)
        cmd.update(al)
        return cmd

    # ------------------------------------------------------------------ 순항
    def _cruise(self, s, dt):
        v, pl = self.veh, self.plan
        leg = pl["legs"][self.leg]
        Va = s["Va"]
        V_cmd = (self.V_CONV - 1.5) if self.decel_pending else pl["V_cruise"]
        eV = V_cmd - Va
        self.i_V = clamp(self.i_V + 250.0 * eV * dt, -5000.0, 8000.0)
        P_cmd = clamp(self.P_TRIM + 900.0 * eV + self.i_V, 150.0, 12000.0)
        A_T = 0.020 + 0.025 * ramp(P_cmd, 3000.0, 8000.0)      # 큰 추력이 필요하면 노즐을 연다

        self.h_cmd = leg.get("h", self.h_cmd)
        vz = -s["vd"]
        vz_t = clamp(0.4 * (self.h_cmd - s["h"]), -3.0, 3.0)
        self.vz_cmd += clamp(vz_t - self.vz_cmd, -1.0 * dt, 1.0 * dt)      # 상승률 명령 완만하게
        e = self.vz_cmd - vz
        self.i_h = clamp(self.i_h + 0.03 * e * dt, -0.15, 0.15)
        th_max = min(13.0 * D2R, s["theta"] - s["alpha"] + 11.0 * D2R)   # 실속 보호
        th_d = clamp(self.th_ff + 0.05 * e + self.i_h, -8.0 * D2R, th_max)

        gs = math.hypot(s["vn"], s["ve"])
        chi = math.atan2(s["ve"], s["vn"]) if gs > 5.0 else s["psi"]
        e_chi = wrap_pi(math.radians(leg["heading"]) - chi)
        phi_t = clamp(math.atan(0.5 * e_chi * Va / G), -30.0 * D2R, 30.0 * D2R)
        self.phi_cmd += clamp(phi_t - self.phi_cmd, -25.0 * D2R * dt, 25.0 * D2R * dt)
        phi_d = self.phi_cmd

        L, M, N = self._attitude(s, phi_d, th_d, True, dt)
        al = self._allocate(s, L, M, N, False)
        cmd = dict(P=P_cmd, A_L=0.0, th_L=0.0, A_T=A_T, gam_T=0.0, del_T=0.0,
                   A_WL=self.A_W_CRUISE, A_WR=self.A_W_CRUISE, gam_W=0.0, s_front=1.0)
        cmd.update(al)
        return cmd
