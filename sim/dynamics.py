# -*- coding: utf-8 -*-
"""6자유도 강체 운동방정식 + 액추에이터 + 지면 + 기록.

상태 x = [pn, pe, pd, u, v, w, q0, q1, q2, q3, p, q, r]
  위치는 NED, 속도와 각속도는 기체축, 자세는 쿼터니언(기체 -> NED).
팬 로터의 각운동량(자이로 효과)과 회전수 변화에 따른 반작용 토크를 포함한다.
"""
import math

from .vehicle import RHO, G
from .mathutil import clamp, quat_to_R, R_apply, RT_apply, quat_from_euler, euler_from_R
from . import propulsion, aero

# 이름: (시정수 [s], 속도 제한 [/s], 하한, 상한) — 상하한은 기체 값으로 채운다
_ACT_SPEC = {
    "P":       (0.10, 60000.0),
    "A_L":     (0.06, None),
    "th_L":    (0.06, math.radians(120)),
    "A_T":     (0.04, 0.30),
    "gam_T":   (0.08, math.radians(120)),
    "del_T":   (0.05, math.radians(200)),
    "A_WL":    (0.04, 0.10),
    "A_WR":    (0.04, 0.10),
    "gam_W":   (0.08, math.radians(90)),
    "s_front": (0.10, 1.0),
    "de":      (0.04, math.radians(300)),
    "da":      (0.04, math.radians(300)),
    "dr":      (0.04, math.radians(300)),
}


class Sim:
    def __init__(self, veh, controller, wind, dt=0.005, ctrl_div=2, log_div=4):
        self.veh, self.ctrl, self.wind = veh, controller, wind
        self.dt, self.ctrl_div, self.log_div = dt, ctrl_div, log_div
        v = veh
        hp = math.pi / 2
        self.limits = {
            "P": (0.0, v.P_max), "A_L": (0.0, v.A_f), "th_L": (v.th_L_min, v.th_L_max),
            "A_T": (0.0, v.A_T_max), "gam_T": (0.0, hp), "del_T": (-v.del_T_max, v.del_T_max),
            "A_WL": (0.0, v.A_W_max), "A_WR": (0.0, v.A_W_max), "gam_W": (0.0, hp),
            "s_front": (0.0, 1.0), "de": (-v.d_surf_max, v.d_surf_max),
            "da": (-v.d_surf_max, v.d_surf_max), "dr": (-v.d_surf_max, v.d_surf_max),
        }
        self.rates = {k: (s[1] if s[1] is not None else v.A_f / 0.5) for k, s in _ACT_SPEC.items()}
        self.act = propulsion.Act(veh)
        self.cmd = {k: getattr(self.act, k) for k in _ACT_SPEC}
        q = quat_from_euler(0.0, 0.0, math.radians(controller.plan["heading"]))
        self.x = [0.0, 0.0, veh.gear_defl, 0.0, 0.0, 0.0, q[0], q[1], q[2], q[3], 0.0, 0.0, 0.0]
        self.t = 0.0
        self.k = 0
        self.fan_om = 100.0
        self.fan_om_dot = 0.0
        self.E_Wh = 0.0
        self.wind_ned = (0.0, 0.0, 0.0)
        self.log = {}
        _, self.info = self._deriv(self.x, True)

    # ------------------------------------------------------------------ 운동방정식
    def _deriv(self, x, want_info=False):
        veh, a = self.veh, self.act
        pn, pe, pd, u, v, w, q0, q1, q2, q3, p, q, r = x
        R = quat_to_R(q0, q1, q2, q3)
        wb = RT_apply(R, self.wind_ned)
        vr = (u - wb[0], v - wb[1], w - wb[2])

        pr = propulsion.solve(veh, a, vr)
        ae = aero.forces(veh, vr, (p, q, r), a.de, a.da, a.dr, a.A_L / veh.A_f, 1 - a.s_front)
        Fx, Fy, Fz = pr.F[0] + ae.F[0], pr.F[1] + ae.F[1], pr.F[2] + ae.F[2]
        Mx, My, Mz = pr.M[0] + ae.M[0], pr.M[1] + ae.M[1], pr.M[2] + ae.M[2]

        # 스테이터가 못 잡은 팬 반토크
        Mz -= veh.fan_dir * veh.torque_residual * pr.P_shaft / max(self.fan_om, 50.0)

        # 지면 근처 흡착(suckdown): Wyatt 상관식, 하방 제트의 양력 손실
        h = -pd
        F_sd = 0.0
        if pr.TL > 1.0:
            F_sd = propulsion.suckdown_frac(veh, h, a.A_L) * pr.TL * math.cos(a.th_L)
            Fx += R[2][0] * F_sd; Fy += R[2][1] * F_sd; Fz += R[2][2] * F_sd

        # 지면 반력
        N = 0.0
        if h < 0.0:
            vn_, ve_, vd_ = R_apply(R, (u, v, w))
            N = max(0.0, -veh.k_gear * h + veh.c_gear * vd_)
            fg = (-veh.gear_mu * N * math.tanh(vn_ / 0.1),
                  -veh.gear_mu * N * math.tanh(ve_ / 0.1), -N)
            fb = RT_apply(R, fg)
            Fx += fb[0]; Fy += fb[1]; Fz += fb[2]
            sc = min(1.0, N / (veh.m * G))
            phi, th, _ = euler_from_R(R)
            Mx -= sc * (veh.gear_k_att * phi + veh.gear_c_att * p)
            My -= sc * (veh.gear_k_att * th + veh.gear_c_att * q)
            Mz -= sc * veh.gear_c_att * r

        m = veh.m
        du = Fx / m + R[2][0] * G - (q * w - r * v)
        dv = Fy / m + R[2][1] * G - (r * u - p * w)
        dw = Fz / m + R[2][2] * G - (p * v - q * u)

        Hx, Hy = veh.Ixx * p, veh.Iyy * q
        Hz = veh.Izz * r + veh.fan_dir * veh.I_fan * self.fan_om
        dp_ = (Mx - (q * Hz - r * Hy)) / veh.Ixx
        dq_ = (My - (r * Hx - p * Hz)) / veh.Iyy
        dr_ = (Mz - (p * Hy - q * Hx) - veh.fan_dir * veh.I_fan * self.fan_om_dot) / veh.Izz

        vn, ve, vd = R_apply(R, (u, v, w))
        dx = [vn, ve, vd, du, dv, dw,
              -0.5 * (q1 * p + q2 * q + q3 * r),
              0.5 * (q0 * p + q2 * r - q3 * q),
              0.5 * (q0 * q - q1 * r + q3 * p),
              0.5 * (q0 * r + q1 * q - q2 * p),
              dp_, dq_, dr_]
        if not want_info:
            return dx
        phi, th, psi = euler_from_R(R)
        info = dict(pr=pr, ae=ae, R=R, vr=vr, vned=(vn, ve, vd), phi=phi, theta=th, psi=psi,
                    N=N, F_sd=F_sd)
        return dx, info

    # ------------------------------------------------------------------ 한 스텝
    def sensors(self):
        """제어기가 보는 값. 현재는 오차 없는 완전 상태 궤환 (센서/추정기 모델은 아직 없음)."""
        x, i = self.x, self.info
        ae = i["ae"]
        return dict(
            t=self.t, pn=x[0], pe=x[1], h=-x[2],
            vn=i["vned"][0], ve=i["vned"][1], vd=i["vned"][2],
            phi=i["phi"], theta=i["theta"], psi=i["psi"], p=x[10], q=x[11], r=x[12],
            vr=i["vr"], Va=ae.Va, alpha=ae.alpha, beta=ae.beta, qbar=ae.qbar,
            F_aero=ae.F, prop=i["pr"], act=self.act, on_ground=(i["N"] > 1.0),
            fan_om=self.fan_om,
        )

    def _move_actuators(self, dt):
        a = self.act
        for name, (tau, _) in _ACT_SPEC.items():
            lo, hi = self.limits[name]
            c = clamp(self.cmd[name], lo, hi)
            xv = getattr(a, name)
            step = (c - xv) * dt / (tau + dt)
            lim = self.rates[name] * dt
            setattr(a, name, xv + clamp(step, -lim, lim))

    def step(self):
        veh, dt = self.veh, self.dt
        self.wind_ned = self.wind.update(self.t, dt, self.info["ae"].Va, self.ctrl.mode_times)
        if self.k % self.ctrl_div == 0:
            self.cmd = self.ctrl.update(self.t, self.sensors(), dt * self.ctrl_div)
        self._move_actuators(dt)

        dp_fan = self.info["pr"].dp
        om_t = clamp(math.sqrt(max(dp_fan, 30.0) / (RHO * veh.psi_tip)) / (veh.fan_D / 2), 80.0, 450.0)
        self.fan_om_dot = (om_t - self.fan_om) / veh.tau_fan

        x = self.x
        k1, self.info = self._deriv(x, True)
        k2 = self._deriv([x[i] + 0.5 * dt * k1[i] for i in range(13)])
        k3 = self._deriv([x[i] + 0.5 * dt * k2[i] for i in range(13)])
        k4 = self._deriv([x[i] + dt * k3[i] for i in range(13)])
        x = [x[i] + dt / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]) for i in range(13)]
        qn = math.sqrt(x[6] ** 2 + x[7] ** 2 + x[8] ** 2 + x[9] ** 2)
        for i in range(6, 10):
            x[i] /= qn
        self.x = x
        self.fan_om += self.fan_om_dot * dt
        P_el = self.info["pr"].P_shaft / (veh.eta_motor * veh.eta_esc) + veh.P_avionics
        self.E_Wh += P_el * dt / 3600.0
        if self.k % self.log_div == 0:
            self._record(P_el)
        self.t += dt
        self.k += 1

    # ------------------------------------------------------------------ 기록
    def _record(self, P_el):
        i, a, x, veh = self.info, self.act, self.x, self.veh
        pr, ae = i["pr"], i["ae"]
        R = i["R"]

        def up(F):                       # 기체축 힘의 연직 상방 성분
            return -(R[2][0] * F[0] + R[2][1] * F[1] + R[2][2] * F[2])

        W = veh.m * G
        row = dict(
            t=self.t, mode=self.ctrl.mode, pn=x[0], pe=x[1], h=-x[2],
            vn=i["vned"][0], ve=i["vned"][1], vz=-i["vned"][2],
            Va=ae.Va, u_air=i["vr"][0], alpha=math.degrees(ae.alpha), beta=math.degrees(ae.beta),
            phi=math.degrees(i["phi"]), theta=math.degrees(i["theta"]), psi=math.degrees(i["psi"]),
            p=x[10], q=x[11], r=x[12],
            P_shaft=pr.P_shaft, P_el=P_el, E_Wh=self.E_Wh, mdot=pr.mdot, p0=pr.p, dp_fan=pr.dp,
            eta_fan=pr.eta, rpm=self.fan_om * 30 / math.pi,
            lift_wing=up(ae.F) / W, lift_fan=up(pr.F_L) / W,
            lift_jets=(up(pr.F_T) + up(pr.F_W)) / W, F_sd=i["F_sd"] / W,
            ram_drag=math.sqrt(pr.F_ram[0] ** 2 + pr.F_ram[1] ** 2 + pr.F_ram[2] ** 2),
            A_L=a.A_L / veh.A_f, th_L=math.degrees(a.th_L),
            A_T=a.A_T / veh.A_T_max, gam_T=math.degrees(a.gam_T), del_T=math.degrees(a.del_T),
            A_WL=a.A_WL / veh.A_W_max, A_WR=a.A_WR / veh.A_W_max, gam_W=math.degrees(a.gam_W),
            s_front=a.s_front, de=math.degrees(a.de), da=math.degrees(a.da), dr=math.degrees(a.dr),
            wind_n=self.wind_ned[0], wind_e=self.wind_ned[1], wind_d=self.wind_ned[2],
            th_d=math.degrees(self.ctrl.dbg.get("th_d", 0.0)),
            phi_d=math.degrees(self.ctrl.dbg.get("phi_d", 0.0)),
            h_cmd=self.ctrl.h_cmd,
            unmet_roll=self.ctrl.dbg.get("unmet", (0.0, 0.0, 0.0))[0],
            unmet_pitch=self.ctrl.dbg.get("unmet", (0.0, 0.0, 0.0))[1],
            unmet_yaw=self.ctrl.dbg.get("unmet", (0.0, 0.0, 0.0))[2],
        )
        for k, v in row.items():
            self.log.setdefault(k, []).append(v)

    def run(self, t_max):
        n = int(t_max / self.dt)
        for _ in range(n):
            self.step()
            if self.ctrl.mode == "DONE" and self.t - self.ctrl.mode_times["DONE"] > 2.0:
                break
            if not (-50.0 < -self.x[2] < 2000.0) or abs(self.info["theta"]) > 1.4 \
                    or abs(self.info["phi"]) > 1.4:
                self.ctrl.failed = "자세/고도 발산 (t=%.1f s, mode=%s)" % (self.t, self.ctrl.mode)
                break
        return self.log
