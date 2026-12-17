# -*- coding: utf-8 -*-
"""바람 모델: 정상풍 + 난류(1차 가우스-마르코프) + 이산 돌풍(1 - cos)."""
import math
import random


class Wind:
    """steady: 공기가 움직이는 방향의 NED 속도 [m/s].
    북쪽으로 비행할 때의 정풍 8 m/s 는 (-8, 0, 0).

    gusts: dict 목록. {"vec": (n, e, d), "dur": 초, "t0": 절대시각}
           또는 {"vec":..., "dur":..., "mode": "ACCEL", "delay": 초} (해당 비행 모드 진입 후).
    """

    def __init__(self, steady=(0.0, 0.0, 0.0), sigma=0.0, L=60.0, gusts=(), seed=1):
        self.steady = steady
        self.sigma = sigma
        self.L = L
        self.gusts = [dict(g) for g in gusts]
        self.rng = random.Random(seed)
        self.turb = [0.0, 0.0, 0.0]

    def update(self, t, dt, Va, mode_times):
        w = list(self.steady)
        if self.sigma > 0:
            a = max(Va, 5.0) / self.L
            for i in range(3):
                sg = self.sigma * (0.6 if i == 2 else 1.0)
                self.turb[i] += -a * self.turb[i] * dt \
                    + sg * math.sqrt(2 * a * dt) * self.rng.gauss(0.0, 1.0)
                w[i] += self.turb[i]
        for g in self.gusts:
            t0 = g.get("t0")
            if t0 is None:
                tm = mode_times.get(g["mode"])
                if tm is None:
                    continue
                t0 = tm + g.get("delay", 0.0)
            tau = (t - t0) / g["dur"]
            if 0.0 <= tau <= 1.0:
                k = 0.5 * (1 - math.cos(2 * math.pi * tau))
                for i in range(3):
                    w[i] += k * g["vec"][i]
        return tuple(w)
