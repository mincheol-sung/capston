"""발표 시연 경로 shape:=orbit (2026-11-30, 기본 반지름 1.2 m — 사용자 요청) — 직진 → 중심 응시 공전 → 자전 + 공전 → 옆걸음 복귀.

Figure8·Square 와 같은 꼴 (at, peak_load, max_curvature, path_xy, T_total, T_path, T_align, V, A).
속도 ur 은 몸체 좌표 [vx, vy, ω]. 출발 포즈 (origin) 가 원 중심, 출발 헤딩이 로컬 +x.

구간 (로컬 좌표, 원 중심 (0, 0), 반지름 r)
  ① 직진      (0,0) → (r,0), 헤딩 0. 사다리꼴 0 → speed → 0 (가감속 accel, square._Edge)
  ② 돌아섬    쉼 dwell → 제자리 +180° (스무스스텝 rot_s) → 쉼 dwell. 헤딩 0 → π (중심을 본다)
  ③ 공전 2 바퀴 (멈추지 않고 이어서). 호길이 s ∈ [0, 4πr] 를 사다리꼴 0 → speed → 0, 공전각 φ = s/r (반시계)
       p = r (cos φ, sin φ),  ψ = π + φ + σ(s)
       1 바퀴째 σ = 0 → 늘 중심을 본다. 몸체 속도 vx = 0, vy = −v (오른쪽 옆걸음), ω = v/r
       2 바퀴째 σ: 0 → σ_tot = 2π·spin_turns + π/2 (반시계, 공전과 같은 방향 = 지구 자전·공전 방향).
         dσ/ds 는 스무스스텝 램프 (길이 spin_ramp × 2πr) − 평탄 − 램프. 평탄 값 c = σ_tot / (2πr − b), b = 램프 길이.
         ω = v (1/r + dσ/ds). 끝 헤딩 ψ = π + 4π + σ_tot ≡ 3π/2 → 몸체 −y 축이 중심을 향한다 (④ 를 위해 +π/2 를 더 돈다).
       spin_turns = "중심을 보는 자세에 대해 더 도는 바퀴 수". 월드 기준 자전은 spin_turns + 1 + 1/4 바퀴 (공전 1 바퀴 몫 포함).
  ④ 옆걸음    쉼 dwell → (r,0) → (0,0) 월드 −x 로, 헤딩 3π/2 고정 → 몸체 속도 (0, −v, 0) (오른쪽 옆걸음). 사다리꼴
"""
import math

import numpy as np

from amr_mpc.core.square import _Edge, _smooth, wrap


def _smooth_int(x):
    """∫₀ˣ S(u) du = x³ − x⁴/2 (x 를 [0, 1] 로 자름, 끝값 1/2)."""
    x = min(max(x, 0.0), 1.0)
    return x ** 3 - 0.5 * x ** 4


class Orbit:
    def __init__(self, radius=1.2, speed=0.45, accel=0.4, spin_turns=2.0, spin_ramp=0.25, rot_s=3.0, dwell_s=0.5):
        if radius <= 0.0 or speed <= 0.0 or accel <= 0.0:
            raise ValueError("orbit: radius·speed·accel > 0")
        if spin_turns < 0.0:
            raise ValueError(f"orbit: orbit_spin_turns ≥ 0 (반시계 = 공전과 같은 방향) — 받은 값 {spin_turns}")
        if not 0.0 < spin_ramp <= 0.5:
            raise ValueError(f"orbit: 0 < orbit_spin_ramp ≤ 0.5 (한 바퀴 중 램프 몫) — 받은 값 {spin_ramp}")
        if rot_s <= 0.0 or dwell_s < 0.0:
            raise ValueError("orbit: orbit_rot_s > 0, orbit_dwell_s ≥ 0")
        self.r, self.V, self.A = float(radius), float(speed), float(accel)
        self.spin_turns, self.rot, self.dwell = float(spin_turns), float(rot_s), float(dwell_s)
        self.lap = 2.0 * math.pi * self.r
        self.b = float(spin_ramp) * self.lap                            # 자전 램프 호길이
        self.sig_tot = 2.0 * math.pi * self.spin_turns + 0.5 * math.pi
        self.c = self.sig_tot / (self.lap - self.b)                      # 평탄 dσ/ds [rad/m]
        self.e_line = _Edge(self.r, 0.0, 0.0, self.A, self.V)
        self.e_orb = _Edge(2.0 * self.lap, 0.0, 0.0, self.A, self.V)
        self.e_crab = _Edge(self.r, 0.0, 0.0, self.A, self.V)
        # 구간 경계 시각
        self.t1 = self.e_line.T
        self.t2 = self.t1 + 2.0 * self.dwell + self.rot
        self.t3 = self.t2 + self.e_orb.T
        self.t4 = self.t3 + self.dwell
        self.T_path = self.t4 + self.e_crab.T
        self.T_align, self.T_total = 0.0, self.T_path
        self.psi_end = math.pi + 2.0 * self.lap / self.r + self.sig_tot  # 펼친 값
        self.L = 2.0 * self.r + 2.0 * self.lap
        self.phases = [("직진", 0.0, self.t1), ("돌아섬 +180°", self.t1, self.t2), ("공전 (중심 응시)", self.t2, None),
                       ("공전 + 자전", None, self.t3), ("옆걸음 복귀", self.t3, self.T_path)]
        self.t_spin = self.t2 + self._time_at_arc(self.lap)              # 2 바퀴째 시작 시각
        self.phases[2] = (self.phases[2][0], self.t2, self.t_spin)
        self.phases[3] = (self.phases[3][0], self.t_spin, self.t3)

    def _time_at_arc(self, s):
        lo, hi = 0.0, self.e_orb.T
        for _ in range(60):
            m = 0.5 * (lo + hi)
            lo, hi = (m, hi) if self.e_orb.at(m)[0] < s else (lo, m)
        return 0.5 * (lo + hi)

    def _sigma(self, s):
        """공전 호길이 s → (σ, dσ/ds)."""
        u = s - self.lap
        if u <= 0.0:
            return 0.0, 0.0
        if u >= self.lap:
            return self.sig_tot, 0.0
        b, c = self.b, self.c
        if u < b:
            return c * b * _smooth_int(u / b), c * _smooth(u / b)[0]
        if u <= self.lap - b:
            return c * (0.5 * b + (u - b)), c
        w = self.lap - u
        return self.sig_tot - c * b * _smooth_int(w / b), c * _smooth(w / b)[0]

    def local(self, t):
        """시각 t → (로컬 위치 p, 로컬 월드 속도 v, 헤딩 ψ (펼친 값), ω)."""
        t = float(t)
        z = np.zeros(2)
        if t <= 0.0:
            return z, z.copy(), 0.0, 0.0
        if t < self.t1:                                                  # ① 직진
            s, v = self.e_line.at(t)
            return np.array([s, 0.0]), np.array([v, 0.0]), 0.0, 0.0
        if t < self.t2:                                                  # ② 돌아섬
            S, dS = _smooth((t - self.t1 - self.dwell) / self.rot)
            inside = self.t1 + self.dwell < t < self.t1 + self.dwell + self.rot
            return np.array([self.r, 0.0]), z.copy(), math.pi * S, (math.pi * dS / self.rot if inside else 0.0)
        if t < self.t3:                                                  # ③ 공전
            s, v = self.e_orb.at(t - self.t2)
            ph = s / self.r
            sig, dsig = self._sigma(s)
            p = self.r * np.array([math.cos(ph), math.sin(ph)])
            vel = v * np.array([-math.sin(ph), math.cos(ph)])
            return p, vel, math.pi + ph + sig, v * (1.0 / self.r + dsig)
        if t < self.t4:                                                  # 쉼
            return np.array([self.r, 0.0]), z.copy(), self.psi_end, 0.0
        s, v = self.e_crab.at(t - self.t4)                               # ④ 옆걸음 (월드 −x)
        return np.array([self.r - s, 0.0]), np.array([-v, 0.0]), self.psi_end, 0.0

    def at(self, t, origin=(0.0, 0.0, 0.0)):
        p, vel, yl, wl = self.local(t)
        c, s = math.cos(yl), math.sin(yl)
        x0, y0, a0 = origin
        c0, s0 = math.cos(a0), math.sin(a0)
        Xr = np.array([x0 + c0 * p[0] - s0 * p[1], y0 + s0 * p[0] + c0 * p[1], wrap(a0 + yl)])
        return Xr, np.array([c * vel[0] + s * vel[1], -s * vel[0] + c * vel[1], wl])

    # ---------- 검토 ----------
    def peak_load(self, k_geom, n=12000):
        """(전체, 0) — L1 부하 |vx|+|vy|+k|ω| 최대. 돌아섬도 주행에 넣는다 (정렬 회전 칸은 0)."""
        run = 0.0
        for t in np.linspace(0.0, self.T_total, n):
            u = self.at(t)[1]
            run = max(run, abs(u[0]) + abs(u[1]) + k_geom * abs(u[2]))
        return run, 0.0

    def max_curvature(self):
        return 1.0 / self.r

    def phase_summary(self):
        return [(name, a, b) for name, a, b in self.phases]

    def path_xy(self, n=0, origin=(0.0, 0.0, 0.0)):
        """RViz 표시: 반지름 선 + 원 (2 cm 간격)."""
        x0, y0, a0 = origin
        c0, s0 = math.cos(a0), math.sin(a0)
        pts = [(x, 0.0) for x in np.linspace(0.0, self.r, max(2, int(self.r / 0.02)))]
        pts += [(self.r * math.cos(a), self.r * math.sin(a)) for a in np.linspace(0.0, 2.0 * math.pi, max(8, int(self.lap / 0.02)))]
        return [(x0 + c0 * x - s0 * y, y0 + s0 * x + c0 * y) for x, y in pts]


if __name__ == "__main__":
    # 검산: 몸체 속도를 위치·헤딩 유한차분과 비교, 끝 포즈, 구간 시각
    o = (0.3, -0.2, 0.7)
    for kw in (dict(), dict(speed=0.6, spin_turns=3.0), dict(spin_turns=-1.0)):
        ob = Orbit(**kw)
        h, err = 1e-5, 0.0
        for t in np.linspace(0.005, ob.T_total - 0.005, 20000):
            X1, u = ob.at(t, o)
            X2, _ = ob.at(t + h, o)
            Xm, _ = ob.at(t - h, o)
            d = (X2 - Xm) / (2 * h)
            d[2] = wrap(X2[2] - Xm[2]) / (2 * h)
            c, s = math.cos(X1[2]), math.sin(X1[2])
            err = max(err, float(np.abs(np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]]) - u).max()))
        Xe, _ = ob.at(ob.T_total + 1.0, o)
        print(f"{kw}: T {ob.T_total:.2f} s, 속도 vs 유한차분 {err:.1e}, 끝 위치 오차 {math.hypot(Xe[0]-o[0], Xe[1]-o[1])*1e3:.2f} mm, "
              f"끝 헤딩 − 출발 {math.degrees(wrap(Xe[2]-o[2])):+.1f}°")
