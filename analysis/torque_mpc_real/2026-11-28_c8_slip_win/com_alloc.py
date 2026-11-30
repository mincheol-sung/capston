"""하중 이동 (load_transfer.com_height_m) 을 켜면 원 호 구간의 배분 목표 U_s 가 안쪽 앞바퀴 제동을 얼마나 옮기나 — 오프라인 계산.
torque_mpc.cpp 의 식 그대로: N = N0 − s_x m a_x h /(2 wb) − s_y m a_y h /(2 w), s_x = [1,1,−1,−1], s_y = [1,−1,1,−1] (FL FR RL RR), min_frac 0.2.
가중 배분 τ = W⁻¹Fᵀ(F W⁻¹ Fᵀ)⁻¹ rb, W⁻¹ = diag(c²), c_i = τ̄_i N_i/N_i0 (τ̄_i ∝ 하중 몫 — μ̂ 공통이면 비만 중요).
F = force_map (앞·옆 행을 drive_yaw 3.1° 로 회전, sfb_modes.py 와 같다).
몸체 힘 rb 는 실차 호 구간 τ_MPC 평균 (arc_roles_out.txt, grid2 MPC 0.60·1.2, 왼쪽 돌기 FL·FR·RL·RR 순으로 옮김) 에서 F τ 로 되짚고,
마찰 모델 몫 τ_m (네 바퀴 같은 값 t, 앞 힘만 만든다) 을 t = 0 · 0.03 N·m 두 가지로 뺀다. h = 0 은 지금 (하중 이동 끔, c = 정지 상한).
/usr/bin/python3 com_alloc.py → com_alloc_out.txt"""
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
r, k, m, g = 0.04, 0.1932, 4.56, 9.81
wb = 0.1724; w = 2 * k - wb
share = np.array([0.2388, 0.2392, 0.2608, 0.2612])
d = np.radians(3.1)
F = np.array([[1, 1, 1, 1], [-1, 1, 1, -1], [-k, k, -k, k]], float) / r
F[:2] = np.array([[np.cos(d), -np.sin(d)], [np.sin(d), np.cos(d)]]) @ F[:2]
n0 = share * m * g
sx, sy = np.array([1, 1, -1, -1.0]), np.array([1, -1, 1, -1.0])
# 왼쪽 돌기 역할 → 바퀴: 안쪽 앞 FL, 안쪽 뒤 RL, 바깥 앞 FR, 바깥 뒤 RR
roles = np.array([-0.123, 0.156, 0.238, -0.038])          # τ_MPC (안앞, 안뒤, 밖앞, 밖뒤)
tau_obs = np.array([roles[0], roles[2], roles[1], roles[3]])  # FL FR RL RR
ay = 1.0 ** 2 / 0.5                                          # 기준 1.0 m/s · R 0.5 → 구심 2.0 m/s² (몸체 +y = 왼쪽 = 원 중심)
out = open(os.path.join(HERE, "com_alloc_out.txt"), "w")


def P(*a):
    print(*a); print(*a, file=out)


def alloc(rb, h):
    n = np.maximum(n0 - sx * 0.0 - sy * (m * ay * h / (2 * w)), 0.2 * n0)
    c = share * n / n0                                       # τ̄_i ∝ share_i × N_i/N_i0 (μ̂ 공통)
    Wi = np.diag(c ** 2)
    return Wi @ F.T @ np.linalg.solve(F @ Wi @ F.T, rb), n


P(f"몸체 치수: wb {wb:.4f} · width {w:.4f} m · m {m} kg · 정지 하중 N0 {np.round(n0, 2)} N (FL FR RL RR)")
P(f"실차 τ_MPC (FL FR RL RR) {tau_obs} → F τ = {np.round(F @ tau_obs, 3)} [N, N, N·m]")
for t in (0.0, 0.03):
    rb = F @ (tau_obs - t)
    P(f"\n마찰 모델 몫 t = {t} N·m → 배분할 몸체 힘 rb = {np.round(rb, 3)} (옆 힘 {rb[1]:.2f} N, 구심 m a_y = {m * ay:.2f} N)")
    P("| h [m] | N (FL FR RL RR) | U_s 안쪽 앞 FL | 안쪽 뒤 RL | 바깥 앞 FR | 바깥 뒤 RR | null 몫 N | FL / τ̄_FL(N) |")
    P("|---|---|---|---|---|---|---|---|")
    for h in (0.0, 0.04, 0.06, 0.08, 0.10, 0.12, 0.15):
        u, n = alloc(rb, h)
        u = u + t
        nm = (u @ np.array([1, 1, -1, -1]) / 2)
        cap_fl = 0.0798 * 0.60 / 0.33 * n[0] / n0[0]        # μ̂ 0.60 상한 × 하중 비
        P(f"| {h:.2f} | {np.round(n, 2)} | {u[0]:+.3f} | {u[2]:+.3f} | {u[1]:+.3f} | {u[3]:+.3f} | {nm:+.3f} | {abs(u[0]) / cap_fl:.2f} |")
P("\n참고 실차 호 구간 명령 (게이트 뒤): PP 안앞 −0.016 · 안뒤 +0.080 · 밖앞 +0.191 · 밖뒤 +0.014 / MPC 0.60·1.2 τ_MPC 안앞 −0.123, Δτ 더한 명령 −0.045")
out.close()
