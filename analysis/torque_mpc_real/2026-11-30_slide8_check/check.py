"""발표 슬라이드 8 (5. 메카넘휠 접지력 및 토크 MPC 예측모델) 의 예측식 검산 (2026-11-30).
1) 슬라이드 A·B·E 가 Ẍ = G u + c (스텝 안 G·u·c 상수) 의 정확한 ZOH 이산화인지: 증강행렬 행렬지수와 비교.
2) 슬라이드에 없는 항 (구동 방향 R(δ0), 롤러 구름 저항 a_rr) 과 w 항의 크기 — 보고서 기준 원 (pit s1: width 3.5 → R 0.875 m, 1.0 m/s, tangent).
값: torque_plant.yaml (m 4.56, J_w 8.9e-4, r 0.04, wheel_base 0.1724, k 0.1932, drive yaw_offset 3.1°), torque_mpc.yaml (roller_rr 0.88 N, Ts 0.01), MPC inertia_z 0.03 (11-26 기본).
/usr/bin/python3 check.py → check_out.txt"""
import numpy as np
from scipy.linalg import expm

out = open("check_out.txt", "w")


def P(*a):
    print(*a); print(*a, file=out)


m, Jw, r, wb, k, Iz, Ts = 4.56, 8.9e-4, 0.04, 0.1724, 0.1932, 0.03, 0.01
lx = wb / 2
mu = 4 * Jw / r ** 2; meff = m + mu; Ieff = Iz + mu * k ** 2
M = np.diag([meff, meff, Ieff])
TinvT = np.array([[1, 1, 1, 1], [-1, 1, 1, -1], [-k, k, -k, k]], float) / r
R3 = lambda a: np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
P(f"m_w = 4J_w/r² = {mu:.4f} kg, m_eff = {meff:.4f} kg, I_eff = I_z + m_w k² = {Iz:.3f} + {mu * k ** 2:.4f} = {Ieff:.4f} kg·m²")

# 1) ZOH
th = 0.7
G = np.linalg.solve(M, R3(th) @ TinvT)
Ac = np.zeros((6, 6)); Ac[:3, 3:] = np.eye(3)
Bc = np.zeros((6, 4)); Bc[3:, :] = G
Ec = np.zeros((6, 3)); Ec[3:, :] = np.eye(3)
aug = np.zeros((13, 13)); aug[:6, :6] = Ac; aug[:6, 6:10] = Bc; aug[:6, 10:13] = Ec
Phi = expm(aug * Ts)
Ad, Bd, Ed = Phi[:6, :6], Phi[:6, 6:10], Phi[:6, 10:13]
A_s = np.block([[np.eye(3), Ts * np.eye(3)], [np.zeros((3, 3)), np.eye(3)]])
B_s = np.vstack([0.5 * Ts ** 2 * G, Ts * G]); E_s = np.vstack([0.5 * Ts ** 2 * np.eye(3), Ts * np.eye(3)])
P(f"\n1) ZOH: max|A_d − A_슬라이드| {abs(Ad - A_s).max():.2e}, max|B_d − B_슬라이드| {abs(Bd - B_s).max():.2e}, max|E_d − E_슬라이드| {abs(Ed - E_s).max():.2e}")
P(f"   A_c² 의 최대 원소 {abs(Ac @ Ac).max():.1f} (= 0 이라 e^(A_c Ts) = I + A_c Ts, 급수가 두 항에서 끝난다)")

# 2) 보고서 기준 원
v, R = 1.0, 3.5 / 4
wz = v / R
P(f"\n2) 보고서 기준 원: v {v} m/s, R {R} m, ω_z = v/R {wz:.3f} rad/s, 구심가속 v²/R {v * v / R:.3f} m/s² (구심력 m_eff·v²/R {meff * v * v / R:.2f} N)")
# (a) 구동 방향 δ0: 같은 토크로 힘 방향이 3.1° 돈다 → 필요한 몸체 힘 F 를 내려고 슬라이드 식으로 푼 토크를 실제 (코드) 모델에 넣으면 남는 힘
d0 = np.radians(3.1)
F_need = np.array([0.0, meff * v * v / R, 0.0])     # 몸체 좌표: 앞 0, 원 중심 쪽 (왼쪽) 구심력, 모멘트 0 (등속 선회)
tau = np.linalg.pinv(TinvT) @ F_need
F_code = R3(d0) @ TinvT @ tau
P(f"   (a) 구동 방향 R(δ0), δ0 3.1°: 슬라이드 식으로 구심력 {F_need[1]:.2f} N 을 내는 토크를 코드 모델에 넣으면 몸체 힘 "
  f"[앞 {F_code[0]:+.3f}, 옆 {F_code[1]:+.3f}] N — 앞 방향으로 {F_code[0]:+.3f} N (= 가속 {F_code[0] / meff:+.3f} m/s²) 차이")
# (b) 롤러 구름 저항: s_f = √2 (v_y + l_x ω_z), s_r = √2 (v_y − l_x ω_z), tangent 라 v_y = 0 → 회전 몫만
Frr = 0.88
Qz = -4 * np.sqrt(2) * lx * Frr * np.sign(wz)
P(f"   (b) 롤러 구름 저항 F_rr {Frr} N: 순수 회전 몫 Q_z = −4√2 l_x F_rr = {Qz:.3f} N·m → 각가속 {Qz / Ieff:.2f} rad/s² "
  f"(지평 0.75 s 동안 그대로 두면 ω_z 오차 {abs(Qz / Ieff) * 0.75:.2f} rad/s, ω_z 자체 {wz:.2f})")
# (c) w 항: w = (m_w/m_eff) ω_z S Ẋ_xy, 크기 (m_w/m_eff) ω_z v
wmag = mu / meff * wz * v
P(f"   (c) w 항 (슬라이드 03 에 s_w w 로 있음, 정의 없음): |w| = (m_w/m_eff)·ω_z·v = {wmag:.3f} m/s² — 구심가속 {v * v / R:.3f} 의 {100 * wmag / (v * v / R):.0f} %")
out.close()
