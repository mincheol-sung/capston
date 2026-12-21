"""원 8 자 호 구간 — 바퀴 역할 (안쪽 앞 · 안쪽 뒤 · 바깥 앞 · 바깥 뒤) 별 모터 명령 토크 · λ̃ · 되먹임 Δτ 평균. 같은 세션 세 제어기.
yaw_mode tangent 라 왼쪽으로 돌 때 (ω_ref > 0) 안쪽 = FL·RL, 오른쪽이면 FR·RR. 호 = 기준 속력 ≥ 0.9 최고 · |ω_ref| ≥ 0.8 최고 · 교차 ± 0.5 s 밖.
토크 = /wheel_torque_cmd (게이트 뒤 낸 명령), MPC 는 /torque_mpc/slip_fb 의 τ_MPC (10~13) · Δτ (6~9) 도. 부호: + = 앞으로 미는 쪽.
source install/setup.bash 뒤 nice -n 19 /usr/bin/python3 arc_roles.py → arc_roles_out.txt"""
import os
import sys

import numpy as np
from scipy.signal import butter, filtfilt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "2026-11-28_c_sfb_q4"))
sys.path.insert(0, "/home/smoc/capston/capston/src/amr_basic_stack/controller/mpc/tools")
B = "/home/smoc/capston/capston/bags/2026-11-28/"
BAGS = ["183517_seq_sfbq4", "204627_grid2"]
ROLES = ("안쪽 앞", "안쪽 뒤", "바깥 앞", "바깥 뒤")
# 왼쪽 돌기: FL 안앞, RL 안뒤, FR 밖앞, RR 밖뒤 / 오른쪽: FR 안앞, RR 안뒤, FL 밖앞, RL 밖뒤  (열 순서 FL FR RL RR)
IDX = {True: [0, 2, 1, 3], False: [1, 3, 0, 2]}


def arc_mask(D, t, t_on, t_off):
    tr, R = D["tr"], D["R"]
    k = (tr >= t_on - 1) & (tr <= t_off + 1); tr, R = tr[k], R[k]
    vref = np.hypot(R[:, 3], R[:, 4]); wref = R[:, 5]
    flip = tr[1:][np.sign(wref[1:]) * np.sign(wref[:-1]) < 0]
    v_t, w_t = np.interp(t, tr, vref), np.interp(t, tr, wref)
    near = np.zeros_like(t, bool)
    for f in flip:
        near |= np.abs(t - f) < 0.5
    m = (t >= t_on) & (t <= t_off) & (v_t >= 0.9 * vref.max()) & (np.abs(w_t) >= 0.8 * np.abs(wref).max()) & ~near
    return m, w_t > 0


def by_role(X, m, left):
    """X (n×4) 를 호 구간에서 역할 순서로 평균."""
    out = np.zeros(4); n = 0
    for lf in (True, False):
        k = m & (left == lf)
        if k.any():
            out += X[k][:, IDX[lf]].sum(0); n += k.sum()
    return out / max(n, 1)


def main():
    import seq_s1 as S
    import seq_s1_cause as C
    from bag_runs import runs
    f = open(os.path.join(HERE, "arc_roles_out.txt"), "w")

    def P(*a):
        print(*a); print(*a, file=f)

    for bag in BAGS:
        path = B + bag
        RS, D, F = runs(path), S.read(path), C.read_sfb(path)
        G = {}
        for r in RS:
            sq = r.get("seq") or {}
            shp = (r.get("ref") or {}).get("cfg", {}).get("shape") or (r.get("ref") or {}).get("shape")
            if not r["armed"] or sq.get("kind") == "return" or shp not in (None, "circles8"):
                continue
            (t_on, t_off), = r["armed"][:1]
            if t_off - t_on < 12:
                continue
            c = (r["controller"] or "mpc").lower(); live = r["mpc"] or {}
            name = c.upper() if c != "mpc" else f"MPC {live.get('mu_hat', 0.33):.2f}·{live.get('slip_fb_scale', 1.0):g}"
            M = D["mot"]; m, left = arc_mask(D, M[:, 0], t_on, t_off)
            row = {"τ 명령": by_role(M[:, 1:5], m, left)}
            Sl = D["slip"]; tsl = Sl[:, 0]; L = np.where(np.isfinite(Sl[:, 1:5]), Sl[:, 1:5], 0.0)
            Lf = filtfilt(*butter(1, 10.0 / (0.5 / np.median(np.diff(tsl)))), L, axis=0)
            ml, ll = arc_mask(D, tsl, t_on, t_off)
            row["λ̃ 평균"] = by_role(Lf, ml, ll)
            row["λ̃ < −0.25 %"] = 100 * by_role((Lf < -0.25).astype(float), ml, ll)
            row["λ̃ > +0.25 %"] = 100 * by_role((Lf > 0.25).astype(float), ml, ll)
            if c == "mpc" and F is not None and len(F):
                mf, lf_ = arc_mask(D, F[:, 0], t_on, t_off)
                row["τ_MPC"] = by_role(F[:, 10:14], mf, lf_)
                row["Δτ 되먹임"] = by_role(F[:, 6:10], mf, lf_)
            G.setdefault(name, []).append(row)
        P(f"\n━━ {bag} — 호 구간, 역할 순서 {' · '.join(ROLES)}")
        for name in sorted(G, key=lambda k: (k.startswith("MPC"), k)):
            v = G[name]
            P(f"  {name} (n{len(v)})")
            for key in v[0]:
                a = np.mean([x[key] for x in v], 0)
                fmt = "{:+.3f}" if key not in ("λ̃ < −0.25 %", "λ̃ > +0.25 %") else "{:5.1f}"
                P(f"    {key:12s} " + " · ".join(fmt.format(x) for x in a))
    f.close()


if __name__ == "__main__":
    main()
