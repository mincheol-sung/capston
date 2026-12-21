"""원 8 자 중간 슬립 (최대 |λ̃| > 0.25 시간 %) — MPC 가 PP·ADPP 보다 많은 몫이 어디서 나는가. 같은 세션 세 제어기끼리.
λ̃ = (ω − ω_nom)·sgn(ω_nom) / max(|ω|, |ω_nom|, 2.5 rad/s), ω_nom = T⁻¹ v̂ (slip_logger.py). 10 Hz LPF 는 seq_s1.metrics 와 같다.
나누는 축:
  1) 바퀴별 > 0.25 시간 %, 그중 헛돎 (λ > 0) · 끌림 (λ < 0) 몫, 바퀴별 λ 평균 (한쪽으로 치우친 슬립인지)
  2) 원 안쪽 바퀴 · 바깥 바퀴 (yaw_mode tangent 라 왼쪽으로 돌 때 FL·RL 이 안쪽)
  3) 구간: 호 (기준 속력 ≥ 0.9 최고 · |ω_ref| ≥ 0.8 최고) · 교차 (기준 ω 부호가 바뀌는 시각 ± 0.5 s) · 가감속 (기준 속력 < 0.9 최고)
  4) 시간차: ω_nom 을 δ 만큼 늦게 맞춰 (ω(t) 대 ω_nom(t + δ)) 다시 센 중간 슬립 — 바퀴가 추정기보다 앞서는 몫 (11-27 큰 슬립 분해 40 ms)
창: 무장 · 추정기 속력 > 0.05 m/s (metrics 의 wl 과 같다).
source install/setup.bash 뒤 nice -n 19 /usr/bin/python3 mid_slip_cause.py → mid_slip_cause_out.txt · mid_slip_cause.json"""
import json
import os
import sys

import numpy as np
from scipy.signal import butter, filtfilt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "2026-11-28_c_sfb_q4"))
sys.path.insert(0, "/home/smoc/capston/capston/src/amr_basic_stack/controller/mpc/tools")
B = "/home/smoc/capston/capston/bags/2026-11-28/"
BAGS = ["183517_seq_sfbq4", "220501_tuned_mu060", "204627_grid2"]
W4 = ("FL", "FR", "RL", "RR")
EPS = 2.5
DELAYS = (0.0, 0.02, 0.04, 0.06, 0.08)


def lam(w, wn):
    return (w - wn) * np.sign(wn) / np.maximum(np.maximum(np.abs(w), np.abs(wn)), EPS)


def lpf(x, t):
    return filtfilt(*butter(1, 10.0 / (0.5 / np.median(np.diff(t)))), x, axis=0)


def one(D, t_on, t_off):
    S, W, od = D["slip"], D["ws"], D["od"]
    tsl = S[:, 0]
    # 바퀴 ω 를 slip 시각에 맞춤 (slip_logger 는 /wheel_states 시각으로 낸다 — metrics 와 같은 짝짓기)
    wkey = {round(t * 1e6): i for i, t in enumerate(W[:, 0])}
    idx = np.array([wkey.get(round(t * 1e6), -1) for t in tsl])
    ok = (idx >= 0) & np.isfinite(S[:, 1:9]).all(1)
    t, w, wn = tsl[ok], W[idx[ok], 1:5], S[ok, 5:9]
    sp = np.hypot(np.interp(t, od[:, 0], od[:, 4]), np.interp(t, od[:, 0], od[:, 5]))
    win = (t >= t_on) & (t <= t_off) & (sp > 0.05)
    # 기준: 속력·요 속도·교차
    tr, R = D["tr"], D["R"]
    k = (tr >= t_on - 1) & (tr <= t_off + 1)
    tr, R = tr[k], R[k]
    vref = np.hypot(R[:, 3], R[:, 4]); wref = R[:, 5]
    flip = tr[1:][np.sign(wref[1:]) * np.sign(wref[:-1]) < 0]
    v_t = np.interp(t, tr, vref); w_t = np.interp(t, tr, wref)
    vmax, wmax = vref.max(), np.abs(wref).max()
    near = np.zeros_like(t, bool)
    for f in flip:
        near |= np.abs(t - f) < 0.5
    arc = (v_t >= 0.9 * vmax) & (np.abs(w_t) >= 0.8 * wmax) & ~near
    acc = v_t < 0.9 * vmax
    cross = near & ~acc
    L0 = lpf(lam(w, wn), t)
    out = {}
    A = np.abs(L0[win]); big = A.max(1) > 0.25
    out["m25"] = 100 * big.mean()
    out["m50"] = 100 * (A.max(1) > 0.5).mean()
    for i, n in enumerate(W4):
        li = L0[win, i]
        out[f"p25_{n}"] = 100 * (np.abs(li) > 0.25).mean()
        out[f"spin_{n}"] = 100 * (li > 0.25).mean()
        out[f"drag_{n}"] = 100 * (li < -0.25).mean()
        out[f"mean_{n}"] = float(li.mean())
    # 안쪽 · 바깥 (왼쪽으로 돌 때 = ω_ref > 0 → FL·RL 안쪽)
    left = w_t[win] > 0
    inner = np.where(left[:, None], np.array([1, 0, 1, 0], bool), np.array([0, 1, 0, 1], bool))
    Ai = np.where(inner, A, 0).max(1); Ao = np.where(~inner, A, 0).max(1)
    out["m25_inner"] = 100 * (Ai > 0.25).mean(); out["m25_outer"] = 100 * (Ao > 0.25).mean()
    # 구간
    for name, msk in (("arc", arc), ("cross", cross), ("acc", acc)):
        m = msk[win]
        out[f"share_{name}"] = 100 * m.mean()                                  # 창에서 그 구간이 차지하는 시간 %
        out[f"m25_{name}"] = 100 * big[m].mean() if m.any() else np.nan        # 그 구간 안의 중간 슬립 %
        out[f"contrib_{name}"] = 100 * (big & m).mean()                        # 전체 m25 에 보태는 몫 (%p)
    # 시간차
    for d in DELAYS:
        wn_d = np.column_stack([np.interp(t + d, t, wn[:, i]) for i in range(4)])
        Ld = lpf(lam(w, wn_d), t)
        out[f"m25_d{int(d * 1000)}"] = 100 * (np.abs(Ld[win]).max(1) > 0.25).mean()
        out[f"m50_d{int(d * 1000)}"] = 100 * (np.abs(Ld[win]).max(1) > 0.5).mean()
    return out


def main():
    import seq_s1 as S
    from bag_runs import runs
    rows = []
    for bag in BAGS:
        path = B + bag
        print(f"읽는 중 {bag} …", flush=True)
        RS, D = runs(path), S.read(path)
        for r in RS:
            sq = r.get("seq") or {}
            shp = (r.get("ref") or {}).get("cfg", {}).get("shape") or (r.get("ref") or {}).get("shape")
            if not r["armed"] or sq.get("kind") == "return" or shp not in (None, "circles8") or r["end"].startswith("버림"):
                continue
            (t_on, t_off), = r["armed"][:1]
            if t_off - t_on < 12:
                continue
            c = (r["controller"] or "mpc").lower(); live = r["mpc"] or {}
            o = one(D, t_on, t_off)
            o.update(bag=bag, run=r["run"], ctrl=c, mu=live.get("mu_hat", 0.33), sc=live.get("slip_fb_scale", 1.0))
            rows.append(o)
            print(f"  {bag} 판 {r['run']:2d} {c:4s} μ̂ {o['mu']:.2f}·{o['sc']:g} | m25 {o['m25']:.1f} (40 ms 맞춤 {o['m25_d40']:.1f}) · 안쪽 {o['m25_inner']:.1f} 바깥 {o['m25_outer']:.1f} · "
                  + " ".join(f"{n} {o[f'p25_{n}']:.0f}" for n in W4), flush=True)
    json.dump(rows, open(os.path.join(HERE, "mid_slip_cause.json"), "w"), ensure_ascii=False, indent=0)
    report(rows)


def report(rows):
    f = open(os.path.join(HERE, "mid_slip_cause_out.txt"), "w")

    def P(*a):
        print(*a); print(*a, file=f)

    def grp(r):
        return r["ctrl"].upper() if r["ctrl"] != "mpc" else f"MPC {r['mu']:.2f}·{r['sc']:g}"

    for bag in BAGS:
        G = {}
        for r in rows:
            if r["bag"] == bag:
                G.setdefault(grp(r), []).append(r)
        if not G:
            continue
        P(f"\n━━ {bag}")
        cols = [("m25", "중간 %"), ("m50", "큰 %"), ("m25_inner", "안쪽 바퀴"), ("m25_outer", "바깥 바퀴")] + \
               [(f"p25_{n}", f"{n} >.25") for n in W4] + [(f"mean_{n}", f"{n} λ평균") for n in W4] + \
               [(f"drag_{n}", f"{n} 끌림") for n in W4] + \
               [("share_arc", "호 시간"), ("m25_arc", "호 안 중간"), ("share_cross", "교차 시간"), ("m25_cross", "교차 안 중간"),
                ("share_acc", "가감속 시간"), ("m25_acc", "가감속 안 중간")] + \
               [(f"m25_d{int(d * 1000)}", f"δ{int(d * 1000)}ms 중간") for d in DELAYS] + [(f"m50_d{int(d * 1000)}", f"δ{int(d * 1000)}ms 큰") for d in DELAYS]
        names = sorted(G, key=lambda k: (k.startswith("MPC"), k))
        P(f"| 지표 | " + " | ".join(f"{k} (n{len(G[k])})" for k in names) + " |")
        P("|---|" + "---|" * len(names))
        for key, lab in cols:
            fmt = "{:+.3f}" if key.startswith("mean_") else "{:.1f}"
            P(f"| {lab} | " + " | ".join(fmt.format(np.nanmean([r[key] for r in G[k]])) for k in names) + " |")
    f.close()


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "report":
        report(json.load(open(os.path.join(HERE, "mid_slip_cause.json"))))
    else:
        main()
