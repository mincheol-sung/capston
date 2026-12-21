"""원 8 자 — slip velocity · 떨림 빼고 위치 + slip ratio (큰 슬립 >50 %, 중간 슬립 >25 %) 만으로 μ̂ · 배율 고르기.
c8_rows.json 의 MPC 판 (무장 > 12 s) 에 2 차 회귀 y = [1, μ, s, μs, μ², s²] (../2026-11-28_c_sfb_q4/grid1.py 와 같은 꼴).
남는 차 σ 와 같은 조합 반복 σ 를 같이 낸다. 한 판 빼기 (leave-one-out) 예측 오차도.
/usr/bin/python3 slip_only.py → slip_only_out.txt"""
import json
import os

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
rows = [m for m in json.load(open(os.path.join(HERE, "c8_rows.json"))) if m["armed"] > 12]
mp = [m for m in rows if m["ctrl"] == "mpc"]
pp = [m for m in rows if m["ctrl"] == "pp"]; ad = [m for m in rows if m["ctrl"] == "adpp"]
out = open(os.path.join(HERE, "slip_only_out.txt"), "w")


def P(*a):
    print(*a); print(*a, file=out)


def X_of(mu, s):
    mu, s = np.asarray(mu, float), np.asarray(s, float)
    return np.column_stack([np.ones_like(mu), mu, s, mu * s, mu ** 2, s ** 2])


mu = np.array([m["mu"] for m in mp]); s = np.array([m["sc"] for m in mp]); X = X_of(mu, s)
P(f"MPC {len(mp)} 판 (μ̂ {mu.min():.2f}~{mu.max():.2f} · 배율 {s.min():.1f}~{s.max():.1f}), PP {len(pp)} · ADPP {len(ad)}")
for k, lab in (("pos", "위치 RMS cm"), ("m50", "큰 슬립 >50 %"), ("m25", "중간 슬립 >25 %")):
    P(f"  기준 {lab}: PP {np.mean([m[k] for m in pp]):.1f} (σ {np.std([m[k] for m in pp], ddof=1):.1f}) · ADPP {np.mean([m[k] for m in ad]):.1f} (σ {np.std([m[k] for m in ad], ddof=1):.1f})")
G = {}
for m in mp:
    G.setdefault((round(m["mu"], 2), round(m["sc"], 2)), []).append(m)
fits = {}
P("\n## 1) 2 차 회귀")
for k, lab in (("pos", "위치 RMS cm"), ("m50", "큰 슬립 >50 %"), ("m25", "중간 슬립 >25 %")):
    y = np.array([m[k] for m in mp]); b, *_ = np.linalg.lstsq(X, y, rcond=None); r = y - X @ b
    loo = []
    for i in range(len(y)):
        kk = np.arange(len(y)) != i; bi, *_ = np.linalg.lstsq(X[kk], y[kk], rcond=None); loo.append(y[i] - X[i] @ bi)
    rep = np.sqrt(np.mean([np.var([m[k] for m in v], ddof=1) for v in G.values() if len(v) > 1]))
    fits[k] = b
    P(f"- {lab}: R² {1 - r.var() / y.var():.2f} · 남는 차 σ {r.std(ddof=6):.2f} · 한 판 빼기 RMS {np.sqrt(np.mean(np.square(loo))):.2f} · 같은 조합 반복 σ {rep:.2f}")

MU = np.round(np.arange(0.45, 0.801, 0.05), 2); SC = np.round(np.arange(0.9, 1.51, 0.1), 2)
P("\n## 2) 예측 격자 — 칸 = 위치 / 큰 슬립 / 중간 슬립. ◆ = 위치 < 4.0 cm 이면서 큰 슬립 < ADPP 평균. (밖) = 판이 없는 배율 1.5 · μ̂ 0.45 등 외삽")
P("| μ̂ \\ 배율 | " + " | ".join(f"{x:g}" for x in SC) + " |")
P("|---|" + "---|" * len(SC))
adm50 = np.mean([m["m50"] for m in ad]); cand = []
for a in MU:
    cells = []
    for c in SC:
        x = X_of([a], [c]); p_, b_, m_ = (float(x @ fits[k]) for k in ("pos", "m50", "m25"))
        near = any(abs(m["mu"] - a) <= 0.05 + 1e-9 and abs(m["sc"] - c) <= 0.1 + 1e-9 for m in mp)
        ok = p_ < 4.0 and b_ < adm50
        cells.append(("◆" if ok else "") + f"{p_:.1f}/{b_:.1f}/{m_:.0f}" + ("" if near else " (밖)"))
        if ok and near:
            cand.append((b_, a, c, p_, m_))
    P(f"| {a:.2f} | " + " | ".join(cells) + " |")
P("\n◆ 이면서 판이 근처에 있는 칸, 큰 슬립 작은 순:")
for b_, a, c, p_, m_ in sorted(cand)[:8]:
    P(f"- μ̂ {a:.2f} · 배율 {c:g}: 위치 {p_:.1f} · 큰 슬립 {b_:.1f} · 중간 슬립 {m_:.0f}")

P("\n## 3) 배율로 묶은 실측 (μ̂ ≥ 0.50 MPC 판만) — 회귀 없이")
for lo, hi in ((0.65, 0.75), (0.95, 1.05), (1.05, 1.25), (1.25, 1.45)):
    v = [m for m in mp if m["mu"] >= 0.495 and lo <= m["sc"] <= hi]
    if v:
        P(f"- 배율 {lo:.2f}~{hi:.2f}: n {len(v)} · 위치 {np.mean([m['pos'] for m in v]):.1f} · 큰 슬립 {np.mean([m['m50'] for m in v]):.1f} (중앙 {np.median([m['m50'] for m in v]):.1f}) · 중간 슬립 {np.mean([m['m25'] for m in v]):.1f}"
          f"  [판: " + " ".join(f"{m['mu']:.2f}·{m['sc']:g}→{m['m50']:.1f}" for m in v) + "]")
out.close()
