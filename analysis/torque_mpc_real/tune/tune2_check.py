"""tune2 (2026-11-29 00:09, amrtune 첫 실차 배치) 정직 점검 — 누적표 판정 (세션 섞음) 과 같은 세션 비교를 나란히.
rows.json (tune_report 누적표) 만 읽는다. Welch t (scipy), 판 수가 적은 칸은 p 를 믿지 말 것.
/usr/bin/python3 tune2_check.py → tune2_check_out.txt"""
import json
import os

import numpy as np
from scipy.stats import ttest_ind

HERE = os.path.dirname(os.path.abspath(__file__))
R = json.load(open(os.path.join(HERE, "rows.json")))
K = [("pos", "위치 RMS"), ("pos_max", "위치 최대"), ("head", "헤딩"), ("m50", "큰 슬립"), ("m25", "중간 슬립")]
T2 = "000948_tune2"
out = open(os.path.join(HERE, "tune2_check_out.txt"), "w")


def P(*a):
    print(*a); print(*a, file=out)


def sel(p, ctrl, cond=None, bag=None, notbag=None):
    return [r for r in R if r["preset"] == p and r["ctrl"] == ctrl and (cond is None or r.get("cond") == cond)
            and (bag is None or r["bag"] == bag) and (notbag is None or r["bag"] != notbag)]


def m(v, k):
    return np.mean([x[k] for x in v]) if v else np.nan


def welch(a, b, k):
    a = [x[k] for x in a]; b = [x[k] for x in b]
    return ttest_ind(a, b, equal_var=False).pvalue if len(a) >= 2 and len(b) >= 2 else np.nan


H = {"h0": "mu0.60_s1.2_h0", "h0.10": "mu0.60_s1.2_h0.1", "h0.15": "mu0.60_s1.2_h0.15"}
for p in ("s1", "s2", "s3"):
    P(f"\n━━ {p}")
    P("| 지표 | PP 전체 | ADPP 전체 | PP tune2 | ADPP tune2 | h0 tune2 | h0.10 tune2 | h0.15 tune2 | h0.15 전체 (n) | h0.15 전체 대 나은 기준 p | h0 전체 → h0.15 전체 p |")
    P("|---|---|---|---|---|---|---|---|---|---|---|")
    for k, lab in K:
        pp, ad = sel(p, "pp"), sel(p, "adpp")
        better = pp if m(pp, k) <= m(ad, k) else ad
        h15 = sel(p, "mpc", H["h0.15"]); h0 = sel(p, "mpc", H["h0"])
        tv = lambda c, cond=None: " / ".join(f"{x[k]:.1f}" for x in sel(p, c, cond, bag=T2)) or "-"
        P(f"| {lab} | {m(pp, k):.2f} | {m(ad, k):.2f} | {tv('pp')} | {tv('adpp')} | {tv('mpc', H['h0'])} | {tv('mpc', H['h0.10'])} | {tv('mpc', H['h0.15'])} | "
          f"{m(h15, k):.2f} ({len(h15)}) | {welch(h15, better, k):.3f} | {welch(h0, h15, k):.3f} |")
# 원 h0.15 판별 (bag · 온도 · 판 순서)
P("\n원 (s1) h 0.15 판별: bag · 판 · 모터 °C · 위치 · 큰 · 중간")
for r in sel("s1", "mpc", H["h0.15"]):
    P(f"- {r['bag']} 판 {r['run']}: {r['temp']:.1f} °C · {r['pos']:.2f} · {r['m50']:.1f} · {r['m25']:.1f}")
P("원 (s1) tune2 세션 전체 판 순서 (판 · 제어기 · 모터 °C · 중간 슬립):")
for r in sorted([r for r in R if r["bag"] == T2 and r["preset"] == "s1"], key=lambda r: r["run"]):
    P(f"  {r['run']:2d} {r['ctrl']:4s} {r.get('cond', ''):18s} {r['temp']:.1f} °C · 중간 {r['m25']:.1f} · 큰 {r['m50']:.1f}")
# 같은 세션 h 효과 (원): h0 대 h>0
s1_t2 = [r for r in R if r["bag"] == T2 and r["preset"] == "s1" and r["ctrl"] == "mpc"]
h0t = [r for r in s1_t2 if r["cond"] == H["h0"]]; hpt = [r for r in s1_t2 if r["cond"] != H["h0"]]
P(f"\n원 tune2 같은 세션: h0 중간 {m(h0t, 'm25'):.1f} (n {len(h0t)}) 대 h 0.10·0.15 중간 {m(hpt, 'm25'):.1f} (n {len(hpt)}), "
  f"PP·ADPP 감시 {m(sel('s1', 'pp', bag=T2), 'm25'):.1f} · {m(sel('s1', 'adpp', bag=T2), 'm25'):.1f}")
# zigzag 큰 슬립 판 편차 → 차 1 %p 를 가르는 데 필요한 판 수 (Welch, 양측 0.05, 검정력 0.8 근사: n ≈ 2 (1.96 + 0.84)² σ² / d²)
for p, k in (("s2", "m50"), ("s2", "m25"), ("s1", "m25"), ("s1", "m50")):
    pool = sel(p, "pp") + sel(p, "adpp") + sel(p, "mpc")
    sd = np.std([x[k] for x in sel(p, "pp")], ddof=1)
    gap = m(sel(p, "mpc", H["h0.15"]), k) - min(m(sel(p, "pp"), k), m(sel(p, "adpp"), k))
    n_need = 2 * (1.96 + 0.84) ** 2 * sd ** 2 / max(abs(gap), 1e-9) ** 2
    P(f"{p} {dict(K)[k]}: PP 판 σ {sd:.1f} %p, h0.15 − 나은 기준 = {gap:+.1f} %p → 이 차를 가르려면 제어기마다 약 {n_need:.0f} 판")
out.close()
