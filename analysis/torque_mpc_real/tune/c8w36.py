"""c8w36 (2026-11-29 00:38): circles8 width 3.5 (원 지름 1.75 m) · speed 1.26 (바퀴 속도 예산 99 %) · accel 1.5, amrseq MPC→PP→ADPP × 6.
지표 = tools/tune_metrics.py (11-28 분석과 같은 정의). Welch t · Mann–Whitney U (양측). 판별 표·판 순서·모터 온도.
source install/setup.bash 뒤 nice -n 19 /usr/bin/python3 c8w36.py → c8w36_out.txt"""
import os
import sys

import numpy as np
from scipy.stats import mannwhitneyu, ttest_ind

sys.path.insert(0, "/home/smoc/capston/capston/src/amr_basic_stack/controller/mpc/tools")
import tune_metrics as TM  # noqa: E402
from bag_runs import runs  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
BAG = "/home/smoc/capston/capston/bags/2026-11-29/003832_c8w36"
K = [("pos", "위치 RMS cm"), ("pos_max", "위치 최대 cm"), ("head", "헤딩 RMS °"), ("m50", "큰 슬립 %"), ("m25", "중간 슬립 %"),
     ("sv", "slip vel RMS cm/s (참고)"), ("dtick", "떨림 mN·m (참고)"), ("along", "뒤처짐 cm (참고)"), ("inside", "안쪽 cm (참고)")]
out = open(os.path.join(HERE, "c8w36_out.txt"), "w")


def P(*a):
    print(*a); print(*a, file=out)


RS = runs(BAG); D = TM.read(BAG)
rows = []
for r in RS:
    if not r["armed"]:
        continue
    (t0, t1), = r["armed"][:1]
    m = TM.metrics_full(D, t0, t1)
    m.update(run=r["run"], ctrl=(r["controller"] or "?").lower(), h=(r["mpc"] or {}).get("load_com_height"))
    rows.append(m)
P(f"{BAG}: 판 {len(rows)} 개, MPC h (live) = {sorted({x['h'] for x in rows if x['ctrl'] == 'mpc'})}")
P("\n판별 (판 · 제어기 · 모터 °C · 위치 · 최대 · 헤딩 · 큰 · 중간)")
for x in rows:
    P(f"  {x['run']:2d} {x['ctrl']:4s} {x['temp']:.1f} °C · {x['pos']:.2f} · {x['pos_max']:.1f} · {x['head']:.2f} · {x['m50']:.1f} · {x['m25']:.1f}")
G = {c: [x for x in rows if x["ctrl"] == c] for c in ("mpc", "pp", "adpp")}
P("\n| 지표 | MPC | PP | ADPP | MPC−PP p (W / MW) | MPC−ADPP p (W / MW) | 판단 |")
P("|---|---|---|---|---|---|---|")
for k, lab in K:
    a = {c: np.array([x[k] for x in G[c]]) for c in G}
    cell = lambda v: f"{v.mean():.2f} ± {v.std(ddof=1):.2f}"
    pw1, pm1 = ttest_ind(a["mpc"], a["pp"], equal_var=False).pvalue, mannwhitneyu(a["mpc"], a["pp"]).pvalue
    pw2, pm2 = ttest_ind(a["mpc"], a["adpp"], equal_var=False).pvalue, mannwhitneyu(a["mpc"], a["adpp"]).pvalue
    if "참고" in lab:
        j = ""
    else:
        lo = a["mpc"].mean() < a["pp"].mean() and a["mpc"].mean() < a["adpp"].mean()
        sig = max(pw1, pw2) < 0.05 and max(pm1, pm2) < 0.05
        j = "이김 (둘 다 p<0.05)" if lo and sig else ("평균만 낮음" if lo else "못 이김")
    P(f"| {lab} | {cell(a['mpc'])} | {cell(a['pp'])} | {cell(a['adpp'])} | {pw1:.3f} / {pm1:.3f} | {pw2:.3f} / {pm2:.3f} | {j} |")
# 판별로 겹치나: MPC 최악 판 대 PP·ADPP 최선 판
P("\n판 범위가 겹치는가 (MPC 가장 나쁜 판 vs PP·ADPP 가장 좋은 판):")
for k, lab in K[:5]:
    mw = max(x[k] for x in G["mpc"]); ob = min(x[k] for c in ("pp", "adpp") for x in G[c])
    P(f"  {lab}: MPC 최악 {mw:.2f} {'<' if mw < ob else '≥'} 두 PP 최선 {ob:.2f}")
out.close()
