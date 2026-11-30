"""c8w36 — 위치 오차를 경로 법선 방향 오차 (contouring error) 로 다시 (2026-11-29 사용자 결정: 접선 방향 오차는 배제).
반드시 이길 다섯 지표 (새 정의): 법선 오차 RMS · 법선 오차 최대 · 헤딩 (사영점 경로 방향 기준) · 큰 슬립 % · 중간 슬립 %.
참고: 같은 시각 추종 오차 RMS (예전 "위치 RMS"), 같은 시각 헤딩 (예전), 뒤처짐 (lag, 사영 기준).
지표 = tools/tune_metrics.py metrics_full · contour_metrics. 검산: c8w36_contour.py 의 창 없는 최단 거리 최대 (d_max) 와 비교.
source install/setup.bash 뒤 nice -n 19 /usr/bin/python3 c8w36_normal.py → c8w36_normal_out.txt · c8w36_normal_metrics.png · c8w36_normal_paths.png"""
import os
import sys

import numpy as np
from scipy import stats

sys.path.insert(0, "/home/smoc/capston/capston/src/amr_basic_stack/controller/mpc/tools")
import tune_metrics as TM  # noqa: E402
from bag_runs import runs  # noqa: E402

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
BAG = "/home/smoc/capston/capston/bags/2026-11-29/003832_c8w36"
CTRL = ("mpc", "pp", "adpp")
NAME = {"mpc": "MPC", "pp": "PP", "adpp": "ADPP"}
COL = {"mpc": "#2a78d6", "pp": "#eb6834", "adpp": "#1baf7a"}
MK = {"mpc": "o", "pp": "s", "adpp": "^"}
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
D_MAX_OLD = {1: 10.1, 4: 13.9, 7: 12.0, 10: 6.2, 13: 19.0, 16: 8.1, 2: 7.4, 5: 12.3, 8: 11.4, 11: 8.6, 14: 9.0, 17: 15.2,
             3: 7.4, 6: 10.0, 9: 8.8, 12: 9.0, 15: 7.1, 18: 7.0}          # c8w36_contour_out.txt 경로 이탈 최대 (창 없는 최단 거리)
KEYS = [("cn_rms", "법선 오차 RMS [cm]", True), ("cn_max", "법선 오차 최대 [cm]", True), ("hp_rms", "헤딩 RMS [°] (사영점 경로 방향 기준)", True),
        ("m50", "큰 슬립 (|λ|>0.5) [% 시간]", True), ("m25", "중간 슬립 (|λ|>0.25) [% 시간]", True),
        ("pos", "참고: 같은 시각 추종 오차 RMS [cm]", False), ("head", "참고: 같은 시각 헤딩 RMS [°]", False),
        ("lag_p", "참고: 뒤처짐 평균 [cm] (+ = 뒤)", False), ("cn_in", "참고: 법선 오차 부호 평균 [cm] (+ = 안쪽)", False)]
for fp in ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
    if os.path.exists(fp):
        font_manager.fontManager.addfont(fp); plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp).get_name(); break
plt.rcParams.update({"axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": INK2,
                     "xtick.color": INK2, "ytick.color": INK2})
out = open(os.path.join(HERE, "c8w36_normal_out.txt"), "w")


def P(*a):
    print(*a); print(*a, file=out)


RS = runs(BAG); D = TM.read(BAG)
rows = []
for r in RS:
    if not r["armed"]:
        continue
    (t0, t1), = r["armed"][:1]
    m = TM.metrics_full(D, t0, t1)
    c = TM.contour_metrics(D, t0, t1)
    row = {**m, **{k: v for k, v in c.items()}}
    row.update(run=r["run"], ctrl=(r["controller"] or "?").lower())
    rows.append(row)
G = {c: [x for x in rows if x["ctrl"] == c] for c in CTRL}
P("판 · 제어기 · 법선 RMS / 최대 [cm] (검산: 창 없는 최단 거리 최대) · 헤딩 사영 / 같은 시각 [°] · 뒤처짐 [cm] · 큰 · 중간 [%]")
for x in rows:
    P(f"  {x['run']:2d} {x['ctrl']:4s} {x['cn_rms']:5.2f} / {x['cn_max']:5.1f} ({D_MAX_OLD[x['run']]:5.1f}) · {x['hp_rms']:4.2f} / {x['head']:4.2f} · "
      f"{x['lag_p']:+5.2f} · {x['m50']:4.1f} · {x['m25']:4.1f}")
P("\n| 지표 | MPC | PP | ADPP | p MPC−PP (W/MW) | p MPC−ADPP (W/MW) | 판단 |")
P("|---|---|---|---|---|---|---|")
verdict = {}
for k, lab, must in KEYS:
    a = {c: np.array([x[k] for x in G[c]]) for c in CTRL}
    p1, q1 = stats.ttest_ind(a["mpc"], a["pp"], equal_var=False).pvalue, stats.mannwhitneyu(a["mpc"], a["pp"]).pvalue
    p2, q2 = stats.ttest_ind(a["mpc"], a["adpp"], equal_var=False).pvalue, stats.mannwhitneyu(a["mpc"], a["adpp"]).pvalue
    if must:
        lo = a["mpc"].mean() < min(a["pp"].mean(), a["adpp"].mean())
        j = "이김 (둘 다 p<0.05)" if lo and max(p1, p2) < 0.05 else ("평균만 가장 낮음" if lo else "못 이김")
        verdict[k] = j
    else:
        j = ""
    P(f"| {lab} | " + " | ".join(f"{a[c].mean():.2f} ± {a[c].std(ddof=1):.2f}" for c in CTRL) + f" | {p1:.3f} / {q1:.3f} | {p2:.3f} / {q2:.3f} | {j} |")
out.close()

# 그림 1: 지표
fig, axs = plt.subplots(3, 3, figsize=(13.5, 11))
rng = np.random.default_rng(1)
for ax, (k, lab, must) in zip(axs.flat, KEYS):
    v = {c: np.array([x[k] for x in G[c]]) for c in CTRL}
    for i, c in enumerate(CTRL):
        a = v[c]; n = len(a)
        ax.scatter(i + rng.uniform(-0.13, 0.13, n), a, s=46, marker=MK[c], color=COL[c], edgecolor="white", linewidth=1.2, zorder=3)
        mu = a.mean(); h = stats.t.ppf(0.975, n - 1) * a.std(ddof=1) / np.sqrt(n)
        ax.plot([i - 0.28, i + 0.28], [mu, mu], color=INK, lw=2, zorder=4)
        ax.plot([i + 0.33, i + 0.33], [mu - h, mu + h], color=INK2, lw=2, zorder=4)
        ax.annotate(f"{mu:.1f}", (i + 0.37, mu), va="center", fontsize=9, color=INK)
    p1 = stats.ttest_ind(v["mpc"], v["pp"], equal_var=False).pvalue
    p2 = stats.ttest_ind(v["mpc"], v["adpp"], equal_var=False).pvalue
    tag = verdict.get(k, "참고")
    ax.set_title(f"{lab}\n{tag} · p(MPC−PP) {p1:.3f} · p(MPC−ADPP) {p2:.3f}", fontsize=10, loc="left", color=INK)
    ax.set_xticks(range(3)); ax.set_xticklabels([NAME[c] for c in CTRL]); ax.set_xlim(-0.5, 2.85)
    ax.grid(axis="y", color=GRID, lw=0.8); ax.set_axisbelow(True)
    if k not in ("lag_p", "cn_in"):
        ax.set_ylim(bottom=0)
fig.suptitle("원 8 자 지름 1.75 m · 1.26 m/s · 가속 1.5 · h 0 (003832_c8w36) — 위치 오차 = 경로 법선 방향 (contouring) 오차, 접선 몫 (뒤처짐) 은 뺌\n"
             "점 = 판, 검은 막대 = 평균, 회색 막대 = 95 % 구간. 위 다섯 칸 = 반드시 이길 지표 (낮을수록 좋음), 아래 넷 = 참고", fontsize=11.5, x=0.01, ha="left", color=INK)
fig.tight_layout(rect=(0, 0, 1, 0.94))
fig.savefig(os.path.join(HERE, "c8w36_normal_metrics.png"), dpi=120)

# 그림 2: 경로 + 법선 오차 최대
fig, axs = plt.subplots(1, 3, figsize=(15, 5.8), sharex=True, sharey=True)
R0 = D["R"]
for ax, c in zip(axs, CTRL):
    for j, x in enumerate(G[c]):
        ax.plot(x["_p"][:, 0], x["_p"][:, 1], color=COL[c], lw=1.0, alpha=0.7, label="판 (SLAM 로봇 중심)" if j == 0 else None, zorder=3)
    x0 = G[c][0]
    ax.plot(x0["_foot"][:, 0], x0["_foot"][:, 1], color=INK, lw=1.2, ls="--", label="기준 경로", zorder=2)
    w = max(G[c], key=lambda x: x["cn_max"])
    i = int(np.argmax(np.abs(w["_cn"])))
    ax.plot([w["_p"][i, 0], w["_foot"][i, 0]], [w["_p"][i, 1], w["_foot"][i, 1]], color=INK, lw=2, zorder=5)
    ax.plot(*w["_p"][i], marker="D", ms=8, color=INK, mec="white", zorder=6, label=f"법선 오차 최대 {w['cn_max']:.0f} cm (판 {w['run']})")
    ax.set_title(f"{NAME[c]} — 법선 오차 RMS {np.mean([x['cn_rms'] for x in G[c]]):.1f} cm · 최대 평균 {np.mean([x['cn_max'] for x in G[c]]):.1f} cm",
                 loc="left", fontsize=10.5, color=INK)
    ax.set_aspect("equal"); ax.grid(color=GRID, lw=0.8); ax.legend(loc="lower left", fontsize=8.5, frameon=False); ax.set_xlabel("지도 x [m]")
axs[0].set_ylabel("지도 y [m]")
fig.suptitle("경로 — ◆ 와 짧은 선 = 그 제어기 판 중 경로에서 법선 방향으로 가장 멀리 벗어난 자리 (선 = 경로까지 수직 거리)",
             fontsize=11.5, x=0.01, ha="left", color=INK)
fig.tight_layout(rect=(0, 0, 1, 0.94))
fig.savefig(os.path.join(HERE, "c8w36_normal_paths.png"), dpi=120)
print("그림: c8w36_normal_metrics.png · c8w36_normal_paths.png")
