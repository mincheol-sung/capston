"""c8w36 — 위치 오차를 두 갈래로 나눈다 (2026-11-29 사용자: "가장 큰 오차 표시가 눈으로 보는 것과 다르다").
  추종 오차 (trajectory tracking error) e(t) = |p_ref(t) − p(t)| — 지금까지 "위치 RMS·최대" (tune_metrics.metrics 의 _epos).
    시간을 기준으로 재므로 로봇이 경로 위에 있어도 기준점보다 늦으면 커진다.
  경로 이탈 (contouring error, Lam·Manzie·Good 2010 MPCC 의 용어) d(t) = 로봇 중심에서 기준 경로 (판 전체 기준 점열) 까지 최단 거리.
    눈으로 보는 "경로에서 벗어난 정도". 뒤처짐 (lag error) = 같은 시각 기준점까지 경로를 따라 잰 몫과 다르다.
그림 c8w36_paths2.png: 제어기마다 추종 오차 최대 시각의 로봇 자리 (X) · 그 시각 기준점 (○) 을 선으로 잇고, 경로 이탈 최대 자리 (◆) 를 따로.
source install/setup.bash 뒤 nice -n 19 /usr/bin/python3 c8w36_contour.py → c8w36_contour_out.txt · c8w36_paths2.png"""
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
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
for fp in ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
    if os.path.exists(fp):
        font_manager.fontManager.addfont(fp); plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp).get_name(); break
plt.rcParams.update({"axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False})
out = open(os.path.join(HERE, "c8w36_contour_out.txt"), "w")


def P(*a):
    print(*a); print(*a, file=out)


RS = runs(BAG); D = TM.read(BAG)
rows = []
for r in RS:
    if not r["armed"]:
        continue
    (t0, t1), = r["armed"][:1]
    m = TM.metrics(D, t0, t1)
    w = m["_win"]; sx, sy, ts = m["_sx"], m["_sy"], m["_ts"]
    R, tr = m["_R"], m["_trR"] - t0
    # 기준 경로 점열 (판 전체, 촘촘히 보간) — 최단 거리용
    tt = np.linspace(tr[0], tr[-1], 6000)
    px, py = np.interp(tt, tr, R[:, 0]), np.interp(tt, tr, R[:, 1])
    P_ = np.column_stack([px, py])
    X = np.column_stack([sx[w], sy[w]])
    dist = np.sqrt(((X[:, None, :] - P_[None, :, :]) ** 2).sum(-1)).min(1)          # 경로 이탈 d(t)
    e = m["_epos"][w]
    i_e = int(np.argmax(e)); i_d = int(np.argmax(dist))
    xr, yr = np.interp(ts[w][i_e], tr, R[:, 0]), np.interp(ts[w][i_e], tr, R[:, 1])
    rows.append(dict(run=r["run"], ctrl=(r["controller"] or "?").lower(), e_rms=100 * np.sqrt(np.mean(e ** 2)), e_max=100 * e.max(),
                     d_rms=100 * np.sqrt(np.mean(dist ** 2)), d_max=100 * dist.max(), lag=m["along"], lag_r=m["along_r"],
                     X=X, P=P_, i_e=i_e, i_d=i_d, ref_at_e=(xr, yr), t_e=ts[w][i_e], t_d=ts[w][i_d], dist_at_e=100 * dist[i_e]))
G = {c: [x for x in rows if x["ctrl"] == c] for c in CTRL}
P("판 · 제어기 · 추종 오차 RMS / 최대 [cm] · 경로 이탈 RMS / 최대 [cm] · 뒤처짐 평균 / RMS [cm] · 추종 오차 최대 시각의 경로 이탈 [cm]")
for x in rows:
    P(f"  {x['run']:2d} {x['ctrl']:4s} {x['e_rms']:5.2f} / {x['e_max']:5.1f} · {x['d_rms']:5.2f} / {x['d_max']:5.1f} · {x['lag']:+5.2f} / {x['lag_r']:5.2f} · "
      f"{x['dist_at_e']:4.1f} (그때 t {x['t_e']:.1f} s, 경로 이탈 최대는 t {x['t_d']:.1f} s)")
P("\n| 지표 (6 판 평균 ± 표준편차) | MPC | PP | ADPP | p MPC−PP | p MPC−ADPP |")
P("|---|---|---|---|---|---|")
for k, lab in (("e_rms", "추종 오차 RMS cm (= 위치 RMS)"), ("e_max", "추종 오차 최대 cm (= 위치 최대)"), ("d_rms", "경로 이탈 RMS cm"),
               ("d_max", "경로 이탈 최대 cm"), ("lag_r", "뒤처짐 RMS cm")):
    a = {c: np.array([x[k] for x in G[c]]) for c in CTRL}
    P(f"| {lab} | " + " | ".join(f"{a[c].mean():.2f} ± {a[c].std(ddof=1):.2f}" for c in CTRL) +
      f" | {stats.ttest_ind(a['mpc'], a['pp'], equal_var=False).pvalue:.3f} | {stats.ttest_ind(a['mpc'], a['adpp'], equal_var=False).pvalue:.3f} |")
out.close()

fig, axs = plt.subplots(1, 3, figsize=(15, 5.8), sharex=True, sharey=True)
for ax, c in zip(axs, CTRL):
    ax.plot(G[c][0]["P"][:, 0], G[c][0]["P"][:, 1], color=INK, lw=1.2, ls="--", label="기준 경로", zorder=2)
    for j, x in enumerate(G[c]):
        ax.plot(x["X"][:, 0], x["X"][:, 1], color=COL[c], lw=1.0, alpha=0.7, label="판 (SLAM 로봇 중심)" if j == 0 else None, zorder=3)
    we = max(G[c], key=lambda x: x["e_max"]); wd = max(G[c], key=lambda x: x["d_max"])
    pe, rf = we["X"][we["i_e"]], we["ref_at_e"]
    ax.plot([pe[0], rf[0]], [pe[1], rf[1]], color=INK, lw=1.5, zorder=5)
    ax.plot(*pe, marker="X", ms=10, color=INK, mec="white", zorder=6, label=f"추종 오차 최대 {we['e_max']:.0f} cm 때 로봇 (판 {we['run']})")
    ax.plot(*rf, marker="o", ms=8, mfc="white", mec=INK, mew=1.8, zorder=6, label="그 시각 기준점")
    pd = wd["X"][wd["i_d"]]
    ax.plot(*pd, marker="D", ms=8, color=INK, mec="white", zorder=6, label=f"경로 이탈 최대 {wd['d_max']:.0f} cm (판 {wd['run']})")
    ax.set_title(f"{NAME[c]} — 추종 오차 RMS {np.mean([x['e_rms'] for x in G[c]]):.1f} · 경로 이탈 RMS {np.mean([x['d_rms'] for x in G[c]]):.1f} cm",
                 loc="left", fontsize=10.5)
    ax.set_aspect("equal"); ax.grid(color=GRID, lw=0.8); ax.legend(loc="lower left", fontsize=8, frameon=False)
    ax.set_xlabel("지도 x [m]")
axs[0].set_ylabel("지도 y [m]")
fig.suptitle("경로 — X 와 ○ 를 잇는 선 = 추종 오차 (같은 시각 기준점까지, 뒤처짐 포함), ◆ = 경로에서 가장 멀리 벗어난 자리 (최단 거리)",
             fontsize=11.5, x=0.01, ha="left", color=INK)
fig.tight_layout(rect=(0, 0, 1, 0.94))
fig.savefig(os.path.join(HERE, "c8w36_paths2.png"), dpi=120)
print("그림 c8w36_paths2.png")
