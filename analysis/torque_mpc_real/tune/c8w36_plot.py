"""c8w36 (원 지름 1.75 m · 1.26 m/s · accel 1.5 · h 0, MPC→PP→ADPP × 6) 그림 세 장.
  c8w36_metrics.png : 지표 9 개 (반드시 이길 5 + 참고 4) — 판별 점 · 평균 (가로 막대) · 95 % 구간 (t), 제목에 MPC 대 PP · ADPP Welch p
  c8w36_paths.png   : 제어기마다 6 판 SLAM 로봇 중심 경로 + 기준 (지도 좌표)
  c8w36_time.png    : 시간에 따른 위치 오차 · 네 바퀴 중 최대 |λ̃| (10 Hz LPF) — 판별 가는 선 + 평균 굵은 선, 교차점 시각 점선
지표 정의 = tools/tune_metrics.py. 색 = dataviz 기본 범주 팔레트 1~3 (파랑 · 주황 · 청록) + 마커 모양 (● ■ ▲) 으로 제어기 구분.
source install/setup.bash 뒤 nice -n 19 /usr/bin/python3 c8w36_plot.py"""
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
KEYS = [("pos", "위치 RMS [cm]", True), ("pos_max", "위치 최대 [cm]", True), ("head", "헤딩 RMS [°]", True),
        ("m50", "큰 슬립 (|λ|>0.5) [% 시간]", True), ("m25", "중간 슬립 (|λ|>0.25) [% 시간]", True),
        ("sv", "slip velocity RMS [cm/s]", False), ("dtick", "모터 명령 떨림 [mN·m]", False),
        ("along", "진행 뒤처짐 평균 [cm]", False), ("inside", "원 안쪽 치우침 평균 [cm] (− = 바깥)", False)]

for fp in ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
           "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc"):
    if os.path.exists(fp):
        font_manager.fontManager.addfont(fp)
        plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp).get_name()
        break
plt.rcParams.update({"axes.unicode_minus": False, "axes.edgecolor": INK2, "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "axes.titlecolor": INK, "axes.spines.top": False, "axes.spines.right": False})

RS = runs(BAG)
D = TM.read(BAG)
rows = []
for r in RS:
    if not r["armed"]:
        continue
    (t0, t1), = r["armed"][:1]
    m = TM.metrics(D, t0, t1)
    Lf = m["_Lf"]
    m["m25"] = 100 * float(np.mean(np.abs(Lf).max(1) > 0.25))
    m["run"], m["ctrl"] = r["run"], (r["controller"] or "?").lower()
    rows.append(m)
G = {c: [x for x in rows if x["ctrl"] == c] for c in CTRL}

# ── 1) 지표 ──
fig, axs = plt.subplots(3, 3, figsize=(13.5, 11))
rng = np.random.default_rng(1)
for ax, (k, lab, must) in zip(axs.flat, KEYS):
    v = {c: np.array([x[k] for x in G[c]]) for c in CTRL}
    for i, c in enumerate(CTRL):
        a = v[c]; n = len(a)
        xs = i + rng.uniform(-0.13, 0.13, n)
        ax.scatter(xs, a, s=46, marker=MK[c], color=COL[c], edgecolor="white", linewidth=1.2, zorder=3)
        mu = a.mean(); h = stats.t.ppf(0.975, n - 1) * a.std(ddof=1) / np.sqrt(n)
        ax.plot([i - 0.28, i + 0.28], [mu, mu], color=INK, lw=2, solid_capstyle="round", zorder=4)
        ax.plot([i + 0.33, i + 0.33], [mu - h, mu + h], color=INK2, lw=2, solid_capstyle="round", zorder=4)
        ax.annotate(f"{mu:.1f}", (i + 0.37, mu), va="center", fontsize=9, color=INK)
    p1 = stats.ttest_ind(v["mpc"], v["pp"], equal_var=False).pvalue
    p2 = stats.ttest_ind(v["mpc"], v["adpp"], equal_var=False).pvalue
    if must:
        win = v["mpc"].mean() < v["pp"].mean() and v["mpc"].mean() < v["adpp"].mean() and max(p1, p2) < 0.05
        tag = "MPC 둘 다 이김" if win else ("MPC 평균만 가장 낮음" if (v["mpc"].mean() < min(v["pp"].mean(), v["adpp"].mean())) else "MPC 못 이김")
    else:
        tag = "참고"
    ax.set_title(f"{lab}\n{tag} · p(MPC−PP) {p1:.3f} · p(MPC−ADPP) {p2:.3f}", fontsize=10, loc="left")
    ax.set_xticks(range(3)); ax.set_xticklabels([NAME[c] for c in CTRL], fontsize=10)
    ax.set_xlim(-0.5, 2.85); ax.grid(axis="y", color=GRID, lw=0.8); ax.set_axisbelow(True)
    if k in ("pos", "pos_max", "head", "m50", "m25", "sv", "dtick"):
        ax.set_ylim(bottom=0)
fig.suptitle("원 8 자 지름 1.75 m (width 3.5) · 1.26 m/s · 가속 1.5 · h 0 — 제어기마다 6 판 (003832_c8w36)\n"
             "점 = 판, 검은 가로 막대 = 평균, 회색 세로 막대 = 95 % 구간, λ = slip_logger 슬립률 (10 Hz LPF). 위 다섯 칸은 낮을수록 좋음 (반드시 이길 지표), 아래 넷은 참고",
             fontsize=11.5, color=INK, x=0.01, ha="left")
fig.tight_layout(rect=(0, 0, 1, 0.94))
fig.savefig(os.path.join(HERE, "c8w36_metrics.png"), dpi=120)

# ── 2) 경로 ──
fig, axs = plt.subplots(1, 3, figsize=(15, 5.6), sharex=True, sharey=True)
for ax, c in zip(axs, CTRL):
    ref = G[c][0]
    R = ref["_R"]
    ax.plot(R[:, 0], R[:, 1], color=INK, lw=1.2, ls="--", label="기준", zorder=2)
    for j, x in enumerate(G[c]):
        w = x["_win"]
        ax.plot(x["_sx"][w], x["_sy"][w], color=COL[c], lw=1.0, alpha=0.75, label="판 (SLAM 로봇 중심)" if j == 0 else None, zorder=3)
    worst = max(G[c], key=lambda x: x["pos_max"])
    i = np.argmax(np.where(worst["_win"], worst["_epos"], -1))
    ax.plot(worst["_sx"][i], worst["_sy"][i], marker="X", ms=10, color=INK, mec="white", zorder=5,
            label=f"가장 큰 오차 {100 * worst['_epos'][i]:.0f} cm (판 {worst['run']})")
    ax.set_title(f"{NAME[c]} — 위치 RMS 평균 {np.mean([x['pos'] for x in G[c]]):.1f} cm", loc="left", fontsize=11)
    ax.set_aspect("equal"); ax.grid(color=GRID, lw=0.8); ax.legend(loc="lower left", fontsize=8.5, frameon=False)
    ax.set_xlabel("지도 x [m]")
axs[0].set_ylabel("지도 y [m]")
fig.suptitle("경로 — 제어기마다 6 판 겹침 (점선 = 기준, X = 그 제어기 판 중 가장 큰 오차)", fontsize=11.5, x=0.01, ha="left", color=INK)
fig.tight_layout(rect=(0, 0, 1, 0.94))
fig.savefig(os.path.join(HERE, "c8w36_paths.png"), dpi=120)

# ── 3) 시간 ──
fig, axs = plt.subplots(2, 1, figsize=(13, 8.5), sharex=True)
grid_t = np.arange(0.0, 18.0, 0.02)
T_ok = []
for c in CTRL:
    E, L = [], []
    for x in G[c]:
        w = x["_win"]
        e = np.interp(grid_t, x["_ts"][w], 100 * x["_epos"][w], left=np.nan, right=np.nan)
        lam = np.interp(grid_t, x["_tl"], np.abs(x["_Lf"]).max(1), left=np.nan, right=np.nan)
        axs[0].plot(grid_t, e, color=COL[c], lw=0.7, alpha=0.35)
        axs[1].plot(grid_t, lam, color=COL[c], lw=0.6, alpha=0.25)
        E.append(e); L.append(lam)
    E, L = np.array(E), np.array(L)
    ok = (np.isfinite(E).sum(0) >= 4)                       # 6 판 중 4 판 이상 있는 시각만 평균 (끝 꼬리 · 이른 한 판 빼기)
    with np.errstate(all="ignore"):
        axs[0].plot(grid_t, np.where(ok, np.nanmean(E, 0), np.nan), color=COL[c], lw=2.2, label=f"{NAME[c]} (6 판 평균)")
        axs[1].plot(grid_t, np.where(ok, np.nanmean(L, 0), np.nan), color=COL[c], lw=2.2, label=f"{NAME[c]} (6 판 평균)")
    T_ok.append(grid_t[ok])
fl = G["mpc"][0]["_flip"]
for ax in axs:
    for f in fl:
        ax.axvline(f, color=INK2, lw=1, ls=":")
    ax.grid(color=GRID, lw=0.8); ax.legend(loc="upper left", frameon=False, fontsize=9)
for yv in (0.25, 0.5):
    axs[1].axhline(yv, color=INK2, lw=1, ls="--")
    axs[1].annotate(f"|λ| {yv}", (grid_t[-1], yv), xytext=(-4, 3), textcoords="offset points", ha="right", fontsize=8.5, color=INK2)
axs[0].set_ylabel("위치 오차 [cm]"); axs[1].set_ylabel("네 바퀴 중 최대 |λ| (슬립률)"); axs[1].set_xlabel("무장 뒤 시간 [s]")
axs[1].set_ylim(0, 1.0)
tt = np.concatenate(T_ok)
axs[1].set_xlim(tt.min() - 0.2, tt.max() + 0.2)
axs[0].annotate("첫 원 (왼쪽으로 돎)", (0.5 * (tt.min() + fl[0]), 38), ha="center", fontsize=10, color=INK2)
axs[0].annotate("둘째 원 (오른쪽으로 돎)", (0.5 * (fl[0] + tt.max()), 38), ha="center", fontsize=10, color=INK2)
axs[0].set_title("시간에 따른 위치 오차 (위) · 슬립 (아래) — 가는 선 = 판, 굵은 선 = 평균, 점선 = 기준 요 속도 부호가 바뀌는 시각 (원 교차)",
                 loc="left", fontsize=10.5)
fig.tight_layout()
fig.savefig(os.path.join(HERE, "c8w36_time.png"), dpi=120)
print("그림: c8w36_metrics.png · c8w36_paths.png · c8w36_time.png")
