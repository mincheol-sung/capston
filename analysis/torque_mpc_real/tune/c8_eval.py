"""원 8 자 세 제어기 bag 하나를 새 정의로 판정 (2026-11-29). 사용: c8_eval.py <bag 폴더> <이름>
반드시 이길 다섯 지표: 법선 오차 RMS · 법선 오차 최대 (contouring, tune_metrics.contour_metrics) · 헤딩 RMS (사영점 경로 방향 기준) ·
  큰 슬립 % (|λ|>0.5) · 중간 슬립 % (|λ|>0.25). 참고: 같은 시각 추종 오차 RMS · 뒤처짐 · 법선 부호 평균 · slip velocity · 떨림.
판단: MPC 평균이 PP·ADPP 둘 다보다 낮고 둘 다 Welch p < 0.05 → 이김, 평균만 낮으면 "평균만 가장 낮음", 아니면 못 이김.
중간 슬립 구간 나누기: 기준 요 속도 부호 (+ 왼쪽 원 · − 오른쪽 원) 의 등속 구간 (기준 속력 ≥ 95 % · |ω_ref| ≥ 90 % 최고) 과 나머지 (가감속·교차).
출력: <이름>_out.txt · <이름>_metrics.png · <이름>_time.png · <이름>_paths.png
source install/setup.bash 뒤 nice -n 19 /usr/bin/python3 c8_eval.py <bag> <이름>"""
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
BAG, TAG = os.path.abspath(sys.argv[1]), sys.argv[2]
CTRL = ("mpc", "pp", "adpp")
NAME = {"mpc": "MPC", "pp": "PP", "adpp": "ADPP"}
COL = {"mpc": "#2a78d6", "pp": "#eb6834", "adpp": "#1baf7a"}
MK = {"mpc": "o", "pp": "s", "adpp": "^"}
INK, INK2, GRID = "#0b0b0b", "#52514e", "#e4e3df"
KEYS = [("cn_rms", "법선 오차 RMS [cm]", True), ("cn_max", "법선 오차 최대 [cm]", True), ("hp_rms", "헤딩 RMS [°] (사영점 기준)", True),
        ("m50", "큰 슬립 (|λ|>0.5) [% 시간]", True), ("m25", "중간 슬립 (|λ|>0.25) [% 시간]", True),
        ("pos", "참고: 같은 시각 추종 오차 RMS [cm]", False), ("lag_p", "참고: 뒤처짐 평균 [cm] (+ = 뒤)", False),
        ("sv", "참고: slip velocity RMS [cm/s]", False), ("dtick", "참고: 모터 명령 떨림 [mN·m]", False)]
for fp in ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
    if os.path.exists(fp):
        font_manager.fontManager.addfont(fp); plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp).get_name(); break
plt.rcParams.update({"axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": INK2,
                     "xtick.color": INK2, "ytick.color": INK2})
out = open(os.path.join(HERE, f"{TAG}_out.txt"), "w")


def P(*a):
    print(*a); print(*a, file=out)


RS = runs(BAG); D = TM.read(BAG)
rows = []
cond = None
for r in RS:
    if not r["armed"]:
        continue
    (t0, t1), = r["armed"][:1]
    cfg = (r.get("ref") or {}).get("cfg") or {}
    cond = cond or f"{cfg.get('shape')} width {cfg.get('width')} (원 지름 {float(cfg.get('width', 0)) / 2:g} m) · speed {cfg.get('speed')} · accel {cfg.get('accel')}"
    m = TM.metrics(D, t0, t1)
    full = TM.metrics_full(D, t0, t1)
    c = TM.contour_metrics(D, t0, t1)
    A = np.abs(m["_Lf"]).max(1); tl = m["_tl"]; R, trR = m["_R"], m["_trR"] - t0
    wr = np.interp(tl, trR, R[:, 5]); vr = np.interp(tl, trR, np.hypot(R[:, 3], R[:, 4]))
    arc = (vr >= 0.95 * vr.max()) & (np.abs(wr) >= 0.9 * np.abs(wr).max())
    seg = {"L": arc & (wr > 0), "R": arc & (wr < 0), "O": ~arc}
    row = {**full, **{k: v for k, v in c.items()}, "run": r["run"], "ctrl": (r["controller"] or "?").lower(), "h": (r["mpc"] or {}).get("load_com_height"),
           "_m": m, "_A": A, "_tl": tl}
    for k, msk in seg.items():
        row[f"m25_{k}"] = 100 * float(np.mean(A[msk] > 0.25)) if msk.any() else np.nan
        row[f"sh_{k}"] = 100 * float(np.mean(msk))
        row[f"med_{k}"] = float(np.median(A[msk])) if msk.any() else np.nan
    rows.append(row)
G = {c: [x for x in rows if x["ctrl"] == c] for c in CTRL}
P(f"{BAG}\n조건: {cond} · MPC h {sorted({x['h'] for x in G['mpc']})} · 판 {len(rows)} (MPC {len(G['mpc'])} · PP {len(G['pp'])} · ADPP {len(G['adpp'])})")
P(f"모터 온도 {min(x['temp'] for x in rows):.1f}~{max(x['temp'] for x in rows):.1f} °C")
P("\n판별: 판 · 제어기 · °C · 법선 RMS / 최대 · 헤딩 · 큰 · 중간")
for x in rows:
    P(f"  {x['run']:2d} {x['ctrl']:4s} {x['temp']:.1f} · {x['cn_rms']:5.2f} / {x['cn_max']:5.1f} · {x['hp_rms']:5.2f} · {x['m50']:4.1f} · {x['m25']:4.1f}")
P("\n| 지표 | MPC | PP | ADPP | p MPC−PP (W/MW) | p MPC−ADPP (W/MW) | 판단 |")
P("|---|---|---|---|---|---|---|")
verdict = {}
for k, lab, must in KEYS:
    a = {c: np.array([x[k] for x in G[c]]) for c in CTRL}
    p1, q1 = stats.ttest_ind(a["mpc"], a["pp"], equal_var=False).pvalue, stats.mannwhitneyu(a["mpc"], a["pp"]).pvalue
    p2, q2 = stats.ttest_ind(a["mpc"], a["adpp"], equal_var=False).pvalue, stats.mannwhitneyu(a["mpc"], a["adpp"]).pvalue
    j = ""
    if must:
        lo = a["mpc"].mean() < min(a["pp"].mean(), a["adpp"].mean())
        j = "이김 (둘 다 p<0.05)" if lo and max(p1, p2) < 0.05 else ("평균만 가장 낮음" if lo else "못 이김")
        verdict[k] = j
    P(f"| {lab} | " + " | ".join(f"{a[c].mean():.2f} ± {a[c].std(ddof=1):.2f}" for c in CTRL) + f" | {p1:.3f} / {q1:.3f} | {p2:.3f} / {q2:.3f} | {j} |")
P(f"\n다섯 지표 중 '이김' {sum(v.startswith('이김') for v in verdict.values())} · '평균만' {sum(v.startswith('평균') for v in verdict.values())} · '못 이김' {sum(v == '못 이김' for v in verdict.values())}")
P("\n중간 슬립 구간 나누기 (6 판 평균): 제어기 | 왼쪽 원 등속 % (시간 몫) | 오른쪽 원 등속 % (시간 몫) | 가감속·교차 % (시간 몫) | |λ| 중앙 왼쪽 / 오른쪽")
for c in CTRL:
    g = G[c]
    mm = lambda k: np.nanmean([x[k] for x in g])
    P(f"  {NAME[c]:5s} | {mm('m25_L'):5.1f} ({mm('sh_L'):.0f} %) | {mm('m25_R'):5.1f} ({mm('sh_R'):.0f} %) | {mm('m25_O'):5.1f} ({mm('sh_O'):.0f} %) | "
      f"{mm('med_L'):.3f} / {mm('med_R'):.3f}")
out.close()

# 그림 1 지표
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
    ax.set_title(f"{lab}\n{verdict.get(k, '참고')} · p(MPC−PP) {p1:.3f} · p(MPC−ADPP) {p2:.3f}", fontsize=10, loc="left", color=INK)
    ax.set_xticks(range(3)); ax.set_xticklabels([NAME[c] for c in CTRL]); ax.set_xlim(-0.5, 2.85)
    ax.grid(axis="y", color=GRID, lw=0.8); ax.set_axisbelow(True)
    if k != "lag_p":
        ax.set_ylim(bottom=0)
fig.suptitle(f"{cond} · h 0 ({os.path.basename(BAG)}) — 위치 오차 = 경로 법선 방향 오차\n"
             "점 = 판, 검은 막대 = 평균, 회색 막대 = 95 % 구간. 위 다섯 칸 = 반드시 이길 지표 (낮을수록 좋음), 아래 넷 = 참고", fontsize=11.5, x=0.01, ha="left", color=INK)
fig.tight_layout(rect=(0, 0, 1, 0.94)); fig.savefig(os.path.join(HERE, f"{TAG}_metrics.png"), dpi=120)

# 그림 2 시간 (법선 오차 · 최대 |λ|)
fig, axs = plt.subplots(2, 1, figsize=(13, 8.5), sharex=True)
grid_t = np.arange(0.0, 25.0, 0.02); T_ok = []
for c in CTRL:
    E, L = [], []
    for x in G[c]:
        e = np.interp(grid_t, x["_ts"], 100 * np.abs(x["_cn"]), left=np.nan, right=np.nan)
        lam = np.interp(grid_t, x["_tl"], x["_A"], left=np.nan, right=np.nan)
        axs[0].plot(grid_t, e, color=COL[c], lw=0.7, alpha=0.35); axs[1].plot(grid_t, lam, color=COL[c], lw=0.6, alpha=0.25)
        E.append(e); L.append(lam)
    E, L = np.array(E), np.array(L); ok = np.isfinite(E).sum(0) >= 4
    with np.errstate(all="ignore"):
        axs[0].plot(grid_t, np.where(ok, np.nanmean(E, 0), np.nan), color=COL[c], lw=2.2, label=f"{NAME[c]} (6 판 평균)")
        axs[1].plot(grid_t, np.where(ok, np.nanmean(L, 0), np.nan), color=COL[c], lw=2.2, label=f"{NAME[c]} (6 판 평균)")
    T_ok.append(grid_t[ok])
fl = [f for f in G["mpc"][0]["_m"]["_flip"]]
tt = np.concatenate(T_ok)
for ax in axs:
    for f in fl:
        if tt.min() < f < tt.max():
            ax.axvline(f, color=INK2, lw=1, ls=":")
    ax.grid(color=GRID, lw=0.8); ax.legend(loc="upper left", frameon=False, fontsize=9)
for yv in (0.25, 0.5):
    axs[1].axhline(yv, color=INK2, lw=1, ls="--")
axs[1].set_xlim(tt.min() - 0.2, tt.max() + 0.2); axs[1].set_ylim(0, 1.0)
axs[0].set_ylabel("법선 오차 |e_n| [cm]"); axs[1].set_ylabel("네 바퀴 중 최대 |λ|"); axs[1].set_xlabel("무장 뒤 시간 [s]")
axs[0].set_title("시간에 따른 법선 오차 (위) · 슬립 (아래) — 가는 선 = 판, 굵은 선 = 평균, 점선 = 기준 요 속도 부호가 바뀌는 시각", loc="left", fontsize=10.5)
fig.tight_layout(); fig.savefig(os.path.join(HERE, f"{TAG}_time.png"), dpi=120)

# 그림 3 경로
fig, axs = plt.subplots(1, 3, figsize=(15, 5.8), sharex=True, sharey=True)
for ax, c in zip(axs, CTRL):
    for j, x in enumerate(G[c]):
        ax.plot(x["_p"][:, 0], x["_p"][:, 1], color=COL[c], lw=1.0, alpha=0.7, label="판 (SLAM 로봇 중심)" if j == 0 else None, zorder=3)
    x0 = G[c][0]
    ax.plot(x0["_foot"][:, 0], x0["_foot"][:, 1], color=INK, lw=1.2, ls="--", label="기준 경로", zorder=2)
    w = max(G[c], key=lambda x: x["cn_max"]); i = int(np.argmax(np.abs(w["_cn"])))
    ax.plot([w["_p"][i, 0], w["_foot"][i, 0]], [w["_p"][i, 1], w["_foot"][i, 1]], color=INK, lw=2, zorder=5)
    ax.plot(*w["_p"][i], marker="D", ms=8, color=INK, mec="white", zorder=6, label=f"법선 오차 최대 {w['cn_max']:.0f} cm (판 {w['run']})")
    ax.set_title(f"{NAME[c]} — 법선 오차 RMS {np.mean([x['cn_rms'] for x in G[c]]):.1f} cm", loc="left", fontsize=10.5, color=INK)
    ax.set_aspect("equal"); ax.grid(color=GRID, lw=0.8); ax.legend(loc="lower left", fontsize=8.5, frameon=False); ax.set_xlabel("지도 x [m]")
axs[0].set_ylabel("지도 y [m]")
fig.suptitle("경로 — ◆ 와 짧은 선 = 경로에서 법선 방향으로 가장 멀리 벗어난 자리", fontsize=11.5, x=0.01, ha="left", color=INK)
fig.tight_layout(rect=(0, 0, 1, 0.94)); fig.savefig(os.path.join(HERE, f"{TAG}_paths.png"), dpi=120)
print(f"그림: {TAG}_metrics.png · {TAG}_time.png · {TAG}_paths.png")
