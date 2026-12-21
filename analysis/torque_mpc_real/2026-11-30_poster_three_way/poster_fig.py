"""포스터 IV 장 그림·표 (2026-11-30). poster_data.py 가 만든 poster_runs.pkl 을 읽는다.
시나리오마다 세 장:
  S{n}_traj.png  — 궤적 겹치기: 기준 경로 (검은 점선) + 세 제어기 (굵은 선 = 위치 RMS 가 중앙값인 판, 가는 선 = 나머지 판), SLAM 로봇 중심
  S{n}_slip.png  — 슬립 지표: 왼쪽 = 대표 판의 바퀴별 슬립률 시간 그래프 (제어기마다 한 칸), 오른쪽 = 바퀴별 |λ| > 50 % (진한) · > 25 % (옅은) 시간 % (6 판 평균 ± 표준편차)
  S{n}_table.png — 세 제어기 지표 표 (평균 ± 표준편차, 6 판): 위치 RMS · 헤딩 RMS · 큰 슬립 % · 중간 슬립 %
그리고 poster_overview.png (세 시나리오 한눈에), summary_out.txt (숫자·p 값·쓴 bag).
python3 -I poster_fig.py"""
import os
import pickle

import numpy as np
from scipy import stats
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Patch
from matplotlib.lines import Line2D

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = pickle.load(open(os.path.join(HERE, "poster_runs.pkl"), "rb"))
CTRL = ("mpc", "pp", "adpp")
NAME = {"mpc": "MPC (제안)", "pp": "PP", "adpp": "ADPP"}
SHORT = {"mpc": "MPC", "pp": "PP", "adpp": "ADPP"}
CCOL = {"mpc": "#7c3aed", "pp": "#b91c1c", "adpp": "#6b7280"}   # 제어기 색 — 바퀴 색 (파랑·주황·초록·노랑) 과 겹치지 않게
WHEEL = ("FL", "FR", "RL", "RR")
WCOL = ("#2a78d6", "#eb6834", "#1baf7a", "#eda100")          # 첨부 그림과 같은 바퀴 색
INK, INK2, MUTED, GRID, SURF = "#0b0b0b", "#52514e", "#8a8984", "#e6e5e1", "#ffffff"
SC = {"S1": ("Scenario 1", "지그재그 — 직선 5 개 × 2 m · 30° · 꼭짓점 통과 0.3 m/s · 가속 1.15 m/s²"),
      "S2": ("Scenario 2", "꺾은선 — 최고 1.5 m/s · 가속 1.5 m/s² · 꼭짓점 통과"),
      "S3": ("Scenario 3", "원 8 자 — 원 지름 1.75 m · 1.0 m/s · 가속 1.5 m/s²")}
MET = [("pos", "위치 RMS [cm]", "{:.2f}"), ("head", "헤딩 RMS [°]", "{:.2f}"), ("m50", "큰 슬립 [%]  (|λ|>0.5)", "{:.1f}"), ("m25", "중간 슬립 [%]  (|λ|>0.25)", "{:.1f}")]

for fp in ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
    if os.path.exists(fp):
        font_manager.fontManager.addfont(fp); plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp).get_name(); break
plt.rcParams.update({"axes.unicode_minus": False, "font.size": 11, "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2,
                     "ytick.color": INK2, "figure.facecolor": SURF, "axes.facecolor": SURF, "axes.spines.top": False, "axes.spines.right": False})
DPI = 300
out = open(os.path.join(HERE, "summary_out.txt"), "w")


def P(*a):
    print(*a); print(*a, file=out)


def group(sid):
    return {c: [x for x in RUNS if x["sid"] == sid and x["ctrl"] == c] for c in CTRL}


def rep(runs):
    """위치 RMS 가 중앙값인 판 (짝수 개면 중앙 둘 중 작은 쪽)."""
    s = sorted(runs, key=lambda x: x["pos"]); return s[(len(s) - 1) // 2]


def ms(v):
    v = np.asarray(v, float); return v.mean(), v.std(ddof=1)


P("포스터 IV 장 — 세 시나리오 × 세 제어기 (2026-11-30, poster_fig.py)")
P("bag:")
for sid in ("S1", "S2", "S3"):
    G = group(sid); b = sorted({x["bag"] for c in CTRL for x in G[c]})
    P(f"  {sid} {SC[sid][0]} ({SC[sid][1]}): {', '.join(b)} — 판 번호 " +
      " / ".join(f"{SHORT[c]} {[x['run'] for x in G[c]]}" for c in CTRL))
m0 = next(x["mpc"] for x in RUNS if x["mpc"])
P(f"MPC 설정 (bag 의 /torque_mpc/config): {m0}")
P("지표: 위치 = 경로 법선 방향 오차 (contouring error) RMS, 헤딩 = 사영점 경로 방향 기준, 슬립률 λ 10 Hz LPF, 큰·중간 슬립 = 네 바퀴 중 최대 |λ| > 0.5 · 0.25 인 시간 %")

summary = {}
for sid in ("S1", "S2", "S3"):
    G = group(sid); title, desc = SC[sid]
    P(f"\n== {title} · {desc}")
    P(f"   모터 온도 {min(x['temp'] for c in CTRL for x in G[c]):.1f}~{max(x['temp'] for c in CTRL for x in G[c]):.1f} °C · 대표 판 (위치 RMS 중앙값): " +
      ", ".join(f"{SHORT[c]} {rep(G[c])['run']}" for c in CTRL))
    P("   | 지표 | MPC | PP | ADPP | MPC 대비 PP | MPC 대비 ADPP | p (MPC−PP / MPC−ADPP, Welch) |")
    summary[sid] = {}
    for k, lab, f in MET + [("sv", "참고: slip velocity RMS [cm/s] (정식 용어 아님)", "{:.2f}"), ("pos_same_time", "참고: 같은 시각 추종 오차 RMS [cm]", "{:.2f}")]:
        a = {c: np.array([x[k] for x in G[c]]) for c in CTRL}
        mu = {c: a[c].mean() for c in CTRL}
        d_pp, d_ad = 100 * (mu["mpc"] / mu["pp"] - 1), 100 * (mu["mpc"] / mu["adpp"] - 1)
        p1 = stats.ttest_ind(a["mpc"], a["pp"], equal_var=False).pvalue; p2 = stats.ttest_ind(a["mpc"], a["adpp"], equal_var=False).pvalue
        summary[sid][k] = dict(a=a, d_pp=d_pp, d_ad=d_ad, p1=p1, p2=p2)
        P(f"   | {lab} | " + " | ".join(f"{f.format(a[c].mean())} ± {f.format(a[c].std(ddof=1))}" for c in CTRL) +
          f" | {'▼' if d_pp < 0 else '▲'}{abs(d_pp):.0f} % | {'▼' if d_ad < 0 else '▲'}{abs(d_ad):.0f} % | {p1:.3f} / {p2:.3f} |")
    P("   바퀴별 |λ|>0.5 · >0.25 시간 % (6 판 평균): " + " · ".join(
        f"{SHORT[c]} " + " ".join(f"{w} {np.mean([x['p50'][i] for x in G[c]]):.1f}/{np.mean([x['p25'][i] for x in G[c]]):.1f}" for i, w in enumerate(WHEEL)) for c in CTRL))

    # ── 1) 궤적 겹치기 ──
    fig, ax = plt.subplots(figsize=(6.2, 5.6))
    r0 = rep(G["mpc"])
    ax.plot(r0["foot"][:, 0], r0["foot"][:, 1], color=INK, lw=1.6, ls=(0, (5, 3)), zorder=5, label="기준 경로")
    for c in CTRL:
        for x in G[c]:
            ax.plot(x["path"][:, 0], x["path"][:, 1], color=CCOL[c], lw=0.7, alpha=0.22, zorder=2)
        r = rep(G[c]); mu, sd = ms([x["pos"] for x in G[c]])
        ax.plot(r["path"][:, 0], r["path"][:, 1], color=CCOL[c], lw=2.0, alpha=0.95, zorder=3 + (c == "mpc"),
                label=f"{NAME[c]}  위치 RMS {mu:.2f} cm")
    ax.set_aspect("equal"); ax.grid(color=GRID, lw=0.7); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.19), ncol=2, frameon=False, fontsize=9)   # 경로를 안 가리게 그림 아래에
    ax.set_title(f"{title} — 궤적 겹치기", loc="left", fontsize=12, color=INK)
    fig.text(0.01, 0.005, "굵은 선 = 위치 RMS 중앙값 판, 가는 선 = 나머지 5 판 (SLAM 로봇 중심)", fontsize=7.5, color=MUTED)
    fig.tight_layout(rect=(0, 0.03, 1, 1)); fig.savefig(os.path.join(HERE, f"{sid}_traj.png"), dpi=DPI, bbox_inches="tight"); plt.close(fig)

    # ── 2) 슬립 지표 (첨부 그림 방식) ──
    fig = plt.figure(figsize=(13, 7.2))
    gs = fig.add_gridspec(3, 2, width_ratios=[2.25, 1.0], hspace=0.35, wspace=0.16, left=0.07, right=0.985, top=0.835, bottom=0.09)
    tmax = max(rep(G[c])["tl"].max() for c in CTRL); tmin = min(rep(G[c])["tl"].min() for c in CTRL)
    for j, c in enumerate(CTRL):
        ax = fig.add_subplot(gs[j, 0]); r = rep(G[c])
        tl, Lf = r["tl"], r["Lf"].astype(float)
        cut = np.flatnonzero(np.diff(tl) > 0.05) + 1                 # 창 밖 (속력 ≤ 0.05 m/s) 틈은 선을 끊는다
        tl = np.insert(tl, cut, np.nan); Lf = np.insert(Lf, cut, np.nan, axis=0)
        for i, w in enumerate(WHEEL):
            ax.plot(tl, Lf[:, i], color=WCOL[i], lw=1.0)
        for yv, ls in ((0.25, (0, (1, 2))), (0.5, (0, (4, 3)))):
            ax.axhline(yv, color=MUTED, lw=0.8, ls=ls); ax.axhline(-yv, color=MUTED, lw=0.8, ls=ls)
        ax.set_ylim(-1.6, 1.6); ax.set_xlim(tmin - 0.3, tmax + 0.3); ax.set_yticks([-1, -0.5, 0, 0.5, 1]); ax.grid(axis="x", color=GRID, lw=0.6)
        ax.set_ylabel("슬립률 λ")
        ax.set_title(f"{NAME[c]} — 판 {r['run']} (위치 RMS 중앙값 판)   네 바퀴 중 최대 |λ|>0.5: {r['m50']:.1f} %  ·  >0.25: {r['m25']:.1f} %",
                     loc="left", fontsize=10, color=INK, pad=4)
        if j == 2:
            ax.set_xlabel("무장 뒤 시간 [s]")
        else:
            ax.tick_params(labelbottom=False)
        ax.text(0.995, 0.04, "헛돎 ↑ / 끌림 ↓", transform=ax.transAxes, ha="right", fontsize=8, color=MUTED)
    ax = fig.add_subplot(gs[:, 1]); bw = 0.19; x0 = np.arange(3)
    for i, w in enumerate(WHEEL):
        for k, c in enumerate(CTRL):
            p25 = [x["p25"][i] for x in G[c]]; p50 = [x["p50"][i] for x in G[c]]
            xs = x0[k] + (i - 1.5) * (bw + 0.02)
            ax.bar(xs, np.mean(p25), bw, color=WCOL[i], alpha=0.28, edgecolor=WCOL[i], lw=1.0, zorder=2)
            ax.bar(xs, np.mean(p50), bw, color=WCOL[i], edgecolor=SURF, lw=0.6, zorder=3)
            ax.errorbar(xs, np.mean(p25), yerr=np.std(p25, ddof=1), color=INK2, lw=0.8, capsize=2, zorder=4)
            ax.errorbar(xs, np.mean(p50), yerr=np.std(p50, ddof=1), color=INK, lw=0.8, capsize=2, zorder=4)
    top = max(np.mean([x["p25"][i] for x in G[c]]) + np.std([x["p25"][i] for x in G[c]], ddof=1) for c in CTRL for i in range(4))
    for k, c in enumerate(CTRL):
        a50, s50 = ms([x["m50"] for x in G[c]]); a25, s25 = ms([x["m25"] for x in G[c]])
        ax.text(x0[k], top * 1.08, f"최대 바퀴\n>50 % {a50:.1f}±{s50:.1f}\n>25 % {a25:.1f}±{s25:.1f}", ha="center", va="bottom", fontsize=8.2, color=INK)
    ax.set_xticks(x0); ax.set_xticklabels([SHORT[c] for c in CTRL], fontsize=11); ax.set_ylim(0, top * 1.42)
    ax.set_ylabel("창 안 시간 중 %"); ax.grid(axis="y", color=GRID, lw=0.6); ax.set_axisbelow(True)
    ax.set_title("바퀴별 |λ| > 50 % (진한) · > 25 % (옅은)\n6 판 평균 ± 표준편차", loc="left", fontsize=10, color=INK, pad=4)
    hw = [Line2D([], [], color=WCOL[i], lw=2.2) for i in range(4)] + [Line2D([], [], color=MUTED, lw=0.9, ls=(0, (1, 2))), Line2D([], [], color=MUTED, lw=0.9, ls=(0, (4, 3)))]
    fig.legend(hw, list(WHEEL) + ["±0.25", "±0.5"], loc="upper left", bbox_to_anchor=(0.065, 0.93), ncol=6, frameon=False, fontsize=10)
    fig.text(0.07, 0.975, f"{title} — 슬립 지표 · {desc}", fontsize=13, color=INK, va="top")
    fig.text(0.07, 0.945, "슬립률 λ = /slip_logger/slip, 10 Hz 1차 Butterworth filtfilt · 창 = 무장 중 · 추정 속력 > 0.05 m/s · "
             "큰·중간 슬립 = 네 바퀴 중 최대 |λ| 가 0.5 · 0.25 를 넘는 시간 비율 (프로젝트 지표)", fontsize=8, color=MUTED, va="top")
    fig.savefig(os.path.join(HERE, f"{sid}_slip.png"), dpi=DPI); plt.close(fig)

    # ── 3) 표 ──
    fig, ax = plt.subplots(figsize=(6.4, 1.9)); ax.axis("off")
    cols = ["지표"] + [SHORT[c] for c in CTRL]
    cell = []
    for k, lab, f in MET:
        a = summary[sid][k]["a"]; best = min(CTRL, key=lambda c: a[c].mean())
        cell.append([lab] + [(f"{f.format(a[c].mean())} ± {f.format(a[c].std(ddof=1))}", c == best) for c in CTRL])
    tb = ax.table(cellText=[[r[0]] + [v for v, _ in r[1:]] for r in cell], colLabels=cols, cellLoc="center", colLoc="center", loc="upper center",
                  colWidths=[0.36, 0.213, 0.213, 0.213])
    tb.auto_set_font_size(False); tb.set_fontsize(10); tb.scale(1, 1.55)
    for (i, j), cl in tb.get_celld().items():
        cl.set_edgecolor(GRID); cl.set_linewidth(0.8)
        if i == 0:
            cl.set_facecolor("#f3f2ef"); cl.get_text().set_color(CCOL.get(CTRL[j - 1], INK) if j else INK); cl.get_text().set_weight("bold")
        elif j == 0:
            cl.get_text().set_ha("left"); cl._loc = "left"; cl.PAD = 0.04
        elif cell[i - 1][j][1]:
            cl.get_text().set_weight("bold"); cl.set_facecolor("#eef5fd")
    d = summary[sid]["pos"]
    ax.set_title(f"{title} — 세 제어기 지표 (평균 ± 표준편차, 6 판)", loc="left", fontsize=11, color=INK)
    fig.text(0.02, -0.02, f"굵게 = 가장 낮은 값 (낮을수록 좋음). 위치 RMS: MPC 가 PP 대비 {'▼' if d['d_pp'] < 0 else '▲'}{abs(d['d_pp']):.0f} %, "
             f"ADPP 대비 {'▼' if d['d_ad'] < 0 else '▲'}{abs(d['d_ad']):.0f} %", fontsize=8, color=INK2)
    fig.savefig(os.path.join(HERE, f"{sid}_table.png"), dpi=DPI, bbox_inches="tight"); plt.close(fig)

# ── 한눈에 (포스터 IV 장 배치 미리 보기) ──
fig = plt.figure(figsize=(15, 13.5))
gs = fig.add_gridspec(3, 3, width_ratios=[1.0, 1.25, 0.95], hspace=0.38, wspace=0.22, left=0.04, right=0.99, top=0.94, bottom=0.04)
for row, sid in enumerate(("S1", "S2", "S3")):
    G = group(sid); title, desc = SC[sid]
    ax = fig.add_subplot(gs[row, 0]); r0 = rep(G["mpc"])
    ax.plot(r0["foot"][:, 0], r0["foot"][:, 1], color=INK, lw=1.4, ls=(0, (5, 3)), zorder=5)
    for c in CTRL:
        r = rep(G[c]); ax.plot(r["path"][:, 0], r["path"][:, 1], color=CCOL[c], lw=1.6, zorder=3 + (c == "mpc"))
    ax.set_aspect("equal"); ax.grid(color=GRID, lw=0.6); ax.tick_params(labelsize=8)
    ax.set_title(f"{title} — {desc.split(' — ')[0]}", loc="left", fontsize=11, color=INK)
    ax = fig.add_subplot(gs[row, 1]); bw = 0.19; x0 = np.arange(3)
    for i, w in enumerate(WHEEL):
        for k, c in enumerate(CTRL):
            xs = x0[k] + (i - 1.5) * (bw + 0.02)
            ax.bar(xs, np.mean([x["p25"][i] for x in G[c]]), bw, color=WCOL[i], alpha=0.28, edgecolor=WCOL[i], lw=0.8)
            ax.bar(xs, np.mean([x["p50"][i] for x in G[c]]), bw, color=WCOL[i], edgecolor=SURF, lw=0.5)
    ax.set_xticks(x0); ax.set_xticklabels([SHORT[c] for c in CTRL]); ax.grid(axis="y", color=GRID, lw=0.6); ax.set_axisbelow(True)
    ax.set_title("바퀴별 |λ|>50 % (진한) · >25 % (옅은) [시간 %], 6 판 평균", loc="left", fontsize=10, color=INK)
    ax = fig.add_subplot(gs[row, 2]); ax.axis("off")
    txt = []
    for k, lab, f in MET:
        a = summary[sid][k]["a"]
        txt.append([lab.split("  ")[0]] + [f"{f.format(a[c].mean())}±{f.format(a[c].std(ddof=1))}" for c in CTRL])
    tb = ax.table(cellText=txt, colLabels=["지표"] + [SHORT[c] for c in CTRL], cellLoc="center", loc="center", colWidths=[0.34, 0.22, 0.22, 0.22])
    tb.auto_set_font_size(False); tb.set_fontsize(9); tb.scale(1, 1.7)
    for (i, j), cl in tb.get_celld().items():
        cl.set_edgecolor(GRID)
        if i == 0:
            cl.set_facecolor("#f3f2ef"); cl.get_text().set_weight("bold")
    d = summary[sid]["pos"]
    ax.set_title(f"위치 RMS: PP 대비 {'▼' if d['d_pp'] < 0 else '▲'}{abs(d['d_pp']):.0f} % · ADPP 대비 {'▼' if d['d_ad'] < 0 else '▲'}{abs(d['d_ad']):.0f} %",
                 loc="left", fontsize=10, color=INK)
hl = [Line2D([], [], color=INK, lw=1.4, ls=(0, (5, 3)))] + [Line2D([], [], color=CCOL[c], lw=2) for c in CTRL] + [Patch(color=WCOL[i]) for i in range(4)]
fig.legend(hl, ["기준 경로"] + [NAME[c] for c in CTRL] + list(WHEEL), loc="upper left", bbox_to_anchor=(0.04, 0.985), ncol=8, frameon=False, fontsize=10)
fig.savefig(os.path.join(HERE, "poster_overview.png"), dpi=150); plt.close(fig)
out.close()
print("그림:", ", ".join(f"{s}_{k}.png" for s in ("S1", "S2", "S3") for k in ("traj", "slip", "table")), "· poster_overview.png")
