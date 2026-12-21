"""포스터 IV 장 빈 칸 (Scenario 1~3 의 [그림] · [표]) 을 채우는 겹침 페이지 → overlay.pdf (2026-11-30).
포스터 PDF (PowerPoint 출력, 2551.56 × 3571.68 pt) 와 같은 크기의 투명 페이지에 칸 자리만 흰 바탕 + 벡터 그림으로 그린다.
칸 좌표는 포스터를 72 dpi 로 렌더링해 점선 테두리에서 잰 값 (pt, 왼쪽 위 원점).
  왼쪽 칸 = 궤적 겹치기 (기준 + 세 제어기: 굵은 선 = 위치 RMS 중앙값 판, 가는 선 = 나머지 판, SLAM 로봇 중심)
  오른쪽 칸 = 세 제어기 지표 표 (평균 ± 표준편차, 6 회) + 바퀴별 |λ| > 50 % · > 25 % 시간 비율 막대 (6 회 평균)
시나리오 순서는 포스터 문구·경로 그림을 따른다: 1 = 지그재그, 2 = 꺾은선, 3 = 원 8 자. ▼ __% 칸은 건드리지 않는다.
합치기: gs 로 포스터 위에 overlay.pdf 를 그린다 (poster_overlay.sh).
python3 -I poster_overlay.py"""
import os
import pickle

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Rectangle
from matplotlib.lines import Line2D

HERE = os.path.dirname(os.path.abspath(__file__))
RUNS = pickle.load(open(os.path.join(HERE, "poster_runs.pkl"), "rb"))
PW, PH = 2551.56, 3571.68                                   # 포스터 페이지 [pt]
BOX = {"S1": (1184, 1542), "S2": (1601, 1959), "S3": (2018, 2376)}   # 위·아래 y [pt]
LX, RX = (1606, 1920), (1932, 2373)                          # 왼쪽 (그림) · 오른쪽 (표) 칸 x [pt]
CTRL = ("mpc", "pp", "adpp")
SHORT = {"mpc": "MPC", "pp": "PP", "adpp": "ADPP"}
CCOL = {"mpc": "#0050ff", "pp": "#ff1a1a", "adpp": "#00b33c"}   # 2026-11-30 사용자: 채도 높은 RGB
WHEEL = ("FL", "FR", "RL", "RR")
B50, B25, EDGE = "#111111", "#cfcfcf", "#333333"                 # 막대는 흑백 두 단계 (사용자 요청) — 바퀴는 막대 아래 글자로 구별
INK, INK2, MUTED, GRID = "#111111", "#4a4a4a", "#8a8984", "#e2e1dd"
MET = [("pos", "위치 RMS [cm]", "{:.2f}"), ("head", "헤딩 RMS [°]", "{:.2f}"), ("m50", "큰 슬립 [%]", "{:.1f}"), ("m25", "중간 슬립 [%]", "{:.1f}")]

for fp in ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
    if os.path.exists(fp):
        font_manager.fontManager.addfont(fp); plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp).get_name(); break
plt.rcParams.update({"axes.unicode_minus": False, "axes.spines.top": False, "axes.spines.right": False, "axes.edgecolor": "#bdbcb8",
                     "xtick.color": INK2, "ytick.color": INK2, "axes.labelcolor": INK2, "pdf.fonttype": 42})

fig = plt.figure(figsize=(PW / 72, PH / 72))
fig.patch.set_visible(False)        # 페이지 배경을 아예 안 그린다 — PostScript 로 바꿀 때 투명도가 없어 흰 판이 포스터를 덮는다


def light(c, a):
    """투명도 대신 흰색과 섞은 색 (PostScript 에 알파가 없어서)."""
    r, g, b = matplotlib.colors.to_rgb(c); return (1 - a + a * r, 1 - a + a * g, 1 - a + a * b)


def frac(x0, x1, y0, y1):
    """pt (왼쪽 위 원점) → figure 비율 [left, bottom, width, height]."""
    return [x0 / PW, 1 - y1 / PH, (x1 - x0) / PW, (y1 - y0) / PH]


def white(x0, x1, y0, y1):
    fig.patches.append(Rectangle((x0 / PW, 1 - y1 / PH), (x1 - x0) / PW, (y1 - y0) / PH, transform=fig.transFigure,
                                 facecolor="white", edgecolor="#bdbcb8", lw=1.0, zorder=-5))


def group(sid):
    return {c: [x for x in RUNS if x["sid"] == sid and x["ctrl"] == c] for c in CTRL}


def rep(runs):
    s = sorted(runs, key=lambda x: x["pos"]); return s[(len(s) - 1) // 2]


for sid, (y0, y1) in BOX.items():
    G = group(sid)
    # ── 왼쪽: 궤적 겹치기 ──
    white(LX[0] - 1, LX[1] + 1, y0 - 1, y1 + 1)
    ax = fig.add_axes(frac(LX[0] + 46, LX[1] - 8, y0 + 10, y1 - 70)); ax.patch.set_visible(False)
    r0 = rep(G["mpc"])
    for c in CTRL:
        for x in G[c]:
            ax.plot(x["path"][:, 0], x["path"][:, 1], color=light(CCOL[c], 0.25), lw=0.6, zorder=2)
    for c in CTRL:
        r = rep(G[c]); ax.plot(r["path"][:, 0], r["path"][:, 1], color=CCOL[c], lw=1.8, zorder=3 + (c == "mpc"))
    ax.plot(r0["foot"][:, 0], r0["foot"][:, 1], color=INK, lw=1.3, ls=(0, (4, 2.5)), zorder=6)
    ax.set_aspect("equal", adjustable="datalim"); ax.grid(color=GRID, lw=0.6)
    ax.tick_params(labelsize=12, length=3); ax.set_xlabel("x [m]", fontsize=13, labelpad=1); ax.set_ylabel("y [m]", fontsize=13, labelpad=1)
    lax = fig.add_axes(frac(LX[0] + 6, LX[1] - 6, y1 - 48, y1 - 6)); lax.axis("off"); lax.patch.set_visible(False)
    h = [Line2D([], [], color=INK, lw=1.6, ls=(0, (4, 2.5)))] + [Line2D([], [], color=CCOL[c], lw=2.6) for c in CTRL]
    lax.legend(h, ["기준", "MPC", "PP", "ADPP"], loc="center", ncol=4, frameon=False, fontsize=14, handlelength=1.6, columnspacing=1.0, handletextpad=0.4)

    # ── 오른쪽: 표 + 바퀴별 슬립 막대 ──
    white(RX[0] - 1, RX[1] + 1, y0 - 1, y1 + 1)
    fig.text((RX[0] + 10) / PW, 1 - (y0 + 10) / PH, "세 제어기 지표 (평균 ± 표준편차, 6회)", fontsize=16, fontweight="bold", color=INK, va="top")
    tax = fig.add_axes(frac(RX[0] + 8, RX[1] - 8, y0 + 36, y0 + 178)); tax.axis("off"); tax.patch.set_visible(False)
    cell, best = [], []
    for k, lab, f in MET:
        a = {c: np.array([x[k] for x in G[c]]) for c in CTRL}
        cell.append([lab] + [f"{f.format(a[c].mean())} ± {f.format(a[c].std(ddof=1))}" for c in CTRL])
        best.append(min(CTRL, key=lambda c: a[c].mean()))
    tb = tax.table(cellText=cell, colLabels=["지표"] + [SHORT[c] for c in CTRL], cellLoc="center", loc="upper center",
                   colWidths=[0.28, 0.24, 0.24, 0.24], bbox=[0, 0, 1, 1])
    tb.auto_set_font_size(False); tb.set_fontsize(14)
    for (i, j), cl in tb.get_celld().items():
        cl.set_edgecolor("#d9d8d4"); cl.set_linewidth(0.8)
        if i == 0:
            cl.set_facecolor("#f3f2ef"); cl.get_text().set_weight("bold"); cl.get_text().set_color(CCOL[CTRL[j - 1]] if j else INK)
        elif j == 0:
            cl.get_text().set_ha("left"); cl._loc = "left"; cl.PAD = 0.05
        elif best[i - 1] == CTRL[j - 1]:
            cl.get_text().set_weight("bold")
    bax = fig.add_axes(frac(RX[0] + 50, RX[1] - 10, y0 + 214, y1 - 46)); bax.patch.set_visible(False)
    bw, x0 = 0.19, np.arange(3)
    for i, w in enumerate(WHEEL):
        for k, c in enumerate(CTRL):
            xs = x0[k] + (i - 1.5) * (bw + 0.02)
            bax.bar(xs, np.mean([x["p25"][i] for x in G[c]]), bw, color=B25, edgecolor=EDGE, lw=0.5, zorder=2)
            bax.bar(xs, np.mean([x["p50"][i] for x in G[c]]), bw, color=B50, edgecolor=EDGE, lw=0.5, zorder=3)
    bax.set_xticks(x0); bax.set_xticklabels([SHORT[c] for c in CTRL], fontsize=14); bax.tick_params(axis="x", pad=15)
    for k in range(3):
        for i, w in enumerate(WHEEL):
            bax.text(x0[k] + (i - 1.5) * (bw + 0.02), -0.03, w, transform=bax.get_xaxis_transform(), ha="center", va="top", fontsize=9, color=INK2)
    for t, c in zip(bax.get_xticklabels(), CTRL):
        t.set_color(CCOL[c]); t.set_fontweight("bold")
    bax.tick_params(axis="y", labelsize=12, length=3); bax.tick_params(axis="x", length=0)
    bax.set_ylabel("시간 비율 [%]", fontsize=13, labelpad=2); bax.grid(axis="y", color=GRID, lw=0.6); bax.set_axisbelow(True)
    bax.set_title("바퀴별 슬립 시간 비율 (범례는 맨 위)", loc="left", fontsize=13, color=INK, pad=6)
    top = max(np.mean([x["p25"][i] for x in G[c]]) for c in CTRL for i in range(4))
    bax.set_ylim(0, top * 1.08)
    fig.text((RX[0] + 10) / PW, 1 - (y1 - 8) / PH, "위치 = 경로 법선 오차 · 헤딩 = 경로 방향 기준 · 슬립률 10 Hz LPF, 큰/중간 = 네 바퀴 중 최대 |λ| > 0.5 / 0.25",
             fontsize=9.5, color=MUTED, va="bottom")

# ── 맨 위 통일 범례 (Scenario 1 위 빈 줄, y 1096~1134 pt) — 바퀴 막대 범례를 세 칸에 반복하지 않고 한 번만.
#    흰 판은 안 깐다 (원래 흰 자리 · 포스터 둥근 테두리 선을 덮지 않게)
gax = fig.add_axes(frac(LX[0], 2350, 1096, 1134)); gax.axis("off"); gax.patch.set_visible(False)
gax.set_xlim(0, 2350 - LX[0]); gax.set_ylim(0, 38)
gax.text(4, 19, "바퀴 슬립 막대", fontsize=15, fontweight="bold", color=INK, va="center")
gax.add_patch(Rectangle((130, 10), 22, 18, facecolor=B50, edgecolor=EDGE, lw=0.6))
gax.text(158, 19, "|λ| > 50 %", fontsize=15, color=INK, va="center")
gax.add_patch(Rectangle((262, 10), 22, 18, facecolor=B25, edgecolor=EDGE, lw=0.6))
gax.text(290, 19, "|λ| > 25 %   (무장 중 · 속력 > 0.05 m/s 인 시간 중 %, 6회 평균)", fontsize=15, color=INK, va="center")

out = os.path.join(HERE, "overlay.pdf")
fig.savefig(out)
print("저장:", out)
