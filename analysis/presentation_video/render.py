"""발표 영상 오른쪽 화면: RViz 처럼 map 위에 기준 경로 · 지나간 경로 · 로봇을 실시간으로 (2026-11-29).

  /usr/bin/python3 render.py CACHE.pkl RUN [--fps 30] [--size 840x1080] [--rot 0] [--ghost RUN,RUN] [--pre 2] [--post 2]

  RUN      extract.py 가 출력한 run 번호
  --ghost  같은 경로의 다른 회차를 같은 시계(무장 시각 기준)로 함께 그린다 (얇게). 같은 세션 회차만 쓸 것
  --rot    화면 회전 [deg] — 카메라가 보는 방향에 map 을 맞춘다 (반시계 +)
출력  out/run<RUN>_right.mp4 (H.264, OpenCV FFMPEG backend) + .json (T0 · 출발 시각 onset [영상 s] — compose.py 싱크용)
      영상 시각 τ = 0 이 무장 시각 t_on − pre. 프레임 k 의 bag 시각 = t_on − pre + k / fps (header stamp 축)

그리는 것 (데이터 = extract.py 머리주석)
  map         /map_carto. 어두운 배경 (free 어두운 회색 · occupied 밝은 회색 · unknown = 배경) — 흰 글씨가 읽히게
  기준 경로    기준열 전체 (굵은 연회색 — paths_overlay.png 와 같은 표현. RViz 색 120,120,255 는 C 파랑과 겹쳐서 안 쓴다)
  지나간 경로  /tracked_pose → base_footprint, 표본 사이는 cubic spline 보간 (표시 전용 — 10 Hz 라 각지는 것을 없앤다)
  로봇        URDF base 상자 0.286 × 0.188 m, 중심 x +0.0074 (amr_basic_base.urdf.xacro) + 헤딩 화살표
  기준점      그 시각의 기준 위치 (점)
  글자        제어기 · 경로 · 시각 · 지금 위치 오차 · 누적 위치 RMS (창 = 기준 속력 > 0.05, seq_s1.metrics 와 같은 값)
"""
import argparse
import json
import os
import pickle

import cv2
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
BODY_X, BODY_Y, BODY_CX = 0.28584, 0.18841, 0.00744
CTRL = {"mpc": ("C (MPC)", "#3d8ef0"), "pp": ("PP", "#f07a3d"), "adpp": ("ADPP", "#2fd08a")}
SHAPE = {"circles8": "s1 circles8", "zigzag": "s2 zigzag", "polyline": "s3 polyline"}
BG, REF = "#303030", (0.80, 0.80, 0.80)

fp = [f for f in font_manager.findSystemFonts() if "NotoSansCJK" in f and "Regular" in f]
if fp:
    font_manager.fontManager.addfont(fp[0])
    plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp[0]).get_name()
plt.rcParams["axes.unicode_minus"] = False


def rot2(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s], [s, c]])


def map_rgb(M):
    g = M["grid"]
    rgb = np.empty(g.shape + (3,))
    rgb[:] = (0.19, 0.19, 0.19)                                   # unknown (−1) = 배경
    known = g >= 0
    occ = np.clip(g / 100.0, 0, 1)
    v = 0.25 + 0.60 * occ                                         # free 0.25 (어두운 회색) → occupied 0.85 (벽이 밝게)
    rgb[known] = np.stack([v, v, v], -1)[known]
    return rgb


def interp_pose(sl, t):
    """표시용 보간: x·y 는 cubic spline (10 Hz 표본 사이가 각지지 않게), ψ 는 선형. 오차·RMS 계산에는 쓰지 않는다."""
    from scipy.interpolate import CubicSpline
    k = np.r_[True, np.diff(sl[:, 0]) > 0]
    s = sl[k]
    t = np.clip(t, s[0, 0], s[-1, 0])
    return CubicSpline(s[:, 0], s[:, 1])(t), CubicSpline(s[:, 0], s[:, 2])(t), np.interp(t, s[:, 0], np.unwrap(s[:, 3]))


def dense_trail(sl, t0, t1, dt=0.01):
    """표시용 보간 경로 (t, x, y) — t0..t1 안의 SLAM 표본 사이를 dt 로 채운다."""
    tt = np.arange(max(t0, sl[0, 0]), min(t1, sl[-1, 0]), dt)
    x, y, _ = interp_pose(sl, tt)
    return np.c_[tt, x, y]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cache"); ap.add_argument("run", type=int)
    ap.add_argument("--fps", type=float, default=30.0); ap.add_argument("--size", default="840x1080")
    ap.add_argument("--rot", type=float, default=0.0); ap.add_argument("--ghost", default="")
    ap.add_argument("--pre", type=float, default=2.0); ap.add_argument("--post", type=float, default=2.0)
    ap.add_argument("--margin", type=float, default=0.45); ap.add_argument("--out", default="")
    ap.add_argument("--bare", action="store_true", help="싱크 시험용 가짜 카메라: 로봇 몸체만 (궤적·기준·글자 없음)")
    a = ap.parse_args()
    C = pickle.load(open(a.cache, "rb"))
    byrun = {r["run"]: r for r in C["runs"]}
    R = byrun[a.run]
    ghosts = [byrun[int(g)] for g in a.ghost.split(",") if g]
    W, H = (int(v) for v in a.size.split("x"))
    Rm = rot2(np.radians(a.rot))
    tf = lambda xy: xy @ Rm.T                                     # 화면 좌표 = R(rot)·map 좌표

    t_on = R["t_on"]
    win = R["err"][:, 2] > 0.5
    t_end = R["err"][win, 0].max() if win.any() else R["t_off"]
    T0, T1 = t_on - a.pre, t_end + a.post
    nfr = int((T1 - T0) * a.fps) + 1

    fig = plt.figure(figsize=(W / 100, H / 100), dpi=100, facecolor=BG)
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_facecolor(BG); ax.set_axis_off(); ax.set_aspect("equal")

    # 보이는 범위 = 기준 경로 + 이 회차 경로 bbox + margin
    refxy = R["ref"][(R["ref"][:, 0] >= t_on) & (R["ref"][:, 0] <= t_end), 1:3]
    trail_all = dense_trail(R["sl"], t_on, T1)
    pts = tf(np.vstack([refxy, trail_all[:, 1:3]]))
    lo, hi = pts.min(0) - a.margin, pts.max(0) + a.margin
    cx, cy = (lo + hi) / 2; half = max((hi - lo)[0] / W, (hi - lo)[1] / H) / 2
    ax.set_xlim(cx - half * W, cx + half * W); ax.set_ylim(cy - half * H, cy + half * H)

    # map (회전은 imshow 대신 pcolormesh 없이 — 셀 중심을 점으로 돌리면 느리니, rot 가 0 이 아니면 transform 사용)
    M = C["map"]
    if M is not None:
        import matplotlib.transforms as mt
        h, w = M["grid"].shape
        ext = (M["ox"], M["ox"] + w * M["res"], M["oy"], M["oy"] + h * M["res"])
        im = ax.imshow(map_rgb(M), origin="lower", extent=ext, interpolation="nearest", zorder=0)
        im.set_transform(mt.Affine2D().rotate_deg(a.rot) + ax.transData)
    # 1 m grid (RViz Grid)
    g0 = np.floor((np.array([cx, cy]) - half * max(W, H)) )
    for v in np.arange(g0.min() - 2, g0.min() + 2 * half * max(W, H) + 4, 1.0):
        ax.axvline(v, color=(0.63, 0.63, 0.64), lw=0.5, alpha=0.35, zorder=1)
        ax.axhline(v, color=(0.63, 0.63, 0.64), lw=0.5, alpha=0.35, zorder=1)

    ax.plot(*tf(refxy).T, color=REF, lw=9.0, alpha=0.35, zorder=2, solid_capstyle="round")
    lab, col = CTRL.get(R["controller"], (str(R["controller"]), "#3d8ef0"))
    gl = []
    for g in ghosts:
        gt = dense_trail(g["sl"], g["t_on"], g["t_on"] + (T1 - t_on))
        gcol = CTRL.get(g["controller"], ("", "#aaaaaa"))[1]
        ln, = ax.plot([], [], color=gcol, lw=1.6, alpha=0.55, zorder=3)
        gl.append((ln, gt, g["t_on"]))
    trail, = ax.plot([], [], color=col, lw=3.2, zorder=4, solid_capstyle="round")
    body = Polygon(np.zeros((4, 2)), closed=True, fc=col, ec="white", lw=1.5, alpha=0.95, zorder=5); ax.add_patch(body)
    head, = ax.plot([], [], color="white", lw=2.5, zorder=6)
    tgt, = ax.plot([], [], "o", ms=9, mfc="none", mec=REF, mew=2.5, zorder=6)

    fs = H / 1080
    txt = dict(color="white", transform=ax.transAxes, va="top", zorder=10)
    ax.text(0.03, 0.97, f"{SHAPE.get(R['shape'], R['shape'])}  ·  {lab}", fontsize=30 * fs, weight="bold", **txt)
    clock = ax.text(0.03, 0.915, "", fontsize=22 * fs, **txt)
    errt = ax.text(0.03, 0.87, "", fontsize=22 * fs, **txt)
    gleg = list(dict.fromkeys((CTRL[g["controller"]][0] + " (같은 세션 회차)", CTRL[g["controller"]][1]) for g in ghosts))   # 제어기마다 한 줄
    leg = [("기준 경로", REF), (f"{lab} 실제 경로 (SLAM)", col)] + gleg
    for i, (s, c) in enumerate(leg):
        ax.text(0.03, 0.06 + 0.04 * (len(leg) - 1 - i), "━  " + s, color=c, fontsize=18 * fs, transform=ax.transAxes, va="bottom", zorder=10)

    corners = np.array([[BODY_X / 2, BODY_Y / 2], [-BODY_X / 2, BODY_Y / 2], [-BODY_X / 2, -BODY_Y / 2], [BODY_X / 2, -BODY_Y / 2]]) + [BODY_CX, 0]
    E = R["err"]
    os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
    dst = a.out or os.path.join(HERE, "out", f"run{a.run}_right.mp4")
    vw = cv2.VideoWriter(dst, cv2.VideoWriter_fourcc(*"avc1"), a.fps, (W, H))
    for k in range(nfr):
        t = T0 + k / a.fps
        sel = trail_all[:, 0] <= t
        trail.set_data(*tf(trail_all[sel, 1:3]).T) if sel.any() else trail.set_data([], [])
        for ln, gt, g_on in gl:
            s = gt[:, 0] - g_on <= t - t_on
            ln.set_data(*tf(gt[s, 1:3]).T) if s.any() else ln.set_data([], [])
        x, y, psi = interp_pose(R["sl"], t)
        P = tf((corners @ rot2(psi).T) + [x, y]); body.set_xy(P)
        hd = tf(np.array([[x, y], [x + 0.22 * np.cos(psi), y + 0.22 * np.sin(psi)]])); head.set_data(*hd.T)
        rk = R["ref"]
        if rk[0, 0] <= t <= rk[-1, 0] and t >= t_on:
            tgt.set_data(*tf(np.array([[np.interp(t, rk[:, 0], rk[:, 1]), np.interp(t, rk[:, 0], rk[:, 2])]])).T)
        else:
            tgt.set_data([], [])
        clock.set_text(f"t = {t - t_on:5.1f} s" + ("   (대기)" if t < t_on else ""))
        m = (E[:, 0] <= t) & (E[:, 2] > 0.5)
        if m.any():
            now = E[m][-1, 1] * 100
            errt.set_text(f"위치 오차 {now:4.1f} cm   ·   RMS {np.sqrt(np.mean(E[m, 1] ** 2)) * 100:4.1f} cm")
        else:
            errt.set_text("")
        if a.bare:
            for art in [trail, head, tgt, clock, errt] + [g[0] for g in gl] + list(ax.texts) + list(ax.lines):
                art.set_visible(False)
        fig.canvas.draw()
        img = np.asarray(fig.canvas.buffer_rgba())[:, :, :3]
        vw.write(cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
    vw.release()
    plt.close(fig)
    # 싱크용: bag 쪽 출발 시각 = 무장 뒤 SLAM 속력이 처음 0.05 m/s 를 넘는 표본 (header stamp, 영상 시각 τ 로)
    sl = R["sl"]; v = np.hypot(np.diff(sl[:, 1]), np.diff(sl[:, 2])) / np.maximum(np.diff(sl[:, 0]), 1e-3)
    tm = 0.5 * (sl[1:, 0] + sl[:-1, 0]); k = np.where((tm >= t_on - 0.5) & (v > 0.05))[0]
    onset = float(tm[k[0]] - T0) if k.size else float(t_on - T0)
    tt = np.arange(T0, T1, 0.01); xs, ys, _ = interp_pose(sl, tt)
    spd = np.hypot(np.gradient(xs, tt), np.gradient(ys, tt))                       # cross-correlation 싱크용 속력 곡선
    json.dump(dict(mp4=dst, run=a.run, controller=R["controller"], shape=R["shape"], fps=a.fps, size=[W, H], T0=T0, t_on=t_on,
                   onset=onset, pos_rms=R["pos"], speed_tau=np.round(tt - T0, 3).tolist(), speed=np.round(spd, 4).tolist()),
              open(dst[:-4] + ".json", "w"))
    print(f"{dst}  {nfr} 프레임 ({(T1 - T0):.1f} s @ {a.fps:g} fps)  출발 τ {onset:.2f} s  최종 RMS {R['pos']:.2f} cm (보고서 값)")


if __name__ == "__main__":
    main()
