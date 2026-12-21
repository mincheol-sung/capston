import sys, math, numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
from amr_mpc.core.orbit import Orbit
plt.rcParams["font.family"] = ["Noto Sans CJK JP"]; plt.rcParams["axes.unicode_minus"] = False
S = sys.argv[1]; wrap = lambda a: (a + np.pi) % (2*np.pi) - np.pi
for lab, v in (("orbit_r12", 0.45),):
    F = np.load(f"{S}/simR/{lab}.npz")["full"]; ob = Orbit(radius=1.2, speed=v, accel=0.4)
    t, x, y, yaw, xr, yr, yr_, = F[:,0], F[:,1], F[:,2], F[:,3], F[:,4], F[:,5], F[:,6]
    ur = F[:,7:10]; mv = np.abs(ur).sum(1) > 1e-4
    t0 = t[mv][0] - 1e-3                                         # 기준 출발 시각 (첫 움직임) — 직진 시작
    tl = t - t0
    e = np.hypot(x-xr, y-yr)*1e3; ey = np.degrees(wrap(yaw-yr_))
    print(f"\n{lab}  (speed {v}, 기준 {ob.T_total:.1f} s)")
    print(f"  {'구간':14s} {'시간[s]':>7s} {'위치 RMS':>8s} {'최대[mm]':>8s} {'헤딩 RMS':>8s} {'최대[°]':>7s}  ω_ref max")
    out = []
    for name, a, b in ob.phase_summary():
        m = (tl >= a) & (tl < b)
        print(f"  {name:14s} {b-a:7.1f} {np.sqrt(np.mean(e[m]**2)):8.1f} {e[m].max():8.1f} {np.sqrt(np.mean(ey[m]**2)):8.2f} {np.abs(ey[m]).max():7.2f}  {np.abs(ur[m,2]).max():.2f}")
    m = (tl >= 0) & (tl <= ob.T_total)
    print(f"  {'전체':14s} {ob.T_total:7.1f} {np.sqrt(np.mean(e[m]**2)):8.1f} {e[m].max():8.1f} {np.sqrt(np.mean(ey[m]**2)):8.2f} {np.abs(ey[m]).max():7.2f}")
    xe, ye = x[-1]-x[0], y[-1]-y[0]
    print(f"  끝 위치 − 출발 {math.hypot(xe,ye)*1e3:.1f} mm, 끝 헤딩 − 출발 {math.degrees(wrap(yaw[-1]-yaw[0])):+.1f}°")
    if lab != "orbit_r12": continue
    fig = plt.figure(figsize=(14, 7)); ax = fig.add_subplot(1, 2, 1)
    cols = ["#1f77b4", "#7f7f7f", "#2ca02c", "#d62728", "#9467bd"]
    th = np.linspace(0, 2*np.pi, 400); ax.plot(1.2*np.cos(th), 1.2*np.sin(th), color="#ccc", lw=6, zorder=0)
    for (name, a, b), c in zip(ob.phase_summary(), cols):
        mm = (tl >= a) & (tl < b); ax.plot(x[mm], y[mm], color=c, lw=1.6, label=name)
        idx = np.where(mm)[0][::max(1, mm.sum()//(10 if "자전" not in name else 40))]
        ax.quiver(x[idx], y[idx], np.cos(yaw[idx]), np.sin(yaw[idx]), color=c, scale=22, width=0.004, zorder=3)
    ax.plot(0, 0, "k+", ms=12); ax.set_aspect("equal"); ax.set_xlim(-2, 2); ax.set_ylim(-2, 2); ax.grid(alpha=.3)
    ax.set_title("시뮬 참값 경로 + 헤딩 (화살표 = 몸체 +x)"); ax.legend(loc="lower left", fontsize=9); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    for k, (yv, lbl) in enumerate(((e, "위치 오차 [mm]"), (ey, "헤딩 오차 [°]"), (None, "기준 몸체 속도"))):
        a2 = fig.add_subplot(3, 2, 2*(k+1))
        if yv is None:
            a2.plot(tl, ur[:,0], label="v_x [m/s]"); a2.plot(tl, ur[:,1], label="v_y [m/s]"); a2.plot(tl, ur[:,2], label="ω [rad/s]"); a2.legend(fontsize=8, ncol=3)
        else:
            a2.plot(tl, yv, lw=0.8, color="k")
        for (name, a, b), c in zip(ob.phase_summary(), cols): a2.axvspan(a, b, color=c, alpha=.12)
        a2.set_xlim(-1, ob.T_total+1); a2.set_ylabel(lbl); a2.grid(alpha=.3)
    a2.set_xlabel("기준 시각 [s]")
    fig.suptitle(f"shape:=orbit · C (limit_mode:=friction) 시뮬 · r 1.2 · speed 0.45 · accel 0.4 · 자전 2+1/4 바퀴", fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.95]); fig.savefig(f"{S}/orbit_r12_C.png", dpi=110)
