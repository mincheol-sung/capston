"""circles8 (width 2.0 · accel 1.0) 기준 속도 0.7 · 0.8 · 0.9 m/s × 세 제어기 (234906_seq_sfbq4, 4 판씩) + 1.0 m/s (220501, 6 판씩).
C = μ̂ 0.60 · 배율 1.2. 지표 정의는 tuned3.py 와 같다 (seq_s1.metrics + 슬립 > 25 % + 토크 사용량). 더한 것 (원인 확인용, why_slip_out.txt 와 같은 정의):
  앞바퀴 제동 시간 = FL·FR 평균 τ·ω < 0 인 시간 %, 옆 힘 a_y RMS = 바퀴 토크의 [−1, 1, 1, −1] 성분 (몸체 옆 힘 F_y = 4 a_y / r),
  > 25 % 순간 끌림 몫 = 네 바퀴 중 최대 |λ̃| 인 바퀴가 λ̃ < 0.
source install/setup.bash 뒤 /usr/bin/python3 speed3.py rows → speed_rows.json · /usr/bin/python3 speed3.py report → speed3_out.txt · speed3.png"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "2026-11-28_c_sfb_q4"))
sys.path.insert(0, "/home/smoc/capston/capston/src/amr_basic_stack/controller/mpc/tools")
B = "/home/smoc/capston/capston/bags/"
BAGS = ["2026-11-28/234906_seq_sfbq4", "2026-11-28/220501_tuned_mu060", "2026-11-29/002556_seq_sfbq4"]   # 마지막 = 0.8 m/s 추가 2 바퀴 (다른 launch)
R_W = 0.04
CY = np.array([-1, 1, 1, -1.])
KEYS = [("pos", "위치 RMS (SLAM 중심) [cm]"), ("pos_max", "위치 최대 [cm]"), ("along", "진행 평균 (+뒤처짐) [cm]"), ("cross_r", "옆 RMS [cm]"),
        ("head", "헤딩 RMS [°]"), ("m25", "슬립 > 25 % [%]"), ("m50", "슬립 > 50 % [%]"), ("drag25", "  > 25 % 순간 끌림 몫 [%]"),
        ("sv", "미끄럼 속도 RMS [cm/s]"), ("sv20", "미끄럼 속도 > 20 cm/s [%]"), ("brake_f", "앞바퀴 제동 토크 시간 [%]"), ("fy", "옆 힘 F_y RMS [N]"),
        ("dtick", "모터 명령 떨림 [mN·m]"), ("tau_rms", "토크 RMS [N·m]"), ("w_drive", "구동 일 [J]"), ("w_brake", "제동 일 [J]"),
        ("sat", "C 상한 붙음 [%]"), ("vtop", "실제 최고 속력 [m/s]")]


def cmd_rows(only=None):
    import seq_s1 as S
    import seq_s1_cause as C
    import sfb_modes as SM
    from scen import sat_moving
    from bag_runs import runs
    jp = os.path.join(HERE, "speed_rows.json")
    out = [m for m in json.load(open(jp)) if m["bag"] not in [b.split("/")[-1] for b in (only or [])]] if only else []
    for bag in (only or BAGS):
        path = B + bag
        print(f"읽는 중 {bag} …", flush=True)
        RS, D, F, CAP = runs(path), S.read(path), C.read_sfb(path), SM.read_cap(path)
        M, W = D["mot"], D["ws"]
        for r in RS:
            sq = r.get("seq") or {}
            rc = r.get("ref") or {}
            if not r["armed"] or sq.get("kind") == "return" or rc.get("shape") != "circles8" or r["end"].startswith("버림"):
                continue
            (t_on, t_off), = r["armed"][:1]
            c = r["controller"]; live = r["mpc"] or {}
            mu = live.get("mu_hat", 0.33)
            m = S.metrics(D, t_on, t_off)
            Lf = m["_Lf"]; A = np.abs(Lf)
            mid = A.max(1) > 0.25
            imax = A.argmax(1); sgn = np.sign(Lf[np.arange(len(imax)), imax])
            ts, vr = m["_ts"] + t_on, m["_vref"]
            km = (M[:, 0] >= t_on) & (M[:, 0] <= t_off) & (np.interp(M[:, 0], ts, vr) > 0.05)
            tq, tm = M[km, 1:5], M[km, 0]
            om = np.column_stack([np.interp(tm, W[:, 0], W[:, 1 + i]) for i in range(4)])
            pw = tq * om; dt = np.minimum(np.diff(tm, prepend=tm[0]), 0.05)
            ay = tq @ CY / 4.0
            row = {k: float(v) for k, v in m.items() if not k.startswith("_") and np.ndim(v) == 0}
            row.update(bag=bag.split('/')[-1], run=r["run"], ctrl=c, mu=mu, sc=live.get("slip_fb_scale", 1.0), speed=float(rc["relevant"]["speed"]),
                       m25=100 * float(mid.mean()), drag25=100 * float(np.mean(sgn[mid] < 0)) if mid.any() else np.nan,
                       brake_f=100 * float(np.mean(pw[:, :2] < 0)), fy=float(np.sqrt(np.mean((4 * ay / R_W) ** 2))),
                       tau_rms=float(np.sqrt(np.mean(tq ** 2))), w_drive=float((np.clip(pw, 0, None) * dt[:, None]).sum()),
                       w_brake=float((np.clip(pw, None, 0) * dt[:, None]).sum()),
                       sat=sat_moving(F, CAP, t_on, t_off, ts, vr, mu) if c == "mpc" else np.nan)
            out.append(row)
            print(f"  {bag} 판 {r['run']:2d} v {row['speed']:.1f} {c:4s} 위치 {row['pos']:.2f} >25 {row['m25']:.1f} >50 {row['m50']:.1f} "
                  f"앞제동 {row['brake_f']:.0f} F_y {row['fy']:.2f}", flush=True)
    json.dump(out, open(os.path.join(HERE, "speed_rows.json"), "w"), ensure_ascii=False, indent=0)
    print(f"speed_rows.json: {len(out)} 판")


def cmd_report():
    from scipy.stats import mannwhitneyu, ttest_ind
    rows = json.load(open(os.path.join(HERE, "speed_rows.json")))
    f = open(os.path.join(HERE, "speed3_out.txt"), "w")

    def P(*a):
        print(*a); print(*a, file=f)

    speeds = sorted({m["speed"] for m in rows})
    G = {(v, c): [m for m in rows if m["speed"] == v and m["ctrl"] == c] for v in speeds for c in ("mpc", "pp", "adpp")}
    for v in speeds:
        P(f"\n━━ {v:.1f} m/s — 판 C {len(G[v, 'mpc'])} · PP {len(G[v, 'pp'])} · ADPP {len(G[v, 'adpp'])}"
          + ("  (220501, 1 시간 반 전 세션)" if v == 1.0 else "  (234906)"))
        P(f"{'지표':30}{'C':>15}{'PP':>15}{'ADPP':>15}   {'C−PP (W/MW p)':>22}   {'C−ADPP (W/MW p)':>22}")
        for k, lab in KEYS:
            a = {c: np.array([m[k] for m in G[v, c]], float) for c in ("mpc", "pp", "adpp")}
            cell = lambda x: f"{np.nanmean(x):7.2f}±{np.nanstd(x, ddof=1):5.2f}" if np.isfinite(x).sum() > 1 else f"{'-':>13}"

            def cmp(x, y):
                x, y = x[np.isfinite(x)], y[np.isfinite(y)]
                if len(x) < 2 or len(y) < 2:
                    return f"{'-':>22}"
                return f"{x.mean() - y.mean():+7.2f} ({ttest_ind(x, y, equal_var=False).pvalue:.3f}/{mannwhitneyu(x, y).pvalue:.3f})"
            P(f"{lab:30}{cell(a['mpc']):>15}{cell(a['pp']):>15}{cell(a['adpp']):>15}   {cmp(a['mpc'], a['pp']):>22}   {cmp(a['mpc'], a['adpp']):>22}")
    f.close()
    # 그림: 속도에 따른 지표 (평균 ± 표준편차)
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    fp = [x for x in font_manager.findSystemFonts() if "NotoSansCJK" in x and "Regular" in x]
    if fp:
        font_manager.fontManager.addfont(fp[0]); plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp[0]).get_name()
    INK, INK2, GRID = "#1f2328", "#57606a", "#d0d7de"
    plt.rcParams.update({"axes.unicode_minus": False, "font.size": 10, "axes.edgecolor": GRID, "axes.labelcolor": INK2, "xtick.color": INK2,
                         "ytick.color": INK2, "axes.spines.top": False, "axes.spines.right": False})
    CT = [("mpc", "C", "#2a78d6", "o", "-"), ("pp", "PP", "#eb6834", "s", "--"), ("adpp", "ADPP", "#1baf7a", "^", ":")]
    panels = [("pos", "위치 RMS [cm]"), ("m25", "슬립 > 25 % 시간 [%]"), ("m50", "슬립 > 50 % 시간 [%]"),
              ("sv", "미끄럼 속도 RMS [cm/s]"), ("brake_f", "앞바퀴 제동 토크 시간 [%]"), ("fy", "옆 힘 F_y RMS [N]")]
    fig, axs = plt.subplots(2, 3, figsize=(15, 8.2))
    for ax, (k, lab) in zip(axs.ravel(), panels):
        for c, name, col, mk, ls in CT:
            mu_ = [np.nanmean([m[k] for m in G[v, c]]) for v in speeds]
            sd = [np.nanstd([m[k] for m in G[v, c]], ddof=1) for v in speeds]
            ax.errorbar(speeds, mu_, yerr=sd, color=col, marker=mk, ms=8, lw=2, ls=ls, capsize=4, label=name)
        if k == "fy":
            vv = np.linspace(min(speeds), max(speeds), 50)
            ax.plot(vv, 4.56 * vv ** 2 / 0.5, color=INK2, lw=1, ls="-.", label="구심력 m v²/R")
        ax.axvspan(0.95, 1.05, color="#eaeef2", lw=0, zorder=0)
        ax.set_title(lab, loc="left", fontsize=10.5, color=INK); ax.grid(color=GRID, lw=0.5)
        ax.set_xticks(speeds); ax.set_xlabel("기준 속도 [m/s]")
    axs[0, 0].legend(frameon=False, fontsize=9)
    axs[1, 2].legend(frameon=False, fontsize=9)
    fig.text(0.01, 0.995, "circles8 (width 2.0 · accel 1.0) 기준 속도별 — C $\\hat{\\mu}$ 0.60 · 배율 1.2. 0.7~0.9 = 234906 (4 판씩), 1.0 = 220501 (6 판씩, 회색 띠 = 다른 세션)",
             fontsize=11, color=INK, va="top")
    fig.tight_layout(rect=(0, 0, 1, 0.96)); fig.savefig(os.path.join(HERE, "speed3.png"), dpi=130); plt.close(fig)
    print("그림:", os.path.join(HERE, "speed3.png"))


if __name__ == "__main__":
    cmd_rows(sys.argv[2:] or None) if sys.argv[1] == "rows" else cmd_report()
