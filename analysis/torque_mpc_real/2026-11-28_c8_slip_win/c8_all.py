"""2026-11-28 S1 circles8 (width 2.0 → R 0.5 m · 1.0 m/s · accel 1.0) 오늘 모든 판 — MPC 가 슬립에서도 PP·ADPP 를 이기는 μ̂ · 배율 조합이 있는가.
지표 정의는 ../2026-11-28_tuned_three/tuned3.py 와 같다 (seq_s1.metrics + 중간 슬립 > 25 % + sat_moving).
  위치 RMS = 기준 − SLAM 로봇 중심, 창 = 무장 · 기준 속력 > 0.05 m/s.
  큰 슬립 % (m50) = 네 바퀴 중 최대 |λ̃| > 0.5 인 시간 %, 중간 슬립 % (m25) = > 0.25.
  slip velocity RMS (sv) = r (ω − ω_nom) 네 바퀴 중 최대 |·| 의 RMS, 10 Hz LPF — 정식 용어 아님 (메카넘 바퀴 공간 판, 이 프로젝트 지표).
  sv20 = 그 값 > 0.20 m/s 인 시간 %.  inside = 기준 대비 원 중심 쪽 옆 오차 평균 (+ = 안쪽).
bag: 183517 · 220501 은 tuned_three/rows.json 재사용, 나머지는 여기서 읽는다.
source install/setup.bash 뒤 nice -n 19 /usr/bin/python3 c8_all.py rows   → c8_rows.json
                                         /usr/bin/python3 c8_all.py report → c8_out.txt · c8_pareto.png"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
Q4 = os.path.join(HERE, "..", "2026-11-28_c_sfb_q4")
T3 = os.path.join(HERE, "..", "2026-11-28_tuned_three")
sys.path.insert(0, Q4)
sys.path.insert(0, "/home/smoc/capston/capston/src/amr_basic_stack/controller/mpc/tools")
B = "/home/smoc/capston/capston/bags/2026-11-28/"
NEW = ["192447_mu041", "200047", "200153", "202908_grid", "204627_grid2"]
TIME = {"183517_seq_sfbq4": "18:35", "192447_mu041": "19:24", "200047": "20:00", "200153": "20:01", "202908_grid": "20:29",
        "204627_grid2": "20:46", "220501_tuned_mu060": "22:05"}


def cmd_rows():
    import seq_s1 as S
    import seq_s1_cause as C
    import sfb_modes as SM
    from scen import sat_moving
    from bag_runs import runs
    out = [m for m in json.load(open(os.path.join(T3, "rows.json"))) if m["shape"] == "circles8"]
    for bag in NEW:
        path = B + bag
        print(f"읽는 중 {bag} …", flush=True)
        RS, D, F, CAP = runs(path), S.read(path), C.read_sfb(path), SM.read_cap(path)
        for r in RS:
            sq = r.get("seq") or {}
            shp = (r.get("ref") or {}).get("cfg", {}).get("shape") or (r.get("ref") or {}).get("shape")
            if not r["armed"] or sq.get("kind") == "return" or (shp not in (None, "circles8")) or r["end"].startswith("버림"):
                print(f"  {bag} 판 {r['run']} 뺌 (armed {bool(r['armed'])} · kind {sq.get('kind')} · shape {shp} · end {r['end']})")
                continue
            (t_on, t_off), = r["armed"][:1]
            c = (r["controller"] or "mpc").lower(); live = r["mpc"] or {}
            mu, sc = live.get("mu_hat", 0.33), live.get("slip_fb_scale", 1.0)
            try:
                m = S.metrics(D, t_on, t_off)
            except Exception as ex:  # noqa: BLE001
                print(f"  {bag} 판 {r['run']}: 지표 실패 {ex}"); continue
            Lf = m["_Lf"]
            m25 = 100 * float(np.mean(np.abs(Lf).max(1) > 0.25)) if len(Lf) else np.nan
            sat = sat_moving(F, CAP, t_on, t_off, m["_ts"] + t_on, m["_vref"], mu) if c == "mpc" else np.nan
            row = {k: (float(v) if np.ndim(v) == 0 else [float(x) for x in v]) for k, v in m.items() if not k.startswith("_")}
            row.update(period="-", shape="circles8", shape_tag=shp, bag=bag, run=r["run"], ctrl=c, mu=mu, sc=sc, dir=sq.get("dir"), m25=m25, sat=sat)
            out.append(row)
            print(f"  {bag} 판 {r['run']:2d} {c:4s} μ̂ {mu:.2f} · {sc:g} | 위치 {row['pos']:.2f} 큰 {row['m50']:.1f} 중 {m25:.1f} sv {row['sv']:.1f} 안쪽 {row['inside']:+.2f} 무장 {row['armed']:.1f} s", flush=True)
    json.dump(out, open(os.path.join(HERE, "c8_rows.json"), "w"), ensure_ascii=False, indent=0)
    print(f"c8_rows.json: {len(out)} 판")


KEYS = [("pos", "위치 RMS cm"), ("m50", "큰 슬립 >50 %"), ("m25", "중간 슬립 >25 %"), ("sv", "slip vel RMS cm/s"), ("sv20", "slip vel >0.2 %"),
        ("inside", "안쪽 평균 cm"), ("along", "뒤처짐 cm"), ("head", "헤딩 °"), ("dtick", "떨림 mN·m"), ("sat", "상한 붙음 %")]
SLIP = ["m50", "m25", "sv", "sv20"]


def welch(x, y):
    from scipy.stats import ttest_ind
    x, y = np.asarray(x, float), np.asarray(y, float)
    if len(x) < 2 or len(y) < 2:
        return np.nan
    return float(ttest_ind(x, y, equal_var=False).pvalue)


def cmd_report():
    rows = json.load(open(os.path.join(HERE, "c8_rows.json")))
    rows = [m for m in rows if m["armed"] > 12]                     # 무장이 짧게 끊긴 판 빼기 (원 한 바퀴 ~15.8 s)
    f = open(os.path.join(HERE, "c8_out.txt"), "w")

    def P(*a):
        print(*a); print(*a, file=f)

    def key(m):
        return ("MPC", round(m["mu"], 2), round(m["sc"], 2)) if m["ctrl"] == "mpc" else (m["ctrl"].upper(), 0, 0)

    G = {}
    for m in rows:
        G.setdefault(key(m), []).append(m)
    P(f"판 {len(rows)} 개 (무장 > 12 s). bag 별: " + " · ".join(f"{TIME.get(b, b)} {sum(m['bag'] == b for m in rows)}" for b in TIME))
    P("\n## 1) 조합별 평균 (범위) — 오늘 모든 세션 합침")
    P("| 조건 | 판 | " + " | ".join(lab for _, lab in KEYS) + " |")
    P("|---|---|" + "---|" * len(KEYS))
    order = sorted(G, key=lambda k: (k[0] != "PP", k[0] != "ADPP", k[1], k[2]))
    for k in order:
        v = G[k]; name = k[0] if k[0] != "MPC" else f"MPC {k[1]:.2f}·{k[2]:g}"
        cells = []
        for q, _ in KEYS:
            a = np.array([m[q] for m in v], float)
            if not np.isfinite(a).any():
                cells.append("-"); continue
            cells.append(f"{np.nanmean(a):.1f}" + (f" ({np.nanmin(a):.1f}~{np.nanmax(a):.1f})" if len(v) > 1 else ""))
        P(f"| {name} | {len(v)} | " + " | ".join(cells) + " |")

    # 2) 같은 세션 기준: PP·ADPP 가 있는 세션마다 그 세션 평균 대비 차
    P("\n## 2) 같은 세션 PP · ADPP 평균 (세션마다 바닥·배터리가 달라 기준이 흔들리는 폭)")
    for b in TIME:
        for c in ("PP", "ADPP"):
            v = [m for m in rows if m["bag"] == b and m["ctrl"] == c.lower()]
            if v:
                P(f"- {TIME[b]} {c} n {len(v)}: " + " · ".join(f"{lab} {np.mean([m[q] for m in v]):.1f}" for q, lab in KEYS if q != "sat"))

    # 3) 이기는 조합 찾기: 기준 = 오늘 PP 전체 · ADPP 전체 평균, 위치는 min(PP, ADPP) 보다 작고, 슬립 지표는 둘 다보다 작은가
    pp = G[("PP", 0, 0)]; ad = G[("ADPP", 0, 0)]
    ref = {q: (np.mean([m[q] for m in pp]), np.mean([m[q] for m in ad])) for q, _ in KEYS if q != "sat"}
    P(f"\n## 3) MPC 조합 판정 — 기준 PP n {len(pp)} · ADPP n {len(ad)} (오늘 전체). ✓ = 평균이 PP·ADPP 둘 다보다 작음, (p) = 더 나은 쪽과 Welch t")
    P("| 조건 | 판 | 위치 | " + " | ".join(dict(KEYS)[q] for q in SLIP) + " | 슬립 ✓ 수 |")
    P("|---|---|---|" + "---|" * len(SLIP) + "---|")
    for k in order:
        if k[0] != "MPC":
            continue
        v = G[k]; cells = []; nwin = 0
        for q in ["pos"] + SLIP:
            a = [m[q] for m in v]; best = pp if ref[q][0] <= ref[q][1] else ad
            win = np.mean(a) < min(ref[q]); p = welch(a, [m[q] for m in best])
            nwin += int(win and q != "pos")
            cells.append(f"{np.mean(a):.1f} {'✓' if win else '✗'}" + (f" ({p:.2f})" if np.isfinite(p) else ""))
        P(f"| MPC {k[1]:.2f}·{k[2]:g} | {len(v)} | " + " | ".join(cells) + f" | {nwin}/4 |")
    P("| 기준 PP / ADPP | | " + " | ".join(f"{ref[q][0]:.1f} / {ref[q][1]:.1f}" for q in ["pos"] + SLIP) + " | |")

    # 4) 판 단위로: 위치 < 그 판 세션 기준이 아니라 오늘 PP 최소 위치보다 작으면서 sv 가 ADPP 평균보다 작은 MPC 판
    P("\n## 4) 판 단위 — MPC 판 중 위치 < PP 평균 이면서 slip velocity RMS < ADPP 평균 (%.1f) 인 판" % ref["sv"][1])
    hit = [m for m in rows if m["ctrl"] == "mpc" and m["pos"] < ref["pos"][0] and m["sv"] < ref["sv"][1]]
    for m in hit:
        P(f"- {TIME[m['bag']]} 판 {m['run']} μ̂ {m['mu']:.2f}·{m['sc']:g}: 위치 {m['pos']:.1f} · sv {m['sv']:.1f} · 큰 {m['m50']:.1f} · 중 {m['m25']:.1f} · 안쪽 {m['inside']:+.1f}")
    P(f"  → {len(hit)} 판 / MPC {sum(m['ctrl'] == 'mpc' for m in rows)} 판")

    # 5) MPC 판 전체에서 위치와 슬립 지표의 상관 (trade-off 가 판 단위에서도 보이나)
    P("\n## 5) MPC 판 (μ̂ ≥ 0.33 전체) — 위치 RMS 와 슬립 지표의 Pearson r, 그리고 상한 붙음 % 와의 r")
    mp = [m for m in rows if m["ctrl"] == "mpc"]
    for q in SLIP + ["inside"]:
        x = np.array([m["pos"] for m in mp]); y = np.array([m[q] for m in mp]); s = np.array([m["sat"] for m in mp])
        P(f"- {dict(KEYS)[q]}: r(위치, ·) {np.corrcoef(x, y)[0, 1]:+.2f} · r(상한 붙음, ·) {np.corrcoef(s, y)[0, 1]:+.2f}")

    f.close()
    plot(rows, G, order, ref)


def plot(rows, G, order, ref):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    for p in ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
        if os.path.exists(p):
            font_manager.fontManager.addfont(p); plt.rcParams["font.family"] = font_manager.FontProperties(fname=p).get_name(); break
    plt.rcParams["axes.unicode_minus"] = False
    fig, axs = plt.subplots(1, 4, figsize=(20, 5.2))
    for ax, q in zip(axs, SLIP):
        mp = [m for m in rows if m["ctrl"] == "mpc"]
        sc = ax.scatter([m["pos"] for m in mp], [m[q] for m in mp], c=[m["mu"] for m in mp], cmap="viridis", s=18, alpha=0.45, vmin=0.33, vmax=0.8)
        for k in order:
            v = G[k]; x = np.mean([m["pos"] for m in v]); y = np.mean([m[q] for m in v])
            if k[0] == "MPC":
                if len(v) >= 2:
                    ax.plot(x, y, "o", ms=8, mfc=plt.cm.viridis((k[1] - 0.33) / 0.47), mec="k")
                    ax.annotate(f"{k[1]:.2f}·{k[2]:g} (n{len(v)})", (x, y), fontsize=7, xytext=(4, 3), textcoords="offset points")
            else:
                ax.plot([m["pos"] for m in v], [m[q] for m in v], "x" if k[0] == "PP" else "+", color="C3" if k[0] == "PP" else "C1", alpha=0.6)
                ax.plot(x, y, "s", ms=10, color="C3" if k[0] == "PP" else "C1", mec="k", label=k[0])
        ax.axhline(min(ref[q]), color="0.5", ls="--", lw=0.8); ax.axvline(min(ref["pos"]), color="0.5", ls="--", lw=0.8)
        ax.fill_between([0, min(ref["pos"])], 0, min(ref[q]), color="C2", alpha=0.08)
        ax.set_xlabel("위치 RMS [cm]"); ax.set_ylabel(dict(KEYS)[q]); ax.set_xlim(0, 16); ax.set_ylim(0, None); ax.grid(alpha=0.3)
        ax.set_title(f"{dict(KEYS)[q]} — 초록 = PP·ADPP 둘 다 이김")
    axs[0].legend(loc="upper right")
    fig.colorbar(sc, ax=axs, label="mu_hat (작은 점 = MPC 판)", fraction=0.015)
    fig.suptitle("S1 circles8 R 0.5 m · 1.0 m/s, 2026-11-28 모든 판 — 큰 점 = MPC 조합 평균 (n ≥ 2), 사각형 = PP·ADPP 평균")
    fig.savefig(os.path.join(HERE, "c8_pareto.png"), dpi=110, bbox_inches="tight")


if __name__ == "__main__":
    cmd_rows() if sys.argv[1] == "rows" else cmd_report()
