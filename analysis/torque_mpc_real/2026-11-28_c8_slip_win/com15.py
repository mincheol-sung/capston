"""무게중심 높이 h (mpc_com_height) A/B — 232735_com15 (h 0.15 · μ̂ 0.60 · 배율 1.2, MPC 4 판) 대 h 0 판들.
같은 원 (pit s1: circles8 width 2.0 · 1.0 m/s · accel 1.0, 기준 부하 89 % 로 같음), max_com_height:=0 이라 기준 경로는 22:05 와 같다.
지표 정의는 c8_all.py (tuned3 와 같음) · mid_slip_cause.one · arc_roles 와 같다.
비교: (가) 22:05 세션 (220501) MPC h0 0.60·1.2 · PP · ADPP 각 6 판, (나) 오늘 모든 h0 MPC 0.60·1.2 9 판, PP 18 · ADPP 11.
같은 세션 h0 대조 판이 없다 — 22:05 와 1 시간 20 분 차 (재시작·배터리·온도 차가 섞인다).
source install/setup.bash 뒤 nice -n 19 /usr/bin/python3 com15.py → com15_out.txt · com15.json"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "2026-11-28_c_sfb_q4"))
sys.path.insert(0, "/home/smoc/capston/capston/src/amr_basic_stack/controller/mpc/tools")
B = "/home/smoc/capston/capston/bags/2026-11-28/"
BAG = "232735_com15"
KEYS = [("pos", "위치 RMS cm"), ("pos_max", "위치 최대 cm"), ("head", "헤딩 RMS °"), ("m50", "큰 슬립 >50 %"), ("m25", "중간 슬립 >25 %"),
        ("sv", "slip vel RMS cm/s (참고)"), ("inside", "안쪽 평균 cm"), ("along", "뒤처짐 cm"), ("dtick", "떨림 mN·m"), ("temp", "모터 °C")]
MUST = ("pos", "pos_max", "head", "m50", "m25")


def rows_new():
    import seq_s1 as S
    from bag_runs import runs
    import mid_slip_cause as MS
    import arc_roles as AR
    import seq_s1_cause as C
    path = B + BAG
    RS, D, F = runs(path), S.read(path), C.read_sfb(path)
    out = []
    for r in RS:
        if not r["armed"]:
            continue
        (t_on, t_off), = r["armed"][:1]
        m = S.metrics(D, t_on, t_off)
        Lf = m["_Lf"]
        row = {k: (float(v) if np.ndim(v) == 0 else [float(x) for x in v]) for k, v in m.items() if not k.startswith("_")}
        row["m25"] = 100 * float(np.mean(np.abs(Lf).max(1) > 0.25))
        row.update(run=r["run"], ctrl="mpc", h=0.15, mu=(r["mpc"] or {}).get("mu_hat"), sc=(r["mpc"] or {}).get("slip_fb_scale"))
        row["cause"] = MS.one(D, t_on, t_off)
        Mt = D["mot"]; mk, left = AR.arc_mask(D, Mt[:, 0], t_on, t_off)
        row["τ 명령"] = AR.by_role(Mt[:, 1:5], mk, left).tolist()
        mf, lf = AR.arc_mask(D, F[:, 0], t_on, t_off)
        row["τ_MPC"] = AR.by_role(F[:, 10:14], mf, lf).tolist()
        row["Δτ 되먹임"] = AR.by_role(F[:, 6:10], mf, lf).tolist()
        out.append(row)
        print(f"판 {r['run']}: 위치 {row['pos']:.2f} · 최대 {row['pos_max']:.1f} · 헤딩 {row['head']:.2f} · 큰 {row['m50']:.1f} · 중간 {row['m25']:.1f} · "
              f"안쪽 바퀴 {row['cause']['m25_inner']:.1f} · 호 안 중간 {row['cause']['m25_arc']:.1f} · τ 안쪽 앞 {row['τ 명령'][0]:+.3f}", flush=True)
    return out


def main():
    new = rows_new()
    json.dump(new, open(os.path.join(HERE, "com15.json"), "w"), ensure_ascii=False, indent=0)
    old = [m for m in json.load(open(os.path.join(HERE, "c8_rows.json"))) if m["armed"] > 12]
    cause = json.load(open(os.path.join(HERE, "mid_slip_cause.json")))
    f = open(os.path.join(HERE, "com15_out.txt"), "w")

    def P(*a):
        print(*a); print(*a, file=f)

    from scipy.stats import ttest_ind
    s22 = {c: [m for m in old if m["bag"] == "220501_tuned_mu060" and m["ctrl"] == c] for c in ("mpc", "pp", "adpp")}
    day = {"mpc": [m for m in old if m["ctrl"] == "mpc" and round(m["mu"], 2) == 0.6 and round(m["sc"], 2) == 1.2],
           "pp": [m for m in old if m["ctrl"] == "pp"], "adpp": [m for m in old if m["ctrl"] == "adpp"]}
    P(f"h 0.15 MPC {len(new)} 판 ({BAG}) · 22:05 h0 MPC {len(s22['mpc'])} · PP {len(s22['pp'])} · ADPP {len(s22['adpp'])} · 오늘 h0 MPC 0.60·1.2 {len(day['mpc'])} · PP {len(day['pp'])} · ADPP {len(day['adpp'])}")
    P("\n## 1) 지표 — 평균 (범위). ✓ = h 0.15 평균이 PP·ADPP 둘 다보다 작음 (22:05 기준 / 오늘 전체 기준). p = h0.15 대 22:05 h0 MPC Welch")
    P("| 지표 | h 0.15 MPC | 22:05 h0 MPC | 22:05 PP | 22:05 ADPP | 오늘 PP | 오늘 ADPP | ✓ 22:05 · 오늘 | p (대 h0) |")
    P("|---|---|---|---|---|---|---|---|---|")
    cell = lambda v, k: f"{np.mean([m[k] for m in v]):.2f} ({min(m[k] for m in v):.1f}~{max(m[k] for m in v):.1f})" if v else "-"
    for k, lab in KEYS:
        a = [m[k] for m in new]
        if k in ("inside", "along", "dtick", "temp", "sv"):
            ok = ""
        else:
            w1 = np.mean(a) < min(np.mean([m[k] for m in s22["pp"]]), np.mean([m[k] for m in s22["adpp"]]))
            w2 = np.mean(a) < min(np.mean([m[k] for m in day["pp"]]), np.mean([m[k] for m in day["adpp"]]))
            ok = f"{'✓' if w1 else '✗'} · {'✓' if w2 else '✗'}"
        p = ttest_ind(a, [m[k] for m in s22["mpc"]], equal_var=False).pvalue
        P(f"| {lab} | {cell(new, k)} | {cell(s22['mpc'], k)} | {cell(s22['pp'], k)} | {cell(s22['adpp'], k)} | "
          f"{np.mean([m[k] for m in day['pp']]):.2f} | {np.mean([m[k] for m in day['adpp']]):.2f} | {ok} | {p:.3f} |")

    P("\n## 2) 중간 슬립이 어디서 — mid_slip_cause 와 같은 정의 (22:05 세 제어기 대 h 0.15)")
    c22 = {c: [x for x in cause if x["bag"] == "220501_tuned_mu060" and x["ctrl"] == c] for c in ("pp", "adpp", "mpc")}
    keys = [("m25_inner", "안쪽 바퀴 >.25"), ("m25_outer", "바깥 바퀴 >.25"), ("m25_arc", "호 안 중간"), ("m25_cross", "교차 안 중간"), ("m25_acc", "가감속 안 중간"),
            ("drag_FL", "FL 끌림"), ("drag_FR", "FR 끌림"), ("spin_RL", "RL 헛돎"), ("spin_RR", "RR 헛돎")]
    P("| | PP 22:05 | ADPP 22:05 | MPC h0 22:05 | MPC h0.15 |")
    P("|---|---|---|---|---|")
    for k, lab in keys:
        P(f"| {lab} | " + " | ".join(f"{np.mean([x[k] for x in c22[c]]):.1f}" for c in ("pp", "adpp", "mpc")) + f" | {np.mean([m['cause'][k] for m in new]):.1f} |")

    P("\n## 3) 호 구간 바퀴 역할별 토크 [N·m] (안쪽 앞 · 안쪽 뒤 · 바깥 앞 · 바깥 뒤) — h0 값은 arc_roles_out.txt (grid2 MPC 0.60·1.2 · PP)")
    for key in ("τ 명령", "τ_MPC", "Δτ 되먹임"):
        a = np.mean([m[key] for m in new], 0)
        P(f"- h 0.15 {key}: " + " · ".join(f"{x:+.3f}" for x in a))
    P("- h 0 (grid2) τ 명령: −0.045 · +0.086 · +0.180 · +0.003 / τ_MPC: −0.123 · +0.156 · +0.238 · −0.038 / Δτ: +0.078 · −0.070 · −0.058 · +0.041")
    P("- PP (grid2) τ 명령: −0.016 · +0.080 · +0.191 · +0.014")
    P("- com_alloc.py 예측 (h 0.15, U_s): −0.052 · +0.085 · +0.309 · −0.109")
    P("\n## 4) 판별")
    for m in new:
        P(f"- 판 {m['run']}: 위치 {m['pos']:.2f} · 최대 {m['pos_max']:.1f} · 헤딩 {m['head']:.2f} · 큰 {m['m50']:.1f} · 중간 {m['m25']:.1f} · slip v {m['sv']:.1f} · 떨림 {m['dtick']:.1f} · 모터 {m['temp']:.1f} °C")
    f.close()


if __name__ == "__main__":
    main()
