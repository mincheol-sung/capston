#!/usr/bin/env python3
"""tune_report — amrtune 배치 bag → 다섯 지표 × 세 경로 판정 · 다음 후보 (2026-11-28 밤).

  amrtunerep <bag 폴더> [...]      그 bag 의 판을 누적표에 더하고 (이미 있으면 건너뜀) 판정·다음 후보 출력
  amrtunerep                       누적표만으로 출력
  amrtunerep --seed                11-28 기준 bag (세 제어기 · μ̂·배율·h 판) 을 누적표에 넣는다 (한 번, 오래 걸림 — 주행 중에는 돌리지 말 것)

반드시 이겨야 할 지표 (2026-11-28 사용자 결정 "그 넷으로" + "중간 슬립도 이기고 싶은데"):
  법선 오차 RMS · 법선 오차 최대 · 헤딩 RMS (사영점 기준) · 큰 슬립 % (|λ̃| > 0.5) · 중간 슬립 % (|λ̃| > 0.25) — 경로 s1·s2·s3 마다,
  PP 평균·ADPP 평균 둘 다보다 작으면 ✓ (2026-11-29 부터 위치 = 법선 방향 오차만, tune_metrics.contour_metrics).
  15 칸이 다 ✓ 이고 경로마다 6 판 이상이면 그 후보로 멈춘다. 판정은 평균 기준 (판 편차가 커서 유의성 조건은 끝나지 않는다 — RESULTS c8_slip_win).
지표 정의 = tune_metrics.py (11-28 분석 seq_s1.py 와 같은 코드, 232735 판에서 차 0 확인).
판 고르기: data 다리만 (amrtune 의 복귀·이동 다리, 무장이 기준 시간의 80 % 안 된 판, 버린 판은 뺀다).
  경로 = 기준 값이 어느 프리셋과 같은지로 (2026-11-29 부터 /seq/status 이름은 안 믿는다 — s1 이 바뀜). MPC 조건 = /torque_mpc/config live (μ̂ · 배율 · h,
  h 가 live 에 없는 옛 빌드 판은 run_info/params/torque_mpc_node.yaml load_com_height).
기준선 = 누적표의 그 경로 PP · ADPP 판 전부. 배치의 감시 판이 기준선 평균 ± 2σ 밖이면 그날 바닥·배터리가 다르다고 알린다.
다음 후보: 대조 (yaml 기본값) + 가장 나쁜 칸 비 J = max (MPC 평균 / min(PP, ADPP)) 가 가장 작은 후보 + 이웃 (μ̂ ±0.05 · 배율 ±0.1 · h ±0.05).
  서로 다른 후보가 8 개 이상 모이면 경로·지표마다 2 차 (대각) ridge 회귀로 이웃 J 를 예측해 고른다. 그 전에는 가장 나쁜 칸의 종류로 정한다
  (슬립 칸 → h↑ · 배율↑, 추종 칸 → μ̂↑ · h↓ — 11-23 h 훑기: h 0.25 는 추종을 깎았다).
"""
import argparse
import glob
import json
import math
import os
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
CONFIG = os.path.join(HERE, "..", "config")
REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", "..", ".."))
STORE_DIR = os.path.join(REPO, "analysis", "torque_mpc_real", "tune")
STORE = os.path.join(STORE_DIR, "rows.json")
BAGS = os.path.join(REPO, "bags")
PRESETS = ("s1", "s2", "s3")
# 2026-11-29 사용자 결정: 위치 오차 = 경로 법선 방향 (contouring) 오차만, 접선 (뒤처짐) 은 배제 → tune_metrics.contour_metrics.
#   헤딩도 사영점 경로 방향 기준. 예전 같은 시각 값 (pos · pos_max · head) 은 EXTRA 로 남긴다 (11-29 전 누적표는 --seed --force 로 다시 뽑을 것).
MUST = (("cn_rms", "법선 오차 RMS cm"), ("cn_max", "법선 오차 최대 cm"), ("hp_rms", "헤딩 RMS °"), ("m50", "큰 슬립 %"), ("m25", "중간 슬립 %"))
SLIP_KEYS = ("m50", "m25")
EXTRA = ("sv", "dtick", "temp", "along", "inside", "pos", "pos_max", "head")
# 11-28 기준 bag (18:35 이후 세 경로 · 세 제어기 · μ̂·배율·h 판). 프리셋 기준과 다른 판은 자동으로 빠진다
SEED = ["183517_seq_sfbq4", "184556_seq_sfbq4", "192447_mu041", "194358_seq_sfbq4", "200047", "200153", "202908_grid", "204627_grid2",
        "205948_zz", "211522_zz_2", "213115_poly", "220501_tuned_mu060", "232735_com15"]
STEP = {"mu_hat": 0.05, "slip_fb_scale": 0.1, "load_com_height": 0.05}
BOUNDS = {"mu_hat": (0.33, 0.85), "slip_fb_scale": (0.8, 1.6), "load_com_height": (0.0, 0.2)}


def cond_name(mu, sc, h):
    return f"mu{mu:.2f}_s{sc:g}_h{h:g}"


def bag_path(b):
    if os.path.isdir(b):
        return os.path.abspath(b)
    hits = glob.glob(os.path.join(BAGS, "*", b))
    if not hits:
        raise SystemExit(f"bag {b} 를 못 찾음 (폴더 경로나 bags/<날짜>/ 아래 이름)")
    return hits[0]


def launch_h(path):
    f = os.path.join(path, "run_info", "params", "torque_mpc_node.yaml")
    if not os.path.exists(f):
        f2 = path + ".run_info.tmp/params/torque_mpc_node.yaml"
        f = f2 if os.path.exists(f2) else None
    if not f:
        return 0.0
    with open(f) as fh:
        d = yaml.safe_load(fh) or {}
    p = next(iter(d.values()), {}).get("ros__parameters", {}) if d else {}
    return float(p.get("load_com_height", 0.0) or 0.0)


def preset_of(cfg, refs):
    """run_config 의 기준 값이 프리셋 기준과 같으면 그 이름 (모양별 RELEVANT 값 + yaw_mode)."""
    from amr_mpc.core import ref_config
    if not cfg:
        return None
    shape = str(cfg.get("shape", "")).strip().lower()
    for name, ref in refs.items():
        if str(ref.get("shape")).strip().lower() != shape:
            continue
        ok = True
        for k in (*ref_config.RELEVANT.get(shape, ()), "yaw_mode"):
            if k not in ref or k not in cfg:
                continue
            a, b = ref[k], cfg[k]
            if isinstance(a, (int, float)) and isinstance(b, (int, float)) and not isinstance(a, bool):
                ok &= abs(float(a) - float(b)) < 1e-6
            elif isinstance(a, (list, tuple)):
                ok &= len(a) == len(b) and all(abs(float(x) - float(y)) < 1e-6 for x, y in zip(a, b))
            else:
                ok &= str(a).strip().lower() == str(b).strip().lower()
        if ok:
            return name
    return None


def rows_of(path, refs, log=print):
    import tune_metrics as TM
    from bag_runs import runs
    RS = runs(path)
    D = TM.read(path)
    hl = launch_h(path)
    out = []
    bag = os.path.basename(path.rstrip("/"))
    for r in RS:
        sq = r.get("seq") or {}
        if not r["armed"] or sq.get("kind") in ("return", "transit") or r["end"].startswith("버림"):
            continue
        cfg = (r.get("ref") or {}).get("cfg") or {}
        p = preset_of(cfg, refs)       # 2026-11-29: /seq/status 의 이름 대신 기준 값으로 (s1 이 바뀌어 옛 tune 판의 "s1" 은 지금 s1_w2)
        if p not in PRESETS:
            continue
        (t_on, t_off), = r["armed"][:1]
        T = float((r.get("ref") or {}).get("T_total") or 0.0)
        if T and t_off - t_on < 0.8 * T:
            log(f"  {bag} 판 {r['run']}: 무장 {t_off - t_on:.1f} s < 기준 {T:.1f} s 의 80 % — 뺌")
            continue
        ctrl = (r.get("controller") or sq.get("ctrl") or "mpc").lower()
        try:
            m = TM.metrics_full(D, t_on, t_off)
        except Exception as e:  # noqa: BLE001
            log(f"  {bag} 판 {r['run']}: 지표 실패 {e}")
            continue
        cm = TM.contour_metrics(D, t_on, t_off)
        m.update({k: v for k, v in cm.items() if not k.startswith("_")})
        row = {k: m[k] for k in (*[k for k, _ in MUST], *EXTRA, "lag_p", "cn_in")}
        row.update(bag=bag, run=r["run"], preset=p, ctrl=ctrl, dir=sq.get("dir"), t_on=t_on, tune=bool(sq.get("preset")))
        if ctrl == "mpc":
            L = r.get("mpc") or {}
            mu, sc = float(L.get("mu_hat", 0.33)), float(L.get("slip_fb_scale", 1.0))
            h = float(L["load_com_height"]) if "load_com_height" in L else hl
            row.update(mu=mu, sc=sc, h=h, cond=cond_name(mu, sc, h))
        out.append(row)
        log(f"  {bag} 판 {r['run']:3d} {p} {ctrl:4s} {row.get('cond', ''):20s} 법선 {row['cn_rms']:.2f} 최대 {row['cn_max']:.1f} 헤딩 {row['hp_rms']:.2f} "
            f"큰 {row['m50']:.1f} 중간 {row['m25']:.1f}")
    return out


def load_store():
    if os.path.exists(STORE):
        with open(STORE) as f:
            return json.load(f)
    return []


def save_store(rows):
    os.makedirs(STORE_DIR, exist_ok=True)
    tmp = STORE + ".tmp"
    with open(tmp, "w") as f:
        json.dump(rows, f, ensure_ascii=False, indent=0)
    os.replace(tmp, STORE)


def add_bags(names, force=False):
    from amr_mpc.core import presets as P
    refs = {p: P.reference_values(CONFIG, p) for p in P.load_presets(CONFIG)}   # 모든 프리셋 (s1_w2 등) — 판정은 PRESETS 만
    rows = load_store()
    have = {r["bag"] for r in rows}
    new_bags = []
    for b in names:
        path = bag_path(b)
        bag = os.path.basename(path.rstrip("/"))
        if bag in have and not force:
            print(f"{bag}: 이미 누적표에 있음 — 건너뜀 (--force 로 다시)")
            continue
        print(f"읽는 중 {bag} …", flush=True)
        rows = [r for r in rows if r["bag"] != bag] + rows_of(path, refs)
        save_store(rows)
        new_bags.append(bag)
    return rows, new_bags


def mean(v, k):
    a = [x[k] for x in v if x.get(k) is not None and np.isfinite(x[k])]
    return float(np.mean(a)) if a else float("nan")


def verdict(rows):
    """{preset: {"pp": [...], "adpp": [...]}}, {cond: {preset: [...]}} , 기준 best[preset][k] = min(PP, ADPP) 평균."""
    base = {p: {c: [r for r in rows if r["preset"] == p and r["ctrl"] == c] for c in ("pp", "adpp")} for p in PRESETS}
    best = {p: {k: min(mean(base[p]["pp"], k), mean(base[p]["adpp"], k)) for k, _ in MUST} for p in PRESETS}
    conds = {}
    for r in rows:
        if r["ctrl"] == "mpc":
            conds.setdefault(r["cond"], {}).setdefault(r["preset"], []).append(r)
    return base, best, conds


def score(cd, best):
    """후보 하나: 칸별 비 (MPC 평균 / min(PP, ADPP)), J = 가장 나쁜 비, 이긴 칸 수, 판 수."""
    ratios = {}
    for p in PRESETS:
        v = cd.get(p) or []
        for k, _ in MUST:
            if v and np.isfinite(best[p][k]) and best[p][k] > 0:
                ratios[(p, k)] = mean(v, k) / best[p][k]
    J = max(ratios.values()) if ratios else float("inf")
    won = sum(x < 1.0 for x in ratios.values())
    n = {p: len(cd.get(p) or []) for p in PRESETS}
    return ratios, J, won, n


def params_of(name):
    mu, sc, h = name[2:].split("_s")[0], name.split("_s")[1].split("_h")[0], name.split("_h")[1]
    return {"mu_hat": float(mu), "slip_fb_scale": float(sc), "load_com_height": float(h)}


def neighbors(c):
    out = []
    for k, st in STEP.items():
        for sgn in (-1, 1):
            q = dict(c)
            q[k] = round(min(max(c[k] + sgn * st, BOUNDS[k][0]), BOUNDS[k][1]), 3)
            if q != c:
                out.append(q)
    return out


def yaml_default():
    """torque_mpc.yaml 기본 후보 (대조군): torque_limit.mu_hat · slip_feedback.gain_scale · load_transfer.com_height_m."""
    with open(os.path.join(CONFIG, "torque_mpc.yaml")) as f:
        y = yaml.safe_load(f)
    return {"mu_hat": float(y["torque_limit"]["mu_hat"]), "slip_fb_scale": float(y["slip_feedback"]["gain_scale"]),
            "load_com_height": float((y.get("load_transfer") or {}).get("com_height_m", 0.0) or 0.0)}


def step_to(c, k, sgn):
    q = dict(c)
    q[k] = round(min(max(c[k] + sgn * STEP[k], BOUNDS[k][0]), BOUNDS[k][1]), 3)
    return q


def suggest(rows, base, best, conds, P):
    """다음 후보 3 개 [(params, 이유)] — 첫째는 대조군 (yaml 기본값, 이동 다리 값).
    최고 = 판이 2 개 이상인 경로가 하나라도 있는 후보 중 J (있는 칸만) 최소. 경로가 빠졌으면 "세 경로 채우기".
    셋째: 세 경로가 다 있는 후보 8 개 이상이면 2 차 대각 ridge 회귀로 최고의 이웃 중 예측 J 최소, 아니면 규칙
      (최고가 진 칸이 있으면 그 칸 종류로 — 슬립 칸: h↑ · 배율↑, 추종 칸: μ̂↑ · h↓ / 다 이겼으면 낮은 쪽 이웃 h↓ 로 기울기 확인)."""
    full = {c: d for c, d in conds.items() if all(d.get(p) for p in PRESETS)}
    elig = {c: d for c, d in conds.items() if any(len(d.get(p) or []) >= 2 for p in PRESETS)}
    if not elig:
        return [], "MPC 판이 없다"
    tested = {c: sum(len(v) for v in d.values()) for c, d in conds.items()}
    top = min(elig, key=lambda c: score(elig[c], best)[1])
    c0 = params_of(top)
    ratios, J, won, n = score(conds[top], best)
    miss = [p for p in PRESETS if not n[p]]
    picks = []
    dflt = yaml_default()
    if dflt != c0:
        dn = cond_name(dflt["mu_hat"], dflt["slip_fb_scale"], dflt["load_com_height"])
        rd = score(conds[dn], best) if dn in conds else None
        picks.append((dflt, "대조 (yaml 기본값, 이동 다리 값)" + (f" — J {rd[1]:.2f}, 판 {rd[3]['s1']}·{rd[3]['s2']}·{rd[3]['s3']}" if rd else " — 판 없음")))
    if miss:
        picks.append((c0, f"지금 최고 (있는 칸 J {J:.2f}, 이긴 칸 {won}/{len(ratios)}) — {', '.join(miss)} 판이 없어 세 경로 채우기"))
    else:
        picks.append((c0, f"지금 최고 (J {J:.2f}, 이긴 칸 {won}/{len(ratios)}) — " + ("판 쌓기" if min(n.values()) < 6 else "경로마다 6 판 넘음")))
    distinct = len(full)
    taken = {cond_name(q["mu_hat"], q["slip_fb_scale"], q["load_com_height"]) for q, _ in picks}

    def add(q, why):
        nm = cond_name(q["mu_hat"], q["slip_fb_scale"], q["load_com_height"])
        if q != c0 and nm not in taken and tested.get(nm, 0) < 6 and len(picks) < 3:
            picks.append((q, why))
            taken.add(nm)

    if distinct >= 8:
        # 경로·지표마다 2 차 대각 ridge: 칸 비 = b0 + Σ b_i z_i + Σ c_i z_i² (z = (값 − 최고 값)/단계)
        names = list(full)
        Z = np.array([[(params_of(c)[k] - c0[k]) / STEP[k] for k in STEP] for c in names])
        X = np.column_stack([np.ones(len(Z)), Z, Z ** 2])
        reg = np.diag([0.0] + [1.0] * (X.shape[1] - 1))
        coef = {}
        for p in PRESETS:
            for k, _ in MUST:
                y = np.array([mean(full[c][p], k) / best[p][k] for c in names])
                coef[(p, k)] = np.linalg.solve(X.T @ X + reg, X.T @ y)
        cand = []
        for q in neighbors(c0):
            z = np.array([(q[k] - c0[k]) / STEP[k] for k in STEP])
            x = np.concatenate([[1.0], z, z ** 2])
            cand.append((max(float(x @ b) for b in coef.values()), q))
        for Jq, q in sorted(cand, key=lambda t: t[0]):
            add(q, f"회귀 예측 J {Jq:.2f} (세 경로가 다 있는 후보 {distinct} 개로 맞춤)")
        how = "회귀"
    else:
        lost = {pk: r for pk, r in ratios.items() if r >= 1.0}
        if lost:
            p_w, k_w = max(lost, key=lost.get)
            if k_w in SLIP_KEYS:
                order = [("load_com_height", +1), ("slip_fb_scale", +1), ("mu_hat", -1)]
                why = f"최고가 진 칸 중 가장 나쁜 = {p_w} {dict(MUST)[k_w]} (비 {lost[(p_w, k_w)]:.2f}) → 슬립 쪽: h↑ · 배율↑"
            else:
                order = [("mu_hat", +1), ("load_com_height", -1), ("slip_fb_scale", -1)]
                why = f"최고가 진 칸 중 가장 나쁜 = {p_w} {dict(MUST)[k_w]} (비 {lost[(p_w, k_w)]:.2f}) → 추종 쪽: μ̂↑ · h↓"
        else:
            order = [("load_com_height", -1), ("mu_hat", +1), ("slip_fb_scale", -1)]
            why = "최고가 있는 칸을 다 이겼다 → 낮은 쪽 이웃 (h↓) 으로 기울기 확인"
        for k, sgn in order:
            add(step_to(c0, k, sgn), why)
        how = f"규칙 (세 경로가 다 있는 후보 {distinct} 개 < 8)"
    return picks, how


def report(rows, new_bags, out_path):
    lines = []

    def P(s=""):
        print(s)
        lines.append(s)

    base, best, conds = verdict(rows)
    P(f"누적표 {STORE} — 판 {len(rows)} 개 (bag {len({r['bag'] for r in rows})} 개)")
    P("\n## 1) 기준선 — 경로마다 PP · ADPP 평균 (판 수)")
    P("| 경로 | 제어기 | 판 | " + " | ".join(lab for _, lab in MUST) + " |")
    P("|---|---|---|" + "---|" * len(MUST))
    for p in PRESETS:
        for c in ("pp", "adpp"):
            v = base[p][c]
            P(f"| {p} | {c.upper()} | {len(v)} | " + " | ".join(f"{mean(v, k):.2f}" for k, _ in MUST) + " |")
    # 2) 후보 판정
    sc = []
    for c, d in conds.items():
        ratios, J, won, n = score(d, best)
        sc.append((not all(d.get(p) for p in PRESETS), J, c, ratios, won, n))
    sc.sort(key=lambda t: (t[0], t[1]))
    P("\n## 2) MPC 후보 판정 — 칸 = 평균 (비 = MPC / min(PP, ADPP)), ✓ = 비 < 1. J = 가장 나쁜 비. 세 경로가 다 있는 후보부터 J 순")
    P("| 후보 | 판 s1·s2·s3 | J | 이긴 칸 | " + " | ".join(f"{p} {lab}" for p in PRESETS for _, lab in MUST) + " |")
    P("|---|---|---|---|" + "---|" * (len(PRESETS) * len(MUST)))
    for miss, J, c, ratios, won, n in sc[:15]:
        cells = []
        for p in PRESETS:
            for k, _ in MUST:
                if (p, k) in ratios:
                    cells.append(f"{mean(conds[c][p], k):.1f} ({ratios[(p, k)]:.2f}{'✓' if ratios[(p, k)] < 1 else '✗'})")
                else:
                    cells.append("-")
        P(f"| {c} | {n['s1']}·{n['s2']}·{n['s3']} | {J:.2f} | {won}/{len(ratios)} | " + " | ".join(cells) + " |")
    done = [c for miss, J, c, ratios, won, n in sc if not miss and won == len(PRESETS) * len(MUST) and min(n.values()) >= 6]
    P("\n" + (f"★ 멈춤 조건 만족: {', '.join(done)} — 15 칸 모두 ✓ · 경로마다 6 판 이상" if done else
              "멈춤 조건 (15 칸 모두 ✓ · 경로마다 6 판 이상) 을 만족한 후보는 아직 없다"))
    # 3) 이번 배치 감시 판
    if new_bags:
        P(f"\n## 3) 이번 bag ({', '.join(new_bags)}) 감시 판 — 기준선 평균 ± 2σ 밖이면 ⚠ (그날 바닥·배터리·온도가 다를 수 있다)")
        for r in [r for r in rows if r["bag"] in new_bags and r["ctrl"] in ("pp", "adpp")]:
            v = [x for x in base[r["preset"]][r["ctrl"]] if x["bag"] not in new_bags]
            flags = []
            for k, lab in MUST:
                a = np.array([x[k] for x in v], float)
                if len(a) >= 3:
                    z = (r[k] - a.mean()) / max(a.std(ddof=1), 1e-9)
                    flags.append(f"{lab} {r[k]:.1f} (z {z:+.1f}{' ⚠' if abs(z) > 2 else ''})")
            P(f"- {r['preset']} {r['ctrl'].upper()} 판 {r['run']}: " + " · ".join(flags))
        temps = [r["temp"] for r in rows if r["bag"] in new_bags]
        if temps:
            P(f"- 모터 온도 {min(temps):.1f}~{max(temps):.1f} °C (11-28 기준 판 37~41 °C)")
    # 4) 다음 후보
    picks, how = suggest(rows, base, best, conds, None)
    P(f"\n## 4) 다음 후보 ({how})")
    for q, why in picks:
        P(f"- {cond_name(q['mu_hat'], q['slip_fb_scale'], q['load_com_height'])}: {why}")
    if picks:
        arg = ",".join(f"{q['mu_hat']:.2f}:{q['slip_fb_scale']:g}:{q['load_com_height']:g}" for q, _ in picks)
        P(f"\n다음 배치:  amrtune --cond {arg}")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with open(out_path, "w") as f:
        f.write("\n".join(lines) + "\n")
    print(f"\n저장: {out_path}")


def main(argv=None):
    sys.stdout.reconfigure(line_buffering=True)          # 파일·tee 로 내보내도 다리마다 바로 보이게
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("bags", nargs="*", help="bag 폴더 (경로 또는 bags/<날짜>/ 아래 이름)")
    ap.add_argument("--seed", action="store_true", help="11-28 기준 bag 을 누적표에 넣는다")
    ap.add_argument("--force", action="store_true", help="이미 있는 bag 도 다시 읽는다")
    a = ap.parse_args(argv)
    names = (SEED if a.seed else []) + a.bags
    rows, new_bags = add_bags(names, a.force) if names else (load_store(), [])
    if not rows:
        print("누적표가 비었다 — amrtunerep --seed 로 11-28 기준 판부터")
        return 1
    report(rows, [b for b in new_bags if b not in SEED] if a.seed else new_bags,
           os.path.join(STORE_DIR, f"report_{time.strftime('%Y%m%d_%H%M%S')}.txt"))
    return 0


if __name__ == "__main__":
    sys.exit(main())
