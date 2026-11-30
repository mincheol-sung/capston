#!/usr/bin/env python3
"""tune — 세 경로 × MPC 후보 조건을 사람 없이 한 배치로 돈다 (2026-11-28 밤 사용자 요청: "사람이 손으로 옮기지 않고도").

  amrtune --cond 0.60:1.2:0,0.60:1.2:0.15,0.60:1.2:0.10        후보 = μ̂:슬립 되먹임 배율:무게중심 높이 h [m] (쉼표로 여럿)
  amrtune --cond … --reps 2 --shapes s1,s2,s3 --sentinels pp,adpp   (기본값 그대로 적은 것)
  amrtune --cond … --dry [--plot plan.png]                     ROS 없이 계획·예상 시간·지도 위 그림 (로봇이 도는 중에도 된다)
  amrtune --print-pose                                         지금 로봇 자리 (출발점 파일 config/tune_anchors.yaml 고칠 때)
  amrtune --cond … --skip K                                    중단 뒤 이어서 (지금 자리에서 K+1 번째 다리 출발점까지 알아서 간다)
  amrtune --cond 0.60:1.2:0 --order pp,adpp,mpc                 경로마다 이 순서로 1 판씩 (발표 영상 촬영, 2026-11-29). --reps · --sentinels 는 무시

먼저: amrall3 bag:=<이름> 로 띄우고 초록 배너 ("측위 맞추기 끝: 맞음") 를 본 뒤 실행. 로봇은 지도 위 아무 데나 (첫 출발점에서 --max-approach 3 m 안).
  MPC 노드가 load_com_height 를 실행 중에 받는 빌드여야 한다 (2026-11-28 밤 torque_mpc_node.cpp kLiveParams). launch 의 mpc_com_height 는 안 줘도 된다.
  기준 노드 부하 예산은 launch 값 그대로 (max_com_height 를 주지 말 것 — 주면 zigzag 최고 속도가 PP·ADPP 기준 판과 달라진다).

한 배치 (경로마다, 프리셋 s1·s2·s3 = config/pitwall_presets.yaml)
  1. 경로 사이 이동: 앞 출발점 → 다음 출발점 직선 (line, 헤딩 그대로, --transit-speed) → 제자리 회전 (rotate). 제어기 MPC, 후보 첫째 값.
  2. 프리셋 적용: 기준 값 전체 · PP 룩어헤드 · fault 한계 · MPC W·slip_fb_enable (pit <프리셋> 과 같은 값, μ̂·배율·h 는 후보 값이 이긴다)
  3. data 다리: 후보마다 --reps 판 + 감시 판 (--sentinels 제어기마다 1 판). 원·꺾은선은 회차마다 후보 순서를 한 칸씩 돌린다.
     zigzag 는 후보마다 fwd 1 · rev 1 짝 (방향 몫이 같게, 짝수 판이라 출발점으로 돌아온다) + data 뒤마다 180° 복귀 회전 (seq.py 와 같다).
  4. MPC 판 직전에 후보 값을 MPC 노드에 넣고 /torque_mpc/config 에 보일 때까지 확인한 뒤 무장.
  끝나면 첫 경로 출발점으로 돌아와 첫 프리셋 · 후보 첫째 값으로 둔다 (다음 배치를 바로 부를 수 있게).
--order (2026-11-29): 경로마다 data 다리 = 주어진 제어기 순서로 1 판씩 (mpc 는 후보 첫째 값). zigzag 도 홀수 판을 허용한다 —
  다리 수가 홀수면 zigzag 는 B (출발점에서 2.5 m) 에서 180° 복귀 회전 뒤 끝나므로, 다음 경로로 가는 이동 다리를 A 가 아니라
  그 자리 (복귀 다리 출발점 + 180°) 에서 만든다. 짝수면 그 자리가 A 라 예전과 같다.
기록: /seq/status (seq.py 와 같은 꼴 + preset · cond, 이동 다리는 kind transit) → tools/bag_runs.py r["seq"]. 판별 MPC 값 (h 포함) 은 /torque_mpc/config.
중단 (seq.py 와 같다): 무장 꺼짐 · 기준 abort · 출발 거부 · 제한 시간 · 값 거부 · Ctrl+C → /mpc/arm false, 다시 무장하지 않는다. --skip 으로 이어서.
분석: tools/tune_report.py <bag> (다섯 지표 × 세 경로 판정 · 다음 후보).
"""
import argparse
import json
import math
import os
import sys
import time

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, ".."))
CONFIG = os.path.join(HERE, "..", "config")
from seq import (FAULT, MPC, PP, REF, ROTATE, Abort, compose, end_offset_of, leg_origin, origin_params,  # noqa: E402
                 ros_node, run_leg)

MPC_KEYS = ("mu_hat", "slip_fb_scale", "load_com_height")
SENTINELS = ("pp", "adpp")
LIVE_DEFAULTS = {"origin_mode": "robot", "origin_x": 0.0, "origin_y": 0.0, "origin_yaw_deg": 0.0, "start_tolerance_xy": 0.3,
                 "start_tolerance_yaw_deg": 30.0, "lead_speed": 0.1, "lead_yaw_rate": 0.5}
# 실차 기준 노드 launch 값 (2026-11-28 232735 run_info/params) — --dry 에서 ROS 없이 경로 시간을 낼 때
OFFLINE = {"load_budget": 1.0, "max_wheel_rad_per_sec": 38.746309394274114}
MAP_YAML = os.path.join(HERE, "..", "..", "..", "planner", "global_planner", "maps", "smoc_lab", "smoc_lab.yaml")


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def parse_conds(text):
    """'0.60:1.2:0.15,0.60:1.2:0' → [{mu_hat, slip_fb_scale, load_com_height, name}]. h 를 빼면 0."""
    out = []
    for tok in [t.strip() for t in str(text).split(",") if t.strip()]:
        parts = tok.split(":")
        if len(parts) not in (2, 3):
            raise ValueError(f"--cond {tok!r} — μ̂:배율[:h] 꼴 (예: 0.60:1.2:0.15)")
        mu, sc = float(parts[0]), float(parts[1])
        h = float(parts[2]) if len(parts) == 3 else 0.0
        if not (0.0 < mu <= 1.5 and 0.0 <= sc <= 5.0 and 0.0 <= h <= 0.3):
            raise ValueError(f"--cond {tok!r} — 범위 μ̂ (0, 1.5] · 배율 [0, 5] · h [0, 0.3] (torque_mpc_node 검사와 같다)")
        out.append({"mu_hat": mu, "slip_fb_scale": sc, "load_com_height": h, "name": f"mu{mu:.2f}_s{sc:g}_h{h:g}"})
    if not out:
        raise ValueError("--cond 가 비었다")
    if len({c["name"] for c in out}) != len(out):
        raise ValueError("--cond 에 같은 후보가 두 번 있다")
    return out


def mpc_values(c):
    return {k: c[k] for k in MPC_KEYS}


def load_anchors(path):
    with open(path) as f:
        d = yaml.safe_load(f) or {}
    return {k: (float(v[0]), float(v[1]), math.radians(float(v[2]))) for k, v in d.items()}


def anchors_from_here(anchors, first, pose):
    """출발점들을 강체로 옮겨 first 의 출발점이 pose 가 되게 (시뮬 · 지도 없이 상대 배치만 쓸 때)."""
    a = anchors[first]
    dth = pose[2] - a[2]
    c, s = math.cos(dth), math.sin(dth)
    out = {}
    for k, (x, y, th) in anchors.items():
        dx, dy = x - a[0], y - a[1]
        out[k] = (pose[0] + c * dx - s * dy, pose[1] + s * dx + c * dy, th + dth)
    return out


def shape_order(conds, reps, sentinels, zigzag):
    """경로 하나의 data 다리 순서 [(제어기, 후보 번호 | None)].
    원·꺾은선: 회차 r 마다 후보 순서를 r 칸 돌린 것을 잇고, 감시 판을 고르게 끼운다 (1/(S+1), 2/(S+1) … 자리).
    zigzag: 후보마다 (fwd, rev) 짝 — 회차마다 짝 순서를 돌리고, 감시 판은 가운데에 (pp fwd, adpp rev) 짝 (하나면 그 제어기 fwd·rev).
      → data 다리 수가 짝수라 출발점으로 돌아오고, 후보마다 fwd·rev 가 같은 수."""
    K = len(conds)
    if zigzag:
        if reps % 2:
            raise ValueError(f"zigzag 는 --reps 가 짝수여야 한다 (후보마다 fwd·rev 짝, 지금 {reps})")
        pairs = []
        for r in range(reps // 2):
            pairs += [[("mpc", (k + r) % K)] * 2 for k in range(K)]
        sp = []
        if len(sentinels) == 2:
            sp = [[(sentinels[0], None), (sentinels[1], None)]]
        else:
            sp = [[(c, None)] * 2 for c in sentinels]
        mid = len(pairs) // 2
        pairs = pairs[:mid] + sp + pairs[mid:]
        return [x for p in pairs for x in p]
    seq = []
    for r in range(reps):
        seq += [("mpc", (k + r) % K) for k in range(K)]
    S = len(sentinels)
    out = list(seq)
    for j, c in enumerate(sentinels):
        pos = round(len(seq) * (j + 1) / (S + 1)) + j
        out.insert(pos, (c, None))
    return out


def transit_vals(P, Q, speed, accel, yaw_rate, yaw_accel, min_d=0.03, min_ang_deg=1.0):
    """P → Q 이동 다리의 기준 값 목록 [(종류, 값, 출발 포즈)]. line = 몸체 방향으로 직선 (헤딩 P 그대로), rotate = Q 자리에서 Q 헤딩으로."""
    out = []
    dx, dy = Q[0] - P[0], Q[1] - P[1]
    c, s = math.cos(P[2]), math.sin(P[2])
    bx, by = c * dx + s * dy, -s * dx + c * dy                     # R(−θ_P) (Q − P)
    d = math.hypot(bx, by)
    if d >= min_d:
        out.append(("line", {"shape": "line", "seg_distance": float(d), "seg_dir_deg": float(math.degrees(math.atan2(by, bx))),
                             "speed": float(speed), "accel": float(accel), "seg_out_and_back": False, "seg_pause_s": 0.0,
                             "hold_s": 1.0}, P))
    ang = math.degrees(wrap(Q[2] - P[2]))
    if abs(ang) >= min_ang_deg:
        out.append(("rotate", {"shape": "rotate", "seg_angle_deg": float(ang), "seg_yaw_rate": float(yaw_rate),
                               "seg_yaw_accel": float(yaw_accel), "seg_out_and_back": False, "seg_pause_s": 0.0, "hold_s": 1.0},
                    (Q[0], Q[1], P[2])))
    return out


def build_legs(presets, conds, reps, sentinels, anchors, end_offsets, base_refs, transit, home=True, return_ctrl="mpc", order=None):
    """한 배치의 다리 목록 (처음 다가가는 이동은 빼고 — 실행할 때 지금 자리에서 첫 다리 출발점까지 따로 만든다).
    base_refs[preset] = 그 프리셋의 기준 값 전체 (shape 와 ROTATE 값을 data 다리에서 되돌릴 때 쓴다).
    order = 제어기 목록이면 경로마다 그 순서로 1 판씩 (shape_order 대신, mpc 는 후보 첫째 값).
    경로를 마친 자리 = A, zigzag 는 마지막 복귀 다리 출발점 + 180° (홀수 판이면 B 쪽, 짝수 판이면 A) — 다음 이동 다리가 여기서 출발한다.
    다리: {i, kind data|return|transit, ctrl, preset, cond, round, dir, data_i, origin, vals, mpc}"""
    legs = []
    cur = None
    for p in presets:
        A = anchors[p]
        shape = str(base_refs[p]["shape"]).strip().lower()
        zz = shape == "zigzag"
        end = end_offsets.get(p, (0.0, 0.0, 0.0))
        if cur is not None:
            for kind, v, o in transit_vals(cur, A, **transit):
                legs.append({"kind": "transit", "ctrl": "mpc", "preset": None, "cond": conds[0]["name"], "round": None, "dir": None,
                             "data_i": None, "origin": o, "vals": dict(v, **origin_params(o)), "mpc": mpc_values(conds[0]), "what": kind})
        count = {}
        last = A
        seqk = [(c, 0 if c == "mpc" else None) for c in order] if order else shape_order(conds, reps, sentinels, zz)
        for k, (ctrl, ci) in enumerate(seqk, 1):
            key = (ctrl, ci)
            count[key] = count.get(key, 0) + 1
            d = ("fwd" if k % 2 == 1 else "rev") if zz else None
            g = {"kind": "data", "ctrl": ctrl, "preset": p, "cond": conds[ci]["name"] if ci is not None else None,
                 "round": count[key], "dir": d, "data_i": k, "mpc": mpc_values(conds[ci]) if ci is not None else None}
            g["origin"] = leg_origin(g, A, end)
            g["vals"] = dict({kk: base_refs[p][kk] for kk in ("shape", *ROTATE)}, **origin_params(g["origin"]))
            legs.append(g)
            if zz:
                r = {"kind": "return", "ctrl": return_ctrl, "preset": p, "cond": None, "round": count[key], "dir": d, "data_i": k, "mpc": None}
                r["origin"] = leg_origin(r, A, end)
                r["vals"] = dict(ROTATE, **origin_params(r["origin"]))
                legs.append(r)
                o = r["origin"]
                last = (o[0], o[1], wrap(o[2] + math.pi))               # 복귀 180° 뒤 자리
        cur = last
    if home and presets and cur is not None and cur != anchors[presets[0]]:
        for kind, v, o in transit_vals(cur, anchors[presets[0]], **transit):
            legs.append({"kind": "transit", "ctrl": "mpc", "preset": None, "cond": conds[0]["name"], "round": None, "dir": None,
                         "data_i": None, "origin": o, "vals": dict(v, **origin_params(o)), "mpc": mpc_values(conds[0]), "what": kind})
    for i, g in enumerate(legs, 1):
        g["i"] = i
    return legs


def preset_cfg(name, live=None):
    """프리셋 기준 값 + 빠진 LIVE 값 (지금 노드 값, 없으면 기본) — ref_config.build 에 넣을 수 있는 꼴."""
    from amr_mpc.core import presets as P
    from amr_mpc.core import ref_config
    cfg = dict(P.track_base(CONFIG), **P.reference_values(CONFIG, name))
    for k in ref_config.LIVE:
        if k not in cfg:
            cfg[k] = (live or {}).get(k, LIVE_DEFAULTS.get(k))
    return cfg


def leg_time(cfg, vals, v_limit, budget, settle):
    """다리 하나 예상 시간 [s] = 기준 T_total + hold_s + 정지 확인 + 4 s (무장·출발·끝 확인 몫 — 220501 실측 원 18.4 · 꺾은선 24.1 s/판에 맞춤)."""
    from amr_mpc.core import ref_config
    from amr_mpc.body import mpc as mpc_mod
    c = dict(cfg, **{k: v for k, v in vals.items() if not k.startswith("origin")})
    path, _, _ = ref_config.build(c, v_limit, budget, mpc_mod.K_GEOM)
    return float(path.T_total) + max(0.0, float(c.get("hold_s", 0.0))) + settle + 4.0


def plan_for(a, anchors, v_limit, budget, live=None):
    """명령 인자 → (다리 목록, 프리셋별 기준 값, 프리셋별 cfg)."""
    from amr_mpc.body import mpc as mpc_mod
    from amr_mpc.core import presets as P
    presets = [s.strip() for s in a.shapes.split(",") if s.strip()]
    allp = P.load_presets(CONFIG)
    for p in presets:
        if p not in allp:
            raise Abort(f"프리셋 {p} 가 없다 ({', '.join(allp)})")
        if p not in anchors:
            raise Abort(f"출발점 파일에 {p} 가 없다 ({a.anchors})")
    conds = parse_conds(a.cond)
    sentinels = [c.strip().lower() for c in a.sentinels.split(",") if c.strip()]
    for c in sentinels:
        if c not in SENTINELS:
            raise Abort(f"--sentinels {c} — {', '.join(SENTINELS)}")
    base_refs = {p: P.reference_values(CONFIG, p) for p in presets}
    cfgs = {p: preset_cfg(p, live) for p in presets}
    ends = {}
    for p in presets:
        if str(cfgs[p]["shape"]).strip().lower() == "zigzag":
            if int(cfgs[p]["zigzag_n"]) % 2 == 0:
                raise Abort(f"{p}: zigzag_n={cfgs[p]['zigzag_n']} (짝수) — 180° 복귀 뒤 rev 판이 다른 바닥을 지난다 (seq.py 와 같은 검사)")
            ends[p] = end_offset_of(cfgs[p], v_limit, budget, mpc_mod.K_GEOM)
    transit = {"speed": a.transit_speed, "accel": a.transit_accel, "yaw_rate": a.transit_yaw_rate, "yaw_accel": a.transit_yaw_accel}
    order = None
    if a.order:
        order = [c.strip().lower() for c in a.order.split(",") if c.strip()]
        for c in order:
            if c not in ("mpc",) + SENTINELS:
                raise Abort(f"--order {c} — mpc, {', '.join(SENTINELS)}")
    legs = build_legs(presets, conds, a.reps, sentinels, anchors, ends, base_refs, transit, home=not a.no_home, return_ctrl=a.return_ctrl,
                      order=order)
    return legs, base_refs, cfgs, conds, presets


def describe(legs, cfgs, v_limit, budget, settle, out=print):
    total = 0.0
    last_cfg = next(iter(cfgs.values()))
    for g in legs:
        cfg = cfgs.get(g["preset"]) or last_cfg
        if g["preset"]:
            last_cfg = cfg
        t = leg_time(cfg, g["vals"], v_limit, budget, settle)
        total += t
        o = g["origin"]
        if g["kind"] == "data":
            txt = f"{g['preset']} {g['ctrl']:4s}" + (f" {g['cond']}" if g["cond"] and g["ctrl"] == "mpc" else "") + (f" {g['dir']}" if g["dir"] else "")
        elif g["kind"] == "return":
            txt = f"{g['preset']} 복귀 180° ({g['ctrl']})"
        elif g["what"] == "line":
            txt = f"이동 line: {g['vals']['seg_distance']:.2f} m 몸체 {g['vals']['seg_dir_deg']:+.0f}°"
        else:
            txt = f"이동 rotate: {g['vals']['seg_angle_deg']:+.0f}°"
        out(f"  {g['i']:3d}  {g['kind']:7s} {txt:44s} 출발 ({o[0]:+.2f}, {o[1]:+.2f}, {math.degrees(o[2]):+6.1f}°)  ~{t:4.0f} s")
    nd = sum(g["kind"] == "data" for g in legs)
    nm = sum(g["kind"] == "data" and g["ctrl"] == "mpc" for g in legs)
    out(f"다리 {len(legs)} 개 = data {nd} (MPC {nm} · 감시 {nd - nm}) + 복귀 {sum(g['kind'] == 'return' for g in legs)} + 이동 "
        f"{sum(g['kind'] == 'transit' for g in legs)} — 예상 {total / 60:.1f} 분 (220501 실측: 원 18 · zigzag 다리 20 · 꺾은선 24 s/판)")
    return total


def plot_plan(legs, cfgs, v_limit, budget, path):
    """지도 위에 출발점 · data 경로 · 이동 직선을 그린다 (경로는 기준 at(t, origin) 을 촘촘히)."""
    import numpy as np
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from amr_mpc.core import ref_config
    from amr_mpc.body import mpc as mpc_mod
    from matplotlib import font_manager
    for fp in ("/usr/share/fonts/truetype/nanum/NanumGothic.ttf", "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
        if os.path.exists(fp):
            font_manager.fontManager.addfont(fp)
            plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp).get_name()
            break
    fig, ax = plt.subplots(figsize=(9, 9))
    try:
        with open(MAP_YAML) as f:
            m = yaml.safe_load(f)
        img = plt.imread(os.path.join(os.path.dirname(MAP_YAML), m["image"]))
        res, (ox, oy, _) = float(m["resolution"]), m["origin"]
        h, w = img.shape[:2]
        ax.imshow(img, cmap="gray", extent=[ox, ox + w * res, oy, oy + h * res], origin="upper")
    except Exception as e:  # noqa: BLE001
        print(f"  지도 못 읽음 ({e}) — 경로만 그린다")
    col = {"s1": "C0", "s2": "C2", "s3": "C3"}
    seen = set()
    last_cfg = next(iter(cfgs.values()))
    for g in legs:
        cfg = cfgs.get(g["preset"]) or last_cfg
        if g["preset"]:
            last_cfg = cfg
        if g["kind"] == "return":
            continue
        key = (g["preset"], g["dir"], g["kind"], round(g["origin"][0], 3), round(g["origin"][1], 3))
        if key in seen:
            continue
        seen.add(key)
        c = dict(cfg, **{k: v for k, v in g["vals"].items() if not k.startswith("origin")})
        p, _, _ = ref_config.build(c, v_limit, budget, mpc_mod.K_GEOM)
        ts = np.linspace(0.0, p.T_total, 600)
        X = np.array([p.at(t, g["origin"])[0][:3] for t in ts])
        if g["kind"] == "transit":
            ax.plot(X[:, 0], X[:, 1], "k--", lw=1.5)
        else:
            ax.plot(X[:, 0], X[:, 1], "-", color=col.get(g["preset"], "C1"), lw=1.2, alpha=0.8)
    for g in legs:
        if g["kind"] == "data" and g["data_i"] == 1:
            o = g["origin"]
            ax.plot(o[0], o[1], "o", color=col.get(g["preset"], "C1"), ms=9, mec="k")
            ax.arrow(o[0], o[1], 0.25 * math.cos(o[2]), 0.25 * math.sin(o[2]), head_width=0.06, color="k")
            ax.annotate(f"{g['preset']} 출발", (o[0], o[1]), xytext=(6, 6), textcoords="offset points")
    xs = [g["origin"][0] for g in legs]; ys = [g["origin"][1] for g in legs]
    ax.set_xlim(min(xs) - 2.0, max(xs) + 2.0); ax.set_ylim(min(ys) - 2.0, max(ys) + 2.0)
    ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.set_title("amrtune 계획 — 색 선 = data 경로, 검은 점선 = 경로 사이 이동 (직선 위가 비었는지 확인)")
    fig.savefig(path, dpi=110, bbox_inches="tight")
    print(f"그림: {path}")


def run(a):
    if a.dry:
        anchors = load_anchors(a.anchors)
        from amr_mpc.body import mpc as mpc_mod
        v_limit = mpc_mod.R_WHEEL * OFFLINE["max_wheel_rad_per_sec"]
        legs, _, cfgs, conds, presets = plan_for(a, anchors, v_limit, OFFLINE["load_budget"])
        print(f"후보 {len(conds)}: " + " · ".join(c["name"] for c in conds) + (f", 경로 {', '.join(presets)}, 경로마다 {a.order} 1 판씩 (--order)" if a.order else
              f" × {a.reps} 회차, 경로 {', '.join(presets)}, 감시 {a.sentinels or '없음'}"))
        print("(처음 다가가는 이동은 실행할 때 지금 자리에서 만든다)")
        describe(legs, cfgs, v_limit, OFFLINE["load_budget"], a.settle)
        if a.plot:
            plot_plan(legs, cfgs, v_limit, OFFLINE["load_budget"], a.plot)
        return 0

    from amr_mpc.core import presets as P
    from amr_mpc.core import ref_config
    from amr_mpc.body import mpc as mpc_mod
    rclpy, s = ros_node()
    legs, base_refs, conds, presets = [], {}, [], []
    try:
        s.spin_for(1.0)
        if a.print_pose:
            s.wait(lambda: s.odom and time.time() - s.odom[0] < 0.5, 3.0, "/state_estimator/odom")
            x, y, th = s.odom[1]
            print(f"지금 자리: [{x:.4f}, {y:.4f}, {math.degrees(th):.2f}]  (tune_anchors.yaml 꼴)")
            return 0
        old_faults = len(s.faults)
        try:
            s.wait(lambda: s.mpc_cfg is not None and s.status is not None, 5.0, "스택 토픽")
        except Abort:
            if s.status is None and s.mpc_cfg is None:
                raise Abort("스택이 안 보인다 (/figure8/status · /torque_mpc/config 둘 다 5 s 동안 없음) — "
                            "먼저 amrall3 bag:=<이름> 으로 띄우고 초록 배너 (\"측위 맞추기 끝: 맞음\") 를 본 뒤 다시") from None
            raise Abort("/torque_mpc/config 를 못 받음 — MPC 노드가 없는 스택이다 (controller:=all · use_mpc:=true 인 amrall3 로 띄울 것)") from None
        if "load_com_height" not in (s.mpc_cfg.get("live") or {}):
            raise Abort("MPC 노드가 load_com_height 를 실행 중에 못 받는 옛 빌드 — colcon build (amr_mpc_cpp) 뒤 다시 띄울 것")
        live = {k: v for k, (_, v) in s.get(REF, list(ref_config.LIVE)).items()}
        lim = s.get(REF, ["load_budget", "max_wheel_rad_per_sec"])
        budget = float(lim["load_budget"][1])
        v_limit = mpc_mod.R_WHEEL * float(lim["max_wheel_rad_per_sec"][1])
        if abs(budget - OFFLINE["load_budget"]) > 1e-9:
            print(f"⚠ 기준 노드 load_budget {budget} — PP·ADPP 기준 판 (1.0) 과 다르다")
        if s.armed is None or s.armed:
            raise Abort("게이트가 무장 중이거나 /mpc/armed 를 못 받음 — 's' 로 정지한 뒤")
        s.wait(lambda: s.odom and time.time() - s.odom[0] < 0.5, 3.0, "/state_estimator/odom")
        anchors = load_anchors(a.anchors)
        first_preset = [p.strip() for p in a.shapes.split(",") if p.strip()][0]
        if a.from_here:
            anchors = anchors_from_here(anchors, first_preset, s.odom[1])
            print(f"출발점을 지금 자리 기준으로 옮김 (--from-here): {first_preset} = 지금 자리")
        legs, base_refs, cfgs, conds, presets = plan_for(a, anchors, v_limit, budget, live)
        print(f"후보 {len(conds)}: " + " · ".join(c["name"] for c in conds) + (f", 경로 {', '.join(presets)}, 경로마다 {a.order} 1 판씩 (--order)" if a.order else
              f" × {a.reps} 회차, 경로 {', '.join(presets)}, 감시 {a.sentinels or '없음'}"))
        describe(legs, cfgs, v_limit, budget, a.settle)
        todo = [g for g in legs if g["i"] > a.skip]
        if not todo:
            raise Abort(f"--skip {a.skip} — 남은 다리가 없다")
        # 처음 다가가는 이동: 지금 자리 → 첫 다리 출발점
        here = s.odom[1]
        tgt = todo[0]["origin"]
        dist = math.hypot(tgt[0] - here[0], tgt[1] - here[1])
        if dist > a.max_approach:
            raise Abort(f"첫 다리 출발점까지 {dist:.2f} m — --max-approach {a.max_approach} m 보다 멀다 (직선 길에 무엇이 있을지 모른다). 가까이 옮긴 뒤")
        transit = {"speed": a.transit_speed, "accel": a.transit_accel, "yaw_rate": a.transit_yaw_rate, "yaw_accel": a.transit_yaw_accel}
        approach = [{"i": 0, "kind": "transit", "ctrl": "mpc", "preset": None, "cond": conds[0]["name"], "round": None, "dir": None, "data_i": None,
                     "origin": o, "vals": dict(v, **origin_params(o)), "mpc": mpc_values(conds[0]), "what": kind}
                    for kind, v, o in transit_vals(here, tgt, **transit, min_d=0.05, min_ang_deg=3.0)]
        if approach:
            print(f"처음 이동: 지금 ({here[0]:+.2f}, {here[1]:+.2f}, {math.degrees(here[2]):+.1f}°) → 다리 {todo[0]['i']} 출발점 "
                  f"({tgt[0]:+.2f}, {tgt[1]:+.2f}, {math.degrees(tgt[2]):+.1f}°), {dist:.2f} m")
        # 값 검사: 후보마다 MPC 에, 프리셋마다 기준·PP·fault 에 한 번씩 넣어 본다 (거부되면 움직이기 전에 멈춘다)
        allp = P.load_presets(CONFIG)
        groups = {}
        for p in presets:
            pr = allp[p]
            groups[p] = {REF: dict(base_refs[p]), PP: dict(pr.get("pp") or {}), FAULT: dict(pr.get("fault") or {}),
                         MPC: {k: v for k, v in (pr.get("mpc") or {}).items() if k not in MPC_KEYS}}
        print("값 검사 …")
        for c in conds:
            s.set_mpc(mpc_values(c))
        for p in presets:
            for node, v in groups[p].items():
                if v:
                    s.set(node, v)
        s.set_mpc(mpc_values(conds[0]))
        print("값 검사 끝 — 모든 후보 · 프리셋을 노드가 받았다")
        for k in range(int(a.countdown), 0, -1):
            print(f"  {k} s 뒤 시작 — 멈추려면 Ctrl+C", end="\r", flush=True)
            s.spin_for(1.0)
        print()
        s.say("start", tune=True, conds=conds, presets=presets, reps=a.reps, sentinels=a.sentinels,
              anchors={k: list(v) for k, v in anchors.items()}, legs=len(legs), skip=a.skip)
        cur_preset = None
        for g in approach + todo:
            tag = f"[{g['i']}/{len(legs)}] {g['kind']}" + (f" {g['what']}" if g["kind"] == "transit" else "") + f" {g['ctrl']}" + \
                  (f" {g['preset']}" if g["preset"] else "") + (f" {g['cond']}" if g["cond"] and g["kind"] == "data" and g["ctrl"] == "mpc" else "") + \
                  (f" 회차 {g['round']}" if g["round"] else "") + (f" {g['dir']}" if g["dir"] else "")
            grp = groups[g["preset"]] if g["preset"] and g["preset"] != cur_preset else None
            run_leg(s, g, tag, g["vals"], a.settle, mpc=g["mpc"], groups=grp, old_faults=old_faults)
            cur_preset = g["preset"] if g["kind"] != "transit" else None
        # 다음 배치를 바로 부를 수 있게: 첫 프리셋 · 후보 첫째 값
        for node, v in groups[presets[0]].items():
            if v:
                s.set(node, v)
        s.set_mpc(mpc_values(conds[0]))
        s.say("end")
        print("배치 끝 — 모두 완주. 분석: amrtunerep <bag 폴더>")
        return 0
    except (Abort, KeyboardInterrupt, ValueError) as e:
        s.disarm()
        why = "Ctrl+C" if isinstance(e, KeyboardInterrupt) else str(e)
        try:
            s.say("abort", reason=why)
            s.spin_for(0.2)
        except Exception:
            pass
        print(f"\n✗ 배치 중단: {why}\n  /mpc/arm false 를 냈다. 다시 무장하지 않는다.\n"
              "  이어서: 같은 --cond · --reps · --shapes 로 amrtune ... --skip <마지막으로 '끝' 이 찍힌 다리 번호>"
              " (지금 자리에서 그 다음 다리 출발점까지 알아서 간다, --max-approach 안이면)")
        return 1
    finally:
        s.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv=None):
    sys.stdout.reconfigure(line_buffering=True)          # 파일·tee 로 내보내도 다리마다 바로 보이게
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("--cond", default="", help="MPC 후보 μ̂:배율[:h] 를 쉼표로 (예: 0.60:1.2:0,0.60:1.2:0.15). 첫째가 이동 다리·끝 값")
    ap.add_argument("--reps", type=int, default=2, help="후보마다 경로당 판 수 (zigzag 는 짝수, 기본 2)")
    ap.add_argument("--shapes", default="s1,s2,s3", help="경로 프리셋 순서 (config/pitwall_presets.yaml, 기본 s1,s2,s3)")
    ap.add_argument("--sentinels", default="pp,adpp", help="경로마다 1 판씩 넣는 감시 제어기 (기본 pp,adpp, 빈 문자열 = 없음)")
    ap.add_argument("--order", default="", help="경로마다 이 제어기 순서로 1 판씩 (예: pp,adpp,mpc). 주면 --reps · --sentinels 무시")
    ap.add_argument("--anchors", default=os.path.join(CONFIG, "tune_anchors.yaml"), help="경로별 출발점 파일")
    ap.add_argument("--from-here", action="store_true", help="출발점들을 강체로 옮겨 첫 경로 출발점 = 지금 자리 (시뮬용)")
    ap.add_argument("--transit-speed", type=float, default=0.3, help="경로 사이 직선 최고 속도 [m/s]")
    ap.add_argument("--transit-accel", type=float, default=0.5, help="경로 사이 직선 가속 [m/s²]")
    ap.add_argument("--transit-yaw-rate", type=float, default=0.8, help="경로 사이 회전 각속도 [rad/s] (실차 seg_yaw_rate 와 같게)")
    ap.add_argument("--transit-yaw-accel", type=float, default=1.6, help="경로 사이 회전 각가속 [rad/s²]")
    ap.add_argument("--max-approach", type=float, default=3.0, help="지금 자리에서 첫 다리 출발점까지 이 거리 [m] 안일 때만 알아서 간다")
    ap.add_argument("--no-home", action="store_true", help="끝나고 첫 경로 출발점으로 돌아가지 않는다")
    ap.add_argument("--return-ctrl", default="mpc", help="zigzag 복귀 회전 제어기 (기본 mpc)")
    ap.add_argument("--settle", type=float, default=2.0, help="무장 전 로봇이 서 있어야 하는 시간 [s]")
    ap.add_argument("--countdown", type=float, default=5.0, help="시작 전 대기 [s]")
    ap.add_argument("--skip", type=int, default=0, help="앞 K 다리 건너뜀 (중단 뒤 이어서)")
    ap.add_argument("--dry", action="store_true", help="ROS 없이 계획·예상 시간만")
    ap.add_argument("--plot", default="", help="--dry 와 같이: 지도 위 계획 그림 파일")
    ap.add_argument("--print-pose", action="store_true", help="지금 로봇 자리만 출력")
    a = ap.parse_args(argv)
    if not a.print_pose and not a.cond:
        ap.error("--cond 가 필요하다 (예: --cond 0.60:1.2:0,0.60:1.2:0.15)")
    if not a.print_pose:
        try:
            parse_conds(a.cond)
        except ValueError as e:
            ap.error(str(e))
    return run(a)


if __name__ == "__main__":
    sys.exit(main())
