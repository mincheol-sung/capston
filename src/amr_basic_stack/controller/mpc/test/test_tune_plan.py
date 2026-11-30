# pytest -q controller/mpc/test/test_tune_plan.py   (ROS 불필요) — 2026-11-28 밤 amrtune 계획 (tools/tune.py)
import math
import os
import sys

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "tools"))
sys.path.insert(0, os.path.join(HERE, ".."))
from tune import (anchors_from_here, build_legs, load_anchors, parse_conds, preset_cfg, shape_order,  # noqa: E402
                  transit_vals, CONFIG, OFFLINE)
from seq import end_offset_of  # noqa: E402
from amr_mpc.core import presets, ref_config  # noqa: E402
from amr_mpc.body import mpc as mpc_mod  # noqa: E402

V_LIMIT = mpc_mod.R_WHEEL * OFFLINE["max_wheel_rad_per_sec"]
BUDGET = OFFLINE["load_budget"]
TRANSIT = {"speed": 0.3, "accel": 0.5, "yaw_rate": 0.8, "yaw_accel": 1.6}
CONDS = parse_conds("0.60:1.2:0,0.60:1.2:0.15,0.60:1.2:0.10")


def _end_pose(cfg, vals):
    """기준 경로를 끝까지 따라간 포즈 (origin 은 vals 의 origin_*)."""
    c = dict(cfg, **vals)
    o = (vals["origin_x"], vals["origin_y"], math.radians(vals["origin_yaw_deg"]))
    path, _, _ = ref_config.build(c, V_LIMIT, BUDGET, mpc_mod.K_GEOM)
    return path.at(path.T_total + 1.0, o)[0][:3]


def _same_pose(a, b, xy=1e-6, yaw=1e-6):
    return math.hypot(a[0] - b[0], a[1] - b[1]) < xy and abs(math.remainder(a[2] - b[2], 2 * math.pi)) < yaw


def test_parse_conds():
    c = parse_conds("0.60:1.2:0.15, 0.55:1.0")
    assert c[0] == {"mu_hat": 0.6, "slip_fb_scale": 1.2, "load_com_height": 0.15, "name": "mu0.60_s1.2_h0.15"}
    assert c[1]["load_com_height"] == 0.0
    for bad in ("0.6", "0:1:0", "0.6:1.2:0.4", "0.6:6:0", "0.6:1.2:0,0.6:1.2:0", ""):
        with pytest.raises(ValueError):
            parse_conds(bad)


def test_closed_order_rotates_and_spreads_sentinels():
    o = shape_order(CONDS, 2, ["pp", "adpp"], zigzag=False)
    assert o == [("mpc", 0), ("mpc", 1), ("pp", None), ("mpc", 2), ("mpc", 1), ("adpp", None), ("mpc", 2), ("mpc", 0)]
    for k in range(3):
        assert o.count(("mpc", k)) == 2
    assert shape_order(CONDS, 1, [], zigzag=False) == [("mpc", 0), ("mpc", 1), ("mpc", 2)]


def test_zigzag_order_pairs_balance_directions():
    """zigzag: 후보마다 fwd·rev 같은 수, 감시 판 짝, data 수 짝수 (출발점으로 돌아온다). 홀수 reps 는 거부."""
    for reps in (2, 4):
        o = shape_order(CONDS, reps, ["pp", "adpp"], zigzag=True)
        assert len(o) % 2 == 0
        for key in [("mpc", k) for k in range(3)]:
            pos = [i for i, x in enumerate(o) if x == key]
            assert len(pos) == reps
            assert sum(p % 2 == 0 for p in pos) == sum(p % 2 == 1 for p in pos)     # fwd (짝수 자리) = rev
    o = shape_order(CONDS, 2, ["pp"], zigzag=True)
    assert [i for i, x in enumerate(o) if x == ("pp", None)] in ([2, 3], [4, 5], [0, 1], [6, 7])
    with pytest.raises(ValueError):
        shape_order(CONDS, 3, [], zigzag=True)


@pytest.mark.parametrize("P, Q", [((-0.0927, 1.3652, math.radians(22.41)), (-1.8842, 2.3834, math.radians(-65.67))),
                                  ((-1.8842, 2.3834, math.radians(-65.67)), (-1.2825, 0.8002, math.radians(24.49))),
                                  ((0.0, 0.0, 0.0), (0.0, 0.0, math.radians(170.0))),
                                  ((1.0, -1.0, math.radians(-170.0)), (1.5, -1.2, math.radians(170.0)))])
def test_transit_reaches_target_along_reference(P, Q):
    """이동 다리 (line → rotate) 를 기준 경로 at() 으로 끝까지 따라가면 Q 에 닿는다 (헤딩은 line 동안 P 그대로)."""
    cfg = preset_cfg("s1")
    legs = transit_vals(P, Q, **TRANSIT)
    pose = P
    from seq import origin_params
    for kind, v, o in legs:
        assert _same_pose(o, pose, xy=1e-9, yaw=1e-9)                 # 다리 출발 = 앞 다리 끝
        pose = _end_pose(cfg, dict(v, **origin_params(o)))
        if kind == "line":
            assert abs(math.remainder(pose[2] - P[2], 2 * math.pi)) < 1e-9
    assert _same_pose(pose, Q, xy=1e-6, yaw=1e-6)
    assert all(v["hold_s"] == 1.0 and v["seg_out_and_back"] is False for _, v, _ in legs)


def test_transit_skips_tiny_moves():
    assert transit_vals((0, 0, 0), (0.01, 0.0, math.radians(0.5)), **TRANSIT) == []
    k = [kind for kind, _, _ in transit_vals((0, 0, 0), (0.0, 0.0, 0.3), **TRANSIT)]
    assert k == ["rotate"]


def _plan(sentinels=("pp", "adpp"), home=True):
    anchors = load_anchors(os.path.join(CONFIG, "tune_anchors.yaml"))
    names = ["s1", "s2", "s3"]
    base = {p: presets.reference_values(CONFIG, p) for p in names}
    ends = {"s2": end_offset_of(preset_cfg("s2"), V_LIMIT, BUDGET, mpc_mod.K_GEOM)}
    return anchors, build_legs(names, CONDS, 2, list(sentinels), anchors, ends, base, TRANSIT, home=home)


def test_build_legs_chain_closes():
    """한 배치를 다리마다 기준 경로로 따라가면 다음 다리 출발점에 닿고 (zigzag 복귀 포함), 끝은 s1 출발점이다."""
    anchors, legs = _plan()
    assert [g["i"] for g in legs] == list(range(1, len(legs) + 1))
    cfgs = {p: preset_cfg(p) for p in ("s1", "s2", "s3")}
    pose = anchors["s1"]
    last = "s1"
    for g in legs:
        assert _same_pose(g["origin"], pose, xy=1e-6, yaw=1e-6), (g["i"], g["kind"], g["origin"], pose)
        last = g["preset"] or last
        pose = _end_pose(cfgs[last], g["vals"])
    assert _same_pose(pose, anchors["s1"], xy=1e-6, yaw=1e-6)


def test_build_legs_counts_and_values():
    _, legs = _plan()
    data = [g for g in legs if g["kind"] == "data"]
    assert len(data) == 24 and sum(g["ctrl"] == "mpc" for g in data) == 18
    for p in ("s1", "s2", "s3"):
        d = [g for g in data if g["preset"] == p]
        assert [g["data_i"] for g in d] == list(range(1, 9))
        assert sum(g["ctrl"] == "pp" for g in d) == 1 and sum(g["ctrl"] == "adpp" for g in d) == 1
        for c in CONDS:
            gs = [g for g in d if g["cond"] == c["name"]]
            assert len(gs) == 2 and [g["round"] for g in gs] == [1, 2]
            assert all(g["mpc"] == {"mu_hat": c["mu_hat"], "slip_fb_scale": c["slip_fb_scale"], "load_com_height": c["load_com_height"]} for g in gs)
    assert all(g["mpc"] is None for g in data if g["ctrl"] != "mpc")
    zz = [g for g in legs if g["preset"] == "s2"]
    assert [g["kind"] for g in zz] == ["data", "return"] * 8
    tr = [g for g in legs if g["kind"] == "transit"]
    assert [g["what"] for g in tr] == ["line", "rotate"] * 3
    assert all(g["mpc"] == {k: CONDS[0][k] for k in ("mu_hat", "slip_fb_scale", "load_com_height")} for g in tr)
    assert {g["vals"]["shape"] for g in data if g["preset"] == "s1"} == {"circles8"}
    _, legs2 = _plan(sentinels=(), home=False)
    assert sum(g["kind"] == "data" for g in legs2) == 18 and legs2[-1]["kind"] == "data"


def test_anchors_from_here_rigid():
    anchors = load_anchors(os.path.join(CONFIG, "tune_anchors.yaml"))
    pose = (0.5, -0.2, math.radians(-40.0))
    m = anchors_from_here(anchors, "s1", pose)
    assert _same_pose(m["s1"], pose, xy=1e-12, yaw=1e-12)
    for a, b in (("s1", "s2"), ("s2", "s3"), ("s1", "s3")):
        d0 = math.hypot(anchors[a][0] - anchors[b][0], anchors[a][1] - anchors[b][1])
        d1 = math.hypot(m[a][0] - m[b][0], m[a][1] - m[b][1])
        assert d1 == pytest.approx(d0, abs=1e-12)
        assert math.remainder((m[a][2] - m[b][2]) - (anchors[a][2] - anchors[b][2]), 2 * math.pi) == pytest.approx(0.0, abs=1e-12)


def test_order_one_each_chain_closes_with_odd_zigzag():
    """--order pp,adpp,mpc (2026-11-29 발표 영상): 경로마다 그 순서로 1 판씩. zigzag 는 홀수 판이라 B 쪽에서 끝나는데,
    다음 이동 다리가 그 자리에서 출발해야 한다 (예전 build_legs 는 A 로 보고 이동 다리를 만들었다 → 출발 거부 0.3 m 밖)."""
    anchors = load_anchors(os.path.join(CONFIG, "tune_anchors.yaml"))
    names = ["s1", "s2", "s3"]
    base = {p: presets.reference_values(CONFIG, p) for p in names}
    ends = {"s2": end_offset_of(preset_cfg("s2"), V_LIMIT, BUDGET, mpc_mod.K_GEOM)}
    legs = build_legs(names, CONDS[:1], 2, ["pp", "adpp"], anchors, ends, base, TRANSIT, order=["pp", "adpp", "mpc"])
    data = [g for g in legs if g["kind"] == "data"]
    assert [(g["preset"], g["ctrl"]) for g in data] == [(p, c) for p in names for c in ("pp", "adpp", "mpc")]
    assert [g["dir"] for g in data if g["preset"] == "s2"] == ["fwd", "rev", "fwd"]
    assert all(g["mpc"] is None for g in data if g["ctrl"] != "mpc") and all(g["mpc"] for g in data if g["ctrl"] == "mpc")
    cfgs = {p: preset_cfg(p) for p in names}
    pose, last = anchors["s1"], "s1"
    for g in legs:
        assert _same_pose(g["origin"], pose, xy=1e-6, yaw=1e-6), (g["i"], g["kind"], g["origin"], pose)
        last = g["preset"] or last
        pose = _end_pose(cfgs[last], g["vals"])
    assert _same_pose(pose, anchors["s1"], xy=1e-6, yaw=1e-6)
    # zigzag 를 마친 자리 (s3 로 가는 이동 다리 출발점) 는 A 가 아니다
    tr = [g for g in legs if g["kind"] == "transit"]
    assert math.hypot(tr[2]["origin"][0] - anchors["s2"][0], tr[2]["origin"][1] - anchors["s2"][1]) > 2.0
