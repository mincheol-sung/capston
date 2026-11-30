# pytest -q controller/mpc/test/test_orbit.py   (ROS 불필요) — 2026-11-30 발표 시연 shape:=orbit (core/orbit.py)
import math

import numpy as np
import pytest

from amr_mpc.core.orbit import Orbit
from amr_mpc.core.square import wrap
from amr_mpc.core import ref_config
from test_ref_config import base_cfg, V, B, K


def _body_fd(ob, t, o, h=1e-5):
    X1, u = ob.at(t, o)
    X2, _ = ob.at(t + h, o)
    Xm, _ = ob.at(t - h, o)
    d = (X2 - Xm) / (2 * h)
    d[2] = wrap(X2[2] - Xm[2]) / (2 * h)
    c, s = math.cos(X1[2]), math.sin(X1[2])
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]]), u


def test_velocity_matches_finite_difference_and_ends_at_center():
    ob, o = Orbit(), (0.3, -0.2, 0.7)
    err = max(np.abs(np.subtract(*_body_fd(ob, t, o))).max() for t in np.linspace(0.01, ob.T_total - 0.01, 4000))
    assert err < 1e-6
    Xe, ue = ob.at(ob.T_total + 1.0, o)
    assert math.hypot(Xe[0] - o[0], Xe[1] - o[1]) < 1e-9 and np.abs(ue).max() == 0.0
    assert math.isclose(wrap(Xe[2] - o[2]), -0.5 * math.pi, abs_tol=1e-9)   # 옆걸음 자세 (몸체 −y 가 진행 방향)


def test_phases_are_what_the_scenario_says():
    ob = Orbit()
    mid = lambda a, b: 0.5 * (a + b)
    # ① 직진: 몸체 +x 만
    u = ob.at(mid(0.0, ob.t1))[1]
    assert u[0] > 0.0 and abs(u[1]) < 1e-12 and u[2] == 0.0
    # ③ 1 바퀴째: 늘 중심을 본다 → 몸체 vx 0, 헤딩 = 중심 방향
    for t in np.linspace(ob.t2 + 0.1, ob.t_spin - 0.1, 50):
        X, u = ob.at(t)
        to_c = math.atan2(-X[1], -X[0])
        assert abs(wrap(X[2] - to_c)) < 1e-9 and abs(u[0]) < 1e-9
        assert math.isclose(math.hypot(X[0], X[1]), ob.r, rel_tol=1e-9)
    # ③ 2 바퀴째: 자전 σ_tot = 2π·N + π/2 를 더 돈다
    assert math.isclose(ob._sigma(2 * ob.lap)[0], 2 * math.pi * 2 + 0.5 * math.pi)
    # ④ 옆걸음: 몸체 −y 만, 헤딩 고정
    u = ob.at(mid(ob.t4, ob.T_path))[1]
    assert abs(u[0]) < 1e-12 and u[1] < 0.0 and u[2] == 0.0


def test_ref_config_builds_orbit_within_budget_and_rejects_too_fast():
    path, run, _ = ref_config.build(base_cfg(shape="orbit", origin_mode="robot", speed=0.5, accel=0.4, orbit_spin_turns=2.0), V, B, K)
    assert isinstance(path, Orbit) and run < 0.7 * V
    with pytest.raises(ValueError, match="orbit 기준 부하"):
        ref_config.build(base_cfg(shape="orbit", speed=1.0, accel=0.4, orbit_spin_turns=4.0), V, B, K)
    with pytest.raises(ValueError, match="orbit_spin_turns"):
        ref_config.build(base_cfg(shape="orbit", orbit_spin_turns=-1.0), V, B, K)
