"""포스터 IV 장 (세 시나리오 × 세 제어기) 데이터 뽑기 → poster_runs.pkl (2026-11-30).
시나리오 (포스터 순서 ↔ pit 프리셋):
  Scenario 1 = 지그재그 (s2: 직선 5 개 × 2 m · 30° · square · 꼭짓점 통과 0.3 m/s · accel 1.15)   ← bags/2026-11-28/220501_tuned_mu060
  Scenario 2 = 꺾은선   (s3: R1,L1,L2,R1,R1,R2 · 최고 1.5 m/s · accel 1.5 · 꼭짓점 통과)          ← bags/2026-11-28/220501_tuned_mu060
  Scenario 3 = 원 8 자  (s1: width 3.5 (원 지름 1.75 m) · 1.0 m/s · accel 1.5 · 교차 완화 0.6)     ← bags/2026-11-29/005911_c8vsweep
MPC 는 세 bag 모두 W [80 80 10 2 2 1] · μ̂ 0.60 · 슬립 되먹임 lqr 배율 1.2 · 하중 이동 h 0. 제어기마다 6 판, 회차 안에서 MPC → PP → ADPP 번갈아.
지표 정의는 tools/tune_metrics.py 그대로 (c8_eval.py 와 같음):
  위치 RMS = 경로 법선 방향 오차 (contouring error, Lam·Manzie·Good 2010) — SLAM 로봇 중심을 기준 경로에 직교 사영한 거리. 창 = 무장 · 기준 속력 > 0.05 m/s
  헤딩 RMS = 사영점의 경로 방향 − SLAM 헤딩
  슬립률 λ = /slip_logger/slip (10 Hz 1차 Butterworth filtfilt), 창 = 무장 · 추정 속력 > 0.05 m/s
  큰 슬립 % = 네 바퀴 중 최대 |λ| > 0.5 인 시간 %, 중간 슬립 % = > 0.25 (프로젝트 지표, 11-23 회의). 바퀴별로도 같은 식.
source install/setup.bash 뒤  nice -n 19 /usr/bin/python3 poster_data.py"""
import os
import pickle
import sys

import numpy as np

sys.path.insert(0, "/home/smoc/capston/capston/src/amr_basic_stack/controller/mpc/tools")
import tune_metrics as TM  # noqa: E402
from bag_runs import runs  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
B = "/home/smoc/capston/capston/bags"
SCEN = [("S1", "zigzag", f"{B}/2026-11-28/220501_tuned_mu060"),
        ("S2", "polyline", f"{B}/2026-11-28/220501_tuned_mu060"),
        ("S3", "circles8", f"{B}/2026-11-29/005911_c8vsweep")]
out, cache = [], {}
for sid, shape, bag in SCEN:
    if bag not in cache:
        print("읽는 중", bag, flush=True)
        cache[bag] = (runs(bag), TM.read(bag))
    RS, D = cache[bag]
    for r in RS:
        cfg = (r.get("ref") or {}).get("cfg") or {}
        if cfg.get("shape") != shape or not r["armed"]:
            continue
        (t0, t1), = r["armed"][:1]
        m = TM.metrics(D, t0, t1); full = TM.metrics_full(D, t0, t1); c = TM.contour_metrics(D, t0, t1)
        Lf = np.abs(m["_Lf"])
        mpc = r.get("mpc") or {}
        out.append(dict(sid=sid, shape=shape, bag=os.path.basename(bag), run=r["run"], ctrl=(r["controller"] or "?").lower(), t_on=t0,
                        cfg={k: cfg.get(k) for k in ("shape", "width", "speed", "accel", "square_v_max", "square_corner_mode", "zigzag_n", "zigzag_length",
                                                    "zigzag_angle_deg", "zigzag_corner", "zigzag_corner_speed", "crossing_blend_m", "laps")},
                        mpc={k: mpc.get(k) for k in ("W", "mu_hat", "slip_fb_enable", "slip_fb_scale", "load_com_height")} if r["controller"] == "mpc" else None,
                        temp=full["temp"], pos=c["cn_rms"], pos_max=c["cn_max"], head=c["hp_rms"], m50=full["m50"], m25=full["m25"], sv=full["sv"],
                        pos_same_time=full["pos"], head_same_time=full["head"],
                        p50=100 * (Lf > 0.5).mean(0), p25=100 * (Lf > 0.25).mean(0),
                        tl=m["_tl"], Lf=m["_Lf"], path=c["_p"], foot=c["_foot"], ts=c["_ts"]))
        x = out[-1]
        print(f"{sid} {shape:8s} 판 {x['run']:2d} {x['ctrl']:4s} · 위치 {x['pos']:.2f} cm · 헤딩 {x['head']:.2f}° · 큰 {x['m50']:.1f} · 중간 {x['m25']:.1f} % · {x['temp']:.1f} °C", flush=True)
pickle.dump(out, open(os.path.join(HERE, "poster_runs.pkl"), "wb"))
print("저장:", os.path.join(HERE, "poster_runs.pkl"), len(out), "판")
