"""발표 영상 오른쪽 화면용 데이터 뽑기 (2026-11-29). bag 하나 → cache/<bag 이름>.pkl

  source ~/capston/capston/install/setup.bash
  /usr/bin/python3 extract.py BAG

담는 것 (data 다리만 — seq kind 가 return (zigzag 180° 복귀) · transit (amrtune 경로 사이 이동) 인 다리는 뺀다)
  runs[i]  run · controller · shape · t_on · t_off · 보고서와 같은 위치 RMS (seq_s1.metrics)
           sl  : /tracked_pose → base_footprint (header stamp, x, y, ψ)   p_base = p − R(ψ)·r, r = IMU_OFF
           ref : 기준열 (/dra_mppi/reference_trajectory 앞 0.15 s, REF_SHIFT 적용 — seq_s1.read 와 같음)
           err : SLAM 표본 시각의 위치 오차 |p_ref − p_base|, 창(win = 기준 속력 > 0.05)
  map      /map_carto 첫 메시지 (Cartographer localization 이라 주행 중 바뀌지 않는다)
  session  bag 전체의 /tracked_pose → base_footprint (sync_session.py 가 카메라 영상 하나 전체와 맞출 때)
"""
import os
import pickle
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "torque_mpc_real", "2026-11-28_c_sfb_q4"))
sys.path.insert(0, "/home/smoc/capston/capston/src/amr_basic_stack/controller/mpc/tools")
import seq_s1 as S  # noqa: E402
from bag_runs import runs  # noqa: E402


def read_map(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    ty = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=["/map_carto"]))
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, get_message(ty["/map_carto"]))
        g = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        o = m.info.origin.position
        return dict(grid=g, res=m.info.resolution, ox=o.x, oy=o.y)   # origin 회전은 0 (Cartographer 2D)
    return None


def main(bag):
    bag = bag.rstrip("/")
    D = S.read(bag)
    SL = D["sl"]
    c, s = np.cos(SL[:, 3]), np.sin(SL[:, 3])
    base = np.c_[SL[:, 0], SL[:, 1] - (c * S.IMU_OFF[0] - s * S.IMU_OFF[1]), SL[:, 2] - (s * S.IMU_OFF[0] + c * S.IMU_OFF[1]), SL[:, 3]]
    out = []
    for r in runs(bag):
        sq = r.get("seq") or {}
        if not r["armed"] or sq.get("kind") not in (None, "data"):     # return (zigzag 180°) · transit (amrtune 경로 사이 이동) 은 뺀다
            continue
        t_on, t_off = r["armed"][0]
        if not np.isfinite(t_off):
            continue
        m = S.metrics(D, t_on, t_off)
        k = (base[:, 0] >= t_on - 3.0) & (base[:, 0] <= t_off + 3.0)
        out.append(dict(run=r["run"], controller=r["controller"], shape=(r.get("ref") or {}).get("shape"), dir=sq.get("dir"),
                        t_on=t_on, t_off=t_off, pos=m["pos"], sl=base[k],
                        ref=np.c_[m["_trR"], m["_R"][:, :2]],
                        err=np.c_[m["_ts"] + t_on, m["_epos"], m["_win"]]))
        print(f"run {r['run']:3d} {str(r['controller']):5s} {out[-1]['shape']:9s} armed {t_off - t_on:5.1f} s  위치 RMS {m['pos']:.2f} cm")
    os.makedirs(os.path.join(HERE, "cache"), exist_ok=True)
    dst = os.path.join(HERE, "cache", os.path.basename(bag) + ".pkl")
    pickle.dump(dict(bag=bag, runs=out, map=read_map(bag), session=base), open(dst, "wb"))
    print("→", dst)


if __name__ == "__main__":
    main(sys.argv[1])
