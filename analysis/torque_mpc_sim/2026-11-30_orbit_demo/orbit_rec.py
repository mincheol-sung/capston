#!/usr/bin/python3
"""pf_rec 의 PfRec 에 참값 yaw·기준 포즈·기준 몸체 속도·바퀴 토크를 더 남긴다 (orbit 시연 검토용)."""
import argparse, importlib.util, json, math, signal, time
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from amr_interfaces.msg import WheelTorqueCommand
P = "/home/smoc/capston/capston/analysis/torque_mpc_sim/2026-11-23_path_follow/pf_rec.py"
spec = importlib.util.spec_from_file_location("pf_rec", P); pf = importlib.util.module_from_spec(spec); spec.loader.exec_module(pf)
sr = pf.sr

class OrbitRec(pf.PfRec):
    def __init__(self, end_after):
        super().__init__(end_after)
        self.full, self.tq = [], []
        self.create_subscription(Odometry, "/sim/ground_truth", self.on_full, 50)
        self.create_subscription(WheelTorqueCommand, "/wheel_torque_cmd", self.on_tq, 50)
    def on_full(self, m):
        if not self.armed or self.ref is None: return
        t = sr.cr.stamp_s(m.header); Xr, ur = self.ref.at(t); q = m.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); tw = m.twist.twist
        self.full.append([t, m.pose.pose.position.x, m.pose.pose.position.y, yaw, Xr[0], Xr[1], Xr[2], ur[0], ur[1], ur[2],
                          tw.linear.x, tw.linear.y, tw.angular.z])
    def on_tq(self, m):
        if self.armed: self.tq.append([sr.cr.stamp_s(m.header)] + [float(x) for x in m.torque])

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--label", default="run"); ap.add_argument("--timeout", type=float, default=150.0)
    ap.add_argument("--npz", default=""); a = ap.parse_args()
    rclpy.init(); node = OrbitRec(1.5); stop = {"f": False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(f=True)); t0 = time.monotonic()
    while rclpy.ok() and not stop["f"] and not node.finished() and time.monotonic() - t0 < a.timeout:
        rclpy.spin_once(node, timeout_sec=0.05)
    s = node.summary(a.label)
    lam = np.array(node.lam, float).reshape(-1, 4); lam = lam[np.all(np.isfinite(lam), axis=1)]
    if len(lam):
        mx = np.abs(lam).max(axis=1); s.update(slip_frac10=float(np.mean(mx > 0.1)), slip_frac25=float(np.mean(mx > 0.25)),
                                               slip_frac50=float(np.mean(mx > 0.5)), slip_max=float(mx.max()))
    if a.npz:
        np.savez(a.npz, full=np.array(node.full), tq=np.array(node.tq).reshape(-1, 5),
                 path=node.path_xy if node.path_xy is not None else np.zeros((0, 2)))
    s["timed_out"] = time.monotonic() - t0 >= a.timeout
    print(json.dumps(s, ensure_ascii=False), flush=True)

if __name__ == "__main__":
    main()
