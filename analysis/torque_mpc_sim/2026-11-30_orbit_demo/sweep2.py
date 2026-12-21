import numpy as np
from amr_mpc.core.orbit import Orbit
from amr_mpc.core import fig8_limits
c = fig8_limits.plant_constants("config"); VL = c["r"]*38.746
print("speed spin rot | T[s] 부하% ff비 | ω_max: 돌아섬 응시 자전 | 자전 평탄 dσ/ds·v")
for v in (0.5, 0.6, 0.7):
    for N in (1, 2, 3):
        ob = Orbit(speed=v, accel=0.4, spin_turns=N, rot_s=3.0)
        ts = np.linspace(0, ob.T_total, 12000); U = np.array([ob.at(t)[1] for t in ts])
        load = (np.abs(U[:,0])+np.abs(U[:,1])+c["k"]*np.abs(U[:,2])).max()
        w = lambda a,b: np.abs(U[(ts>=a)&(ts<b),2]).max()
        print(f"{v:.1f}  {N}  3.0 | {ob.T_total:4.1f} {load/VL*100:4.0f} {fig8_limits.ff_ratio(ob,c):.2f} | "
              f"{w(ob.t1,ob.t2):.2f}  {w(ob.t2,ob.t_spin):.2f}  {w(ob.t_spin,ob.t3):.2f} | {ob.c*v:.2f}")
ob = Orbit(speed=0.6, accel=0.4, spin_turns=2, rot_s=3.0)
for name,a,b in ob.phase_summary(): print(f"  {name:14s} {a:6.2f} → {b:6.2f} s ({b-a:.2f})")
