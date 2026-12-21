"""amrtune 지표 — analysis/torque_mpc_real/2026-11-28_c_sfb_q4/seq_s1.py 의 read() · metrics() 를 그대로 옮긴 것 (2026-11-28 밤).
같은 정의라야 11-28 PP·ADPP 기준 판과 견줄 수 있다 — 고치지 말 것 (고치면 tune_report 기준 판도 다시 뽑아야 한다).
  위치 = 기준 − SLAM 로봇 중심 (/tracked_pose 는 IMU 점 → IMU_OFF 만큼 옮김), 창 = 무장 · 기준 속력 > 0.05 m/s.
  큰 슬립 % (m50) = /slip_logger/slip λ̃ (10 Hz LPF) 네 바퀴 중 최대 |λ̃| > 0.5 인 시간 % (창 = 무장 · 추정 속력 > 0.05).
  중간 슬립 % (m25) = 같은 λ̃ 에서 > 0.25 (tuned_three/tuned3.py 와 같다, metrics_full 이 더한다).
  slip velocity (sv) = r (ω − ω_nom) 네 바퀴 중 최대의 RMS [cm/s] — 정식 용어 아님 (메카넘 바퀴 공간 판, 이 프로젝트 지표).
  헤딩 = 기준 yaw − SLAM yaw RMS [°]. 떨림 = /wheel_torque_cmd 한 틱 차분 RMS [mN·m]. 모터 온도 = /wheel_states 네 바퀴 평균 (무장 구간 중앙값)."""
import json
import math
import warnings

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.signal import butter, filtfilt

warnings.filterwarnings("ignore")
WANT = ["/dra_mppi/reference_trajectory", "/state_estimator/odom", "/mpc/armed", "/slip_logger/slip", "/tracked_pose", "/wheel_states",
        "/wheel_torque_cmd", "/seq/status", "/fault_monitor/fault"]
REF_SHIFT = +0.05
R_W = 0.04
IMU_OFF = (0.1093, 0.017)
WH = ["FL", "FR", "RL", "RR"]


def stamp(h):
    return h.stamp.sec + 1e-9 * h.stamp.nanosec


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def rms(a):
    a = np.asarray(a)
    return float(np.sqrt(np.mean(np.square(a)))) if a.size else np.nan


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read(path):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    have = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in WANT if t in have]))
    ty = {n: get_message(have[n]) for n in WANT if n in have}
    ref, od, arm, slip, sl, ws, mot, seq, flt = {}, [], [], [], [], [], [], [], []
    while r.has_next():
        n, data, ns = r.read_next()
        m = deserialize_message(data, ty[n]); tb = ns * 1e-9
        if n == "/dra_mppi/reference_trajectory":
            t0 = stamp(m.header)
            for j, p in enumerate(m.references):
                if j * m.dt > 0.15:
                    break
                ref[round((t0 + j * m.dt + REF_SHIFT) * 1000)] = (p.x, p.y, p.yaw, p.vx, p.vy, p.yaw_rate)
        elif n == "/state_estimator/odom":
            p, tw = m.pose.pose.position, m.twist.twist
            od.append([stamp(m.header), p.x, p.y, yaw_of(m.pose.pose.orientation), tw.linear.x, tw.linear.y, tw.angular.z])
        elif n == "/mpc/armed":
            arm.append([tb, float(m.data)])
        elif n == "/slip_logger/slip":
            slip.append(list(m.data[:9]))
        elif n == "/tracked_pose":
            sl.append([stamp(m.header), m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation)])
        elif n == "/wheel_states":
            ws.append([stamp(m.header), *m.velocity, *m.temperature])
        elif n == "/wheel_torque_cmd":
            if len(m.torque) == 4:
                mot.append([tb, *m.torque])
        elif n == "/seq/status":
            seq.append((tb, json.loads(m.data)))
        else:
            flt.append((tb, m.data))
    kt = np.array(sorted(ref))
    return dict(tr=kt / 1000.0, R=np.array([ref[k] for k in kt]), od=np.array(od), arm=np.array(arm), slip=np.array(slip), sl=np.array(sl),
                ws=np.array(ws), mot=np.array(mot), seq=seq, flt=flt)



def metrics(D, t_on, t_off):
    tr_all, R_all = D["tr"], D["R"]
    k = (tr_all >= t_on - 0.5) & (tr_all <= t_off + 0.5); tr, R = tr_all[k], R_all[k]
    th_ref = np.unwrap(R[:, 2])
    # SLAM 로봇 중심
    SL = D["sl"]; c, s = np.cos(SL[:, 3]), np.sin(SL[:, 3])
    sx = SL[:, 1] - (c * IMU_OFF[0] - s * IMU_OFF[1]); sy = SL[:, 2] - (s * IMU_OFF[0] + c * IMU_OFF[1])
    ks = (SL[:, 0] >= max(tr[0], t_on)) & (SL[:, 0] <= min(tr[-1], t_off))
    ts = SL[ks, 0]; sx, sy, syaw = sx[ks], sy[ks], SL[ks, 3]
    xr, yr, ub, vb, wr = (np.interp(ts, tr, R[:, i]) for i in (0, 1, 3, 4, 5))
    thr = np.interp(ts, tr, th_ref)
    vxr = np.cos(thr) * ub - np.sin(thr) * vb; vyr = np.sin(thr) * ub + np.cos(thr) * vb        # 기준 vx·vy 는 몸체 좌표
    vref = np.hypot(vxr, vyr); win = vref > 0.05
    ex, ey = xr - sx, yr - sy; epos = np.hypot(ex, ey)
    tx, ty = vxr / np.maximum(vref, 1e-6), vyr / np.maximum(vref, 1e-6)
    along = ex * tx + ey * ty; cross = -(ex * -ty + ey * tx); inside = cross * np.sign(wr)
    head = wrap(thr - syaw)
    wsg = np.sign(R[:, 5]); flip = tr[1:][(wsg[1:] * wsg[:-1] < 0)]
    near_x = np.zeros_like(ts, bool)
    for f in flip:
        near_x |= np.abs(ts - f) < 0.3
    start_err = float(np.hypot(R[np.searchsorted(tr, t_on), 0] - np.interp(t_on, SL[:, 0], SL[:, 1] - (np.cos(SL[:, 3]) * IMU_OFF[0] - np.sin(SL[:, 3]) * IMU_OFF[1])),
                               R[np.searchsorted(tr, t_on), 1] - np.interp(t_on, SL[:, 0], SL[:, 2] - (np.sin(SL[:, 3]) * IMU_OFF[0] + np.cos(SL[:, 3]) * IMU_OFF[1]))))
    # 추정기 속력
    od = D["od"]; ko = (od[:, 0] >= t_on) & (od[:, 0] <= t_off)
    vest = np.hypot(od[ko, 4], od[ko, 5]); vref_o = np.interp(od[ko, 0], ts, vref)
    vtop = vest[vref_o > 0.9 * vref.max()]
    # 슬립 λ
    S = D["slip"]; tsl = S[:, 0]; L = np.where(np.isfinite(S[:, 1:5]), S[:, 1:5], 0.0)
    Lf = filtfilt(*butter(1, 10.0 / (0.5 / np.median(np.diff(tsl)))), L, axis=0)
    sp = np.hypot(np.interp(tsl, od[:, 0], od[:, 4]), np.interp(tsl, od[:, 0], od[:, 5]))
    wl = (tsl >= t_on) & (tsl <= t_off) & (sp > 0.05)
    A4 = np.abs(Lf[wl]); imax = A4.argmax(1); big = A4.max(1) > 0.5
    sgn = np.sign(Lf[wl][np.arange(len(imax)), imax])
    nx_l = np.zeros(wl.sum(), bool)
    for f in flip:
        nx_l |= np.abs(tsl[wl] - f) < 0.3
    # 미끄럼 속도 (circ_slipvel.py)
    W = D["ws"]; wkey = {round(t * 1e6): i for i, t in enumerate(W[:, 0])}
    idx = np.array([wkey.get(round(t * 1e6), -1) for t in tsl])
    ok = (idx >= 0) & np.isfinite(S[:, 5:9]).all(1)
    tv = tsl[ok]; ev = R_W * (W[idx[ok], 1:5] - S[ok, 5:9]); sg = np.sign(S[ok, 5:9])
    ev = filtfilt(*butter(1, 10.0 / (0.5 / np.median(np.diff(tv)))), ev, axis=0)
    wv = (tv >= t_on) & (tv <= t_off) & (np.interp(tv, ts, vref) > 0.05)
    a = np.abs(ev[wv]); iv = a.argmax(1); mx = a.max(1)
    spin_v = (ev[wv] * sg[wv])[np.arange(len(iv)), iv] > 0
    # 온도·명령
    kw = (W[:, 0] >= t_on) & (W[:, 0] <= t_off)
    temp = float(np.median(W[kw, 5:9].mean(1))); temp_max = float(np.median(W[kw, 5:9].max(1)))
    M = D["mot"]; km = (M[:, 0] >= t_on) & (M[:, 0] <= t_off)
    lap = (ts >= ts[win][0]) & win
    return dict(t_on=t_on, armed=t_off - t_on, start=100 * start_err,
                pos=100 * rms(epos[win]), pos_max=100 * float(epos[win].max()), along=100 * float(np.mean(along[win])), along_r=100 * rms(along[win]),
                cross_r=100 * rms(cross[win]), inside=100 * float(np.mean(inside[win])), head=float(np.degrees(rms(head[win]))),
                head_max=float(np.degrees(np.abs(head[win]).max())),
                pos_x=100 * rms(epos[win & near_x]), pos_nx=100 * rms(epos[win & ~near_x]),
                pos_late=100 * rms(epos[win & (ts > ts[win][0] + 1.0)]),
                vtop=float(np.mean(vtop)) if vtop.size else np.nan, vref_max=float(vref.max()),
                m50=100 * float(big.mean()), spin=100 * float(np.mean(sgn[big] > 0)) if big.any() else np.nan,
                big_x=100 * float(np.mean(nx_l[big])) if big.any() else np.nan, x_share=100 * float(nx_l.mean()),
                lrms=np.sqrt(np.mean(Lf[wl] ** 2, 0)), p50=100 * (A4 > 0.5).mean(0),
                sv=100 * float(np.sqrt(np.mean(mx ** 2))), sv20=100 * float((mx > 0.20).mean()), sv_spin=100 * float(spin_v[mx > 0.10].mean()) if (mx > 0.10).any() else np.nan,
                sv_w=100 * np.sqrt(np.mean(ev[wv] ** 2, 0)),
                temp=temp, temp_max=temp_max, tau_max=float(np.abs(M[km, 1:5]).max()), dtick=1e3 * rms(np.diff(M[km, 1:5], axis=0)),
                _ts=ts - t_on, _win=win, _sx=sx, _sy=sy, _epos=epos, _along=along, _inside=inside, _R=R, _trR=tr, _vref=vref,
                _flip=flip - t_on, _tl=tsl[wl] - t_on, _Lf=Lf[wl], _tv=tv[wv] - t_on, _ev=ev[wv], _to=od[ko, 0] - t_on, _vest=vest)



def metrics_full(D, t_on, t_off):
    """metrics() + 중간 슬립 m25 (tuned3.py 와 같다). '_' 로 시작하는 배열은 뺀 dict."""
    m = metrics(D, t_on, t_off)
    Lf = m["_Lf"]
    out = {k: (float(v) if np.ndim(v) == 0 else [float(x) for x in v]) for k, v in m.items() if not k.startswith("_")}
    out["m25"] = 100 * float(np.mean(np.abs(Lf).max(1) > 0.25)) if len(Lf) else float("nan")
    return out


def contour_metrics(D, t_on, t_off, win_s=1.0, dt_ref=0.005):
    """경로 법선 방향 오차 (2026-11-29 사용자 결정 "접선 방향 오차는 배제하고, 횡방향 (normal) 오차만 오차라고").
    = MPCC 의 contouring error (Lam·Manzie·Good 2010): 로봇 중심 (SLAM, IMU_OFF 옮김) 을 기준 경로 선분열에 직교 사영한 수직 거리.
      접선 몫 (lag error, 사영점과 같은 시각 기준점 사이 경로 길이) 은 오차에서 빼고 참고로만.
    사영은 같은 시각 기준점 앞뒤 ± win_s 초 경로 안에서만 찾는다 (8 자 교차점에서 다른 원으로 건너뛰지 않게). 기준은 dt_ref 로 선형 보간.
    창은 metrics() 와 같다 (무장 · 기준 속력 > 0.05 m/s).
    돌려주는 값: cn_rms · cn_max [cm] (|법선 오차|), cn_in [cm] (부호 평균, + = 곡률 중심 쪽), hp_rms · hp_max [°] (사영점 경로 헤딩 − SLAM 헤딩),
      lag_p · lag_p_rms [cm] (+ = 기준보다 뒤), _ts · _cn [m] · _foot (사영점 x, y) · _p (로봇 x, y) 배열."""
    tr_all, R_all = D["tr"], D["R"]
    k = (tr_all >= t_on - 0.5 - win_s) & (tr_all <= t_off + 0.5 + win_s); tr, R = tr_all[k], R_all[k]
    th_ref = np.unwrap(R[:, 2])
    SL = D["sl"]; c, s = np.cos(SL[:, 3]), np.sin(SL[:, 3])
    sx = SL[:, 1] - (c * IMU_OFF[0] - s * IMU_OFF[1]); sy = SL[:, 2] - (s * IMU_OFF[0] + c * IMU_OFF[1])
    ks = (SL[:, 0] >= max(tr[0], t_on)) & (SL[:, 0] <= min(tr[-1], t_off))
    ts = SL[ks, 0]; sx, sy, syaw = sx[ks], sy[ks], SL[ks, 3]
    # 창 (metrics 와 같은 정의)
    ub, vb = np.interp(ts, tr, R[:, 3]), np.interp(ts, tr, R[:, 4])
    win = np.hypot(ub, vb) > 0.05
    # 기준 촘촘히
    tg = np.arange(tr[0], tr[-1], dt_ref)
    gx, gy, gth, gw = np.interp(tg, tr, R[:, 0]), np.interp(tg, tr, R[:, 1]), np.interp(tg, tr, th_ref), np.interp(tg, tr, R[:, 5])
    seg = np.column_stack([np.diff(gx), np.diff(gy)]); L2 = np.maximum((seg ** 2).sum(1), 1e-12)
    sarc = np.concatenate([[0.0], np.cumsum(np.sqrt((seg ** 2).sum(1)))])
    cn, hp, lag, fx, fy = (np.full(len(ts), np.nan) for _ in range(5))
    for i in np.flatnonzero(win):
        j0, j1 = np.searchsorted(tg, ts[i] - win_s), min(np.searchsorted(tg, ts[i] + win_s), len(tg) - 1)
        if j1 - j0 < 2:
            continue
        ax_, ay_ = gx[j0:j1], gy[j0:j1]; dx_, dy_ = seg[j0:j1, 0], seg[j0:j1, 1]
        u = np.clip(((sx[i] - ax_) * dx_ + (sy[i] - ay_) * dy_) / L2[j0:j1], 0.0, 1.0)
        px, py = ax_ + u * dx_, ay_ + u * dy_
        d2 = (sx[i] - px) ** 2 + (sy[i] - py) ** 2
        q = int(np.argmin(d2)); jq = j0 + q
        tx_, ty_ = dx_[q], dy_[q]; nrm = math.hypot(tx_, ty_) or 1.0
        left = (tx_ * (sy[i] - py[q]) - ty_ * (sx[i] - px[q])) / nrm               # + = 경로 진행 방향 왼쪽
        cn[i] = left * (np.sign(gw[jq]) if gw[jq] != 0 else 1.0)                  # + = 곡률 중심 쪽 (왼쪽으로 돌 때 왼쪽)
        th_f = gth[jq] + u[q] * (gth[min(jq + 1, len(gth) - 1)] - gth[jq])
        hp[i] = (th_f - syaw[i] + np.pi) % (2 * np.pi) - np.pi
        s_f = sarc[jq] + u[q] * (sarc[min(jq + 1, len(sarc) - 1)] - sarc[jq])
        s_now = np.interp(ts[i], tg, sarc)
        lag[i] = s_now - s_f
        fx[i], fy[i] = px[q], py[q]
    ok = np.isfinite(cn)
    a = np.abs(cn[ok])
    return dict(cn_rms=100 * rms(cn[ok]), cn_max=100 * float(a.max()) if a.size else np.nan, cn_in=100 * float(np.mean(cn[ok])),
                hp_rms=float(np.degrees(rms(hp[ok]))), hp_max=float(np.degrees(np.abs(hp[ok]).max())) if ok.any() else np.nan,
                lag_p=100 * float(np.mean(lag[ok])), lag_p_rms=100 * rms(lag[ok]),
                _ts=ts[ok] - t_on, _cn=cn[ok], _foot=np.column_stack([fx[ok], fy[ok]]), _p=np.column_stack([sx[ok], sy[ok]]))
