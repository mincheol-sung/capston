"""카메라 영상 하나 (세션 전체를 끊지 않고 찍은 것) 와 bag 하나의 시계 차이 S 를 구한다 (2026-11-29).

  /usr/bin/python3 sync_session.py CAMERA.mp4 cache/<bag>.pkl [--crop x,y,w,h]   → out/session_sync.json · out/session_sync.png

  카메라 시각 = bag header 시각 + S   (세션 전체에서 상수 — 카메라 하나 · bag 하나)
  e(t)  카메라 crop 안 프레임 차분 (compose.motion_curve 와 같다)
  v(t)  bag 전체 /tracked_pose → base_footprint 속력 (cubic spline, 표시용 보간과 같은 식)
  ① 대략: 두 곡선을 10 Hz 로 다시 표본화해 정규화 cross-correlation 을 lag 전 범위에서 (FFT). 카메라를 bag 보다 먼저/늦게
     켰는지 몰라도 된다.
  ② 정밀: ① ± 0.5 s 에서 1 ms 간격 (compose.refine_xcorr).
  카메라 시계 drift: 폰 수정 발진기 ~수십 ppm → 10 분에 수십 ms 이하. 확인 그림에서 앞·뒤 회차 둘 다 겹치는지 본다.
  가짜 세션 시험 (220501 run 1~6, 119 s, 정답 S 앎): ① −7 ms · ② +15 ms.
  아래 "회차만으로 S" 는 참고용 — 한 회차 창은 짧아 상관 0.57~0.69, 옆 봉우리에 걸려 ±300 ms 흔들렸다. 회차별로 따로 맞추지 말 것.
"""
import argparse
import json
import os
import pickle

import cv2
import numpy as np

import compose as C
import render as Rn

HERE = os.path.dirname(os.path.abspath(__file__))


def norm(x):
    return (x - x.mean()) / (x.std() + 1e-9)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("camera"); ap.add_argument("cache"); ap.add_argument("--crop", default="")
    a = ap.parse_args()
    D = pickle.load(open(a.cache, "rb"))
    cap = cv2.VideoCapture(a.camera)
    cw, ch = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    crop = tuple(int(v) for v in a.crop.split(",")) if a.crop else (0, 0, cw, ch)
    ts, e = C.motion_curve(a.camera, crop)
    sl = D["session"]
    tb = np.arange(sl[0, 0], sl[-1, 0], 0.01)
    x, y, _ = Rn.interp_pose(sl, tb)
    v = np.hypot(np.gradient(x, tb), np.gradient(y, tb))
    # ① FFT cross-correlation (10 Hz)
    dt = 0.1
    gc = np.arange(ts[0], ts[-1], dt); ec = norm(np.interp(gc, ts, e))
    gb = np.arange(tb[0], tb[-1], dt); vb = norm(np.interp(gb, tb, v))
    n = 1 << int(np.ceil(np.log2(len(ec) + len(vb))))
    xc = np.fft.irfft(np.fft.rfft(ec, n) * np.conj(np.fft.rfft(vb, n)), n)
    xc = np.r_[xc[-(len(vb) - 1):], xc[:len(ec)]]                 # lag j: ec[i + j] ↔ vb[i],  j = −(len vb − 1) … len ec − 1
    lags = np.arange(-(len(vb) - 1), len(ec))
    ov = np.minimum(len(ec), lags + len(vb)) - np.maximum(0, lags)  # 겹치는 표본 수 — 짧게 겹친 끝 lag 가 이기지 않게
    score = np.where(ov > 0.5 * min(len(ec), len(vb)), xc / np.maximum(ov, 1), -np.inf)
    j = int(np.argmax(score))
    S0 = gc[0] + lags[j] * dt - gb[0]
    # ② 1 ms
    S, r = C.refine_xcorr(ts, e, tb, v, S0, span=0.5)
    print(f"① FFT: S₀ = {S0:+.3f} s (상관 {score[j]:.3f}) · ② 정밀: S = {S:+.3f} s (상관 {r:.3f})  — 카메라 시각 = bag 시각 + S")
    # 회차별 확인: 앞 · 가운데 · 끝 회차에서 각자 따로 맞춘 값과 S 의 차 (drift 확인)
    per = []
    for R in D["runs"]:
        k = (ts >= R["t_on"] - 2 + S) & (ts <= R["t_off"] + 2 + S)
        if k.sum() > 60:
            s_k, r_k = C.refine_xcorr(ts[k], e[k], tb, v, S, span=0.3)
            per.append((R["run"], R["controller"], R["shape"], s_k, r_k))
            print(f"  run {R['run']:3d} {R['controller']:5s} {R['shape']:9s}  회차만으로 S {s_k:+.3f} (차 {1000 * (s_k - S):+4.0f} ms, 상관 {r_k:.2f})")
    os.makedirs(os.path.join(HERE, "out"), exist_ok=True)
    json.dump(dict(camera=a.camera, cache=a.cache, crop=list(crop), S=S, corr=r, per_run=per), open(os.path.join(HERE, "out", "session_sync.json"), "w"), indent=1)
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    from matplotlib import font_manager
    fp = [f for f in font_manager.findSystemFonts() if "NotoSansCJK" in f and "Regular" in f]
    if fp:
        font_manager.fontManager.addfont(fp[0]); plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp[0]).get_name()
    fig, ax = plt.subplots(2, 1, figsize=(16, 7))
    ax[0].plot(ts, norm(e), lw=0.5, label="카메라 프레임 차분"); ax[0].plot(tb + S, norm(v), lw=0.6, label="bag SLAM 속력 (+S)")
    for R in D["runs"]:
        ax[0].axvspan(R["t_on"] + S, R["t_off"] + S, color="0.85", zorder=0)
    ax[0].legend(loc="upper right"); ax[0].set_title(f"세션 전체 — S = {S:+.3f} s · 상관 {r:.3f} (회색 = data 회차)", loc="left")
    if per:
        ax[1].plot([p[0] for p in per], [1000 * (p[3] - S) for p in per], "o-"); ax[1].axhline(0, color="k", lw=0.5)
        ax[1].set_xlabel("run"); ax[1].set_ylabel("회차만으로 맞춘 S − 세션 S [ms]")
    fig.tight_layout(); fig.savefig(os.path.join(HERE, "out", "session_sync.png"), dpi=80)
    print("→ out/session_sync.json · out/session_sync.png")


if __name__ == "__main__":
    main()
