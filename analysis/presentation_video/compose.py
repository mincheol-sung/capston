"""발표 영상 합치기: 왼쪽 카메라 · 오른쪽 render.py 화면, 출발 시각으로 싱크 (2026-11-29).

  /usr/bin/python3 compose.py CAMERA.mp4 out/run<N>_right.json [--offset S] [--crop x,y,w,h] [--out out/run<N>.mp4]
  /usr/bin/python3 compose.py CAMERA.mp4 out/run<N>_right.json --session out/session_sync.json     영상 하나로 세션 전체를 찍었을 때 (회차를 잘라 붙임)

싱크
  오른쪽 출발 τ_R  = render.py 가 .json 에 적은 값 (무장 뒤 SLAM 속력이 처음 0.05 m/s 를 넘은 시각, 영상 s)
  offset (카메라 시각 = 오른쪽 시각 + offset) 을 두 단계로 구한다. --offset 로 직접 주면 둘 다 건너뛴다.
   ① 대략: crop 안 회색조 프레임 차분 평균 e(t) (가로 160 px). 앞 1.5 s 의 median · MAD 로 e > median + 8·MAD 가
      0.3 s 이어진 첫 시각 τ_C → offset₀ = τ_C − τ_R.  (임계값 정의가 양쪽이 달라 이것만으로는 수백 ms 틀린다 —
      가짜 카메라 시험에서 정답 +3.000 s 에 +3.248 s)
   ② 정밀: offset₀ ± 1.5 s 안에서 e(t) 와 bag SLAM 속력 v(t − offset) 의 정규화 cross-correlation 이 최대인 lag (1 ms 간격).
      회차 전체의 가감속 모양을 맞추므로 출발 한 점의 임계값에 기대지 않는다.
  확인 그림 out/run<N>_sync.png (두 곡선을 맞춘 결과 + 출발 전후 카메라 프레임)
  출력 프레임 k (오른쪽 시각 τ = k / fps) 에 카메라 시각 τ + offset 의 프레임을 붙인다.
  카메라 시각은 CAP_PROP_POS_MSEC (프레임 stamp) — 폰 영상이 가변 프레임레이트여도 프레임 번호로 세지 않는다.
화면
  카메라를 crop (기본: 가운데 정사각형) → 높이 H 로 맞춤, 오른쪽 W_R × H 를 옆에. 기본 1080 + 840 = 1920 × 1080.
"""
import argparse
import json
import os

import cv2
import numpy as np


def motion_curve(path, crop, width=160):
    c = cv2.VideoCapture(path)
    ts, e, prev = [], [], None
    while True:
        ok, f = c.read()
        if not ok:
            break
        t = c.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        x, y, w, h = crop
        g = cv2.cvtColor(f[y:y + h, x:x + w], cv2.COLOR_BGR2GRAY)
        g = cv2.resize(g, (width, int(width * h / w))).astype(np.float32)
        g = cv2.GaussianBlur(g, (5, 5), 0)
        if prev is not None and (not ts or t > ts[-1]):           # 끝에서 POS_MSEC 가 0 으로 돌아오는 표본은 버린다
            ts.append(t); e.append(float(np.mean(np.abs(g - prev))))
        prev = g
    return np.array(ts), np.array(e)


def detect_onset(ts, e, quiet=1.5, k=8.0, hold=0.3):
    base = e[ts <= ts[0] + quiet]
    med = np.median(base); mad = np.median(np.abs(base - med)) + 1e-6
    thr = med + k * mad
    above = e > thr
    for i in np.where(above)[0]:
        j = ts <= ts[i] + hold
        if above[i:np.searchsorted(ts, ts[i] + hold)].all() and ts[i] > ts[0] + quiet:
            return float(ts[i]), thr
    return None, thr


def refine_xcorr(ts, e, tau_v, v, off0, span=1.5, step=0.001):
    """e(t_cam) 와 v(t_cam − off) 의 정규화 상관이 최대인 off. 반환 (off, 상관 최대값)."""
    en = (e - e.mean()) / (e.std() + 1e-9)
    best = (off0, -2.0)
    for off in np.arange(off0 - span, off0 + span + step / 2, step):
        tv = ts - off
        m = (tv >= tau_v[0]) & (tv <= tau_v[-1])
        if m.sum() < 30:
            continue
        vi = np.interp(tv[m], tau_v, v)
        r = float(np.mean(((vi - vi.mean()) / (vi.std() + 1e-9)) * ((e[m] - e[m].mean()) / (e[m].std() + 1e-9))))
        if r > best[1]:
            best = (float(off), r)
    return best


def frame_at(path, t):
    c = cv2.VideoCapture(path); c.set(cv2.CAP_PROP_POS_MSEC, t * 1000.0); ok, f = c.read()
    return f if ok else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("camera"); ap.add_argument("right_json")
    ap.add_argument("--offset", type=float, default=None); ap.add_argument("--crop", default="")
    ap.add_argument("--session", default="", help="sync_session.py 의 out/session_sync.json — 영상 하나 전체를 찍었을 때 (offset = T0 + S, crop 도 거기서)")
    ap.add_argument("--height", type=int, default=1080); ap.add_argument("--out", default="")
    a = ap.parse_args()
    J = json.load(open(a.right_json))
    cap = cv2.VideoCapture(a.camera)
    cw, ch = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    crop = tuple(int(v) for v in a.crop.split(",")) if a.crop else ((cw - min(cw, ch)) // 2, (ch - min(cw, ch)) // 2, min(cw, ch), min(cw, ch))
    stem = os.path.splitext(J["mp4"])[0].replace("_right", "")
    if a.session:                                          # 카메라 시각 = bag 시각 + S  →  오른쪽 τ 의 카메라 시각 = T0 + τ + S
        SS = json.load(open(a.session))
        a.offset = J["T0"] + SS["S"]
        if not a.crop:
            crop = tuple(SS["crop"])
        print(f"세션 싱크: S {SS['S']:+.3f} s → 이 회차 offset {a.offset:.3f} s (카메라 {a.offset + J['onset']:.1f} s 에 출발)")

    if a.offset is None:
        ts, e = motion_curve(a.camera, crop)
        tc, thr = detect_onset(ts, e)
        if tc is None:
            raise SystemExit("카메라 출발을 못 찾음 — --offset 로 직접 주세요")
        off0 = tc - J["onset"]
        tau_v, v = np.array(J["speed_tau"]), np.array(J["speed"])
        off, r = refine_xcorr(ts, e, tau_v, v, off0)
        print(f"① 출발 검출: 카메라 {tc:.3f} s · 오른쪽 {J['onset']:.3f} s → offset₀ {off0:+.3f} s")
        print(f"② cross-correlation: offset {off:+.3f} s (상관 {r:.3f})")
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        from matplotlib import font_manager
        fp = [f for f in font_manager.findSystemFonts() if "NotoSansCJK" in f and "Regular" in f]
        if fp:
            font_manager.fontManager.addfont(fp[0]); plt.rcParams["font.family"] = font_manager.FontProperties(fname=fp[0]).get_name()
        fig = plt.figure(figsize=(14, 7))
        ax = fig.add_subplot(2, 1, 1)
        ax.plot(ts, (e - e.mean()) / e.std(), lw=0.8, label="카메라 프레임 차분 (정규화)")
        ax.plot(tau_v + off, (v - v.mean()) / v.std(), lw=0.8, label="bag SLAM 속력 (정규화, offset 적용)")
        ax.axvline(J["onset"] + off, color="k", lw=0.8); ax.legend(loc="upper right", fontsize=8)
        ax.set_xlabel("카메라 시각 [s]"); ax.set_title(f"offset {off:+.3f} s · 상관 {r:.3f}  (세로선 = bag 출발)", loc="left")
        x, y, w, h = crop
        for i, dt in enumerate((-0.5, 0.0, 0.5, 1.0)):
            f = frame_at(a.camera, J["onset"] + off + dt)
            if f is not None:
                b = fig.add_subplot(2, 4, 5 + i); b.imshow(cv2.cvtColor(f[y:y + h, x:x + w], cv2.COLOR_BGR2RGB)); b.set_axis_off()
                b.set_title(f"bag 출발 {dt:+.1f} s")
        fig.tight_layout(); fig.savefig(stem + "_sync.png", dpi=80); plt.close(fig)
    else:
        off = a.offset
    H = a.height; x, y, w, h = crop; WL = int(round(w * H / h))
    rv = cv2.VideoCapture(J["mp4"]); WR, HR = int(rv.get(3)), int(rv.get(4))
    WR = int(round(WR * H / HR))
    dst = a.out or stem + ".mp4"
    vw = cv2.VideoWriter(dst, cv2.VideoWriter_fourcc(*"avc1"), J["fps"], (WL + WR, H))
    cap = cv2.VideoCapture(a.camera)
    cur, cur_t = None, -1e9
    nxt_ok, nxt = cap.read(); nxt_t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
    k = 0
    while True:
        ok, R = rv.read()
        if not ok:
            break
        want = k / J["fps"] + off
        while nxt_ok and nxt_t <= want + 0.5 / J["fps"]:
            cur, cur_t = nxt, nxt_t
            nxt_ok, nxt = cap.read(); nxt_t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        L = np.zeros((H, WL, 3), np.uint8) if cur is None or want < 0 else cv2.resize(cur[y:y + h, x:x + w], (WL, H), interpolation=cv2.INTER_AREA)
        if R.shape[0] != H:
            R = cv2.resize(R, (WR, H), interpolation=cv2.INTER_AREA)
        vw.write(np.hstack([L, R]))
        k += 1
    vw.release()
    print(f"→ {dst}  {WL + WR}×{H}, {k} 프레임")


if __name__ == "__main__":
    main()
