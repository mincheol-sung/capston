# 발표 영상 — 왼쪽 실제 주행 · 오른쪽 RViz 식 경로 (2026-11-29)

## 촬영 (영상 하나 · bag 하나로 9 회차)

```
amrall3 bag:=video_9runs                                         # 초록 배너 ("측위 맞추기 끝: 맞음") 확인
amrtune --cond 0.60:1.2:0 --order pp,adpp,mpc --dry --plot plan.png   # 계획 · 이동 직선 확인 (약 5.5 분)
amrtune --cond 0.60:1.2:0 --order pp,adpp,mpc                    # 카메라 녹화 먼저 켜고 실행
```

- 경로 s1 → s2 → s3, 경로마다 pp → adpp → mpc 1 판씩. 경로 사이는 `config/tune_anchors.yaml` 출발점끼리 직선 + 제자리 회전.
- zigzag 는 3 판 (fwd · rev · fwd) 이라 B 쪽에서 끝난다 → s3 로 가는 이동은 그 자리에서 출발 (`tune.py --order`, `test_tune_plan.py`).
- MPC 값 0.60:1.2:0 = 220501_tuned_mu060 과 같다 (μ̂ 0.60 · 배율 1.2, `pitwall_presets.yaml` s1~s3).

## 만들기

```
/usr/bin/python3 make_all.py CAMERA.mp4 BAG [--crop x,y,w,h] [--rot DEG] [--ghosts]   # → out/run<N>.mp4 · out/presentation.mp4
```
세션 싱크 확인: `out/session_sync.png` (두 곡선이 앞·뒤 회차 모두 겹치는지).
가짜 세션 시험 (220501 run 1~6, 119 s): 세션 S 오차 **+15 ms**. 회차 하나로 따로 맞추면 ±300 ms 흔들려서 쓰지 않는다.

## 낱개 스크립트

```
source ~/capston/capston/install/setup.bash
/usr/bin/python3 extract.py BAG                                    # → cache/<bag>.pkl, 회차 표 (run · 제어기 · 경로 · 위치 RMS)
/usr/bin/python3 render.py cache/<bag>.pkl RUN [--ghost RUN,RUN] [--rot DEG]   # → out/run<RUN>_right.mp4 + .json
/usr/bin/python3 compose.py CAMERA.mp4 out/run<RUN>_right.json [--crop x,y,w,h] [--offset S]   # → out/run<RUN>.mp4 + _sync.png
```

| 파일 | 하는 일 |
|---|---|
| `extract.py` | `/tracked_pose` → base_footprint (p − R(ψ)·r, r = IMU_OFF), 기준열, 위치 오차 (`seq_s1.metrics` 그대로 — 화면 RMS = 보고서 RMS), `/map_carto` |
| `render.py` | 오른쪽 화면 840 × 1080. 궤적은 표시용 cubic spline 보간 (10 Hz 표본이 각지지 않게, 오차 계산에는 안 씀) |
| `compose.py` | 왼쪽 카메라 crop (기본 가운데 정사각형) 1080 × 1080 + 오른쪽 → 1920 × 1080 H.264 |

## 싱크

offset = 카메라 시각 − 오른쪽 시각. ① 출발 임계값으로 대략, ② 카메라 프레임 차분 e(t) 와 bag SLAM 속력 v(t) 의
정규화 cross-correlation 최대 (±1.5 s, 1 ms 간격).

가짜 카메라 시험 (같은 회차를 `--pre 5 --bare` 로 렌더 + 잡음 σ 4 + 29.97 fps, 정답 +3.000 s):

| 방법 | offset | 오차 |
|---|---|---|
| ① 출발 임계값만 | +2.581 s | −419 ms (출발 직전 움찔한 것을 잡음) |
| ② cross-correlation (속력) | +2.936 s | **−64 ms** (2 프레임) |
| ② cross-correlation (몸체 쓸림 면적 모델) | +2.953 s | −47 ms — 거의 같아 속력 모델 유지 |

실제 카메라는 원근·그림자·사람 때문에 다를 수 있다 → `_sync.png` 로 두 곡선이 겹치는지 보고, 어긋나면 `--offset` 로 직접.
가짜 카메라 시험 때 기준점 마커·궤적을 같이 그리면 −198 ms 가 나왔다 (기준이 로봇보다 먼저 움직이므로) — 시험 영상은 `--bare` 로.
