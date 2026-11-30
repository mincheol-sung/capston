"""영상 하나 + bag 하나 → 회차별 클립 9 개 + 이어 붙인 발표 영상 1 개 (2026-11-29).

  source ~/capston/capston/install/setup.bash
  /usr/bin/python3 make_all.py CAMERA.mp4 BAG [--crop x,y,w,h] [--rot DEG] [--ghosts]

  1. extract.py BAG                     data 다리만 (transit · return 은 뺀다)
  2. sync_session.py CAMERA cache       세션 시계 차이 S (out/session_sync.png 로 확인)
  3. render.py cache RUN                회차마다 오른쪽 화면. --ghosts 면 같은 경로의 다른 제어기 회차를 얇게 함께
  4. compose.py CAMERA right --session  회차마다 왼쪽 카메라를 잘라 붙임 → out/run<N>.mp4
  5. ffmpeg concat                      run 순서 (= 찍은 순서 pp → adpp → mpc × s1 · s2 · s3) → out/presentation.mp4
"""
import argparse
import os
import pickle
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PY = "/usr/bin/python3"


def sh(*cmd):
    print("$", " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True, cwd=HERE)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("camera"); ap.add_argument("bag")
    ap.add_argument("--crop", default=""); ap.add_argument("--rot", default="0"); ap.add_argument("--ghosts", action="store_true")
    ap.add_argument("--view-crop", default="", help="왼쪽에 보일 카메라 영역 x,y,w,h (싱크 --crop 과 따로, 2026-11-29 실영상: 330,0,1200,1080)")
    ap.add_argument("--size", default="840x1080", help="오른쪽 화면 크기 (왼쪽 높이 1080 + 이 폭 = 전체 폭)")
    ap.add_argument("--ghost-mode", default="mpc", choices=("mpc", "all", "none"),
                    help="같은 경로 다른 제어기 궤적을 얇게: mpc = 마지막 C 클립에만 (기본), all = 모든 클립, none")
    ap.add_argument("--skip-sync", action="store_true", help="out/session_sync.json 이 이미 있으면 다시 구하지 않는다")
    ap.add_argument("--runs", default="", help="이 run 번호만 (쉼표, 시험용). 비우면 bag 의 data 회차 전부")
    a = ap.parse_args()
    cam = os.path.abspath(a.camera)
    bag = os.path.abspath(a.bag.rstrip("/"))
    cache = os.path.join(HERE, "cache", os.path.basename(bag) + ".pkl")
    sh(PY, "extract.py", bag)
    if not (a.skip_sync and os.path.exists(os.path.join(HERE, "out", "session_sync.json"))):
        sh(PY, "sync_session.py", cam, cache, *(["--crop", a.crop] if a.crop else []))
    runs = pickle.load(open(cache, "rb"))["runs"]
    if a.runs:
        keep = {int(v) for v in a.runs.split(",")}
        runs = [R for R in runs if R["run"] in keep]
    clips = []
    for R in runs:
        use = a.ghosts or a.ghost_mode == "all" or (a.ghost_mode == "mpc" and R["controller"] == "mpc")
        g = [str(o["run"]) for o in runs if o["shape"] == R["shape"] and o["run"] != R["run"]] if use and a.ghost_mode != "none" else []
        sh(PY, "render.py", cache, str(R["run"]), "--rot", a.rot, "--size", a.size, *(["--ghost", ",".join(g)] if g else []))
        sh(PY, "compose.py", cam, os.path.join("out", f"run{R['run']}_right.json"), "--session", os.path.join("out", "session_sync.json"),
           *(["--crop", a.view_crop] if a.view_crop else []))
        clips.append(os.path.join(HERE, "out", f"run{R['run']}.mp4"))
    lst = os.path.join(HERE, "out", "concat.txt")
    open(lst, "w").write("".join(f"file '{c}'\n" for c in clips))
    sh("ffmpeg", "-v", "error", "-y", "-f", "concat", "-safe", "0", "-i", lst, "-c", "copy", os.path.join(HERE, "out", "presentation.mp4"))
    print("→ out/presentation.mp4 (" + " · ".join(f"run{R['run']} {R['shape']} {R['controller']} {R['pos']:.1f} cm" for R in runs) + ")")


if __name__ == "__main__":
    sys.exit(main())
