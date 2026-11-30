#!/bin/bash
# 포스터 PDF 위에 overlay.pdf (poster_overlay.py) 를 찍어 한 쪽짜리 PDF 로 (2026-11-30).
# Ghostscript 10 의 새 PDF 해석기는 showpage 재정의가 안 먹어서, 겹침을 EPS 로 바꿔 페이지 끝 훅 (EndPage) 에서 그린다.
# 사용: bash poster_overlay.sh <포스터.pdf> <출력.pdf>
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; IN="$1"; OUT="$2"; TMP="$(mktemp -d)"
pdftocairo -eps "$HERE/overlay.pdf" "$TMP/overlay.eps"   # pdftops 는 CFF 한글 글꼴 (Noto CJK) 을 깨뜨린다
gs -q -o "$OUT" -sDEVICE=pdfwrite -dNOSAFER \
   -c "<< /EndPage { exch pop dup 2 eq { pop false } { pop gsave initgraphics save /showpage {} def ($TMP/overlay.eps) run restore grestore true } ifelse } bind >> setpagedevice" \
   -f "$IN"
rm -rf "$TMP"
echo "저장: $OUT"
