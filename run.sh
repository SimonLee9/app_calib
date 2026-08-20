#!/bin/bash
# CALIB 실행 스크립트 (~/CALIB/run.sh) — 기존 프로세스 정리 후 재기동
set -e
cd "$(dirname "$0")/bin"

pkill -x calib 2>/dev/null || true
sleep 1

# XAUTHORITY 경로는 로봇마다 다를 수 있음 — GUI 미표시 시 `ps aux | grep Xorg`로 실제 -auth 파일 확인
DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority setsid ./calib > launch.log 2>&1 &
disown
sleep 2

if pgrep -x calib > /dev/null; then
    echo "calib started (pid $(pgrep -x calib))"
else
    echo "calib failed to start — see bin/launch.log"
    exit 1
fi
