#!/usr/bin/env bash
# stop.sh — 인지 노드 · Rviz2 · 가재보(gz sim)까지 확실히 끔. 끄지 않으면 gz sim 이 메모리를 62 GB 까지 먹음
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAP="${CAPSTONE_DIR:-$HOME/Capstone-Design}"
TP="$CAP/1_2026-2학기_강의자료/60-텀프로젝트"
LOG="${TP_LOG_DIR:-/tmp/tp_run}"
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
for f in percep voice rviz gazebo; do
  if [ -f "$LOG/$f.pid" ]; then kill "$(cat "$LOG/$f.pid")" 2>/dev/null; rm -f "$LOG/$f.pid"; fi
done
pkill -f tp_percep_node.py 2>/dev/null
pkill -f tp_voice_node.py 2>/dev/null
# 추력 0 을 한 번 보냄 (가재보 추진기는 마지막 값을 붙잡음)
if command -v ros2 >/dev/null 2>&1 || [ -f /opt/ros/humble/setup.bash ]; then
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash 2>/dev/null
  for s in left right bow; do
    timeout 3 ros2 topic pub --once /wamv/thrusters/$s/thrust std_msgs/msg/Float64 "{data: 0.0}" >/dev/null 2>&1 &
  done
  wait
fi
if [ -f "$TP/TP_vrx_lite/stop_vrx.sh" ]; then
  bash "$TP/TP_vrx_lite/stop_vrx.sh"
fi
# 남은 것 확인
sleep 1
pkill -f "gz sim" 2>/dev/null; pkill -f "ruby.*gz" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null
left=$(pgrep -fc "gz sim" || true)
echo "[stop] 남은 gz sim: ${left:-0} 개"
