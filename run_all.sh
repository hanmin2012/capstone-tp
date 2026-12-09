#!/usr/bin/env bash
# run_all.sh — 월드 · 배 · 인지 노드를 한 번에 띄움 (채점자는 이것 하나 + Simulink Run)
#   bash run_all.sh            # 가재보 GUI
#   bash run_all.sh shot       # 캡처용 창 (1760x980)
#   RVIZ=1 bash run_all.sh     # Rviz2 도 띄움
#   CAPSTONE_DIR=/다른/경로 bash run_all.sh   # 강의자료 저장소가 ~/Capstone-Design 이 아닐 때
#   가산 F (기본 모두 꺼짐 — 아무것도 안 주면 키·인터넷 없이 본 임무만 돎. README 7 장)
#   TP_VLM=1   bash run_all.sh   # F2: 인지 노드가 표식 판정에 VLM(Gemini) 을 씀 (GEMINI_API_KEY 필요, 실패하면 OpenCV)
#   TP_VOICE=1 bash run_all.sh   # F3: 음성 명령 노드 (voice_in/ 폴더의 wav 를 인식 → /tp/voice)
#   TP_HOLD=1  bash run_all.sh   # 배를 Simulink Run 때까지 붙잡아 둠 (기본은 바로 풀어서 Run 전까지 조금 떠내려감)
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CAP="${CAPSTONE_DIR:-$HOME/Capstone-Design}"
TP="$CAP/1_2026-2학기_강의자료/60-텀프로젝트"
MODE="${1:-gui}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export GZ_PARTITION="${GZ_PARTITION:-hy1}"
LOG="${TP_LOG_DIR:-/tmp/tp_run}"; mkdir -p "$LOG"

if [ ! -f "$TP/TP_haeyang/run_haeyang.sh" ]; then
  echo "[run_all] $TP/TP_haeyang/run_haeyang.sh 가 없음 — CAPSTONE_DIR 를 맞추거나 cd ~/Capstone-Design && git pull" >&2
  exit 1
fi
# ROS setup.bash 는 정의 안 된 변수를 읽으므로 set -u 를 잠시 끔
set +u
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
set -u

echo "[run_all] ROS_DOMAIN_ID=$ROS_DOMAIN_ID GZ_PARTITION=$GZ_PARTITION — Simulink 쪽 ROS 네트워크 Domain ID 도 $ROS_DOMAIN_ID 이어야 함"
echo "[run_all] 1/4 가재보 (haeyangnuri, lite $MODE) — 로그 $LOG/gazebo.log"
( cd "$TP/TP_haeyang" && exec bash run_haeyang.sh lite "$MODE" ) > "$LOG/gazebo.log" 2>&1 &
echo $! > "$LOG/gazebo.pid"

echo "[run_all] 2/4 센서 토픽을 기다림 (처음 한 번은 배를 만드느라 1 분쯤 더 걸림)"
ok=0
for i in $(seq 1 180); do
  if ros2 topic list --no-daemon 2>/dev/null | grep -q '/wamv/sensors/gps/gps/fix'; then ok=1; break; fi
  sleep 1
done
if [ "$ok" != 1 ]; then
  echo "[run_all] 3 분 안에 GPS 토픽이 안 보임 — $LOG/gazebo.log 를 볼 것" >&2
  exit 1
fi
sleep 3

release_boat() { for k in 1 2; do gz topic -t /vrx/release -m gz.msgs.Empty -p "" ; sleep 1; done; }
if [ "${TP_HOLD:-0}" = 1 ]; then
  # TP_HOLD=1: Simulink 를 Run 해서 추력 명령이 나오기 시작할 때까지 배를 붙잡아 둠 (그 전에 떠내려가지 않게)
  echo "[run_all] 3/4 배는 Simulink Run 때까지 붙잡아 둠 — Run 하면 자동으로 풂"
  (
    for i in $(seq 1 3600); do
      if ros2 topic info /wamv/thrusters/left/thrust --no-daemon 2>/dev/null | grep -q 'Publisher count: [1-9]'; then
        release_boat > /dev/null 2>&1; echo "[run_all] Simulink 추력이 보여 배를 풂 (/vrx/release)"; exit 0
      fi
      sleep 1
    done
  ) &
else
  echo "[run_all] 3/4 배를 풂 (/vrx/release)"
  release_boat
fi

echo "[run_all] 4/4 인지 노드 tp_percep (제어 없음) — 로그 $LOG/percep.log"
PYTHONNOUSERSITE=1 python3 "$HERE/ros2_ws/src/tp_perception/tp_perception/tp_percep_node.py" \
  > "$LOG/percep.log" 2>&1 &
echo $! > "$LOG/percep.pid"

if [ "${TP_VOICE:-0}" = 1 ]; then
  echo "[run_all] +  음성 명령 노드 tp_voice (F3) — 폴더 $HERE/voice_in, 로그 $LOG/voice.log"
  # faster-whisper 를 ~/.tp_voice_pkgs 에 따로 넣었으면 (README 7장) 그 경로를 더함
  [ -d "$HOME/.tp_voice_pkgs" ] && export PYTHONPATH="$HOME/.tp_voice_pkgs${PYTHONPATH:+:$PYTHONPATH}"
  ( cd "$HERE/ai/f3_voice" && exec python3 tp_voice_node.py "$HERE/voice_in" ) > "$LOG/voice.log" 2>&1 &
  echo $! > "$LOG/voice.pid"
fi

if [ "${RVIZ:-0}" = 1 ]; then
  ( cd "$TP/TP_haeyang" && exec bash ../TP_vrx_lite/rviz_term.sh ) > "$LOG/rviz.log" 2>&1 &
  echo $! > "$LOG/rviz.pid"
fi
sleep 3
for t in /tp/gate /tp/placard /tp/search /tp/obstacle; do
  if ros2 topic list --no-daemon | grep -q "^$t$"; then echo "  OK  $t"; else echo "  ..  $t (아직 안 보임 — $LOG/percep.log)"; fi
done
cat <<MSG

[run_all] 준비 끝. 이제 MATLAB 에서:
    cd <이 저장소>;  setup;  open_system('TP_vrx');   → Run
끝낼 때:  bash stop.sh
MSG
