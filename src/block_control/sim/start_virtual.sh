#!/bin/bash
# 가상 로봇(두산 에뮬레이터 docker) + 컨트롤러 + RViz(블록 표시) 띄우기. 실로봇과 분리된 도메인.
#   bash src/block_control/sim/start_virtual.sh        (끄기: Ctrl+C)
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/env.sh"
rviz2 -d "$HERE/sim.rviz" > /dev/null 2>&1 &
RVIZ=$!
trap "kill $RVIZ 2>/dev/null" EXIT
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=virtual model:=m0609 host:=127.0.0.1 port:=12345 gui:=false
