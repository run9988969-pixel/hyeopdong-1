#!/bin/bash
# 계획 전용 실행 (로봇 bringup 과 분리된 도메인·이름공간, 컨트롤러 없음)
set -e
source /opt/ros/jazzy/setup.bash
source "${DSR_WS:-$HOME/workspace/ws_cobot_pjt/ws_dsr}/install/setup.bash"
export ROS_DOMAIN_ID=187 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_LOG_DIR=$(mktemp -d)
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
exec /usr/bin/python3 "$(dirname "$0")/plan_build.py" "$@"
