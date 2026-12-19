# 가상 로봇 시뮬레이션용 ROS 환경 (실로봇 도메인 140 / Discovery 서버와 섞이지 않게)
#   source src/block_control/sim/env.sh   ← 시뮬레이션 쓰는 모든 터미널에서
source /opt/ros/jazzy/setup.bash
_SIM_PARENT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
_DEFAULT_DSR_WS="${_SIM_PARENT}/ws_cobot_pjt/ws_dsr"
[ -d "${_DEFAULT_DSR_WS}" ] || _DEFAULT_DSR_WS="$HOME/ws_cobot_pjt/ws_dsr"
source "${DSR_WS:-${_DEFAULT_DSR_WS}}/install/setup.bash"
unset _SIM_PARENT _DEFAULT_DSR_WS
export ROS_DOMAIN_ID=${SIM_DOMAIN_ID:-150}
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
echo "[sim] ROS_DOMAIN_ID=$ROS_DOMAIN_ID (localhost 전용, 실로봇과 분리)"
export BLOCK_SIM=1
