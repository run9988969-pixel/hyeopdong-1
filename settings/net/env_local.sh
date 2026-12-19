#!/usr/bin/env bash
# [로컬 실행] 로봇을 랜선으로 직접 물고 이 PC에서 bringup을 돌리는 로컬 격리 환경 스크립트
# 사용법: source settings/net/env_local.sh [--domain <ID>] [--ws-dsr <PATH>] [--no-dsr]
#
# 메인 PC의 Discovery Server를 쓰지 않고 이 PC에서 로봇 드라이버 + 셀 브링업을
# 함께 띄우는 '로컬 격리' 모드(README '로컬 격리' 항목 참조).
# ROS_DISCOVERY_SERVER/ROS_SUPER_CLIENT/FastDDS 프로필을 해제하고 LOCALHOST 탐색을 강제한다.
# (env_host_local.sh는 DDS 격리만 담당 — 이 스크립트는 도메인 ID·워크스페이스 로드까지 담당)

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "[오류] 'source settings/net/env_local.sh' 형태로 실행해야 현재 터미널에 적용됩니다." >&2
  exit 1
fi

_HYEOP_NET_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${_HYEOP_NET_DIR}/_lib.sh"

if ! _hyeopdong_load_config "${_HYEOP_NET_DIR}" "$@"; then
  unset _HYEOP_NET_DIR
  return 1
fi

if [ "${HYEOPDONG_HELP}" -eq 1 ]; then
  _hyeopdong_print_usage "source settings/net/env_local.sh"
  unset _HYEOP_NET_DIR
  return 0
fi

# ── 로컬 격리: Discovery Server 미사용 → 해제, LOCALHOST 탐색 강제 ──
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
unset ROS_LOCALHOST_ONLY

export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
export ROS_DOMAIN_ID="${HYEOPDONG_DOMAIN_ID}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST"

# ── 워크스페이스 로드: jazzy + ws_dsr(로봇 드라이버) + hyeopdong-1(셀 브링업) ──
_hyeopdong_load_dsr

_HYEOP_WS_ROOT="$(cd "${_HYEOP_NET_DIR}/../.." && pwd)"
if [ -f "${_HYEOP_WS_ROOT}/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${_HYEOP_WS_ROOT}/install/setup.bash"
fi

echo "[hyeopdong-1] 로컬 격리 환경 로드 완료 (Discovery Server 미사용 · LOCALHOST 전용)"
echo "  - ROS_DOMAIN_ID                : ${ROS_DOMAIN_ID}"
echo "  - ROS_AUTOMATIC_DISCOVERY_RANGE: ${ROS_AUTOMATIC_DISCOVERY_RANGE}"
echo "  - ROS_DISCOVERY_SERVER         : (해제 — 이 PC 로컬 전용)"
echo "  - 로봇 컨트롤러 IP             : ${HYEOPDONG_ROBOT_IP} (랜선 직결 TCP)"
echo ""
echo "  ── 실행 (별도 터미널 2개, 각각 이 환경 source 후) ──"
echo "  [터미널 1] 로봇 드라이버:"
echo "    ros2 launch m0609_rg2_bringup bringup.launch.py mode:=real host:=${HYEOPDONG_ROBOT_IP} port:=12345"
echo "  [터미널 2] 셀 브링업 (아비터·FSM·HMI):"
echo "    ros2 launch block_control cell_bringup.launch.py pin:=1234"

unset _HYEOP_NET_DIR _HYEOP_WS_ROOT