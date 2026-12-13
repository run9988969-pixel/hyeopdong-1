#!/usr/bin/env bash
# [개인 노트북] 로봇 제어 코드 실행 전 source 하는 클라이언트 환경 스크립트
# 사용법: source settings/net/env_client.sh [--ip <메인PC_IP>] [--domain <ID>] [--server-id <ID>] [--port <PORT>]

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "[오류] 'source settings/net/env_client.sh' 형태로 실행해야 현재 터미널에 적용됩니다." >&2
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
  _hyeopdong_print_usage "source settings/net/env_client.sh"
  unset _HYEOP_NET_DIR
  return 0
fi

# 메인 PC로 나가는 실제 로컬 인터페이스 IP 자동 탐지 (--local-ip 미지정 시)
_HYEOP_LOCAL_IP="${HYEOPDONG_LOCAL_IP}"
if [ -z "${_HYEOP_LOCAL_IP}" ]; then
  _HYEOP_LOCAL_IP="$(ip -4 route get "${HYEOPDONG_SERVER_IP}" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src"){print $(i+1); exit}}')"
fi

if [ -z "${_HYEOP_LOCAL_IP}" ]; then
  echo "[오류] 메인 PC(${HYEOPDONG_SERVER_IP})로 가는 로컬 IP를 찾지 못했습니다." >&2
  echo "       Wi-Fi 연결을 확인하거나 --local-ip <내_PC_IP> 로 직접 지정하세요." >&2
  unset _HYEOP_NET_DIR _HYEOP_LOCAL_IP
  return 1
fi

_HYEOP_PROFILE="/tmp/fastdds_hyeopdong_client_${_HYEOP_LOCAL_IP}.xml"
_hyeopdong_write_fastdds_xml "${_HYEOP_PROFILE}" "${_HYEOP_LOCAL_IP}"

export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
export ROS_DOMAIN_ID="${HYEOPDONG_DOMAIN_ID}"
export ROS_DISCOVERY_SERVER="$(_hyeopdong_build_discovery_str "${HYEOPDONG_SERVER_ID}" "${HYEOPDONG_SERVER_IP}" "${HYEOPDONG_SERVER_PORT}")"
export ROS_SUPER_CLIENT="TRUE"
export FASTRTPS_DEFAULT_PROFILES_FILE="${_HYEOP_PROFILE}"
unset ROS_LOCALHOST_ONLY

_hyeopdong_load_dsr

echo "[hyeopdong-1] 클라이언트(개인 노트북) 환경 로드 완료"
echo "  - ROS_DOMAIN_ID        : ${ROS_DOMAIN_ID}"
echo "  - ROS_DISCOVERY_SERVER : ${ROS_DISCOVERY_SERVER} (ID=${HYEOPDONG_SERVER_ID})"
echo "  - 내 PC 바인딩 IP      : ${_HYEOP_LOCAL_IP} (docker/tailscale 제외)"
echo "  - FastDDS 프로필       : ${FASTRTPS_DEFAULT_PROFILES_FILE}"

if [ "${HYEOPDONG_NO_PING}" -eq 0 ]; then
  if ping -c 1 -W 1 "${HYEOPDONG_SERVER_IP}" >/dev/null 2>&1; then
    echo "  - 메인 PC Ping 점검    : OK (${HYEOPDONG_SERVER_IP})"
  else
    echo "  - 메인 PC Ping 점검    : [경고] ${HYEOPDONG_SERVER_IP} 응답 없음 (같은 네트워크/방화벽 확인)"
  fi
fi

unset _HYEOP_NET_DIR _HYEOP_LOCAL_IP _HYEOP_PROFILE
