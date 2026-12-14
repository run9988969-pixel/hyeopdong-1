#!/usr/bin/env bash
# [메인 PC 터미널 2] bringup 실행 전 source 하는 서버 환경 스크립트
# 사용법: source settings/net/env_server.sh [--ip <IP>] [--domain <ID>] [--server-id <ID>] [--port <PORT>]

if [[ "${BASH_SOURCE[0]}" == "${0}" ]]; then
  echo "[오류] 'source settings/net/env_server.sh' 형태로 실행해야 현재 터미널에 적용됩니다." >&2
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
  _hyeopdong_print_usage "source settings/net/env_server.sh"
  unset _HYEOP_NET_DIR
  return 0
fi

_HYEOP_BIND_IP=""
_HYEOP_BIND_SRC=""
if [ -n "${HYEOPDONG_LOCAL_IP}" ]; then
  _HYEOP_BIND_IP="${HYEOPDONG_LOCAL_IP}"
  _HYEOP_BIND_SRC="수동 지정(--local-ip)"
elif [ "${HYEOPDONG_SERVER_IP_EXPLICIT}" -eq 1 ]; then
  _HYEOP_BIND_IP="${HYEOPDONG_SERVER_IP}"
  _HYEOP_BIND_SRC="수동 지정(--ip)"
elif _HYEOP_WIFI_INFO="$(_hyeopdong_detect_wifi_ip)"; then
  _HYEOP_WIFI_DEV="${_HYEOP_WIFI_INFO%% *}"
  _HYEOP_BIND_IP="${_HYEOP_WIFI_INFO#* }"
  _HYEOP_BIND_SRC="Wi-Fi 자동 탐지(${_HYEOP_WIFI_DEV})"
else
  _HYEOP_BIND_IP="${HYEOPDONG_SERVER_IP}"
  _HYEOP_BIND_SRC="설정 파일 fallback"
  echo "[경고] 활성 Wi-Fi IP를 자동 탐지하지 못해 설정값(${_HYEOP_BIND_IP})을 사용합니다." >&2
fi

_HYEOP_PROFILE="/tmp/fastdds_hyeopdong_server_${_HYEOP_BIND_IP}.xml"

if ! ip -4 -o addr show | awk '{print $4}' | cut -d/ -f1 | grep -qx "${_HYEOP_BIND_IP}"; then
  echo "[경고] 현재 PC에 '${_HYEOP_BIND_IP}' 가 없습니다. 메인 PC가 맞는지 또는 --ip 값을 확인하세요." >&2
  echo "       현재 PC IPv4: $(ip -4 -o addr show scope global | awk '{print $2":"$4}' | tr '\n' ' ')" >&2
fi

_hyeopdong_write_fastdds_xml "${_HYEOP_PROFILE}" "${_HYEOP_BIND_IP}"

export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
export ROS_DOMAIN_ID="${HYEOPDONG_DOMAIN_ID}"
export ROS_DISCOVERY_SERVER="$(_hyeopdong_build_discovery_str "${HYEOPDONG_SERVER_ID}" "${_HYEOP_BIND_IP}" "${HYEOPDONG_SERVER_PORT}")"
export ROS_SUPER_CLIENT="TRUE"
export FASTRTPS_DEFAULT_PROFILES_FILE="${_HYEOP_PROFILE}"
unset ROS_LOCALHOST_ONLY

_hyeopdong_load_dsr

echo "[hyeopdong-1] 서버(메인 PC) 환경 로드 완료"
echo "  - ROS_DOMAIN_ID        : ${ROS_DOMAIN_ID}"
echo "  - ROS_DISCOVERY_SERVER : ${ROS_DISCOVERY_SERVER} (ID=${HYEOPDONG_SERVER_ID})"
echo "  - DDS 바인딩 Wi-Fi IP  : ${_HYEOP_BIND_IP} [${_HYEOP_BIND_SRC}] (유선/docker/tailscale 제외)"
echo "  - FastDDS 프로필       : ${FASTRTPS_DEFAULT_PROFILES_FILE}"
echo "  - 로봇 컨트롤러 IP     : ${HYEOPDONG_ROBOT_IP} (TCP 소켓 직결)"

unset _HYEOP_NET_DIR _HYEOP_BIND_IP _HYEOP_BIND_SRC _HYEOP_WIFI_INFO _HYEOP_WIFI_DEV _HYEOP_PROFILE
