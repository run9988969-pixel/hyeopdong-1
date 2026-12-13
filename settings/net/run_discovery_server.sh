#!/usr/bin/env bash
# [메인 PC 터미널 1] FastDDS Discovery Server 실행 스크립트
# 사용법: bash settings/net/run_discovery_server.sh [--ip <IP>] [--port <PORT>] [--server-id <ID>]

if [[ "${BASH_SOURCE[0]}" != "${0}" ]]; then
  echo "[오류] 'source'가 아니라 'bash settings/net/run_discovery_server.sh' 형태로 실행하세요." >&2
  return 1
fi

set -euo pipefail

NET_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck disable=SC1091
source "${NET_DIR}/_lib.sh"

_hyeopdong_load_config "${NET_DIR}" "$@"
if [ "${HYEOPDONG_HELP}" -eq 1 ]; then
  _hyeopdong_print_usage "bash settings/net/run_discovery_server.sh"
  exit 0
fi

# Discovery Server 자신은 클라이언트 설정/화이트리스트 영향을 받지 않아야 함
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE ROS_LOCALHOST_ONLY

if ! command -v fastdds >/dev/null 2>&1; then
  if [ -f /opt/ros/jazzy/setup.bash ]; then
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    set -u
  fi
fi

if ! command -v fastdds >/dev/null 2>&1; then
  echo "[오류] fastdds 명령을 찾을 수 없습니다. ROS 2 Jazzy / FastDDS 설치를 확인하세요." >&2
  exit 1
fi

BIND_IP=""
BIND_SRC=""
if [ -n "${HYEOPDONG_LOCAL_IP}" ]; then
  BIND_IP="${HYEOPDONG_LOCAL_IP}"
  BIND_SRC="수동 지정(--local-ip)"
elif [ "${HYEOPDONG_SERVER_IP_EXPLICIT}" -eq 1 ]; then
  BIND_IP="${HYEOPDONG_SERVER_IP}"
  BIND_SRC="수동 지정(--ip)"
elif WIFI_INFO="$(_hyeopdong_detect_wifi_ip)"; then
  WIFI_DEV="${WIFI_INFO%% *}"
  BIND_IP="${WIFI_INFO#* }"
  BIND_SRC="Wi-Fi 자동 탐지(${WIFI_DEV})"
else
  BIND_IP="${HYEOPDONG_SERVER_IP}"
  BIND_SRC="설정 파일 fallback"
  echo "[경고] 활성 Wi-Fi IP를 자동 탐지하지 못해 설정값(${BIND_IP})을 사용합니다." >&2
fi

# 지정한 IP가 현재 PC 인터페이스에 실제로 올라와 있는지 확인
if ! ip -4 -o addr show | awk '{print $4}' | cut -d/ -f1 | grep -qx "${BIND_IP}"; then
  echo "[경고] 현재 PC에서 IP '${BIND_IP}' 를 찾지 못했습니다." >&2
  echo "       현재 PC IPv4 목록: $(ip -4 -o addr show scope global | awk '{print $2":"$4}' | tr '\n' ' ')" >&2
  echo "       --ip <이_PC의_Wi-Fi_IP> 로 지정해 실행하세요." >&2
  exit 1
fi

echo "=========================================="
echo "[hyeopdong-1] FastDDS Discovery Server 시작"
echo "  - Server ID : ${HYEOPDONG_SERVER_ID}"
echo "  - Bind IP   : ${BIND_IP}:${HYEOPDONG_SERVER_PORT} [${BIND_SRC}]"
echo "  - 클라이언트: source settings/net/env_client.sh --ip ${BIND_IP} --domain ${HYEOPDONG_DOMAIN_ID} --server-id ${HYEOPDONG_SERVER_ID}"
echo "  - 종료하려면 Ctrl+C"
echo "=========================================="

exec fastdds discovery \
  -i "${HYEOPDONG_SERVER_ID}" \
  -l "${BIND_IP}" \
  -p "${HYEOPDONG_SERVER_PORT}"
