# hyeopdong-1 네트워크 스크립트 공통 라이브러리 (직접 실행 금지)

_hyeopdong_print_usage() {
  local script_name="$1"
  cat <<EOF
사용법: ${script_name} [옵션]
  --ip <IP>            메인 PC(Discovery Server) Wi-Fi IP (기본: ${HYEOPDONG_SERVER_IP})
  --port <PORT>        Discovery Server 포트 (기본: ${HYEOPDONG_SERVER_PORT})
  --domain <ID>        ROS_DOMAIN_ID (기본: ${HYEOPDONG_DOMAIN_ID})
  --server-id <ID>     FastDDS Discovery Server ID, 0 이상 정수 (기본: ${HYEOPDONG_SERVER_ID})
  --local-ip <IP>      (클라이언트/서버) 바인딩할 내 PC IP 수동 지정
  --ws-dsr <PATH>      ws_dsr 워크스페이스 경로 (기본: ${HYEOPDONG_WS_DSR})
  --venv <PATH>        Python venv 경로 (기본: ${HYEOPDONG_VENV})
  --no-ping            (클라이언트) 서버 ping 점검 생략
  --no-dsr             ws_dsr / venv 로드 생략 (DDS 환경변수만 설정)
  -h, --help           도움말 출력
EOF
}

_hyeopdong_load_config() {
  local net_dir="$1"
  shift

  # 1) 팀 공통 기본값
  if [ -f "${net_dir}/common.env" ]; then
    # shellcheck disable=SC1091
    source "${net_dir}/common.env"
  fi

  # 2) 개인 PC 전용 오버라이드 (Git 무시)
  if [ -f "${net_dir}/local.env" ]; then
    # shellcheck disable=SC1091
    source "${net_dir}/local.env"
  fi

  HYEOPDONG_LOCAL_IP=""
  HYEOPDONG_SERVER_IP_EXPLICIT=0
  HYEOPDONG_NO_PING=0
  HYEOPDONG_NO_DSR=0
  HYEOPDONG_HELP=0

  # 3) CLI 옵션 (최우선)
  while [ $# -gt 0 ]; do
    case "$1" in
      --ip)
        HYEOPDONG_SERVER_IP="$2"; HYEOPDONG_SERVER_IP_EXPLICIT=1; shift 2 ;;
      --port)
        HYEOPDONG_SERVER_PORT="$2"; shift 2 ;;
      --domain)
        HYEOPDONG_DOMAIN_ID="$2"; shift 2 ;;
      --server-id)
        HYEOPDONG_SERVER_ID="$2"; shift 2 ;;
      --local-ip)
        HYEOPDONG_LOCAL_IP="$2"; shift 2 ;;
      --ws-dsr)
        HYEOPDONG_WS_DSR="$2"; shift 2 ;;
      --venv)
        HYEOPDONG_VENV="$2"; shift 2 ;;
      --no-ping)
        HYEOPDONG_NO_PING=1; shift ;;
      --no-dsr)
        HYEOPDONG_NO_DSR=1; shift ;;
      -h|--help)
        HYEOPDONG_HELP=1; shift ;;
      *)
        echo "[오류] 알 수 없는 옵션: $1" >&2
        return 1 ;;
    esac
  done

  if ! [[ "${HYEOPDONG_SERVER_ID}" =~ ^[0-9]+$ ]]; then
    echo "[오류] --server-id 는 0 이상의 정수여야 합니다: '${HYEOPDONG_SERVER_ID}'" >&2
    return 1
  fi
  if ! [[ "${HYEOPDONG_DOMAIN_ID}" =~ ^[0-9]+$ ]]; then
    echo "[오류] --domain 은 정수여야 합니다: '${HYEOPDONG_DOMAIN_ID}'" >&2
    return 1
  fi
  return 0
}

_hyeopdong_detect_wifi_ip() {
  local dev ip_addr
  # 1) 커널 /sys/class/net/<dev>/wireless 가 존재하는 실제 Wi-Fi 인터페이스 우선
  for dev in /sys/class/net/*; do
    [ -d "${dev}/wireless" ] || continue
    dev="$(basename "${dev}")"
    ip_addr="$(ip -4 -o addr show dev "${dev}" scope global 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -n 1)"
    if [ -n "${ip_addr}" ]; then
      printf '%s %s\n' "${dev}" "${ip_addr}"
      return 0
    fi
  done
  # 2) wl* 이름 패턴 fallback
  while read -r dev ip_addr; do
    if [[ "${dev}" == wl* ]] && [ -n "${ip_addr}" ]; then
      printf '%s %s\n' "${dev}" "${ip_addr}"
      return 0
    fi
  done < <(ip -4 -o addr show scope global 2>/dev/null | awk '{sub(/\/.*/, "", $4); print $2, $4}')
  return 1
}

_hyeopdong_build_discovery_str() {
  local sid="$1"
  local ip="$2"
  local port="$3"
  local prefix=""
  local i
  for (( i = 0; i < sid; i++ )); do
    prefix="${prefix};"
  done
  printf '%s%s:%s' "${prefix}" "${ip}" "${port}"
}

_hyeopdong_write_fastdds_xml() {
  local profile_path="$1"
  local bind_ip="$2"
  cat > "${profile_path}" <<EOF
<?xml version="1.0" encoding="UTF-8" ?>
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <profiles>
    <transport_descriptors>
      <transport_descriptor>
        <transport_id>hyeopdong_udp</transport_id>
        <type>UDPv4</type>
        <interfaceWhiteList>
          <address>127.0.0.1</address>
          <address>${bind_ip}</address>
        </interfaceWhiteList>
      </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="hyeopdong_wifi_only" is_default_profile="true">
      <rtps>
        <userTransports>
          <transport_id>hyeopdong_udp</transport_id>
        </userTransports>
        <useBuiltinTransports>false</useBuiltinTransports>
      </rtps>
    </participant>
  </profiles>
</dds>
EOF
}

_hyeopdong_load_dsr() {
  if [ "${HYEOPDONG_NO_DSR}" -eq 1 ]; then
    return 0
  fi
  if [ -f "${HYEOPDONG_VENV}/bin/activate" ]; then
    # shellcheck disable=SC1091
    source "${HYEOPDONG_VENV}/bin/activate"
  fi
  if [ -f /opt/ros/jazzy/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
  fi
  if [ -f "${HYEOPDONG_WS_DSR}/install/local_setup.bash" ]; then
    # shellcheck disable=SC1091
    source "${HYEOPDONG_WS_DSR}/install/local_setup.bash"
  fi
  local dsr_imp="${HYEOPDONG_WS_DSR}/install/dsr_common2/lib/dsr_common2/imp"
  if [ -d "${dsr_imp}" ] && [[ ":${PYTHONPATH:-}:" != *":${dsr_imp}:"* ]]; then
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}${dsr_imp}"
  fi
}
