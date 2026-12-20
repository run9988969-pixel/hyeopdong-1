#!/usr/bin/env bash
# hyeopdong-1 원클릭 환경 세팅 · 빌드 스크립트 (Ubuntu 24.04 + ROS 2 Jazzy)
# 사용법: ./scripts/setup.sh [--ws-dsr <PATH>] [--skip-apt] [--with-desktop] [--with-node] [-h|--help]

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
PARENT_DIR="$(cd "${REPO_ROOT}/.." && pwd)"

WS_DSR_ARG=""
SKIP_APT=0
WITH_DESKTOP=0
WITH_NODE=0

usage() {
  cat <<EOF
사용법: ./scripts/setup.sh [옵션]

옵션:
  --ws-dsr <PATH>   두산 드라이버(ws_dsr) 경로 지정 (미지정 시 ../ws_cobot_pjt/ws_dsr 또는 ~/ws_cobot_pjt/ws_dsr 자동 탐지)
  --skip-apt        apt/pip 의존성 설치 건너뛰고 빌드만 수행
  --with-desktop    데스크톱 창(PyQt5/VTK) 모니터 의존성도 함께 설치
  --with-node       JS 판정 동등성 테스트용 nodejs도 함께 설치
  -h, --help        도움말 출력
EOF
}

while [ $# -gt 0 ]; do
  case "$1" in
    --ws-dsr)
      WS_DSR_ARG="$2"; shift 2 ;;
    --skip-apt)
      SKIP_APT=1; shift ;;
    --with-desktop)
      WITH_DESKTOP=1; shift ;;
    --with-node)
      WITH_NODE=1; shift ;;
    -h|--help)
      usage; exit 0 ;;
    *)
      echo "[오류] 알 수 없는 옵션: $1" >&2
      usage >&2
      exit 1 ;;
  esac
done

# 1) ROS 2 Jazzy 확인
if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "[오류] /opt/ros/jazzy/setup.bash 를 찾을 수 없습니다." >&2
  echo "       먼저 README.md '1-1. ROS 2 Jazzy 확인'을 참고해 ROS 2 Jazzy를 설치해 주세요." >&2
  exit 1
fi

# 2) 시스템 · Python 의존성 설치
if [ "${SKIP_APT}" -eq 0 ]; then
  echo "[1/4] 시스템 · Python 의존성 설치 (sudo 권한 필요)"
  PKGS=(
    git python3-pip python3-colcon-common-extensions
    libpoco-dev
    ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui
    ros-jazzy-hardware-interface ros-jazzy-ros2-control ros-jazzy-ros2-controllers
    python3-numpy python3-scipy python3-yaml python3-pytest
  )
  [ "${WITH_DESKTOP}" -eq 1 ] && PKGS+=(python3-pyqt5 python3-vtk9)
  [ "${WITH_NODE}" -eq 1 ] && PKGS+=(nodejs)

  sudo apt update
  sudo apt install -y "${PKGS[@]}"

  if ! python3 -c "import pymodbus" >/dev/null 2>&1; then
    echo "      pymodbus==3.6.9 설치 중..."
    pip3 install --user --break-system-packages pymodbus==3.6.9
  else
    echo "      pymodbus 이미 설치됨 (건너뜀)"
  fi
else
  echo "[1/4] --skip-apt: 시스템 · Python 의존성 설치 건너뜀"
fi

# 3) 두산 Underlay (ws_dsr) 탐지 또는 설치·빌드
if [ -n "${WS_DSR_ARG}" ]; then
  WS_DSR="${WS_DSR_ARG}"
elif [ -d "${PARENT_DIR}/ws_cobot_pjt/ws_dsr" ]; then
  WS_DSR="${PARENT_DIR}/ws_cobot_pjt/ws_dsr"
elif [ -d "${HOME}/ws_cobot_pjt/ws_dsr" ]; then
  WS_DSR="${HOME}/ws_cobot_pjt/ws_dsr"
else
  WS_DSR="${PARENT_DIR}/ws_cobot_pjt/ws_dsr"
fi

echo "[2/4] 두산 드라이버(ws_dsr) 확인: ${WS_DSR}"
if [ -f "${WS_DSR}/install/setup.bash" ]; then
  echo "      이미 빌드된 ws_dsr 발견 (건너뜀)"
else
  if [ ! -d "${WS_DSR}/src" ] || [ -z "$(ls -A "${WS_DSR}/src" 2>/dev/null || true)" ]; then
    echo "      ahnisinc/cobot_rg2 클론 중 -> ${WS_DSR}/src"
    mkdir -p "${WS_DSR}/src"
    git clone https://github.com/ahnisinc/cobot_rg2.git "${WS_DSR}/src"
  fi
  echo "      ws_dsr 빌드 중..."
  (
    set +u
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
    set -u
    cd "${WS_DSR}"
    colcon build --symlink-install
  )
fi

# 4) hyeopdong-1 Overlay 빌드
echo "[3/4] hyeopdong-1 Overlay 빌드: ${REPO_ROOT}"
(
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "${WS_DSR}/install/setup.bash"
  set -u
  cd "${REPO_ROOT}"
  colcon build --symlink-install --packages-select hyeopdong_interfaces
  colcon build --symlink-install
)

# 사용자 지정 경로가 기본 탐지 경로와 다르면 local.env 안내
echo "[4/4] 세팅 완료!"
echo ""
echo "  ── 바로 실행해 보기 (로봇 없이 Mock 테스트) ──"
if [ -n "${WS_DSR_ARG}" ]; then
  echo "  cd ${REPO_ROOT} && source settings/net/env_local.sh --ws-dsr ${WS_DSR}"
else
  echo "  cd ${REPO_ROOT} && source settings/net/env_local.sh"
fi
echo "  ros2 launch block_control cell_bringup.launch.py mock:=true"
echo ""
echo "  접속: 고객 웹 http://localhost:8610  |  운영자 HMI http://localhost:8609"
