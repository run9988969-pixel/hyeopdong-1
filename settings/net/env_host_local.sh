#!/usr/bin/env bash
# 메인 PC(로봇 유선 직결 호스트) 전용 로컬 DDS 격리 환경 설정
# 사용법: source settings/net/env_host_local.sh

unset ROS_DISCOVERY_SERVER
unset ROS_SUPER_CLIENT
unset FASTRTPS_DEFAULT_PROFILES_FILE
unset FASTDDS_DEFAULT_PROFILES_FILE

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

echo "[hyeopdong-1] 로컬 DDS 격리 적용 완료 (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)"
echo "  - 외부 PC에서 /dsr01/* ROS 토픽·서비스 직접 접근이 차단됩니다."
echo "  - 외부 제어 및 단위테스트는 메인 PC 웹 관문(:8609)의 GatewayClient HTTP API를 사용하세요."
