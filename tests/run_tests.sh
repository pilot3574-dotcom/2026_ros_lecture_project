#!/usr/bin/env bash
# ArmPi FPV 자동 테스트 실행기 (실제 로봇 없이 Mock 로봇으로만 동작)
#   bash tests/run_tests.sh            # 전체 (약 3~4분, 60초 타임아웃 테스트 포함)
#   bash tests/run_tests.sh -m "not slow"   # 느린 테스트 제외
#   bash tests/run_tests.sh -k abort   # 이름에 abort 가 들어간 테스트만
# 필요: ROS2 Humble, colcon build 완료, ~/mediapipe_env (setup_env.sh 로 생성)
#       다른 가상환경을 쓰면  ARMPI_VENV_PY=/경로/python3  로 지정
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$REPO/install/setup.bash"
export ROS_LOCALHOST_ONLY=1
cd "$REPO/tests"
exec python3 -m pytest -v -p no:cacheprovider "$@"
