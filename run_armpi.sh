#!/usr/bin/env bash
set -e

echo "=== 1. 로봇(192.168.100.2) 노드 확인 및 자동 기동 ==="
if ssh -o BatchMode=yes -o ConnectTimeout=3 pi@192.168.100.2 "docker exec -d -u ubuntu armpi_fpv bash /home/ubuntu/start_robot_nodes.sh"; then
    sleep 3
else
    echo "[경고] 로봇 SSH 자동 기동 건너뜀 (연결 또는 컨테이너 상태 확인)"
fi

echo "=== 2. 제어 PC ROS 2 통합 시스템 실행 ==="
source /opt/ros/humble/setup.bash
source ~/armpi_ros2_ws/install/setup.bash
ros2 launch armpi_fpv_description display.launch.py
