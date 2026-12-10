#!/usr/bin/env bash
set -e

echo "=== 1. Python 가상환경(~/mediapipe_env) 및 필수 라이브러리 설치 ==="
python3 -m venv ~/mediapipe_env
~/mediapipe_env/bin/pip install --upgrade pip
~/mediapipe_env/bin/pip install "numpy<2.0" mediapipe opencv-python roslibpy

echo "=== 2. ROS 2 워크스페이스 빌드 ==="
source /opt/ros/humble/setup.bash
cd ~/armpi_ros2_ws
colcon build --symlink-install

echo "=== 3. 'safearm' 실행 단축키(~/.bashrc) 등록 ==="
chmod +x ~/armpi_ros2_ws/run_armpi.sh
sed -i '/alias safearm=/d' ~/.bashrc
echo "alias safearm='bash ~/armpi_ros2_ws/run_armpi.sh'" >> ~/.bashrc

echo "=== 설치 완료! ==="
echo "새 터미널을 열거나 'source ~/.bashrc' 입력 후 'safearm' 명령으로 실행하세요."
