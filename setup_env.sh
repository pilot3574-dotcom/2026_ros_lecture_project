#!/usr/bin/env bash
set -e

python3 -m venv ~/mediapipe_env
~/mediapipe_env/bin/pip install --upgrade pip
~/mediapipe_env/bin/pip install "numpy<2.0" mediapipe opencv-python roslibpy

source /opt/ros/humble/setup.bash
cd ~/armpi_ros2_ws
colcon build --symlink-install

ALIAS_CMD="alias armpi='source /opt/ros/humble/setup.bash && source ~/armpi_ros2_ws/install/setup.bash && ros2 launch armpi_fpv_description display.launch.py'"
grep -qxF "$ALIAS_CMD" ~/.bashrc || echo "$ALIAS_CMD" >> ~/.bashrc
echo "설치 완료! 새 터미널에서 'armpi'를 입력하세요."
