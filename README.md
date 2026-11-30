# 2026 ROS Lecture Project
## ArmPi FPV - Human Motion Tracking & Robotic Arm Control

ROS 2 기반의 ArmPi FPV 로봇팔 제어 프로젝트입니다.

MediaPipe를 이용해 사람의 팔과 손가락 움직임을 인식하고,
이를 ROS 2를 통해 로봇팔 관절 제어에 반영하는 것을 목표로 합니다.

## 1. Project Overview

### Mode 1. Human Motion Tracking (구현 중)
- 웹캠 기반 사람 자세 인식
- MediaPipe Pose를 이용한 어깨 및 팔꿈치 추적
- MediaPipe Hand를 이용한 손가락 인식
- ROS 2 JointState를 통한 관절 상태 전달
- RViz2 로봇팔 시각화

### Mode 2. Autonomous Pick & Place (향후 개발)
- 로봇 카메라 기반 물체 인식
- 물체 위치 추정 및 좌표 변환
- Gazebo 시뮬레이션
- 로봇팔 물체 파지 및 이동

## 2. Development Environment

| Component | Version |
|---|---|
| OS | Ubuntu 22.04 |
| ROS 2 | Humble |
| Python | 3.10.12 |
| MediaPipe | 1.2.3 |
| OpenCV | 5.1.0.95 |
| Robot | ArmPi FPV |

팀 개발 환경은 ROS 2 Humble을 기준으로 통일하는 것을 권장합니다.

## 3. Project Structure

- models/: MediaPipe 인식 모델
- scripts/: 로봇팔 제어 스크립트
- src/armpi_fpv_description/: URDF, Mesh, ROS 2 패키지
- human_tracking.py: 인간 동작 추적 메인 프로그램
- hand_test.py: 손 인식 테스트
- pose_test.py: 자세 인식 테스트
- requirements.txt: Python 패키지 의존성
- ArmPi_FPV_프로젝트_개발기록.md: 개발 기록
- ArmPi_FPV_향후_개발_로드맵.md: 향후 개발 계획

## 4. Installation

### 4.1 ROS 2 Humble

Ubuntu 22.04 환경에 ROS 2 Humble을 설치합니다.

공식 설치 문서:
https://docs.ros.org/en/humble/Installation.html

### 4.2 Clone Repository

    git clone https://github.com/pilot3574-dotcom/2026_ros_lecture_project.git
    cd 2026_ros_lecture_project

### 4.3 Install ROS Dependencies

    sudo apt update
    sudo apt install ros-humble-robot-state-publisher ros-humble-joint-state-publisher ros-humble-joint-state-publisher-gui ros-humble-rviz2 ros-humble-xacro python3-colcon-common-extensions

### 4.4 Python Environment

    python3 -m venv --system-site-packages ~/mediapipe_env
    source ~/mediapipe_env/bin/activate
    python -m pip install --upgrade pip
    python -m pip install -r requirements.txt

## 5. Build

    source /opt/ros/humble/setup.bash
    colcon build --symlink-install
    source install/setup.bash

## 6. Execution

### Terminal 1: RViz2

    source /opt/ros/humble/setup.bash
    source install/setup.bash
    ros2 launch armpi_fpv_description display.launch.py

### Terminal 2: Human Motion Tracking

    source /opt/ros/humble/setup.bash
    source install/setup.bash
    source ~/mediapipe_env/bin/activate
    python3 human_tracking.py

ESC 키를 누르면 웹캠 프로그램이 종료됩니다.

주의: /joint_states를 발행하는 다른 노드를 동시에 실행하지 않도록 합니다.

## 7. ROS 2 Communication

| Communication | Usage |
|---|---|
| Topic | 관절 상태 및 인식 데이터 |
| Service | 모드 변경, 초기 자세 설정 |
| Action | 관절 궤적 및 Pick & Place 작업 |

현재 구현은 JointState Topic을 사용합니다.
Service와 Action은 향후 개발 예정입니다.

## 8. Development Roadmap

1. Human Motion Tracking
2. 손가락 제스처 기반 그리퍼 제어
3. ROS 2 Robot Manager 및 모드 전환
4. Gazebo 시뮬레이션
5. ros2_control 관절 제어
6. FollowJointTrajectory Action
7. 카메라 기반 물체 인식
8. TF2 좌표 변환
9. MoveIt 2 경로 계획
10. Pick & Place 구현

## 9. Documentation

- ArmPi_FPV_프로젝트_개발기록.md
- ArmPi_FPV_향후_개발_로드맵.md

## 10. Repository

https://github.com/pilot3574-dotcom/2026_ros_lecture_project
