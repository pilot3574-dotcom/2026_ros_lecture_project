# SAFE ARM(ArmPi FPV 활용) 웨어러블 제어 및 자동 Pick-and-Place 프로젝트

## 1. 프로젝트 개요

ArmPi FPV 로봇팔을 대상으로 사람의 팔·손 동작을 추적하는 웨어러블 방식의 로봇 제어 시스템과 손가락 제스처를 이용한 자동 물체 파지 시스템을 통합 구현한 프로젝트입니다.

제어 PC에서는 Ubuntu 22.04 및 ROS 2 Humble을 사용하고, 로봇 측 Raspberry Pi 5에서는 ROS 1 Noetic을 사용합니다. 두 환경은 rosbridge를 통해 통신합니다.

## 2. 시스템 구성

| 구분 | 개발 환경 | 주요 역할 |
|---|---|---|
| 제어 PC | Ubuntu 22.04 / ROS 2 Humble | MediaPipe 인식, 로봇 제어, 모드 관리 |
| 로봇 제어기 | Raspberry Pi 5 / ROS 1 Noetic | 서보 제어, 색상 인식, 자동 파지 |
| 통신 | ROS 1 rosbridge | PC와 로봇 간 명령 및 데이터 전달 |
| 시각화 | RViz2 | URDF 기반 로봇 모델 확인 |

### 통신 구조

```text
[제어 PC: Ubuntu 22.04 / ROS 2 Humble]
                |
        human_tracking.py
                |
        MediaPipe Pose / Hand
                |
       +--------+--------+
       |                 |
   Mode 1              Mode 2
  TRACKING              AUTO
       |                 |
       |           PickObject Service
       |           Abort Topic
       |                 |
       +--------+--------+
                |
        pick_place_node.py
                |
          rosbridge
                |
====================================
       ROS 1 / ROS 2 통신 경계
====================================
                |
       [Raspberry Pi 5]
                |
        gesture_pick.py
                |
        색상 인식 및 IK
                |
        ArmPi FPV 로봇팔
```

## 3. 주요 구현 기능

### Mode 1. MediaPipe 기반 인간 동작 추적

PC 웹캠으로 사용자의 팔과 손을 인식하고, 추출한 관절 정보를 기반으로 로봇팔을 제어합니다.

- MediaPipe Pose를 이용한 어깨 및 팔꿈치 위치 추적
- MediaPipe Hand를 이용한 손목 및 손가락 동작 인식
- 상완, 팔꿈치, 손목 움직임을 로봇 관절에 대응
- 필터링을 통한 관절 떨림 완화
- 손가락 동작에 따른 그리퍼 개폐 제어
- 일시정지 및 안전 자세 복귀 기능

### Mode 2. 손가락 제스처 기반 자동 Pick-and-Place

손가락 숫자로 대상 물체의 색상을 선택하면 로봇 측에서 카메라 영상을 기반으로 물체를 인식하고 자동 파지를 수행합니다.

| 손가락 제스처 | 선택 대상 |
|---|---|
| 1개 | 빨간색 물체 |
| 2개 | 파란색 물체 |
| 3개 | 초록색 물체 |
| 주먹(0개) | 진행 중인 작업 중단 |

주요 구현 기능:

- 로봇 카메라 기반 색상 인식
- LAB 색상 공간을 이용한 물체 검출
- 역기구학(IK)을 이용한 접근 및 파지
- 물체 이동 및 배치 동작
- 작업 취소 및 안전 복귀 처리
- 로봇 손목 카메라 영상의 PC 전송 및 모니터링

### ROS 1 / ROS 2 통합 제어

서로 다른 ROS 버전을 사용하는 PC와 Raspberry Pi 사이의 통신 구조를 구현했습니다.

- ROS 2 Action: 로봇 제어 모드 전환
- ROS 2 Service: 자동 파지 요청
- ROS 2 Topic: 진행 중인 작업 중단
- ROS 1 rosbridge: 실제 로봇 제어 명령 전달

## 4. 개발 환경

### 제어 PC

- Ubuntu 22.04.5 LTS
- ROS 2 Humble
- Python 3.10
- MediaPipe
- OpenCV
- roslibpy

### 로봇 제어기

- Raspberry Pi 5 (8GB)
- Raspberry Pi OS / Debian 12
- Docker
- ROS 1 Noetic
- ArmPi FPV 전용 ROS 패키지

## 5. 설치 및 실행

### 5.1 개발 환경 설치

프로젝트를 `~/armpi_ros2_ws` 경로에 배치한 후 다음 명령을 실행합니다.

```bash
cd ~/armpi_ros2_ws
chmod +x setup_env.sh
./setup_env.sh
source ~/.bashrc
```

설치 스크립트는 다음 작업을 수행합니다.

- Python 가상환경 생성
- MediaPipe 및 OpenCV 등 필수 라이브러리 설치
- ROS 2 워크스페이스 빌드
- 실행 명령어 `safearm` 등록

### 5.2 통합 시스템 실행

실제 로봇과 유선 네트워크로 연결한 후 실행합니다.

```bash
safearm
```

기본 실행 시 다음 기능이 시작됩니다.

- 로봇 측 ROS 1 노드 원격 기동 시도
- ROS 2 Action/Service 서버 실행
- PC 웹캠 기반 인간 동작 추적
- 로봇 손목 카메라 영상 모니터링

※ Raspberry Pi의 SSH 접속 정보 및 로봇 네트워크 설정은 실제 하드웨어 환경에 따라 조정해야 합니다.

### 5.3 RViz2 로봇 모델 시각화

실제 로봇 없이 URDF 모델을 확인하려면 다음 명령을 사용할 수 있습니다.

```bash
source /opt/ros/humble/setup.bash
source ~/armpi_ros2_ws/install/setup.bash

ros2 launch armpi_fpv_description display.launch.py use_rviz:=true
```

## 6. 키보드 조작

| 키 | 기능 |
|---|---|
| SPACE | Mode 1 제어 시작 / 일시정지 |
| 1 | TRACKING 모드 전환 |
| 2 | AUTO 모드 전환 |
| H | 기본 대기 자세 복귀 |
| 0 | 수직 중립 자세 이동 |
| R | 상완 관절 기준 각도 초기화 |
| ESC | 프로그램 종료 |

## 7. 테스트 및 검증

실제 로봇이나 웹캠 없이 주요 제어 로직을 검증할 수 있도록 Mock 기반 자동 테스트 환경을 구성했습니다.

### 테스트 실행

```bash
cd ~/armpi_ros2_ws

colcon build --symlink-install

bash tests/run_tests.sh
```

일부 장시간 테스트를 제외하려면 다음 명령을 사용합니다.

```bash
bash tests/run_tests.sh -m "not slow"
```

특정 테스트만 실행할 수도 있습니다.

```bash
bash tests/run_tests.sh -k abort
```

### 테스트 주요 항목

- ROS 2 Action 기반 모드 전환
- 자동 파지 Service 요청
- 작업 중단 Topic 처리
- ROS 통신 단절 및 종료 상황
- 손가락 개수 및 관절각 계산
- 팔 추적 및 인식 유실 대응
- 카메라 오류 및 키보드 입력 처리
- 실제 로봇 네트워크 연결 차단 검증

테스트 결과는 기본적으로 `/tmp/armpi_tests/`에 저장됩니다.

※ Mock 테스트는 제어 로직과 예외 처리를 검증하기 위한 것으로, 실제 모터 구동이나 물체 파지 성공률을 검증하지는 않습니다.

## 8. 프로젝트 디렉토리

```text
armpi_ros2_ws/
├── README.md
├── .gitignore
├── human_tracking.py
├── human_tracking_win.py
├── pick_place_node.py
├── run_armpi.sh
├── setup_env.sh
│
├── docs/
│   └── ROBOT_CONNECTION_AND_TROUBLESHOOTING.txt
│
├── models/
│   ├── hand_landmarker.task
│   └── pose_landmarker_lite.task
│
├── robot_side/
│   └── gesture_pick.py
│
├── scripts/
│   └── arm_control.py
│
├── tests/
│   ├── README.md
│   ├── helpers.py
│   ├── pytest.ini
│   ├── run_tests.sh
│   ├── test_human_tracking.py
│   ├── test_pick_place_server.py
│   └── mock/
│
└── src/
    ├── armpi_fpv_description/
    │   ├── launch/
    │   ├── meshes/
    │   └── urdf/
    │
    └── armpi_interfaces/
        ├── action/
        └── srv/
```

## 9. 향후 개발 방향

- Gazebo 기반 로봇 시뮬레이션 구현
- ros2_control 기반 제어 구조 확장
- 관절 움직임의 속도 및 가속도 제한 개선
- 자동 Pick-and-Place 동작 안정성 향상
- 실제 로봇과 시뮬레이션 환경 간 제어 구조 통합

## 10. 추가 문서

- [로봇 연결 및 트러블슈팅 안내](docs/ROBOT_CONNECTION_AND_TROUBLESHOOTING.txt)
- [자동 테스트 안내](tests/README.md)
