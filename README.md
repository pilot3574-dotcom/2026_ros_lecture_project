# ArmPi FPV 웨어러블 제어 & 자동 Pick-and-Place 프로젝트

Ubuntu 22.04(ROS 2 Humble) 환경에서 웹캠 기반 사람 팔·손 추적(**Mode 1**)과 손가락 숫자 선택 기반 자동 물체 파지(**Mode 2**)를 통합 제어하는 프로젝트입니다.

## 1. 시스템 구성 및 통신 구조

* **제어 PC (Ubuntu 22.04 / ROS 2 Humble):** MediaPipe 팔/손 인식, 모드 전환 관리(ROS 2 Action), 파지 요청 및 중단 제어(ROS 2 Service / Topic), PC 웹캠 및 로봇 손목 카메라 모니터링
* **로봇 제어기 (Raspberry Pi 5 / ROS 1 Noetic Docker):** `rosbridge_websocket` (`192.168.100.2:9090`)을 통한 서보 제어 명령 수신 및 `gesture_pick.py` 기반 색상 인식·역기구학(IK) Pick & Place 실행

```text
[제어 PC: human_tracking.py]
   ├── Mode 1 (TRACKING): 어깨·팔꿈치·손목 추적 -> rosbridge 서보 제어
   └── Mode 2 (AUTO):
         ├── 손가락 1·2·3 (0.7초 유지) -> ROS 2 Service (/armpi/pick_object)
         └── 주먹 0 (0.3초 유지)       -> Topic (/armpi/abort_pick: STOP)
                                                │
[제어 PC: pick_place_node.py] ◄─────────────────┘
   ├── Action (/armpi/set_mode): TRACKING ↔ AUTO 전환 시 즉시 정지 및 REST_HOME_RAD 복귀
   └── Service / Topic 중계 -> rosbridge (/gesture: red/blue/green/cancel)
                                                │
[로봇 Docker: gesture_pick.py] ◄────────────────┘
   ├── LAB 색상 검출 + 역기구학(IK) 접근·파지·배치 및 즉시 취소(cancel)
   └── 인식 결과 영상 발행 (/gesture_pick/image_result/compressed) -> PC 'ArmPi Wrist Camera' 창 표시
```

## 2. 최초 설치 방법 (원클릭 세팅)

반드시 홈 디렉토리 아래 `~/armpi_ros2_ws` 경로로 클론한 뒤 설치 스크립트를 실행합니다.

```bash
cd ~
git clone https://github.com/pilot3574-dotcom/2026_ros_lecture_project.git armpi_ros2_ws
cd ~/armpi_ros2_ws
chmod +x setup_env.sh
./setup_env.sh
source ~/.bashrc
```

*(선택) 로봇(192.168.100.2) SSH 자동 기동을 사용하려면 최초 1회 SSH 키를 등록합니다: `ssh-copy-id pi@192.168.100.2`*

## 3. 실행 및 조작 방법

### ① 원클릭 실행
로봇(`192.168.100.2`)과 이더넷 연결 후 제어 PC 터미널에서 아래 명령어 한 단어만 입력하면 로봇 측 노드 자동 기동과 제어 PC 노드 실행이 한 번에 이루어집니다.

```bash
armpi
```

* 실행 시 제어 PC 웹캠 창(`ArmPi FPV Real Robot Control`)과 로봇 손목 카메라 창(`ArmPi Wrist Camera`)이 함께 열립니다.
* RViz2 로봇 모델 시각화가 필요할 경우: `ros2 launch armpi_fpv_description display.launch.py use_rviz:=true`

### ② 키보드 단축키

| 키 | 기능 |
| :--- | :--- |
| **SPACE** | **[Mode 1]** 실물 로봇 제어 시작(`ARMED`) / 즉시 일시정지(`PAUSED`) |
| **1** | **Mode 1 (`TRACKING`)** 전환 (안전 정지 → 홈 복귀 후 팔 추적 모드 활성화) |
| **2** | **Mode 2 (`AUTO`)** 전환 (안전 정지 → 홈 복귀 후 손가락 숫자 선택 모드 활성화) |
| **H** | 일시정지 후 부팅 기본(대기) 자세(`REST_HOME_RAD`)로 복귀 |
| **0** | 일시정지 후 수직 일자 중립 자세(`0°`)로 이동 |
| **R** | `joint2` 기준 상완 각도 영점 초기화 |
| **ESC** | 프로그램 종료 |

### ③ 모드별 손동작 규칙 (오른손 기준)

* **Mode 1 (`TRACKING`):**
  * 상완 기울기 → `joint2` / 팔꿈치 굽힘 → `joint3` / 손목 꺾임 → `joint4`
  * 손가락 **5개 또는 2개**: 그리퍼 열림 / 손가락 **0개(주먹)**: 그리퍼 닫힘
* **Mode 2 (`AUTO`):**
  * 오른손 손가락 **1**(빨강), **2**(파랑), **3**(초록) 중 하나를 약 **0.7초(20프레임)** 유지하면 해당 색상 물체 자동 파지가 시작됩니다.
  * 대기 중이거나 로봇이 이동하는 도중 **주먹(0)**을 약 **0.3초(8프레임)** 유지하면 **진행 중인 작업이 즉시 중단되고 홈 자세(`REST_HOME_RAD`)로 복귀**하며 선택 잠금이 해제됩니다.

## 4. 디렉토리 구조

```text
~/armpi_ros2_ws/
├── human_tracking.py              # 웹캠 MediaPipe 인식, 손목 카메라 뷰어, ROS 2 클라이언트
├── pick_place_node.py             # ROS 2 Action(모드 전환), Service(파지), Abort 중계 서버
├── run_armpi.sh                   # 로봇 원격 노드 자동 기동 + 제어 PC 통합 런치 스크립트
├── setup_env.sh                   # 가상환경, 빌드, 'armpi' 단축키 자동 설정 스크립트
├── robot_side/
│   └── gesture_pick.py            # 라즈베리파이 Docker(ROS 1) 측 비전 인식·IK 파지·즉시 취소 노드
├── models/                        # MediaPipe Pose / Hand Landmarker 모델 파일
└── src/
    ├── armpi_fpv_description/     # ArmPi FPV URDF, 3D 메쉬, 통합 Launch 파일
    └── armpi_interfaces/          # SetMode.action 및 PickObject.srv 정의 패키지
```