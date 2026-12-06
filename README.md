# ArmPi FPV 웨어러블 제어 & 자동 Pick-and-Place 프로젝트

Ubuntu 22.04(ROS 2 Humble) 환경에서 웹캠 기반 사람 팔·손 추적(**Mode 1**)과 손가락 숫자 선택 기반 자동 물체 파지(**Mode 2**)를 통합 제어하는 프로젝트입니다.

---

## 1. 시스템 구성 및 통신 구조

* **제어 PC (Ubuntu 22.04 / ROS 2 Humble):** MediaPipe 인식, 모드 전환 관리(ROS 2 Action), 파지 작업 스케줄링(ROS 2 Service)
* **로봇 제어기 (Raspberry Pi 5 / ROS 1 Noetic Docker):** `rosbridge_websocket` (`192.168.100.2:9090`)을 통해 서보 명령(`/joint*_controller/command_duration`) 수신 및 로봇 카메라(`/usb_cam/image_raw/compressed`) 송신

```text
[웹캠 + MediaPipe (human_tracking.py)]
   ├── Mode 1 (TRACKING): 어깨·팔꿈치·손목 실시간 추적 -> rosbridge 서보 제어
   └── Mode 2 (AUTO): 손가락 1·2·3 인식 -> ROS 2 Service (/armpi/pick_object)
                                                │
[ROS 2 Action & Service 서버 (pick_place_node.py)] ◄──┘
   ├── Action (/armpi/set_mode): TRACKING ↔ AUTO 전환 시 즉시 정지 및 홈 자세(REST_HOME_RAD) 복귀
   └── Service (/armpi/pick_object): 1→red, 2→blue, 3→green 으로 변환해 로봇에 전달
                                                │  rosbridge Topic
                                                ▼  /gesture  ("red"/"blue"/"green"/"cancel")
[로봇 Docker ROS1: robot_side/gesture_pick.py]
   ├── 손목 카메라 LAB 색 인식 → 좌표 계산 → IK → 집기 → place_position에 놓기
   └── /gesture_pick/status 로 결과 회신 ("done:<색>", "failed:<색>", "canceled" ...)
```

---

## 2. 최초 설치 방법 (원클릭 세팅)

반드시 홈 디렉토리 아래 **`~/armpi_ros2_ws`** 경로로 클론한 뒤 설치 스크립트를 실행해 주세요.

```bash
cd ~
git clone [https://github.com/pilot3574-dotcom/2026_ros_lecture_project.git](https://github.com/pilot3574-dotcom/2026_ros_lecture_project.git) armpi_ros2_ws
cd ~/armpi_ros2_ws
chmod +x setup_env.sh
./setup_env.sh
source ~/.bashrc
```

---

## 3. 실행 및 조작 방법

### ① 라즈베리파이(로봇) 측 확인
유선 이더넷(`192.168.100.2`) 연결 후, 로봇 내부 Docker(`armpi_fpv`)에서 `rosbridge_websocket` 및 `usb_cam` 노드가 실행 중인지 확인합니다.

**Mode 2(AUTO)를 쓰려면** 로봇 컨테이너 안에서 자동 파지 노드도 실행합니다.
```bash
# 제어 PC에서 로봇으로 파일 복사 (최초 1회 또는 수정 시)
scp robot_side/gesture_pick.py <로봇계정>@192.168.100.2:~/
# 로봇(Pi)에서 컨테이너로 복사 후 실행 (Hiwonder 워크스페이스가 source된 상태여야 함)
docker cp ~/gesture_pick.py armpi_fpv:/home/ubuntu/gesture_pick.py
docker exec -it armpi_fpv bash
python3 /home/ubuntu/gesture_pick.py
```
* 실행 직후 로봇팔이 자체 대기 자세로 한 번 움직입니다.
* 놓을 위치는 `gesture_pick.py` 상단 `place_position`(m 단위)에서 바꿉니다.
* 단독 테스트: 컨테이너 안에서 `rostopic pub -1 /gesture std_msgs/String "data: 'red'"`

### ② 제어 PC 실행
터미널에 아래 명령어 한 단어만 입력하면 Action/Service 서버와 웹캠 제어 창이 동시에 실행됩니다.
```bash
armpi
```
*(RViz2 로봇 모델 시각화가 함께 필요할 경우: `ros2 launch armpi_fpv_description display.launch.py use_rviz:=true`)*

### ③ 키보드 단축키
| 키 | 기능 |
| :---: | :--- |
| **`SPACE`** | **[Mode 1]** 실물 로봇 제어 시작(`ARMED`) / 즉시 일시정지(`PAUSED`) |
| **`1`** | **Mode 1 (`TRACKING`)** 전환 (안전 정지 → 홈 복귀 후 팔 추적 모드 활성화) |
| **`2`** | **Mode 2 (`AUTO`)** 전환 (안전 정지 → 홈 복귀 후 손가락 숫자 선택 모드 활성화) |
| **`H`** | 일시정지 후 부팅 기본(대기) 자세(`REST_HOME_RAD`)로 복귀 |
| **`0`** | 일시정지 후 수직 일자 중립 자세(`0°`)로 이동 |
| **`R`** | `joint2` 기준 상완 각도 영점 초기화 |
| **`ESC`** | 프로그램 종료 |

### ④ 모드별 손동작 규칙 (오른손 기준)
* **Mode 1 (`TRACKING`):**
  * 상완 기울기 → `joint2` / 팔꿈치 굽힘 → `joint3` / 손목 꺾임 → `joint4`
  * 손가락 **5개 또는 2개**: 그리퍼 열림 / 손가락 **0개(주먹)**: 그리퍼 닫힘
* **Mode 2 (`AUTO`):**
  * 오른손 손가락 **`1`**, **`2`**, **`3`** 중 하나를 약 **0.7초(20프레임)** 유지하면 해당 번호 물체 파지 요청이 1회 전송됩니다.
  * 중복 실행 방지를 위해 작업 후 잠금이 걸리며, **주먹(`0`)**을 쥐면 다음 선택이 가능하도록 잠금이 해제됩니다.

---

## 4. 팀원 개발 가이드 (Mode 2 비전 및 Pick & Place 구현)

> **현재 구현:** 아래 두 작업 영역은 `robot_side/gesture_pick.py`(로봇 쪽 ROS1 노드)와 연결하는 방식으로 채워져 있습니다.
> PC는 색 이름만 보내고 결과(`/gesture_pick/status`)를 기다리며, 60초 안에 완료되지 않으면 `cancel`을 보냅니다.
> 작업이 끝나면 `REST_HOME_RAD`로 복귀합니다.

`pick_place_node.py` 파일 내부에 표시된 두 곳의 작업 영역을 수정하면 됩니다.

1. **`PickPlaceServer.__init__` (`[팀원 작업 영역 1]`):**
   * `self.ros_client`를 사용해 `/usb_cam/image_raw/compressed` 토픽을 구독하고 최신 프레임을 저장합니다.
2. **`PickPlaceServer.execute_pick_and_place(self, object_id)` (`[팀원 작업 영역 2]`):**
   * 전달받은 `object_id` (`1`, `2`, `3`)에 해당하는 색상을 OpenCV로 검출합니다.
   * 검출 좌표를 바탕으로 `self.send_pose_rad(pose_dict, duration=1.5)`를 호출해 **접근 → 그리퍼 열기 → 파지 → 목표 지점 배치 → `REST_HOME_RAD` 복귀** 시퀀스를 작성합니다.

---

## 5. 디렉토리 구조

```text
~/armpi_ros2_ws/
├── human_tracking.py              # 웹캠 MediaPipe 인식 및 ROS 2 Action/Service 클라이언트
├── pick_place_node.py             # ROS 2 Action(모드 전환) & Service(자동 파지) 서버
├── setup_env.sh                   # 가상환경, 빌드, 'armpi' 단축키 자동 설정 스크립트
├── robot_side/
│   └── gesture_pick.py            # [로봇 Docker ROS1] 색 블록 인식·집기·놓기 노드 (Mode 2)
├── models/                        # MediaPipe Pose / Hand Landmarker 모델 파일
└── src/
    ├── armpi_fpv_description/     # ArmPi FPV URDF, 3D 메쉬, 통합 Launch 파일
    └── armpi_interfaces/          # SetMode.action 및 PickObject.srv 정의 패키지
```
