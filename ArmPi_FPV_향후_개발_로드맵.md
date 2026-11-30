# ArmPi FPV 프로젝트 향후 개발 방향 및 로드맵

> 작성 기준일: 2026-11-29\
> 대상 프로젝트: ArmPi FPV 웨어러블 로봇팔 + 카메라 기반 자동 Pick &
> Place\
> 현재 개발 환경: Ubuntu 22.04 / ROS 2 Humble / Python 3.10\
> 시뮬레이션 목표: Gazebo Sim + RViz2

------------------------------------------------------------------------

## 1. 프로젝트의 최종 목표

현재 개발 중인 사람 팔·손동작 기반 로봇팔 제어를 발전시키고, 같은
로봇팔이 카메라를 이용해 물체를 인식하고 자동으로 집어 옮기는 기능까지
수행하도록 통합한다.

최종적으로 두 가지 운용 모드를 제공한다.

### Mode 1 --- Human Tracking / Wearable Teleoperation

사람의 팔과 손동작을 카메라로 인식해 로봇팔에 반영한다.

-   어깨--팔꿈치 방향으로 로봇 joint2 제어
-   팔꿈치 굽힘으로 로봇 joint3 제어
-   오른손 손가락 제스처로 joint4 및 그리퍼 제어
-   사용자가 움직이는 동안 연속적으로 제어 명령 생성

### Mode 2 --- Vision-based Autonomous Pick & Place

로봇에 장착된 카메라로 물체를 인식하고, 물체의 위치를 계산한 뒤 로봇팔이
자동으로 집어 지정된 위치에 놓는다.

-   카메라 영상 수신
-   물체 종류 및 위치 인식
-   카메라 좌표를 로봇 기준 좌표로 변환
-   접근 및 파지 경로 계획
-   그리퍼로 물체 파지
-   목표 위치로 이동 후 물체 배치
-   성공·실패 결과 및 작업 피드백 제공

두 모드는 서로 다른 입력·인식 알고리즘을 사용하지만, 최종적으로 같은
로봇팔과 관절 제어 계층을 사용하도록 설계한다.

------------------------------------------------------------------------

## 2. 현재 구현 상태와 다음 단계의 차이

현재 프로젝트는 MediaPipe 인식 결과를 바탕으로 ROS 2 `/joint_states`
토픽에 관절값을 발행하고 RViz2에서 움직임을 확인하는 단계다.

현재 방식은 시각화와 초기 알고리즘 검증에는 유용하지만, Gazebo에서 물리
시뮬레이션을 수행하고 실제 관절 컨트롤러를 구동하는 구조와는 구분해야
한다.

### 중요한 설계 원칙

`/joint_states`는 일반적으로 로봇의 **현재 관절 상태를 보고하는 피드백
토픽**이다.

Gazebo에서 관절을 움직일 때는 목표값을 `/joint_states`에 발행하는 대신
다음 구조로 전환한다.

``` text
인식 / 제어 알고리즘
        │
        ▼
관절 목표값 또는 궤적
        │
        ▼
ros2_control Controller
        │
        ▼
Gazebo Sim의 관절 인터페이스
        │
        ▼
로봇 물리 시뮬레이션
        │
        ▼
현재 관절 상태
        │
        ▼
/joint_states
```

따라서 현재 RViz 검증 코드는 보존하되, Gazebo 연동 단계에서는 명령
인터페이스와 상태 피드백을 분리한다.

------------------------------------------------------------------------

## 3. 권장 전체 소프트웨어 아키텍처

``` text
                         사용자
                           │
                           ▼
                  Robot Manager Node
                           │
                 /robot/set_mode
                     (Service)
                           │
                 현재 운용 모드 관리
                    /          \
                   /            \
                  ▼              ▼
              Mode 1           Mode 2
          Human Tracking    Vision Pick & Place
                │                 │
         MediaPipe Pose      Robot Camera
         MediaPipe Hand           │
                │            Object Detection
                │                 │
       Human Pose / Gesture   Object Detections
             (Topic)             (Topic)
                │                 │
                ▼                 ▼
          Target Generator / Task Coordinator
                           │
                  Motion Planning Layer
                           │
                    MoveIt 2 (Mode 2
                  및 계획 기반 이동에 활용)
                           │
                  Trajectory / Gripper
                       Commands
                           │
                           ▼
                    ros2_control
                           │
                           ▼
                       Gazebo Sim
                           │
                   Joint State Feedback
                           │
                           ▼
                         RViz2
```

### 주요 노드의 책임

  노드                       담당 기능
  -------------------------- -----------------------------------------------
  `robot_manager`            현재 모드 관리, 모드 전환 및 초기화 요청 처리
  `human_tracking`           웹캠 영상에서 사람의 팔·손 인식
  `human_target_generator`   사람의 움직임을 로봇 관절 목표값으로 변환
  `robot_camera`             Gazebo 또는 실제 카메라 영상 수신
  `object_detection`         물체 종류와 영상 내 위치 검출
  `object_pose_estimator`    물체의 3차원 위치 추정 및 좌표 변환
  `pick_place_server`        Pick & Place 전체 작업 관리
  `motion_planning`          로봇팔 경로 및 충돌 회피 계획
  `ros2_control`             관절 명령 실행 및 상태 인터페이스 관리

초기에는 일부 기능을 하나의 Python 노드에 두어도 된다. 기능이 안정화되면
책임에 따라 노드를 분리한다.

------------------------------------------------------------------------

## 4. ROS 2 Topic / Service / Action 활용 계획

세 가지 통신 방식을 각각 적합한 작업에 사용한다.

### 4.1 Topic --- 연속 데이터와 상태 전달

Topic은 센서 데이터, 인식 결과, 현재 상태처럼 반복적으로 전달되는
데이터에 사용한다.

  ------------------------------------------------------------------------------
  권장 토픽 이름           데이터                        용도
  ------------------------ ----------------------------- -----------------------
  `/camera/image_raw`      `sensor_msgs/Image`           로봇 카메라 영상

  `/human/pose`            사용자 정의 메시지 또는       사람 팔의 랜드마크·관절
                           적절한 표준 메시지            정보

  `/human/hand_gesture`    사용자 정의 메시지 또는       손가락 개수 및 제스처
                           `std_msgs` 기반 초기 메시지   

  `/object/detections`     `vision_msgs` 계열 메시지     검출된 물체 정보

  `/object/pose`           `geometry_msgs/PoseStamped`   추정한 물체 위치·자세
                           등                            

  `/joint_states`          `sensor_msgs/JointState`      로봇의 현재 관절 상태

  `/tf`, `/tf_static`      TF2                           좌표계 변환

  `/robot/current_mode`    사용자 정의 메시지 또는       현재 운용 모드
                           `std_msgs`                    

  `/pick_place/feedback`   Action feedback 또는 상태     작업 진행 상태
                           Topic                         
  ------------------------------------------------------------------------------

실제 메시지 타입은 구현 시 사용하는 패키지와 데이터 구조에 맞춰
확정한다. 특히 손 제스처와 인식 결과가 복잡해지면 사용자 정의 ROS 2
인터페이스 패키지를 만드는 것이 좋다.

### 4.2 Service --- 짧은 요청과 응답

Service는 요청을 수행할 수 있는지 확인하고 짧은 결과를 반환하는 작업에
사용한다.

  권장 서비스 이름      기능
  --------------------- -----------------------
  `/robot/set_mode`     Mode 1 / Mode 2 전환
  `/robot/home`         로봇팔 초기 자세 요청
  `/gripper/open`       그리퍼 열기 요청
  `/gripper/close`      그리퍼 닫기 요청
  `/simulation/reset`   시뮬레이션 초기화
  `/robot/enable`       제어 활성화 요청
  `/robot/disable`      제어 비활성화 요청

서비스는 빠르게 끝나는 명령에 적합하다. 경로 계획이나 Pick & Place처럼
오래 걸리는 작업 전체를 Service 하나로 처리하지 않는다.

### 4.3 Action --- 오래 걸리는 작업과 진행 피드백

Action은 목표를 보내고, 작업 중 피드백을 받으며, 필요하면 취소할 수 있는
작업에 사용한다.

  -----------------------------------------------------------------------
  Action                              기능
  ----------------------------------- -----------------------------------
  `FollowJointTrajectory`             여러 관절의 시간 기반 궤적 실행

  `GripperCommand`                    그리퍼 목표 위치·힘 등의 명령

  MoveIt 2의 계획·실행 인터페이스     로봇팔 경로 계획 및 실행

  사용자 정의 `PickPlace` Action      물체 선택부터 파지·배치까지 전체
                                      작업
  -----------------------------------------------------------------------

`PickPlace`는 프로젝트 목적에 맞춰 직접 정의할 수 있는 사용자 정의
Action의 예시다.

#### PickPlace Action의 개념적 구성

Goal 예시: - 물체 ID 또는 물체 종류 - 목표 배치 위치 - 필요 시 파지 방향

Feedback 예시: - 물체 접근 중 - 파지 위치 도착 - 그리퍼 작동 중 - 파지
확인 - 배치 위치 이동 중 - 배치 완료

Result 예시: - 성공 여부 - 실패 단계 - 실패 원인 또는 상태 코드

Action 내부에서 MoveIt 2와 관절·그리퍼 컨트롤러를 호출하도록 구성한다.

------------------------------------------------------------------------

## 5. Mode 1 개발 방향 --- 웨어러블 로봇팔 제어

현재 구현한 MediaPipe 기능을 유지하면서, Gazebo 관절 컨트롤러에 연결하는
것이 핵심이다.

### 현재 구현된 기능

-   OpenCV 웹캠 영상 획득 및 좌우 반전
-   MediaPipe Pose Landmarker로 어깨·팔꿈치·손목 인식
-   MediaPipe Hand Landmarker로 손 랜드마크 인식
-   손가락 개수 계산
-   오른손만 제어하도록 handedness 보정 및 필터링
-   joint2 상완 방향 제어
-   joint3 팔꿈치 굽힘 제어
-   joint4 제스처 기반 하강·복귀
-   그리퍼 제스처 기반 열기·닫기
-   제스처 연속 프레임 확인
-   관절 목표값의 부드러운 필터링
-   RViz2에서 동작 확인

### 다음 작업

1.  현재 코드를 기능별로 정리한다.
2.  인식 결과와 관절 목표값 생성 로직을 분리한다.
3.  사람의 포즈·제스처를 Topic으로 전달한다.
4.  제어 노드가 해당 Topic을 구독해 관절 목표를 생성한다.
5.  Gazebo의 ros2_control 관절 컨트롤러에 명령을 전달한다.
6.  실제 관절 상태는 `/joint_states`에서 확인한다.
7.  추적 중 손실·오인식·카메라 연결 해제 상황의 안전 동작을 정한다.

### Mode 1의 통신 배치

  데이터·작업               방식
  ------------------------- --------------------------------------
  사람 포즈·손 제스처       Topic
  현재 로봇 관절 상태       Topic
  모드 전환                 Service
  홈 자세 복귀              Service 또는 궤적 Action
  부드러운 관절 궤적 실행   Action 또는 컨트롤러 명령 인터페이스

사람의 움직임을 매우 빠르게 추종해야 하는 경우에는 매 프레임마다 긴
Action을 새로 보내는 방식보다, 컨트롤러의 명령 인터페이스에 적절한
주기로 목표값을 전달하는 구조가 더 적합할 수 있다. Action은 궤적
실행이나 완료 여부를 관리하는 데 활용한다.

------------------------------------------------------------------------

## 6. Gazebo 및 ros2_control 연동

Gazebo에서 물체를 집고 이동하려면 RViz 시각화뿐 아니라 관절의 물리적
움직임과 접촉·충돌을 시뮬레이션해야 한다.

### 도입 기술

-   Gazebo Sim
-   `ros_gz` / `ros_gz_bridge`
-   `ros2_control`
-   `ros2_controllers`
-   `joint_state_broadcaster`
-   `joint_trajectory_controller`
-   그리퍼에 적합한 컨트롤러
-   URDF 또는 Xacro의 ros2_control 설정

### 권장 구성

1.  ArmPi FPV URDF가 Gazebo에서 로드되는지 확인한다.
2.  관절별 명령·상태 인터페이스를 정의한다.
3.  Gazebo와 ros2_control을 연결한다.
4.  `joint_state_broadcaster`로 현재 관절 상태를 발행한다.
5.  `joint_trajectory_controller`로 팔의 관절 궤적을 실행한다.
6.  그리퍼는 구조에 맞는 컨트롤러로 별도 제어한다.
7.  RViz2와 Gazebo에서 같은 관절 상태가 일치하는지 확인한다.

### 반드시 구분할 항목

-   `/joint_states`: 현재 관절 상태 피드백
-   컨트롤러 명령 인터페이스: 관절 목표 명령
-   `FollowJointTrajectory`: 시간 기반 관절 궤적 실행을 위한 Action
    인터페이스

Gazebo에서 실제 관절을 움직이는 명령 경로를 확인한 뒤 Mode 1과 Mode 2를
연결한다.

------------------------------------------------------------------------

## 7. Mode 2 개발 방향 --- 카메라 기반 자동 Pick & Place

Mode 2는 인식, 좌표 추정, 경로 계획, 파지 및 배치로 나누어 개발한다.

### 7.1 카메라 영상 획득

-   Gazebo에 로봇 카메라 센서를 배치한다.
-   카메라 영상을 ROS 2 Image Topic으로 발행한다.
-   OpenCV로 영상을 확인한다.
-   카메라의 위치와 시야각을 점검한다.

### 7.2 물체 인식

초기에는 단순한 물체 몇 종류로 시작한다.

사용 가능한 기술: - OpenCV 기반 색상·윤곽 검출 - YOLO 등 객체 검출
모델 - `vision_msgs` 계열 메시지

처음부터 복잡한 AI 모델을 도입하기보다 Gazebo에서 구분하기 쉬운 물체로
검출 파이프라인을 검증한다.

### 7.3 3차원 위치 추정

2차원 영상의 픽셀 좌표만으로는 로봇팔이 물체를 정확히 집기 어렵다.

필요한 요소: - 카메라 내부 파라미터 보정 - 카메라와 로봇 베이스 사이의
외부 좌표 관계 - Depth 정보 또는 알려진 평면·물체 크기 등의 깊이 추정
방법 - TF2 좌표 변환 - 물체의 접근 방향과 파지 자세 추정

카메라 좌표계에서 추정한 물체 위치를 로봇 베이스 좌표계로 변환해야 한다.

### 7.4 MoveIt 2 경로 계획

MoveIt 2를 활용해 다음을 처리한다.

-   로봇 모델 및 Planning Group 설정
-   역기구학(IK)
-   목표 자세 설정
-   경로 계획
-   충돌 검사
-   궤적 실행

처음에는 물체를 집는 위치와 놓는 위치를 고정해 경로 계획을 검증한다.
이후 비전에서 계산한 동적 목표 좌표를 연결한다.

### 7.5 Pick & Place 작업 흐름

``` text
PickPlace Action Goal 수신
        │
        ▼
물체 검출 결과 확인
        │
        ▼
물체 좌표 및 파지 자세 계산
        │
        ▼
물체 접근 경로 계획
        │
        ▼
접근 위치로 이동
        │
        ▼
그리퍼 닫기
        │
        ▼
파지 성공 여부 확인
        │
        ▼
목표 배치 위치로 이동
        │
        ▼
그리퍼 열기
        │
        ▼
작업 완료 결과 반환
```

각 단계의 진행 상황은 Action Feedback으로 전달한다. 실패하면 원인을
반환하고, 안전한 정지 또는 복구 동작을 수행한다.

------------------------------------------------------------------------

## 8. 모드 관리와 안전 설계

두 모드가 동시에 관절 명령을 보내면 제어 충돌이 발생할 수 있다.

따라서 `robot_manager`가 현재 활성 모드를 관리하고, 한 시점에 하나의
제어 소스만 관절 명령을 내도록 한다.

### 모드 전환 규칙

-   Mode 1 활성화 시 Mode 2의 Pick & Place 실행을 막는다.
-   Mode 2 실행 중에는 Mode 1의 관절 명령을 무시하거나 비활성화한다.
-   모드 전환 전 현재 동작을 안전하게 정지한다.
-   모드 전환 결과를 Service 응답으로 반환한다.
-   현재 모드는 상태 Topic으로 외부에 알린다.

### 안전 항목

-   관절 위치·속도 제한
-   그리퍼 개폐 범위 제한
-   충돌 검사
-   카메라·센서 입력 손실 대응
-   Action 취소 처리
-   파지 실패 감지
-   컨트롤러 비활성화 및 재활성화 절차
-   비상 정지 개념과 실제 하드웨어 적용 시 안전 회로

Gazebo에서 정상 동작하더라도 실제 하드웨어에서 안전하다는 뜻은 아니다.
실물 적용 전 별도의 속도·힘 제한 및 비상 정지 검증이 필요하다.

------------------------------------------------------------------------

## 9. 단계별 개발 로드맵과 완료 기준

한 번에 모든 기능을 구현하지 않고, 각 단계의 완료 조건을 확인한 뒤 다음
단계로 넘어간다.

  ------------------------------------------------------------------------------
  단계              개발 목표         주요 기술               완료 기준
  ----------------- ----------------- ----------------------- ------------------
  1                 현재 Mode 1 정리  Python, MediaPipe,      기존 추적 및
                                      Topic                   제스처 기능 회귀
                                                              테스트 통과

  2                 Topic/Service     rclpy, ROS 2 Interface  모드 전환과 상태
                    구조 확립                                 전달 성공

  3                 Gazebo 로봇 모델  URDF/Xacro, Gazebo Sim  로봇 모델과 관절이
                    구성                                      정상 로드

  4                 관절 제어 연결    ros2_control,           Gazebo에서 관절
                                      controllers             목표 실행 및 상태
                                                              피드백 확인

  5                 Mode 1 Gazebo     MediaPipe, Topic,       사람 동작으로
                    통합              Controller              Gazebo 로봇팔 제어

  6                 Action 기반 궤적  FollowJointTrajectory   목표 궤적
                    실행                                      실행·피드백·취소
                                                              확인

  7                 로봇 카메라 연결  Gazebo Camera, ROS      카메라 영상 Topic
                                      Image                   수신

  8                 물체 인식         OpenCV 또는 YOLO        지정 물체 검출 및
                                                              결과 발행

  9                 물체 좌표 추정    Calibration, TF2, Depth 로봇 베이스 기준
                                                              물체 좌표 산출

  10                MoveIt 2 설정     MoveIt 2, IK, Planning  고정 목표 위치까지
                                                              충돌 없는 경로
                                                              실행

  11                Pick & Place      Action, MoveIt 2,       물체
                    Action            Gripper Controller      집기·이동·놓기
                                                              작업 완료

  12                Mode 1/2 통합     Robot Manager, Service  모드 전환 및 명령
                                                              충돌 방지

  13                실패·안전 처리    Feedback, Cancel,       실패 및 취소 시
                                      Collision               안전 상태 확보
  ------------------------------------------------------------------------------

### 개발 우선순위

가장 먼저 해야 할 것은 **Gazebo에서 ArmPi FPV의 관절을 ros2_control로
움직이는 것**이다.

이 기반이 마련되면 Mode 1을 Gazebo에 연결하고, 그다음 카메라 인식과
MoveIt 2를 이용해 Mode 2를 개발한다.

------------------------------------------------------------------------

## 10. 초기 패키지 및 워크스페이스 구성 제안

기능이 늘어날 때 다음과 같이 패키지를 나누는 것을 권장한다. 실제
패키지명과 의존성은 구현 시 확정한다.

``` text
armpi_ros2_ws/
└── src/
    ├── armpi_fpv_description/
    │   ├── urdf/
    │   ├── meshes/
    │   ├── launch/
    │   └── config/
    │
    ├── armpi_fpv_bringup/
    │   └── launch/
    │
    ├── armpi_human_tracking/
    │   └── armpi_human_tracking/
    │
    ├── armpi_robot_control/
    │   └── armpi_robot_control/
    │
    ├── armpi_vision/
    │   └── armpi_vision/
    │
    ├── armpi_pick_place/
    │   └── armpi_pick_place/
    │
    ├── armpi_interfaces/
    │   ├── msg/
    │   ├── srv/
    │   └── action/
    │
    └── armpi_moveit_config/
```

### 패키지별 책임

-   `armpi_fpv_description`: URDF, Xacro, mesh, 로봇 모델 설정
-   `armpi_fpv_bringup`: 전체 시스템 실행 Launch
-   `armpi_human_tracking`: MediaPipe 사람·손 인식
-   `armpi_robot_control`: 모드 관리 및 관절 제어
-   `armpi_vision`: 카메라 영상 및 물체 검출·좌표 추정
-   `armpi_pick_place`: Pick & Place Action Server
-   `armpi_interfaces`: 프로젝트 전용 Message, Service, Action 정의
-   `armpi_moveit_config`: MoveIt 2 설정

처음부터 모든 패키지를 생성하지 않는다. 기능이 분리될 시점에 하나씩
추가한다.

------------------------------------------------------------------------

## 11. 추천 학습 순서

프로젝트 구현과 함께 아래 기술을 순서대로 학습하면 좋다.

1.  ROS 2 Topic / Publisher / Subscriber
2.  ROS 2 Service / Client / Server
3.  ROS 2 Action / Goal / Feedback / Result / Cancel
4.  Custom Message / Service / Action 인터페이스
5.  URDF와 Xacro
6.  ros2_control 및 ros2_controllers
7.  Gazebo Sim과 ROS-Gazebo 연동
8.  TF2와 좌표계 변환
9.  MoveIt 2 및 역기구학
10. 카메라 Calibration과 3차원 위치 추정
11. 객체 검출과 Pick & Place
12. 통합 테스트와 안전 설계

------------------------------------------------------------------------

## 12. 다음 개발 세션에서 시작할 작업

현재 프로젝트 상태에서 가장 적절한 다음 작업은 아래와 같다.

### 첫 번째 작업: 현재 Mode 1을 보존

-   기존 `human_tracking.py`를 백업한다.
-   joint2·joint3·joint4·그리퍼의 현재 동작을 기록한다.
-   기존 RViz 실행 환경을 정상 상태로 유지한다.

### 두 번째 작업: Gazebo 제어 기반 조사 및 구성

-   현재 ArmPi FPV URDF가 Gazebo에서 정상 로드되는지 확인한다.
-   Gazebo Sim 버전과 ROS 2 Humble용 연동 패키지 호환성을 확인한다.
-   URDF/Xacro에 ros2_control 설정을 추가한다.
-   관절 명령 인터페이스와 상태 인터페이스를 정의한다.
-   컨트롤러를 실행하고 단일 관절부터 움직여 본다.

### 세 번째 작업: Topic / Service / Action 실습

기능을 작게 나누어 구현한다.

-   Topic: 테스트용 관절 목표 또는 센서 데이터 전달
-   Service: 로봇 모드 전환 및 홈 자세 요청
-   Action: 여러 관절의 궤적 실행과 피드백 확인

이후 이 실습 코드를 실제 프로젝트 노드에 통합한다.

------------------------------------------------------------------------

## 13. 다음 대화에서 이어갈 때 제공할 핵심 요약

``` text
프로젝트: ArmPi FPV 웨어러블 로봇팔 + 자동 Pick & Place

현재 환경:
- Ubuntu 22.04
- ROS 2 Humble
- Python 3.10
- Workspace: ~/armpi_ros2_ws
- URDF: armpi_fpv_description/urdf/armpi_fpv.urdf
- Main: ~/armpi_ros2_ws/human_tracking.py
- MediaPipe 가상환경: ~/mediapipe_env

현재 구현:
- MediaPipe Pose로 어깨·팔꿈치·손목 추적
- MediaPipe Hand로 손가락 개수 인식
- 오른손 제스처로 joint4 및 그리퍼 제어
- joint2·joint3 추적
- ROS 2 /joint_states 발행
- RViz2에서 시뮬레이션 확인

현재 통신:
- Topic 사용 중
- Service 미구현
- Action 미구현

최종 목표:
- Mode 1: 사람 팔·손동작 기반 웨어러블 제어
- Mode 2: 로봇 카메라 기반 자동 Pick & Place
- Gazebo Sim에서 물체 파지·이동·배치 시뮬레이션
- Topic, Service, Action 모두 실제 기능에 활용

권장 개발 순서:
1. 기존 Mode 1 보존 및 코드 정리
2. Robot Manager와 Mode 전환 Service
3. Gazebo + ros2_control 관절 제어
4. Mode 1 Gazebo 연동
5. FollowJointTrajectory Action
6. 로봇 카메라 및 객체 인식
7. TF2와 3차원 물체 좌표 추정
8. MoveIt 2 경로 계획
9. Pick & Place Action
10. Mode 1/2 통합 및 안전 처리

주의:
- /joint_states는 상태 피드백용으로 사용하고,
  Gazebo 관절 명령은 ros2_control 컨트롤러를 통해 전달한다.
- 기존 joint2·joint3의 검증된 계산과 부호를 함부로 변경하지 않는다.
- 실제 코드와 환경을 확인한 뒤 한 단계씩 진행한다.
- Gazebo/ROS 연동 패키지 버전 호환성을 확인하고 설치한다.
```

------------------------------------------------------------------------

## 14. 설계 원칙

-   **Topic:** 지속적으로 흐르는 데이터
-   **Service:** 짧은 요청과 응답
-   **Action:** 오래 걸리는 작업과 진행 피드백
-   **Robot Manager:** 현재 모드와 제어 권한 관리
-   **ros2_control:** Gazebo 및 실제 로봇의 관절 명령 실행
-   **MoveIt 2:** 경로 계획과 충돌 검사
-   **TF2:** 카메라·로봇·물체 좌표계 연결

세 가지 ROS 2 통신 방식을 단순히 사용했다는 데 그치지 않고, 각 방식이
필요한 이유와 시스템에서 맡은 역할을 명확하게 보여주는 것을 프로젝트의
목표로 한다.
