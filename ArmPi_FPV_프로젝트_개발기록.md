# ArmPi FPV 웨어러블 로봇팔 프로젝트 개발 기록

> 작성일: 2026-11-29\
> 개발 환경: Ubuntu 22.04 / ROS 2 Humble / Python 3.10\
> 문서 목적: 현재까지 구현한 기능, 기술 구성, 시행착오, 실행 방법을 다음
> 개발 단계에서 이어서 사용할 수 있도록 정리

------------------------------------------------------------------------

## 1. 프로젝트 개요

MediaPipe를 이용해 카메라로 사람의 팔과 손동작을 인식하고, 그 결과를 ROS
2를 통해 ArmPi FPV 로봇팔의 관절 명령으로 전달하는 프로젝트다.

프로젝트의 방향은 일반적인 로봇팔 원격조작이 아니라 **사람의 팔·손동작을
이용한 웨어러블 로봇팔 제어**다.

현재는 실제 하드웨어가 아닌 **RViz 시뮬레이션 환경**에서 관절 움직임을
확인하고 있다.

### 현재 목표 동작

  사람의 움직임                     로봇 동작
  --------------------------------- -------------------------------
  어깨에서 팔꿈치까지의 방향 변화   joint2 회전
  팔꿈치 굽힘 정도 변화             joint3 회전
  오른손 손가락 5개 펼침            joint4 기본 위치, 그리퍼 열림
  오른손 손가락 2개 펼침            joint4 하강, 그리퍼 열림 유지
  오른손 주먹(손가락 0개)           joint4 하강 유지, 그리퍼 닫힘

손가락 상태가 다시 0개 → 2개로 바뀌면 그리퍼가 열리고, 2개 → 5개로
바뀌면 joint4가 기본 위치로 돌아오는 구조다.

현재 joint1은 웨어러블 개념에서 사용하지 않으며 0으로 고정한다. joint5도
현재 0으로 고정한다.

------------------------------------------------------------------------

## 2. 개발 환경 및 프로젝트 경로

### 하드웨어 / 운영체제

-   노트북: MSI Sword 17
-   CPU: Intel Core i7-11800
-   GPU: NVIDIA RTX 3060
-   RAM: 16 GB
-   운영체제: Ubuntu 22.04
-   ROS 2 배포판: **Humble**
-   Python: 3.10.12

### 주요 소프트웨어 및 라이브러리

  기술                        사용 목적
  --------------------------- -----------------------------------------
  ROS 2 Humble                로봇 관절 명령 전달 및 로봇 상태 관리
  RViz2                       로봇팔의 관절 움직임 시각화
  URDF                        ArmPi FPV 로봇의 링크·관절 구조 정의
  robot_state_publisher       URDF와 JointState를 이용해 TF 변환 발행
  Python                      인식 및 제어 로직 구현
  OpenCV                      웹캠 영상 획득, 좌우 반전, 화면 출력
  MediaPipe Tasks API         사람의 포즈 및 손 랜드마크 인식
  MediaPipe Pose Landmarker   어깨·팔꿈치·손목 위치 추출
  MediaPipe Hand Landmarker   손가락 랜드마크 및 손 좌우 판별
  sensor_msgs/JointState      ROS 2 관절 위치 명령 전달

### 주요 경로

``` text
~/armpi_ros2_ws/
├── src/
│   └── armpi_fpv_description/
│       ├── urdf/
│       │   └── armpi_fpv.urdf
│       └── launch/
│           └── display.launch.py
├── models/
│   ├── pose_landmarker_lite.task
│   └── hand_landmarker.task
└── human_tracking.py
```

MediaPipe 가상환경:

``` text
~/mediapipe_env
```

ROS 2 워크스페이스:

``` text
~/armpi_ros2_ws
```

------------------------------------------------------------------------

## 3. 전체 시스템 구성 및 통신 방식

현재 시스템은 카메라 인식 프로그램이 ROS 2의 `/joint_states` 토픽으로
관절값을 발행하는 구조다.

``` text
웹캠
  │
  ▼
OpenCV
  │ 영상 프레임 획득 및 좌우 반전
  ▼
MediaPipe Tasks API
  ├── Pose Landmarker
  │     └── 어깨 / 팔꿈치 / 손목 좌표
  │
  └── Hand Landmarker
        └── 손가락 개수 / 손 좌우 판별
  │
  ▼
Python 제어 로직
  ├── joint2 계산
  ├── joint3 계산
  ├── 손 제스처 상태 판별
  ├── joint4 목표각 설정
  ├── 그리퍼 목표각 설정
  └── 각도 필터링
  │
  ▼
ROS 2 Publisher
  │ sensor_msgs/msg/JointState
  │ Topic: /joint_states
  ▼
robot_state_publisher
  │ URDF 기반 링크 및 관절 변환 계산
  ▼
/tf
  │
  ▼
RViz2
  └── 로봇팔 시각화
```

### 사용 중인 ROS 2 통신

-   토픽: `/joint_states`
-   메시지 타입: `sensor_msgs/msg/JointState`
-   발행 주체: `human_tracking.py`의 ROS 2 Publisher
-   구독 및 TF 계산: `robot_state_publisher`
-   시각화: RViz2

`JointState` 메시지의 `name` 배열과 `position` 배열은 같은 순서로
대응해야 한다.

현재 사용 중인 관절 이름 배열:

``` python
joint_names = [
    'joint1',
    'joint2',
    'joint3',
    'joint4',
    'joint5',
    'r_joint'
]
```

현재 발행 함수의 핵심 구조:

``` python
def publish_joint(joint2_angle, joint3_angle,
                  joint4_angle=0.0, gripper_angle=0.0):

    msg = JointState()
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.name = joint_names

    msg.position = [
        0.0,                              # joint1
        math.radians(-joint2_angle),     # joint2
        math.radians(-joint3_angle),     # joint3
        math.radians(joint4_angle),      # joint4
        0.0,                              # joint5
        math.radians(gripper_angle)      # r_joint
    ]

    publisher.publish(msg)
```

각도 계산은 도(degree) 단위로 진행하고, ROS 메시지에 넣을 때 라디안으로
변환한다.

------------------------------------------------------------------------

## 4. URDF 관절 구조 확인 결과

URDF 파일:

``` text
~/armpi_ros2_ws/src/armpi_fpv_description/urdf/armpi_fpv.urdf
```

확인한 주요 관절:

  관절     부모 링크   자식 링크   타입       축      제한
  -------- ----------- ----------- ---------- ------- -------------------
  joint1   base_link   link1       revolute   0 0 1   -2.09 \~ 2.09 rad
  joint2   link1       link2       revolute   1 0 0   -1.57 \~ 1.57 rad
  joint3   link2       link3       revolute   1 0 0   -2.09 \~ 2.09 rad
  joint4   link3       link4       revolute   1 0 0   -2.09 \~ 2.09 rad
  joint5   link4       link5       revolute   0 0 1   -2.09 \~ 2.09 rad

그리퍼 기준 관절:

-   `r_joint`: revolute, 축 `0 0 -1`, 제한 -1.57 \~ 1.57 rad
-   `r_in_joint`: `r_joint`를 multiplier 1로 따라감
-   `r_out_joint`: `r_joint`를 multiplier 1로 따라감
-   `l_joint`: `r_joint`를 multiplier -1로 따라감
-   `l_in_joint`: `r_joint`를 multiplier -1로 따라감
-   `l_out_joint`: `r_joint`를 multiplier 1로 따라감

그리퍼의 나머지 관절은 URDF의 `<mimic>` 설정으로 기준 관절을 따라가도록
정의되어 있다. 따라서 현재 제어 코드에서는 기준 관절인 `r_joint`만
JointState에 포함해 명령한다.

> 주의: 관절의 축 방향만으로 실제 화면에서 열리는 방향이나 팔이 내려가는
> 방향을 확정할 수 없다. 실제 RViz 움직임으로 부호를 검증해야 한다.

------------------------------------------------------------------------

## 5. 사람 팔 동작 인식

### 5.1 Pose Landmarker

MediaPipe Pose Landmarker에서 사용하는 주요 랜드마크 인덱스:

  신체 부위         랜드마크 인덱스
  --------------- -----------------
  오른쪽 어깨                    11
  왼쪽 어깨                      12
  오른쪽 팔꿈치                  13
  왼쪽 팔꿈치                    14
  오른쪽 손목                    15
  왼쪽 손목                      16

현재 포즈 계산은 오른쪽 어깨(11), 오른쪽 팔꿈치(13), 오른쪽 손목(15)을
기준으로 한다.

### 5.2 joint2: 상완 방향

-   어깨에서 팔꿈치로 향하는 벡터를 이용한다.
-   `atan2()`로 상완의 방향각을 계산한다.
-   프로그램 시작 시 기준 방향각을 저장한다.
-   현재 각도와 기준 각도의 차이를 이용해 상대 각도를 계산한다.
-   목표값을 제한하고 필터링한 뒤 joint2로 발행한다.

현재 확인된 방향 보정:

``` python
math.radians(-joint2_angle)
```

즉, joint2에는 계산한 각도의 음수 부호를 적용한다.

### 5.3 joint3: 팔꿈치 굽힘

-   어깨, 팔꿈치, 손목 세 점으로 팔꿈치 각도를 계산한다.
-   `calculate_angle()` 함수로 각도를 구한다.
-   사람의 팔꿈치 각도를 로봇 joint3의 목표 범위로 변환한다.
-   현재 확인된 방향 보정:

``` python
math.radians(-joint3_angle)
```

joint2와 joint3는 실제 RViz에서 움직임을 확인했으며, 현재 방향 보정
상태가 정상 작동하는 것을 확인했다.

------------------------------------------------------------------------

## 6. 손 인식 및 제스처 제어

### 6.1 Hand Landmarker

MediaPipe Hand Landmarker를 사용한다.

손가락 개수는 `count_fingers(landmarks)` 함수에서 계산한다.

현재 구현 방식:

-   엄지: 엄지 끝점과 손바닥 기준점 사이의 거리를 손바닥 너비와 비교
-   나머지 네 손가락: 손끝 랜드마크와 PIP 관절의 y좌표를 비교
-   펼쳐진 것으로 판정된 손가락 수를 반환

반환값은 0\~5다.

### 6.2 오른손만 제어하도록 좌우 판별

실제 오른손을 카메라에 보여줬을 때 MediaPipe 화면 표시가 `Left`로 나오는
현상을 확인했다.

따라서 MediaPipe의 좌우 판별 결과를 제어용으로 뒤집어 사용한다.

``` python
raw_handedness = hand_result.handedness[i][0].category_name

handedness = "Right" if raw_handedness == "Left" else "Left"
```

제어는 오른손만 허용한다.

``` python
if handedness == "Right":
    update_gesture(fingers)
```

화면 표시에는 다음과 같이 좌우 구분과 손가락 수를 표시할 수 있다.

``` python
f"{handedness}: {fingers}"
```

중요한 점은 **왼손의 손가락 개수가 제어 상태를 덮어쓰지 않도록
`update_gesture()` 호출을 오른손 조건 안에 두는 것**이다.

카메라 프레임은 다음 코드로 좌우 반전한다.

``` python
frame = cv2.flip(frame, 1)
```

화면 반전과 MediaPipe handedness 결과를 혼동하지 않도록 실제 손을 들어
표시 결과를 검증해야 한다.

### 6.3 제스처 상태 전환

제어에 사용하는 손가락 개수:

    손가락 개수 동작
  ------------- -------------------------------
              5 joint4 원위치, 그리퍼 열림
              2 joint4 하강, 그리퍼 열림 유지
              0 joint4 하강 유지, 그리퍼 닫힘

다른 숫자가 인식되면 기존 제어 상태를 유지하도록 구성했다.

순간적인 오인식으로 관절이 움직이지 않도록 동일한 제스처가 **6프레임
연속 인식된 경우에만 상태를 변경**한다.

관련 상태 변수:

``` python
current_gesture = None
gesture_candidate = None
gesture_count = 0
```

관련 목표값 변수:

``` python
target_joint4 = 0.0
target_gripper = -40.0
```

현재 확인된 목표 각도:

  상태           joint4 목표각   r_joint 목표각
  ------------ --------------- ----------------
  손가락 5개                0°             -40°
  손가락 2개              -25°             -40°
  손가락 0개              -25°               0°

-   joint4는 +25° 방향이 의도한 하강 방향과 반대여서 -25°로 변경했다.
-   그리퍼는 RViz에서 -30°보다 더 벌어질 필요가 있어 -40°로 조정했다.
-   현재 그리퍼 열림은 -40°, 닫힘은 0°로 설정했다.

이 값들은 현재 시뮬레이션에서 확인한 설정이다. 실제 하드웨어에 적용하기
전에는 기구의 물리적 제한과 안전 범위를 다시 확인해야 한다.

------------------------------------------------------------------------

## 7. 부드러운 관절 움직임

처음에는 목표 각도를 바로 발행해 관절이 한 번에 움직이는 문제가 있었다.

이를 개선하기 위해 현재값을 목표값 방향으로 조금씩 이동시키는 1차 지수
평활 형태의 필터를 사용한다.

``` python
filtered_joint4 += 0.08 * (
    target_joint4 - filtered_joint4
)

filtered_gripper += 0.08 * (
    target_gripper - filtered_gripper
)
```

이후 필터링된 값을 발행한다.

``` python
publish_joint(
    filtered_angle,
    filtered_joint3,
    filtered_joint4,
    filtered_gripper
)
```

관련 변수:

``` python
filtered_joint4 = 0.0
filtered_gripper = -40.0
```

필터 계수 `0.08`은 현재 적용한 초기값이다. 값이 작을수록 움직임은 더
부드럽고 느려지며, 클수록 목표값에 빠르게 접근한다.

joint2와 joint3에도 기존 필터가 적용되어 있다. 기존에 정상 작동하던
joint2·joint3 계산과 부호는 새 기능을 추가할 때 임의로 변경하지 않는다.

------------------------------------------------------------------------

## 8. 개발 중 발생한 문제와 해결

### 문제 1. RViz에서 로봇 모델이 보이지 않음

-   ROS 2 워크스페이스와 패키지 경로, 빌드 및 source 상태를 확인했다.
-   `armpi_fpv_description` 패키지 설치 경로를 확인하고 RViz 모델 표시를
    해결했다.

### 문제 2. joint2·joint3 회전 방향이 반대

-   실제 RViz에서 관절 움직임을 확인했다.
-   발행 함수에서 joint2·joint3 각도에 음수 부호를 적용해 해결했다.

### 문제 3. joint2 어깨 방향 인식이 불안정

-   상완 방향을 기준 각도와 비교하는 방식으로 계산했다.
-   현재 어깨-팔꿈치 벡터 기반 계산으로 joint2가 움직이는 것을 확인했다.

### 문제 4. 손가락 개수만 표시되고 로봇은 제어되지 않음

-   기존 Hand Landmarker 루프는 손가락 개수를 화면에 표시하는 역할만
    했다.
-   `update_gesture(fingers)`를 연결해 제스처 상태가 목표 관절값을
    변경하도록 확장했다.

### 문제 5. joint4 필터 변수 NameError

다음 오류가 발생했다.

``` text
NameError: name 'filtered_joint4' is not defined
```

목표값 변수와 필터링된 현재값 변수를 혼동한 문제였다.

전역 변수에 `filtered_joint4`를 추가하고, 목표값인 `target_joint4`와
구분해 사용하도록 수정했다.

### 문제 6. publish_joint 함수 중복 정의

수정 과정에서 이전 함수의 일부가 남아 함수가 중복 정의되어 있었다.

불완전한 이전 정의를 삭제하고 확장된 함수 하나만 남겼다.

### 문제 7. 그리퍼가 손가락 2개 상태에서도 닫힘

손가락 2개 상태에서 그리퍼 목표값을 0으로 설정했기 때문이었다.

5개와 2개 상태 모두 그리퍼 열림 각도 -40°를 유지하고, 0개 상태에서만
0°를 명령하도록 변경했다.

### 문제 8. joint4와 그리퍼가 순간적으로 움직임

목표값을 즉시 발행하던 구조를 필터링된 현재값을 발행하는 구조로 바꿨다.

### 문제 9. 왼손이 오른손 제어에 개입

양손을 모두 순회하면서 모든 손의 손가락 개수로 `update_gesture()`를
호출했기 때문에 왼손이 오른손의 상태를 덮어쓸 수 있었다.

MediaPipe handedness로 손을 구분하고, 오른손으로 판별된 경우에만
`update_gesture()`를 호출하도록 수정했다.

또한 실제 오른손이 MediaPipe 화면에 `Left`로 표시되는 것을 확인해 좌우
판별 문자열을 뒤집어 사용했다.

------------------------------------------------------------------------

## 9. 실행 방법

### 터미널 1: RViz 및 로봇 상태 실행

``` bash
source /opt/ros/humble/setup.bash
source ~/armpi_ros2_ws/install/setup.bash

ros2 launch armpi_fpv_description display.launch.py
```

이 터미널은 RViz2와 robot_state_publisher를 실행한다.

### 터미널 2: 사람 동작 인식 프로그램 실행

``` bash
source /opt/ros/humble/setup.bash
source ~/armpi_ros2_ws/install/setup.bash
source ~/mediapipe_env/bin/activate

cd ~/armpi_ros2_ws

python3 human_tracking.py
```

웹캠 창에서 `ESC` 키를 누르면 프로그램이 종료된다.

### 실행 시 주의사항

-   ROS 2 Humble 환경을 사용한다.
-   현재 프로젝트 실행에는 ROS 1 명령이나 ROS 2 Iron 환경을 섞지 않는다.
-   `human_tracking.py`와 다른 `/joint_states` 발행 프로그램을 동시에
    실행하지 않는다.
-   특히 `joint_state_publisher_gui`나 별도의 `scripts/arm_control.py`가
    동시에 `/joint_states`를 발행하지 않도록 한다.
-   ROS 2 환경과 MediaPipe 가상환경을 모두 활성화한 뒤 실행한다.
-   URDF를 수정했다면 워크스페이스를 다시 빌드하고 source해야 할 수
    있다.

------------------------------------------------------------------------

## 10. 현재 구현 상태

  기능                               상태
  ---------------------------------- ------------------------
  ROS 2 Humble 환경 구성             완료
  ArmPi FPV URDF 로딩                완료
  RViz 로봇 모델 표시                완료
  JointState 발행                    완료
  joint2 상완 방향 추적              동작 확인
  joint3 팔꿈치 굽힘 추적            동작 확인
  손가락 개수 인식                   동작 확인
  오른손 중심 제어                   좌우 판별 보정 적용
  5개 / 2개 / 0개 제스처 상태 전환   동작 확인
  joint4 하강 및 복귀                방향 보정 적용
  그리퍼 열기 및 닫기                각도 조정 후 동작 확인
  joint4·그리퍼 부드러운 이동        필터 적용
  실제 ArmPi 하드웨어 구동           아직 진행하지 않음

------------------------------------------------------------------------

## 11. 다음 개발 단계 제안

1.  오른손만 제어되는지 양손을 동시에 사용해 반복 검증한다.
2.  손가락 개수 오인식이 발생하는 자세와 조명 조건을 확인하고
    `count_fingers()`의 판별 기준을 개선한다.
3.  joint4 하강 각도와 그리퍼 개폐 각도를 시뮬레이션에서 세밀하게
    조정한다.
4.  joint2·joint3·joint4의 움직임이 서로 간섭하지 않는지 다양한 팔
    자세에서 확인한다.
5.  손을 잠깐 놓치거나 카메라에서 벗어났을 때 마지막 상태를 유지할지,
    안전한 기본 자세로 복귀할지 정책을 정한다.
6.  실제 하드웨어로 확장하기 전에는 관절 제한, 속도, 충돌, 비상정지 및
    통신 끊김 대응을 별도로 설계한다.

------------------------------------------------------------------------

## 12. 다음 대화에서 이어갈 때 사용할 핵심 정보

-   프로젝트: ArmPi FPV 웨어러블 로봇팔 동작 추적 제어
-   OS: Ubuntu 22.04
-   ROS: ROS 2 Humble
-   작업공간: `~/armpi_ros2_ws`
-   메인 코드: `~/armpi_ros2_ws/human_tracking.py`
-   URDF:
    `~/armpi_ros2_ws/src/armpi_fpv_description/urdf/armpi_fpv.urdf`
-   MediaPipe 가상환경: `~/mediapipe_env`
-   통신: ROS 2 `/joint_states`, `sensor_msgs/msg/JointState`
-   포즈 인식: MediaPipe Pose Landmarker
-   손 인식: MediaPipe Hand Landmarker
-   영상 처리: OpenCV
-   시각화: RViz2
-   joint2·joint3는 현재 동작이 확인된 상태이므로 새 기능을 추가할 때
    기존 계산과 부호를 보존한다.
-   손 제스처 제어는 오른손만 사용한다.
-   손가락 5개: joint4 0°, 그리퍼 -40°
-   손가락 2개: joint4 -25°, 그리퍼 -40°
-   손가락 0개: joint4 -25°, 그리퍼 0°
-   joint4와 그리퍼에는 0.08 필터 계수를 적용 중이다.
-   URDF의 그리퍼 mimic 관절은 `r_joint`를 기준으로 움직이므로 현재
    코드에서는 `r_joint`만 발행한다.
-   실제 하드웨어가 아닌 RViz 시뮬레이션에서 개발 및 검증 중이다.

**개발 원칙:** 기존에 정상 작동하는 코드를 한 번에 크게 바꾸지 않는다.
현재 파일의 실제 코드를 확인한 뒤, 한 단계씩 수정하고 실행 결과를
확인한다.
