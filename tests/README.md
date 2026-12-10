# 자동 테스트 (실제 로봇 없이 실행)

실제 로봇·웹캠 없이 `pick_place_node.py`, `human_tracking.py` 를 검사합니다.
**실제 로봇(192.168.100.2)에는 절대 연결되지 않습니다.**

## 실행 방법

```bash
cd ~/armpi_ros2_ws
colcon build --symlink-install       # 처음 한 번 (armpi_interfaces 필요)
bash tests/run_tests.sh              # 전체 (약 4~5분, 60초 타임아웃 테스트 포함)
bash tests/run_tests.sh -m "not slow"   # 60초 테스트 제외 (약 3분)
bash tests/run_tests.sh -k abort        # 이름에 abort 가 들어간 테스트만
```

- 필요: ROS 2 Humble, `setup_env.sh` 로 만든 `~/mediapipe_env`
  (다른 가상환경이면 `ARMPI_VENV_PY=/경로/python3 bash tests/run_tests.sh`)
- 결과 기록(로그)은 `/tmp/armpi_tests/` 에 저장됩니다 (`ARMPI_TEST_LOG_DIR` 로 변경 가능).

## 구성

| 파일 | 역할 |
|---|---|
| `mock/net_guard.py` | 안전장치. 127.0.0.1 이외 주소로의 모든 연결을 차단하고, 코드에 적힌 로봇 IP 접속을 Mock 로 돌림 |
| `mock/mock_rosbridge.py` | 가짜 로봇(rosbridge). 모터 명령을 기록하고 `gesture_pick.py` 처럼 `busy/done/failed/canceled/rejected:busy` 응답 |
| `mock/ht_harness.py` | 가짜 웹캠 + 가짜 MediaPipe. 프레임마다 손가락 개수·팔 자세·키 입력을 넣어 `human_tracking.py` 를 그대로 실행 |
| `mock/fake_landmarks.py` | 손가락 0~5개, 팔 자세(펴기/90° 굽힘)를 만드는 가짜 랜드마크 |
| `mock/unit_checks.py` | 손가락 세기·각도 계산·안전 범위·실물 보정값 유지 단위 검사 |
| `test_pick_place_server.py` | 모드 전환(Action)·자동 집기(Service)·중단(Topic)·끊김·종료 테스트 |
| `test_human_tracking.py` | AUTO 숫자 선택·주먹 중단·키 충돌·팔 추적·인식 유실·카메라 오류·종료 테스트 |

## Mock 로봇만 따로 띄워 직접 실험하기

```bash
# 터미널 1: 가짜 로봇 (done / failed / silent / busy_only, --start-busy, --drop-on-gesture 2 등)
~/mediapipe_env/bin/python3 tests/mock/mock_rosbridge.py --port 19090 --log /tmp/mock.jsonl --pick-delay 3
# 터미널 2: 안전장치를 씌워 서버 실행
source /opt/ros/humble/setup.bash && source install/setup.bash
MOCK_PORT=19090 ROS_LOCALHOST_ONLY=1 ~/mediapipe_env/bin/python3 tests/mock/net_guard.py pick_place_node.py
```

## 이 테스트로 확인할 수 없는 것

- 실제 손 영상의 MediaPipe 인식 정확도 (웹캠 필요)
- 실제 로봇의 관절 방향·속도·IK·집기 성공률 (`robot_side/gesture_pick.py` 는 로봇 Docker 에서만 실행 가능)
