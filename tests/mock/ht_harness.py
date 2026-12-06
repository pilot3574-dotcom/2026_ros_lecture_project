"""[테스트 전용] human_tracking.py 를 웹캠·MediaPipe 없이 실행하는 하네스.

- cv2.VideoCapture  -> 가짜 카메라 (검은 화면, 약 30fps)
- MediaPipe Pose/Hand Landmarker -> 시나리오에 적힌 손가락 개수·팔 자세를 그대로 돌려주는 가짜 인식기
- cv2.imshow / cv2.waitKey -> 화면 없음, 시나리오에 적힌 키를 해당 프레임에 입력
- net_guard 를 먼저 불러오므로 실제 로봇(192.168.100.2)으로는 절대 연결되지 않음

사용법:
  python ht_harness.py <scenario.json> <human_tracking.py> [human_tracking 인자...]

scenario.json 예:
  {"fps": 30, "segments": [
      {"frames": 30},                              # 사람 없음
      {"frames": 1, "key": "2"},                   # 키 '2' 입력
      {"frames": 40, "hand": 2, "pose": "down"},   # 오른손 손가락 2개 + 팔 내림
      {"frames": 10, "cam_fail": true}             # 카메라 프레임 수신 실패
  ]}
시나리오가 끝나면 ESC 를 눌러 정상 종료한다.
"""
import json
import os
import sys
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import net_guard  # noqa: E402,F401  (반드시 먼저: 네트워크 차단 + roslibpy 우회)

import cv2  # noqa: E402
import numpy as np  # noqa: E402
from mediapipe.tasks.python import vision  # noqa: E402

scenario = json.load(open(sys.argv[1]))
FPS = float(scenario.get('fps', 30))
FRAMES = []
for seg in scenario['segments']:
    for i in range(int(seg.get('frames', 1))):
        f = dict(seg)
        f['key'] = seg.get('key') if i == 0 else None
        FRAMES.append(f)

STATE = {'idx': -1, 'last': time.monotonic()}


def cur():
    i = STATE['idx']
    return FRAMES[i] if 0 <= i < len(FRAMES) else {}


from fake_landmarks import make_hand, make_pose  # noqa: E402


class FakePoseResult:
    def __init__(self, f):
        k = f.get('pose')
        self.pose_landmarks = [make_pose(k)] if k else []
        self.pose_world_landmarks = [make_pose(k, world=True)] if k else []


class FakeHandResult:
    def __init__(self, f):
        n = f.get('hand')
        if n is None:
            self.hand_landmarks, self.handedness = [], []
        else:
            # human_tracking.py 는 'Left' 라벨을 오른손으로 뒤집어 해석함
            self.hand_landmarks = [make_hand(int(n))]
            self.handedness = [[types.SimpleNamespace(category_name=f.get('label', 'Left'), score=0.99)]]


class FakeLandmarker:
    def __init__(self, kind):
        self.kind = kind

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False

    def close(self):
        pass

    def detect_for_video(self, image, ts):
        f = cur()
        return FakePoseResult(f) if self.kind == 'pose' else FakeHandResult(f)


vision.PoseLandmarker.create_from_options = staticmethod(lambda opts: FakeLandmarker('pose'))
vision.HandLandmarker.create_from_options = staticmethod(lambda opts: FakeLandmarker('hand'))


class FakeCap:
    def __init__(self, *a, **k):
        self.opened = not scenario.get('cam_open_fail', False)

    def isOpened(self):
        return self.opened

    def read(self):
        # 약 FPS 속도로 진행
        dt = 1.0 / FPS - (time.monotonic() - STATE['last'])
        if dt > 0:
            time.sleep(dt)
        STATE['last'] = time.monotonic()
        STATE['idx'] += 1
        f = cur()
        if f.get('cam_fail'):
            return False, None
        return True, np.zeros((480, 640, 3), np.uint8)

    def release(self):
        pass


def fake_waitkey(delay=0):
    if STATE['idx'] >= len(FRAMES):
        return 27  # 시나리오 끝 -> ESC
    k = cur().get('key')
    if k is None:
        return 255
    return 27 if k == 'ESC' else (32 if k == 'SPACE' else ord(k))


cv2.VideoCapture = FakeCap
cv2.imshow = lambda *a, **k: None
cv2.waitKey = fake_waitkey
cv2.destroyAllWindows = lambda *a, **k: None

if __name__ == '__main__':
    target = sys.argv[2]
    sys.argv = sys.argv[2:]
    sys.path.insert(0, os.path.dirname(os.path.abspath(target)))
    import runpy
    sys.stdout.reconfigure(line_buffering=True)
    print(f'[HARNESS] frames={len(FRAMES)} fps={FPS}', flush=True)
    runpy.run_path(target, run_name='__main__')
    print('[HARNESS] target returned normally', flush=True)
