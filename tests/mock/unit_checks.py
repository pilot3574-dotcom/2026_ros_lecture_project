"""[테스트 전용] human_tracking.py 의 계산 함수 단위 검사 (가상환경 파이썬에서 실행).

사용법: python unit_checks.py <human_tracking.py 경로>
결과를 JSON 한 줄로 출력: [{"name":..., "ok":true/false, "detail":...}, ...]
"""
import importlib.util
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import net_guard  # noqa: E402,F401
from fake_landmarks import L, make_hand, make_pose  # noqa: E402

spec = importlib.util.spec_from_file_location('ht', sys.argv[1])
ht = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ht)

R = []


def check(name, ok, detail=''):
    R.append({'name': name, 'ok': bool(ok), 'detail': str(detail)})


# 1) 손가락 개수
got = [ht.count_fingers(make_hand(n)) for n in range(6)]
check('count_fingers 0~5', got == [0, 1, 2, 3, 4, 5], got)

# 2) 팔꿈치 각도
p = make_pose('down')
a0 = ht.calculate_angle_3d(p[11], p[13], p[15])
p = make_pose('bent')
a90 = ht.calculate_angle_3d(p[11], p[13], p[15])
check('elbow 3D straight=0deg', abs(a0) < 1e-6, a0)
check('elbow 3D bent=90deg', abs(a90 - 90) < 1e-6, a90)
check('elbow 2D bent=90deg', abs(ht.calculate_angle(p[11], p[13], p[15]) - 90) < 1e-6)
check('elbow zero-length safe', ht.calculate_angle_3d(L(0, 0), L(0, 0), L(1, 1)) == 0.0)

# 3) 손목 부호 있는 각도
check('signed angle +90', abs(ht.calculate_signed_angle((1, 0), (0, 1)) - 90) < 1e-9)
check('signed angle -90', abs(ht.calculate_signed_angle((1, 0), (0, -1)) + 90) < 1e-9)
check('signed angle zero vector', ht.calculate_signed_angle((0, 0), (0, 1)) == 0.0)

# 4) 속도/스텝 제한
check('step_toward limited', ht.step_toward(0.0, 10.0, 2.0) == 2.0)
check('step_toward reach', ht.step_toward(0.0, 1.0, 2.0) == 1.0)
r = ht.limit_step_rad('joint2', math.radians(40), {'joint2': 0.0})
check('limit_step_rad 15deg', abs(math.degrees(r) - 15.0) < 1e-6, math.degrees(r))


# 5) 안전 범위 clamp + 데드밴드 + dry-run
class Pub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append(dict(m))


pubs = {k: Pub() for k in ht.JOINT_TOPICS}
ht.last_sent_angles.clear()
ht.send_joint_commands(pubs, {'joint1': 0, 'joint2': 3.0, 'joint3': -3.0, 'joint4': 3.0,
                              'joint5': 0, 'r_joint': 3.0}, 0.13)
lim_ok = all(ht.JOINT_LIMITS_RAD[k][0] - 1e-9 <= pubs[k].sent[-1]['data'] <= ht.JOINT_LIMITS_RAD[k][1] + 1e-9
             for k in pubs)
check('send_joint_commands clamps to JOINT_LIMITS_RAD', lim_ok,
      {k: round(pubs[k].sent[-1]['data'], 3) for k in pubs})
n_before = sum(len(p.sent) for p in pubs.values())
ht.send_joint_commands(pubs, {k: ht.last_sent_angles[k] + math.radians(0.01) for k in pubs}, 0.13)
check('deadband skips tiny change', sum(len(p.sent) for p in pubs.values()) == n_before)
pubs2 = {k: Pub() for k in ht.JOINT_TOPICS}
ht.last_sent_angles.clear()
ht.send_joint_commands(pubs2, {k: 0.1 for k in pubs2}, 0.13, dry_run=True)
check('dry_run publishes nothing', sum(len(p.sent) for p in pubs2.values()) == 0)

# 6) 그리퍼 제스처: 같은 개수가 6프레임 연속이어야 반영
ht.current_gesture = None
ht.gesture_candidate = None
ht.gesture_count = 0
ht.target_gripper = ht.GRIPPER_OPEN_DEG
for _ in range(5):
    ht.update_gesture(0)
check('gesture needs 6 frames (5 -> no change)', ht.target_gripper == ht.GRIPPER_OPEN_DEG)
ht.update_gesture(0)
check('gesture fist -> gripper close', ht.target_gripper == ht.GRIPPER_CLOSE_DEG, ht.target_gripper)
for _ in range(10):
    ht.update_gesture(3)
check('3 fingers ignored in TRACKING', ht.target_gripper == ht.GRIPPER_CLOSE_DEG)
for _ in range(6):
    ht.update_gesture(5)
check('open hand -> gripper open', ht.target_gripper == ht.GRIPPER_OPEN_DEG)

# 7) 실물 보정값이 바뀌지 않았는지 (reference/human_tracking_real_robot.txt 기준)
check('JOINT_SIGN unchanged', ht.JOINT_SIGN == {'joint2': 1, 'joint3': -1, 'joint4': -1}, ht.JOINT_SIGN)
check('JOINT_LIMITS unchanged', ht.JOINT_LIMITS_RAD == {
    'joint1': (-1.50, 1.50), 'joint2': (-1.05, 1.05), 'joint3': (-1.57, 1.57),
    'joint4': (-1.45, 1.45), 'joint5': (-1.50, 1.50), 'r_joint': (-1.50, 0.70)})
check('REST_HOME unchanged', ht.REST_HOME_RAD == {
    'joint1': 0.0, 'joint2': 0.5236, 'joint3': -1.3614, 'joint4': -1.7593, 'joint5': 0.0, 'r_joint': -1.5708})
check('gripper/wrist calib unchanged',
      (ht.GRIPPER_OPEN_DEG, ht.GRIPPER_CLOSE_DEG, ht.WRIST_GAIN, ht.WRIST_MAX_DEG, ht.WRIST_FILTER_ALPHA)
      == (-70.0, -15.0, 2.0, 80.0, 0.25))

print('UNIT_RESULTS ' + json.dumps(R, ensure_ascii=False))
