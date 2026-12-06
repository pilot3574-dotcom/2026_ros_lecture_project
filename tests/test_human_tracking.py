"""human_tracking.py 자동 테스트 (웹캠·MediaPipe 대신 가짜 카메라/가짜 인식 결과 사용).

tests/mock/ht_harness.py 가 프레임마다 손가락 개수·팔 자세·키 입력을 주입한다.
실제 손 영상 인식 정확도는 이 테스트로 검증되지 않는다 (웹캠 실험 필요).
"""
import json
import math
import os
import signal
import subprocess
import time

import pytest

from helpers import REPO, VENV_PY, MOCK_DIR, System, free_port, start_harness

IDLE = {'frames': 15}


def run_ht(sys_, segments, timeout=60, extra=(), **scn):
    h = start_harness(sys_.name + '.ht', sys_.port, sys_.domain, segments, *extra, **scn)
    rc = h.wait(timeout)
    if rc is None:
        h.stop()
        pytest.fail('harness timeout\n' + h.output()[-2000:])
    h.f.close()
    return rc, h.output()


@pytest.fixture
def make_system(request):
    systems = []

    def _make(*mock_args, client=False):
        s = System(request.node.name, mock_args, client=client)
        systems.append(s)
        return s
    yield _make
    for s in systems:
        s.close()


def ht_client(s):
    return s.mock.client_of('/gesture_pick/image_result/compressed')


def to_auto():
    return [IDLE, {'frames': 1, 'key': '2'}, {'frames': 75}]


# ---------------- 10번 항목 중 AUTO 선택 (기존 기능 회귀) ----------------
def test_auto_select_digit_sends_one_pick(make_system):
    s = make_system('--pick-behavior', 'done', '--pick-delay', '2')
    rc, out = run_ht(s, to_auto() + [{'frames': 30, 'hand': 2, 'pose': 'down'}, {'frames': 150}])
    assert rc == 0 and 'Traceback' not in out, out[-1500:]
    assert [g['msg']['data'] for g in s.mock.gestures()] == ['blue']


def test_auto_holding_digit_does_not_repeat_pick(make_system):
    """작업이 끝난 뒤에도 같은 숫자를 계속 들고 있으면 주먹으로 잠금을 풀기 전까지 다시 집으면 안 된다
    (README: '중복 실행 방지를 위해 작업 후 잠금, 주먹(0)으로 해제')."""
    s = make_system('--pick-behavior', 'done', '--pick-delay', '1.5')
    rc, out = run_ht(s, to_auto() + [{'frames': 270, 'hand': 2, 'pose': 'down'}, {'frames': 30}])
    assert rc == 0, out[-1500:]
    colors = [g['msg']['data'] for g in s.mock.gestures()]
    assert colors == ['blue'], f'같은 숫자 유지로 반복 집기 발생: {colors}'


def test_auto_fist_unlock_then_next_pick(make_system):
    """작업 완료 후 주먹(0)으로 잠금을 풀면 다음 숫자 선택이 정상 동작해야 한다."""
    s = make_system('--pick-behavior', 'done', '--pick-delay', '1')
    rc, out = run_ht(s, to_auto() + [{'frames': 30, 'hand': 2}, {'frames': 120},
                                     {'frames': 15, 'hand': 0}, {'frames': 30, 'hand': 3}, {'frames': 120}])
    assert rc == 0, out[-1500:]
    assert [g['msg']['data'] for g in s.mock.gestures()] == ['blue', 'green']


# ---------------- 3. 작업 중단 (주먹) ----------------
def test_fist_aborts_running_pick(make_system):
    s = make_system('--pick-behavior', 'busy_only')
    rc, out = run_ht(s, to_auto() + [{'frames': 30, 'hand': 2}, {'frames': 20, 'hand': 0}, {'frames': 120}])
    assert rc == 0, out[-1500:]
    assert [g['msg']['data'] for g in s.mock.gestures()] == ['blue', 'cancel']


def test_fist_aborts_after_hand_left_view(make_system):
    """[P2] 숫자 선택 직후 손이 화면에서 사라졌다가 주먹을 쥐어도 중단돼야 한다."""
    s = make_system('--pick-behavior', 'busy_only')
    rc, out = run_ht(s, to_auto() + [{'frames': 20, 'hand': 2}, {'frames': 15},
                                     {'frames': 20, 'hand': 0}, {'frames': 120}])
    assert rc == 0, out[-1500:]
    assert [g['msg']['data'] for g in s.mock.gestures()] == ['blue', 'cancel'], '주먹 중단 신호가 전송되지 않음'


# ---------------- 1. 모드와 키 입력 충돌 ----------------
def test_keys_in_auto_do_not_move_robot(make_system):
    """[P6] AUTO 모드에서 H / 0 / SPACE 키가 로봇에 직접 모터 명령을 보내면 안 된다."""
    s = make_system()
    rc, out = run_ht(s, to_auto() + [{'frames': 1, 'key': 'h'}, {'frames': 40}, {'frames': 1, 'key': '0'},
                                     {'frames': 40}, {'frames': 1, 'key': 'SPACE'}, {'frames': 10},
                                     {'frames': 1, 'key': 'SPACE'}, {'frames': 30}])
    assert rc == 0, out[-1500:]
    assert s.mock.motor(ht_client(s)) == [], 'AUTO 모드에서 human_tracking 이 모터 명령 전송'


def test_home_key_in_tracking_still_works(make_system):
    s = make_system()
    rc, out = run_ht(s, [IDLE, {'frames': 1, 'key': 'h'}, {'frames': 60}])
    assert rc == 0, out[-1500:]
    cmds = s.mock.motor(ht_client(s))
    assert len(cmds) == 6 and all(c['msg']['duration'] == 1.5 for c in cmds)


# ---------------- 8. 팔·손 인식 -> 관절 명령 ----------------
def test_tracking_arm_to_joint_commands(make_system):
    s = make_system()
    segs = [IDLE, {'frames': 1, 'key': 'SPACE'}, {'frames': 120, 'pose': 'bent', 'hand': 5},
            {'frames': 1, 'key': 'SPACE'}, {'frames': 20, 'pose': 'bent', 'hand': 5}]
    rc, out = run_ht(s, segs)
    assert rc == 0, out[-1500:]
    cmds = s.mock.motor(ht_client(s))
    j3 = [c['msg']['data'] for c in cmds if c['topic'].startswith('/joint3_')]
    grip = [c['msg']['data'] for c in cmds if c['topic'].startswith('/r_joint_')]
    assert j3, 'joint3 명령 없음'
    # 팔꿈치 90° -> joint3 = -(90*90/150)= -54°  (JOINT_SIGN joint3 = -1)
    assert j3[-1] == pytest.approx(math.radians(-54), abs=math.radians(3)), math.degrees(j3[-1])
    assert all(-1.57 - 1e-6 <= v <= 1.57 + 1e-6 for v in j3)
    assert grip[-1] == pytest.approx(math.radians(-70), abs=math.radians(3))  # 손 펴짐 -> 그리퍼 열림


def test_tracking_paused_sends_nothing(make_system):
    s = make_system()
    rc, out = run_ht(s, [IDLE, {'frames': 90, 'pose': 'bent', 'hand': 5}])
    assert rc == 0
    assert s.mock.motor(ht_client(s)) == []


# ---------------- 9. 인식 유실 / 카메라 오류 ----------------
def test_pose_lost_auto_pause(make_system):
    s = make_system()
    segs = [IDLE, {'frames': 1, 'key': 'SPACE'}, {'frames': 60, 'pose': 'down', 'hand': 5},
            {'frames': 130}, {'frames': 60, 'pose': 'bent', 'hand': 5}]
    rc, out = run_ht(s, segs)
    assert rc == 0, out[-1500:]
    assert 'AUTO-PAUSED' in out
    recs = s.mock.records()
    cid = ht_client(s)
    t_last = max(r['t'] for r in s.mock.motor(cid))
    t_end = max(r['t'] for r in recs if r['kind'] == 'disconnect' and r.get('client') == cid)
    # 유실(4.3초) + 복귀 후 2초 동안 명령이 없어야 함
    assert t_end - t_last > 5.0, (t_last, t_end)


def test_camera_frame_failure_exits_cleanly(make_system):
    s = make_system()
    rc, out = run_ht(s, [IDLE, {'frames': 15, 'cam_fail': True}, {'frames': 30}])
    assert rc == 0 and 'Traceback' not in out, out[-1500:]
    assert '웹캠 프레임 연속 수신 실패' in out


def test_camera_open_failure_exits_cleanly(make_system):
    s = make_system()
    rc, out = run_ht(s, [IDLE], cam_open_fail=True)
    assert rc == 0 and 'Traceback' not in out, out[-1500:]
    assert '웹캠' in out and '연결 실패' in out


# ---------------- 5. 종료 처리 ----------------
def test_esc_exit_clean(make_system):
    s = make_system()
    rc, out = run_ht(s, [IDLE, {'frames': 1, 'key': 'ESC'}, {'frames': 30}])
    assert rc == 0 and 'Traceback' not in out, out[-1500:]
    assert '실물 제어 종료' in out


def test_ctrl_c_exit_clean(make_system):
    s = make_system()
    h = start_harness(s.name + '.ht', s.port, s.domain, [{'frames': 600}])
    time.sleep(6)
    h.stop(signal.SIGINT, timeout=10)
    out = h.output()
    assert 'Traceback' not in out, out[-2000:]


# ---------------- 4. 통신 끊김 ----------------
def test_rosbridge_drop_exits_cleanly(make_system):
    s = make_system('--drop-after', '6')
    rc, out = run_ht(s, [{'frames': 600}], timeout=40)
    assert 'Traceback' not in out, out[-2000:]
    assert rc == 0


def test_no_robot_clean_message():
    port = free_port()
    h = start_harness('ht_no_robot', port, 56, [IDLE])
    rc = h.wait(20)
    out = h.output()
    h.stop()
    assert rc == 0 and 'Traceback' not in out, out[-1500:]
    assert 'rosbridge 연결 실패' in out


# ---------------- 8. 계산 함수 단위 검사 ----------------
def test_unit_checks():
    env = dict(os.environ)
    p = subprocess.run([VENV_PY, str(MOCK_DIR / 'unit_checks.py'), str(REPO / 'human_tracking.py')],
                       capture_output=True, text=True, env=env, timeout=60)
    line = [ln for ln in p.stdout.splitlines() if ln.startswith('UNIT_RESULTS ')]
    assert line, p.stdout[-1000:] + p.stderr[-2000:]
    res = json.loads(line[0][len('UNIT_RESULTS '):])
    bad = [r for r in res if not r['ok']]
    assert not bad, bad
