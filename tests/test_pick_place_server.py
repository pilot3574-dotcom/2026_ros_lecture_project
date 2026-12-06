"""pick_place_node.py (Action 모드 전환 / Service 자동 집기 / Topic 중단) 자동 테스트.

실제 로봇 대신 tests/mock/mock_rosbridge.py 에만 연결된다. 실행: tests/run_tests.sh
"""
import time

import pytest

from helpers import System, free_port, start_server

REST_J2 = 0.5236  # REST_HOME_RAD['joint2'] – 홈 자세 명령 식별용


@pytest.fixture
def make_system(request):
    systems = []

    def _make(*mock_args, server_args=(), client=True):
        s = System(request.node.name, mock_args, server_args, client)
        systems.append(s)
        return s
    yield _make
    for s in systems:
        s.close()


def home_cmds(sys_, after=0.0):
    cid = sys_.server_client_id()
    return [r for r in sys_.mock.motor(cid) if r['topic'].startswith('/joint2_') and
            abs(r['msg']['data'] - REST_J2) < 1e-6 and r['t'] >= after]


# ---------------- 7. 통신 구조 정상 동작 (Topic / Service / Action) ----------------
def test_structure_action_service_topic(make_system):
    s = make_system('--pick-behavior', 'done', '--pick-delay', '1.5')
    c = s.client
    assert c.wait_mode(lambda m: True, 3) or True  # 초기 방송은 놓칠 수 있음 (volatile)
    r = c.pick(1)
    assert not r.accepted and 'AUTO' in r.message            # TRACKING 에서는 거부
    res, fbs = c.set_mode('AUTO')
    assert res.result.success and res.result.active_mode == 'AUTO'
    assert fbs and fbs[0] == pytest.approx(0.3) and fbs[-1] == pytest.approx(1.0)  # Action feedback
    assert 'TRANSITIONING' in c.modes and c.modes[-1] == 'AUTO'                     # Topic 방송
    assert c.pick(2).accepted                                                       # Service
    assert c.wait_mode(lambda m: m == 'AUTO_BUSY:2', 3)
    assert c.wait_mode(lambda m: m == 'AUTO', 10)
    g = [x['msg']['data'] for x in s.mock.gestures()]
    assert g == ['blue']                                                            # 2 -> blue
    assert any(x['msg']['data'] == 'done:blue' for x in s.mock.robot_out())
    assert home_cmds(s), '작업 후 REST_HOME 복귀 명령 없음'
    res, _ = c.set_mode('tracking')                                                 # 소문자 허용
    assert res.result.success and res.result.active_mode == 'TRACKING'


# ---------------- 6. 비정상 입력 ----------------
def test_invalid_inputs(make_system):
    s = make_system()
    c = s.client
    for bad in ('FLY', '', 'PAUSED', 'TRANSITIONING'):
        res, _ = c.set_mode(bad)
        assert res is None or not res.result.success, bad
    c.set_mode('AUTO')
    for bad_id in (0, 4, -1, 2147483647):
        assert not c.pick(bad_id).accepted, bad_id
    assert s.mock.gestures() == []


# ---------------- 2. 중복 요청 ----------------
def test_duplicate_pick_rejected(make_system):
    s = make_system('--pick-delay', '3')
    c = s.client
    c.set_mode('AUTO')
    assert c.pick(1).accepted
    time.sleep(0.2)
    assert not c.pick(3).accepted
    res, _ = c.set_mode('TRACKING')               # 작업 중 모드 전환 거부
    assert not res.result.success
    assert len(s.mock.gestures()) == 1


def test_concurrent_mode_goals_only_one_runs(make_system):
    """[E2] 모드 전환 Goal 2개를 동시에 보내면 하나만 실행돼야 한다."""
    s = make_system()
    c = s.client
    (g1, _), (g2, _) = c.send_mode('AUTO'), c.send_mode('TRACKING')
    results = []
    for gh in (g1, g2):
        if not gh.accepted:
            results.append('REJECTED')
            continue
        rf = gh.get_result_async()
        assert c.wait(rf, 10)
        results.append('OK' if rf.result().result.success else 'FAIL')
    assert results.count('OK') == 1, results


# ---------------- 1. 모드 전환 중 명령 충돌 ----------------
def test_pick_rejected_during_transition(make_system):
    """[E1] AUTO -> TRACKING 전환 중(TRANSITIONING)에는 집기 요청을 거부해야 한다."""
    s = make_system()
    c = s.client
    c.set_mode('AUTO')
    gh, _ = c.send_mode('TRACKING')
    time.sleep(0.4)
    assert c.modes[-1] == 'TRANSITIONING'
    assert not c.pick(1).accepted
    rf = gh.get_result_async()
    c.wait(rf, 10)
    assert s.mock.gestures() == []


def test_cancel_mode_switch_keeps_state_consistent(make_system):
    """[E3] 모드 전환을 취소하면 방송된 상태와 서버 내부 상태가 같아야 한다 (PAUSED 에서 집기 거부)."""
    s = make_system()
    c = s.client
    c.set_mode('AUTO')
    gh, _ = c.send_mode('TRACKING')
    time.sleep(0.5)
    cf = gh.cancel_goal_async()
    assert c.wait(cf, 5)
    rf = gh.get_result_async()
    assert c.wait(rf, 5)
    assert c.wait_mode(lambda m: m == 'PAUSED', 2)
    assert not c.pick(2).accepted, 'PAUSED 인데 집기 요청이 수락됨'
    res, _ = c.set_mode('AUTO')                    # PAUSED 에서 다시 전환 가능해야 함
    assert res.result.success


# ---------------- 3. 작업 취소 / 중단 ----------------
def test_abort_topic_sends_single_cancel(make_system):
    """[P1] /armpi/abort_pick STOP 1번 -> 로봇에 cancel 1번."""
    s = make_system('--pick-behavior', 'busy_only')
    c = s.client
    c.set_mode('AUTO')
    assert c.pick(1).accepted
    time.sleep(0.5)
    c.abort()
    assert c.wait_mode(lambda m: m == 'AUTO', 8), '중단 후 AUTO 로 돌아오지 않음'
    cancels = [g for g in s.mock.gestures() if g['msg']['data'] == 'cancel']
    assert len(cancels) == 1, f'cancel {len(cancels)}번 전송'
    assert home_cmds(s)


def test_abort_when_idle_does_nothing(make_system):
    s = make_system()
    c = s.client
    c.set_mode('AUTO')
    c.abort()
    time.sleep(1.0)
    assert s.mock.gestures() == []


def test_robot_rejected_busy_no_home_command(make_system):
    """[E5] 로봇이 rejected:busy 로 답하면(다른 작업 중) PC 는 홈 자세 명령을 보내면 안 된다."""
    s = make_system('--start-busy')
    c = s.client
    c.set_mode('AUTO')
    assert c.pick(1).accepted
    assert c.wait_job_end(8)
    time.sleep(0.5)
    assert any(x['msg']['data'] == 'rejected:busy' for x in s.mock.robot_out())
    t_req = s.mock.gestures()[0]['t']          # 집기 요청(red)을 보낸 시각 이후만 검사
    assert home_cmds(s, after=t_req) == [], '로봇이 작업 중인데 홈 자세 명령 전송'


def test_pick_failed_then_home(make_system):
    s = make_system('--pick-behavior', 'failed', '--pick-delay', '1')
    c = s.client
    c.set_mode('AUTO')
    assert c.pick(3).accepted
    assert c.wait_job_end(8)
    assert [g['msg']['data'] for g in s.mock.gestures()] == ['green']
    assert home_cmds(s, after=s.mock.gestures()[0]['t'])


# ---------------- 4. 통신 끊김 / 응답 지연 ----------------
def test_robot_node_not_running_detected_quickly(make_system):
    """[E6] 로봇 쪽 gesture_pick 노드가 꺼져 있으면(응답 없음) 60초가 아니라 수 초 안에 실패 처리."""
    s = make_system('--pick-behavior', 'silent')
    c = s.client
    c.set_mode('AUTO')
    assert c.pick(1).accepted
    t = time.time()
    assert c.wait_job_end(15), '15초 안에 작업이 끝나지 않음'
    assert time.time() - t < 15


@pytest.mark.slow
def test_pick_timeout_sends_cancel(make_system):
    """로봇이 busy 만 보내고 끝을 안 알리면 PICK_TIMEOUT_SEC(60초) 후 cancel + 홈 복귀 (기존 정상 기능)."""
    s = make_system('--pick-behavior', 'busy_only')
    c = s.client
    c.set_mode('AUTO')
    assert c.pick(2).accepted
    assert c.wait_job_end(75)
    assert [g['msg']['data'] for g in s.mock.gestures()] == ['blue', 'cancel']
    assert home_cmds(s)


def test_disconnect_during_pick(make_system):
    """작업 중 로봇 연결이 끊기면 60초를 기다리지 말고 끝내고, 이후 모드 전환·집기는 거부."""
    s = make_system('--pick-behavior', 'busy_only', '--drop-on-gesture', '2')
    c = s.client
    c.set_mode('AUTO')
    assert c.pick(1).accepted
    assert c.wait_job_end(20), '끊김 후 20초 안에 작업 종료 안 됨'
    res, _ = c.set_mode('TRACKING')
    assert res is None or not res.result.success, '로봇 연결이 끊겼는데 모드 전환 성공으로 보고'
    assert not c.pick(1).accepted


def test_server_start_without_robot_clean_error():
    """로봇(rosbridge) 없이 서버를 켜면 Traceback 없이 원인 메시지를 보여주고 종료."""
    port = free_port()  # 아무도 듣지 않는 포트
    p = start_server('server_no_robot', port, 55)
    rc = p.wait(20)
    out = p.output()
    p.stop()
    assert rc is not None, '20초 안에 종료되지 않음'
    assert 'Traceback' not in out, out[-800:]
    assert rc != 0


# ---------------- 5. 종료 처리 ----------------
def test_ctrl_c_shutdown_clean(make_system):
    """[E7] Ctrl+C 종료 시 Traceback(RCLError) 없이 종료."""
    s = make_system(client=False)
    time.sleep(3)
    rc = s.server.stop()
    out = s.server.output()
    assert 'Traceback' not in out, out[-1200:]
    assert rc is not None


def test_shutdown_during_pick_sends_cancel(make_system):
    """[E4] 작업 도중 PC 프로그램을 끄면 로봇에 cancel 이 실제로 도착해야 한다."""
    s = make_system('--pick-behavior', 'busy_only')
    c = s.client
    c.set_mode('AUTO')
    assert c.pick(1).accepted
    time.sleep(1.0)
    c.close()
    s.client = None
    s.server.stop()
    time.sleep(0.5)
    assert any(g['msg']['data'] == 'cancel' for g in s.mock.gestures()), 'cancel 이 로봇에 도착하지 않음'


def test_double_ctrl_c_during_pick_clean(make_system):
    """ros2 launch + 터미널 Ctrl+C 로 종료 신호가 2번 와도 Traceback 없이 cancel 을 보내고 종료."""
    import signal as _signal
    s = make_system('--pick-behavior', 'busy_only')
    c = s.client
    c.set_mode('AUTO')
    assert c.pick(1).accepted
    time.sleep(1.0)
    c.close()
    s.client = None
    s.server.proc.send_signal(_signal.SIGINT)
    time.sleep(0.1)
    s.server.proc.send_signal(_signal.SIGINT)
    s.server.stop()
    time.sleep(0.5)
    out = s.server.output()
    assert 'Traceback' not in out, out[-1500:]
    assert any(g['msg']['data'] == 'cancel' for g in s.mock.gestures())
