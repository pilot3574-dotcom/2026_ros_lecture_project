"""[테스트 전용] 공통 도우미: Mock 로봇 / pick_place_node / human_tracking 하네스 실행과 ROS2 테스트 클라이언트.

모든 프로세스는 tests/mock/net_guard.py 를 거쳐 실행되므로 127.0.0.1(Mock) 이외로는 연결하지 못한다.
"""
import json
import os
import random
import signal
import socket
import subprocess
import tempfile
import threading
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
MOCK_DIR = REPO / 'tests' / 'mock'
VENV_PY = os.environ.get('ARMPI_VENV_PY', os.path.expanduser('~/mediapipe_env/bin/python3'))
LOG_ROOT = Path(os.environ.get('ARMPI_TEST_LOG_DIR', Path(tempfile.gettempdir()) / 'armpi_tests'))
LOG_ROOT.mkdir(parents=True, exist_ok=True)
os.environ['ROS_LOCALHOST_ONLY'] = '1'   # ROS2(DDS) 통신도 이 PC 안으로 한정


def free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


def base_env(port, domain):
    env = dict(os.environ)
    env.update(MOCK_PORT=str(port), ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=str(domain), PYTHONUNBUFFERED='1')
    return env


class MockRobot:
    def __init__(self, name, port, *args):
        self.log = LOG_ROOT / f'{name}.mock.jsonl'
        if self.log.exists():
            self.log.unlink()
        self.port = port
        self.proc = subprocess.Popen([VENV_PY, str(MOCK_DIR / 'mock_rosbridge.py'), '--port', str(port),
                                      '--log', str(self.log), *args],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        end = time.time() + 10
        while time.time() < end:
            try:
                socket.create_connection(('127.0.0.1', port), timeout=0.2).close()
                return
            except OSError:
                time.sleep(0.1)
        raise RuntimeError('mock did not start')

    def records(self):
        if not self.log.exists():
            return []
        return [json.loads(line) for line in self.log.read_text().splitlines() if line.strip()]

    def client_of(self, marker_topic):
        """marker_topic 을 advertise/subscribe 한 클라이언트 번호."""
        for r in self.records():
            if r['kind'] in ('advertise', 'subscribe') and r.get('topic') == marker_topic:
                return r['client']
        return None

    def motor(self, client=None):
        return [r for r in self.records() if r['kind'] == 'publish' and 'command_duration' in r['topic']
                and (client is None or r['client'] == client)]

    def gestures(self):
        return [r for r in self.records() if r['kind'] == 'publish' and r['topic'] == '/gesture']

    def robot_out(self):
        return [r for r in self.records() if r['kind'] == 'robot_out']

    def stop(self):
        if self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(5)
            except subprocess.TimeoutExpired:
                self.proc.kill()


class GuardedProc:
    """net_guard 를 씌워 팀 코드를 실행."""

    def __init__(self, name, argv, port, domain):
        self.out_path = LOG_ROOT / f'{name}.out'
        self.f = open(self.out_path, 'w')
        self.proc = subprocess.Popen(argv, stdout=self.f, stderr=subprocess.STDOUT, env=base_env(port, domain),
                                     cwd=str(REPO))

    def output(self):
        if not self.f.closed:
            self.f.flush()
        return self.out_path.read_text(errors='replace')

    def wait(self, timeout):
        try:
            return self.proc.wait(timeout)
        except subprocess.TimeoutExpired:
            return None

    def stop(self, sig=signal.SIGINT, timeout=10):
        if self.proc.poll() is None:
            self.proc.send_signal(sig)
            if self.wait(timeout) is None:
                self.proc.kill()
                self.proc.wait(5)
        self.f.close()
        return self.proc.returncode


def start_server(name, port, domain, *extra):
    return GuardedProc(name, [VENV_PY, str(MOCK_DIR / 'net_guard.py'), str(REPO / 'pick_place_node.py'), *extra],
                       port, domain)


def start_harness(name, port, domain, segments, *extra, fps=30, **scn):
    scn_path = LOG_ROOT / f'{name}.scenario.json'
    scn_path.write_text(json.dumps(dict(fps=fps, segments=segments, **scn)))
    return GuardedProc(name, [VENV_PY, str(MOCK_DIR / 'ht_harness.py'), str(scn_path),
                              str(REPO / 'human_tracking.py'), '--host', '127.0.0.1', '--port', str(port), *extra],
                       port, domain)


# ---------------- ROS2 테스트 클라이언트 ----------------
class RosClient:
    def __init__(self, domain):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.executors import MultiThreadedExecutor
        from std_msgs.msg import String
        from armpi_interfaces.action import SetMode
        from armpi_interfaces.srv import PickObject
        self.rclpy, self.SetMode, self.PickObject, self.String = rclpy, SetMode, PickObject, String
        self.ctx = rclpy.Context()
        rclpy.init(context=self.ctx, domain_id=domain)
        self.node = rclpy.create_node(f'armpi_test_client_{random.randint(0, 99999)}', context=self.ctx)
        self.modes = []
        self.node.create_subscription(String, '/armpi/current_mode', lambda m: self.modes.append(m.data), 10)
        self.ac = ActionClient(self.node, SetMode, '/armpi/set_mode')
        self.sc = self.node.create_client(PickObject, '/armpi/pick_object')
        self.abort_pub = self.node.create_publisher(String, '/armpi/abort_pick', 10)
        self.ex = MultiThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def ready(self, timeout=15):
        return self.ac.wait_for_server(timeout_sec=timeout) and self.sc.wait_for_service(timeout_sec=timeout)

    @staticmethod
    def wait(fut, timeout):
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            time.sleep(0.02)
        return fut.done()

    def pick(self, obj_id, timeout=5):
        req = self.PickObject.Request()
        req.object_id = obj_id
        fut = self.sc.call_async(req)
        assert self.wait(fut, timeout), 'pick service timeout'
        return fut.result()

    def send_mode(self, mode):
        goal = self.SetMode.Goal()
        goal.target_mode = mode
        fbs = []
        gf = self.ac.send_goal_async(goal, feedback_callback=lambda f: fbs.append(f.feedback.progress))
        assert self.wait(gf, 5), 'goal send timeout'
        gh = gf.result()
        return gh, fbs

    def set_mode(self, mode, timeout=10):
        gh, fbs = self.send_mode(mode)
        if not gh.accepted:
            return None, fbs
        rf = gh.get_result_async()
        assert self.wait(rf, timeout), 'set_mode result timeout'
        return rf.result(), fbs

    def abort(self):
        self.abort_pub.publish(self.String(data='STOP'))

    def wait_mode(self, pred, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if self.modes and pred(self.modes[-1]):
                return True
            time.sleep(0.05)
        return False

    def wait_job_end(self, timeout):
        """AUTO_BUSY:n 방송 이후 다시 AUTO(또는 다른 모드)가 방송될 때까지 대기."""
        end = time.time() + timeout
        while time.time() < end:
            busy = [i for i, m in enumerate(self.modes) if m.startswith('AUTO_BUSY')]
            if busy and any(not m.startswith('AUTO_BUSY') for m in self.modes[busy[-1] + 1:]):
                return True
            time.sleep(0.05)
        return False

    def close(self):
        self.ex.shutdown()
        self.node.destroy_node()
        self.rclpy.try_shutdown(context=self.ctx)


class System:
    """Mock 로봇 + pick_place_node(+선택: ROS2 클라이언트) 묶음."""

    def __init__(self, name, mock_args=(), server_args=(), client=True):
        self.name = name
        self.port = free_port()
        self.domain = random.randint(20, 100)
        self.mock = MockRobot(name, self.port, *mock_args)
        self.server = start_server(name + '.server', self.port, self.domain, *server_args)
        self.client = RosClient(self.domain) if client else None
        if self.client:
            assert self.client.ready(), 'server not ready:\n' + self.server.output()

    def server_client_id(self):
        return self.mock.client_of('/gesture')

    def close(self):
        if self.client:
            self.client.close()
        self.server.stop()
        self.mock.stop()
