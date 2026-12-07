
import argparse
import signal
import sys
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
import roslibpy

from armpi_interfaces.action import SetMode
from armpi_interfaces.srv import PickObject

JOINT_TOPICS = {
    'joint1': '/joint1_controller/command_duration',
    'joint2': '/joint2_controller/command_duration',
    'joint3': '/joint3_controller/command_duration',
    'joint4': '/joint4_controller/command_duration',
    'joint5': '/joint5_controller/command_duration',
    'r_joint': '/r_joint_controller/command_duration',
}

# 손가락 번호 -> 로봇 쪽 gesture_pick.py가 집을 색
OBJECT_COLORS = {1: 'red', 2: 'blue', 3: 'green'}
PICK_TIMEOUT_SEC = 60.0  # 이 시간 안에 done/failed가 안 오면 취소
ROBOT_ACK_TIMEOUT_SEC = 5.0  # 이 시간 안에 로봇이 busy 등 아무 응답도 없으면 gesture_pick 미실행으로 판단
CANCEL_FLUSH_SEC = 0.5       # 종료 직전 cancel 이 실제로 전송되도록 연결을 끊기 전 대기

DEFAULT_ROBOT_HOST = '192.168.100.2'
DEFAULT_ROBOT_PORT = 9090

REST_HOME_RAD = {
    'joint1': 0.0,
    'joint2': 0.5236,    # +30°
    'joint3': -1.3614,   # -78°
    'joint4': -1.7593,   # -100.8°
    'joint5': 0.0,
    'r_joint': -1.5708,  # -90°
}


class PickPlaceServer(Node):
    def __init__(self, host=DEFAULT_ROBOT_HOST, port=DEFAULT_ROBOT_PORT):
        super().__init__('armpi_pick_place_server')
        self.cb_group = ReentrantCallbackGroup()
        self.active_mode = 'TRACKING'
        self.is_busy = False
        self.is_transitioning = False      # 모드 전환(홈 복귀) 진행 중 여부
        self._state_lock = threading.Lock()  # 모드/작업 상태를 여러 콜백이 동시에 바꾸지 못하게 보호

        self.mode_pub = self.create_publisher(String, '/armpi/current_mode', 10)

        # 라즈베리파이 rosbridge 연결 (관절 제어 및 /usb_cam 구독 공용)
        self.ros_client = roslibpy.Ros(host=host, port=port)
        try:
            self.ros_client.run(timeout=5)
        except Exception as e:
            try:
                self.ros_client.terminate()
            except Exception:
                pass
            raise ConnectionError(f'rosbridge({host}:{port}) 연결 실패: {e}') from e

        self.pubs = {}
        for name, topic in JOINT_TOPICS.items():
            pub = roslibpy.Topic(self.ros_client, topic, 'hiwonder_servo_msgs/CommandDuration')
            pub.advertise()
            self.pubs[name] = pub

        # [팀원 작업 영역 1] 로봇 쪽 자동 파지 노드(robot_side/gesture_pick.py, ROS1) 연결
        #   /gesture             (PC -> 로봇) "red" / "blue" / "green" / "cancel"
        #   /gesture_pick/status (로봇 -> PC) "busy:<색>" / "done:<색>" / "failed:<색>" / "canceled" / "rejected:busy"
        # 색 인식·좌표 계산·IK·집기/놓기는 로봇 컨테이너 안의 Hiwonder 라이브러리로 처리한다.
        self.pick_cmd_pub = roslibpy.Topic(self.ros_client, '/gesture', 'std_msgs/String')
        self.pick_cmd_pub.advertise()
        self._pick_status = None
        self._pick_status_event = threading.Event()
        self._pick_ack_event = threading.Event()  # 로봇이 명령을 받았다는 첫 응답(busy 등)
        self.pick_status_sub = roslibpy.Topic(self.ros_client, '/gesture_pick/status', 'std_msgs/String')
        self.pick_status_sub.subscribe(self._on_pick_status)

        self._action_server = ActionServer(
            self, SetMode, '/armpi/set_mode',
            execute_callback=self.execute_set_mode,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group
        )
        self._pick_srv = self.create_service(
            PickObject, '/armpi/pick_object',
            self.handle_pick_object,
            callback_group=self.cb_group
        )

        self._abort_sub = self.create_subscription(
            String, '/armpi/abort_pick',
            self._on_abort_pick,
            10,
            callback_group=self.cb_group
        )

        self.publish_mode(self.active_mode)
        self.get_logger().info('ArmPi Action/Service 서버 준비 완료 (초기 모드: TRACKING)')

    def publish_mode(self, mode_str):
        msg = String()
        msg.data = mode_str
        self.mode_pub.publish(msg)

    def _on_pick_status(self, msg):
        status = msg.get('data', '')
        self.get_logger().info(f'[ROBOT] {status}')
        self._pick_ack_event.set()
        # busy는 진행 알림일 뿐이므로 대기를 끝내지 않는다
        if not status.startswith('busy'):
            self._pick_status = status
            self._pick_status_event.set()

    def _on_abort_pick(self, msg):
        if msg.data.strip().upper() == 'STOP' and self.is_busy:
            self.get_logger().warn('[ABORT] 주먹(0) 중단 신호 수신 -> 현재 파지 작업 즉시 취소!')
            self.send_pick_command('cancel')
            self._pick_status = 'canceled'
            self._pick_ack_event.set()
            self._pick_status_event.set()

    def robot_connected(self):
        return bool(self.ros_client.is_connected)

    def send_pick_command(self, text):
        self.pick_cmd_pub.publish(roslibpy.Message({'data': text}))

    def send_pose_rad(self, pose_rad, duration=1.5):
        for name, rad in pose_rad.items():
            self.pubs[name].publish(roslibpy.Message({
                'data': float(rad),
                'duration': float(duration)
            }))

    # ==========================================================
    # 1. 모드 전환 Action (즉시 정지 -> 홈 복귀 -> 모드 확정)
    # ==========================================================
    def execute_set_mode(self, goal_handle):
        target = goal_handle.request.target_mode.upper()
        result = SetMode.Result()

        # 상태 확인과 '전환 중' 표시를 한 번에(lock) 처리 -> 동시에 들어온 전환 요청은 하나만 실행
        with self._state_lock:
            if target not in ('TRACKING', 'AUTO') or self.is_busy or self.is_transitioning:
                reason = '잘못된 모드이거나 작업 중입니다.'
            elif not self.robot_connected():
                reason = '로봇(rosbridge) 연결이 끊겨 모드를 전환할 수 없습니다.'
            else:
                reason = None
                self.is_transitioning = True
        if reason:
            result.success = False
            result.active_mode = self.active_mode
            result.message = reason
            goal_handle.abort()
            return result
        try:
            return self._run_mode_transition(goal_handle, target, result)
        finally:
            with self._state_lock:
                self.is_transitioning = False

    def _run_mode_transition(self, goal_handle, target, result):

        # (1) 즉시 정지: TRANSITIONING 상태 발행으로 Tracking 명령 차단
        self.publish_mode('TRANSITIONING')
        fb = SetMode.Feedback()
        fb.step_status = '기존 제어 정지 및 홈 자세 복귀 중'
        fb.progress = 0.3
        goal_handle.publish_feedback(fb)

        # (2) 홈 자세(REST_HOME_RAD) 1.5초 복귀 (Cancel 요청 감시)
        self.send_pose_rad(REST_HOME_RAD, duration=1.5)
        for _ in range(16):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                # 방송 상태와 서버 내부 상태를 같게 맞춤 (PAUSED 에서는 집기 요청 거부, 다시 1/2 로 전환 가능)
                self.active_mode = 'PAUSED'
                self.publish_mode('PAUSED')
                result.success = False
                result.active_mode = 'PAUSED'
                result.message = '모드 전환 취소됨'
                return result
            time.sleep(0.1)

        # (3) 모드 확정 및 상태 전파
        self.active_mode = target
        self.publish_mode(self.active_mode)
        fb.step_status = f'{target} 모드 확정 완료'
        fb.progress = 1.0
        goal_handle.publish_feedback(fb)

        goal_handle.succeed()
        result.success = True
        result.active_mode = self.active_mode
        result.message = f'{target} 전환 완료'
        self.get_logger().info(f'모드 확정: {self.active_mode}')
        return result

    # ==========================================================
    # 2. 자동 파지 Service 수신부 (1, 2, 3번 물체 요청 처리)
    # ==========================================================
    def handle_pick_object(self, request, response):
        obj_id = request.object_id
        with self._state_lock:
            if self.active_mode != 'AUTO' or self.is_transitioning:
                response.accepted = False
                response.message = 'AUTO 모드가 아니거나 모드 전환 중입니다.'
                return response
            if self.is_busy or obj_id not in (1, 2, 3):
                response.accepted = False
                response.message = '이미 작업 중이거나 유효하지 않은 번호(1~3)입니다.'
                return response
            if not self.robot_connected():
                response.accepted = False
                response.message = '로봇(rosbridge) 연결이 끊겨 있습니다.'
                return response
            self.is_busy = True
        threading.Thread(target=self._pick_worker, args=(obj_id,), daemon=True).start()
        response.accepted = True
        response.message = f'{obj_id}번 물체 작업 요청 수락됨'
        return response

    def _pick_worker(self, obj_id):
        try:
            self.publish_mode(f'AUTO_BUSY:{obj_id}')
            self.execute_pick_and_place(obj_id)
        finally:
            self.is_busy = False
            if self.active_mode == 'AUTO':
                self.publish_mode('AUTO')

    def execute_pick_and_place(self, object_id: int):
        """
        [팀원 작업 영역 2]
        object_id (1, 2, 3)에 해당하는 색상의 물체를 로봇 카메라로 인식하고
        접근 -> 파지 -> 이동 -> 배치 -> 홈 복귀(REST_HOME_RAD) 동작을 구현하는 함수입니다.
        관절 이동 명령은 self.send_pose_rad({'joint1': ..., ...}, duration=1.5) 를 사용하세요.
        """
        color = OBJECT_COLORS[object_id]
        self._pick_status = None
        self._pick_status_event.clear()
        self._pick_ack_event.clear()

        self.get_logger().info(f'{object_id}번 물체({color}) 자동 파지 요청 -> 로봇')
        self.send_pick_command(color)

        if not self._pick_ack_event.wait(timeout=ROBOT_ACK_TIMEOUT_SEC):
            # 로봇 쪽 gesture_pick.py 가 실행 중이 아니면 busy 응답이 오지 않는다 -> 60초 기다리지 않음
            self.get_logger().error(
                f'{ROBOT_ACK_TIMEOUT_SEC:.0f}초 동안 로봇 응답 없음: 로봇 Docker 안에서 gesture_pick.py 실행 여부를 확인하세요.')
            self.send_pick_command('cancel')
            self._pick_status = self._pick_status or 'no_response'
        elif not self._wait_pick_status(PICK_TIMEOUT_SEC):
            if not self.robot_connected():
                self._pick_status = 'disconnected'
            else:
                self.get_logger().warn(f'{PICK_TIMEOUT_SEC:.0f}초 안에 완료되지 않아 작업을 취소합니다.')
                self.send_pick_command('cancel')
                self._wait_pick_status(5.0)

        status = self._pick_status or 'timeout'
        if status.startswith('done'):
            self.get_logger().info(f'{object_id}번 물체({color}) 옮기기 완료')
        else:
            self.get_logger().warn(f'{object_id}번 물체({color}) 작업 실패/중단: {status}')

        if status.startswith('rejected'):
            # 로봇이 이미 다른 작업 중 -> 그 동작과 충돌하지 않도록 홈 자세 명령을 보내지 않는다
            self.get_logger().warn('로봇이 다른 작업 중이라 홈 자세 복귀 명령을 생략합니다.')
            return
        if status == 'disconnected':
            self.get_logger().error('작업 중 로봇(rosbridge) 연결이 끊겼습니다. 로봇 상태를 직접 확인하세요.')
            return

        # gesture_pick.py는 자체 대기 자세로 끝나므로 팀 공통 홈 자세로 맞춘다
        self.send_pose_rad(REST_HOME_RAD, duration=1.5)
        time.sleep(1.6)

    def _wait_pick_status(self, timeout):
        """로봇 결과를 기다리되, 연결이 끊기면 즉시 False 반환."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self._pick_status_event.wait(timeout=0.2):
                return True
            if not self.robot_connected():
                return False
        return False


def parse_args(argv):
    parser = argparse.ArgumentParser(description='ArmPi 모드 전환(Action) / 자동 집기(Service) 서버')
    parser.add_argument('--host', default=DEFAULT_ROBOT_HOST, help='로봇 rosbridge IP (기본값: 192.168.100.2)')
    parser.add_argument('--port', type=int, default=DEFAULT_ROBOT_PORT, help='rosbridge 포트 (기본값: 9090)')
    return parser.parse_known_args(argv)[0]


def main():
    args = parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init()
    try:
        node = PickPlaceServer(args.host, args.port)
    except ConnectionError as e:
        print(f'[오류] {e}')
        print('로봇 전원, 이더넷 연결(192.168.100.2), 로봇 Docker 안 rosbridge(9090) 실행 여부를 확인하세요.')
        rclpy.try_shutdown()
        sys.exit(1)
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # 정리 중 두 번째 Ctrl+C(ros2 launch + 터미널)가 와도 cancel 전송·종료를 끝까지 수행
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            if node.robot_connected():
                node.send_pick_command('cancel')
                time.sleep(CANCEL_FLUSH_SEC)  # 보낸 직후 연결을 끊으면 cancel 이 유실됨(테스트로 확인)
            node.pick_status_sub.unsubscribe()
            node.pick_cmd_pub.unadvertise()
            for p in node.pubs.values():
                p.unadvertise()
        except Exception:
            pass
        node.ros_client.terminate()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()