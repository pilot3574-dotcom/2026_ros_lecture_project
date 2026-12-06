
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

REST_HOME_RAD = {
    'joint1': 0.0,
    'joint2': 0.5236,    # +30°
    'joint3': -1.3614,   # -78°
    'joint4': -1.7593,   # -100.8°
    'joint5': 0.0,
    'r_joint': -1.5708,  # -90°
}


class PickPlaceServer(Node):
    def __init__(self):
        super().__init__('armpi_pick_place_server')
        self.cb_group = ReentrantCallbackGroup()
        self.active_mode = 'TRACKING'
        self.is_busy = False

        self.mode_pub = self.create_publisher(String, '/armpi/current_mode', 10)

        # 라즈베리파이 rosbridge 연결 (관절 제어 및 /usb_cam 구독 공용)
        self.ros_client = roslibpy.Ros(host='192.168.100.2', port=9090)
        self.ros_client.run(timeout=5)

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
        # busy는 진행 알림일 뿐이므로 대기를 끝내지 않는다
        if not status.startswith('busy'):
            self._pick_status = status
            self._pick_status_event.set()

    def _on_abort_pick(self, msg):
      if msg.data.strip().upper() == 'STOP' and self.is_busy:
          self.get_logger().warn('[ABORT] 주먹(0) 중단 신호 수신 -> 현재 파지 작업 즉시 취소!')
          self.send_pick_command('cancel')
          self._pick_status = 'canceled'
          self._pick_status_event.set()

    def _on_abort_pick(self, msg):
        if msg.data.strip().upper() == 'STOP' and self.is_busy:
            self.get_logger().warn('[ABORT] 주먹(0) 중단 신호 수신 -> 현재 파지 작업 즉시 취소!')
            self.send_pick_command('cancel')
            self._pick_status = 'canceled'
            self._pick_status_event.set()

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

        if target not in ('TRACKING', 'AUTO') or self.is_busy:
            result.success = False
            result.active_mode = self.active_mode
            result.message = '잘못된 모드이거나 작업 중입니다.'
            goal_handle.abort()
            return result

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
        if self.active_mode != 'AUTO':
            response.accepted = False
            response.message = 'AUTO 모드가 아닙니다.'
            return response
        if self.is_busy or obj_id not in (1, 2, 3):
            response.accepted = False
            response.message = '이미 작업 중이거나 유효하지 않은 번호(1~3)입니다.'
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

        self.get_logger().info(f'{object_id}번 물체({color}) 자동 파지 요청 -> 로봇')
        self.send_pick_command(color)

        if not self._pick_status_event.wait(timeout=PICK_TIMEOUT_SEC):
            self.get_logger().warn(f'{PICK_TIMEOUT_SEC:.0f}초 안에 완료되지 않아 작업을 취소합니다.')
            self.send_pick_command('cancel')
            self._pick_status_event.wait(timeout=5.0)

        status = self._pick_status or 'timeout'
        if status.startswith('done'):
            self.get_logger().info(f'{object_id}번 물체({color}) 옮기기 완료')
        else:
            self.get_logger().warn(f'{object_id}번 물체({color}) 작업 실패/중단: {status}')

        # gesture_pick.py는 자체 대기 자세로 끝나므로 팀 공통 홈 자세로 맞춘다
        self.send_pose_rad(REST_HOME_RAD, duration=1.5)
        time.sleep(1.6)


def main():
    rclpy.init()
    node = PickPlaceServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        try:
            node.send_pick_command('cancel')
            node.pick_status_sub.unsubscribe()
            node.pick_cmd_pub.unadvertise()
        except Exception:
            pass
        for p in node.pubs.values():
            p.unadvertise()
        node.ros_client.terminate()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()