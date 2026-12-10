import argparse
import math
import os
import signal
import time



import cv2
import mediapipe as mp
import roslibpy
import base64
import numpy as np
import rclpy

from rclpy.action import ActionClient
from std_msgs.msg import String
from armpi_interfaces.action import SetMode
from armpi_interfaces.srv import PickObject
from mediapipe.tasks import python
from mediapipe.tasks.python import vision





# ==============================

# 기본 설정 및 전역 상태 (human_tracking.py 로직 유지)

# ==============================



SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

POSE_MODEL = os.path.join(SCRIPT_DIR, "models", "pose_landmarker_lite.task")

HAND_MODEL = os.path.join(SCRIPT_DIR, "models", "hand_landmarker.task")



JOINT_TOPICS = {

    'joint1': '/joint1_controller/command_duration',

    'joint2': '/joint2_controller/command_duration',

    'joint3': '/joint3_controller/command_duration',

    'joint4': '/joint4_controller/command_duration',

    'joint5': '/joint5_controller/command_duration',

    'r_joint': '/r_joint_controller/command_duration',

}



# 실물 안전 범위 제한 (라디안, URDF 제한보다 보수적으로 설정)

JOINT_LIMITS_RAD = {

    'joint1': (-1.50, 1.50),

    'joint2': (-1.05, 1.05),   # 약 ±60°

    'joint3': (-1.57, 1.57),   # 약 ±90° (URDF 최대 ±2.09)

    'joint4': (-1.45, 1.45),   # 약 ±83° (URDF 최대 ±2.09)

    'joint5': (-1.50, 1.50),

    'r_joint': (-1.50, 0.70),  # 약 -86° ~ +40°

}



# 관절 회전 방향 부호 (반대로 움직이는 관절은 1 <-> -1 로 변경)

JOINT_SIGN = {

    'joint2': 1,   # 상완(어깨~팔꿈치)

    'joint3': -1,  # 팔꿈치 굽힘 (앞쪽으로 굽도록 -1)

    'joint4': -1,   # 손목(제스처 5/2/0)

}



GRIPPER_OPEN_DEG = -70.0 # 열림, 음수일 수록 더 벌림

GRIPPER_CLOSE_DEG = -15.0 # 닫힘, 양수일 수록 더 오므림



# 손목(joint4) 민감도 튜닝

WRIST_GAIN = 2.0              # 배율 (클수록 손목을 조금만 꺾어도 크게 움직임)

WRIST_MAX_DEG = 80.0          # 최대 가동 각도 (±deg)

WRIST_FILTER_ALPHA = 0.25     # 반응 속도 (0.1~0.4, 클수록 빠름 / 작을수록 부드러움)



filtered_angle = 0.0          # joint2 필터값 (deg)

filtered_joint3 = 0.0         # joint3 필터값 (deg)

filtered_joint4 = 0.0         # joint4 필터값 (deg)

filtered_gripper = GRIPPER_OPEN_DEG   # r_joint 필터값 (deg)

target_joint4 = 0.0

target_gripper = GRIPPER_OPEN_DEG

# 관절별 데드밴드 (도 단위)
JOINT_DEADBAND_DEG = {
    'joint1': 1.5,
    'joint2': 0.15,
    'joint3': 0.15,
    'joint4': 0.5,
    'joint5': 1.5,
    'r_joint': 1.5,
}

# 마지막으로 실제 전송한 관절 각도
last_sent_angles = {}

current_gesture = None

gesture_candidate = None

gesture_count = 0

baseline_upper_arm_angle = None





def clamp(val, low, high):

    return max(low, min(high, val))

MAX_STEP_DEG = 15.0  


def limit_step_rad(name, target_rad, last_angles, max_step_deg=MAX_STEP_DEG):
    if name not in last_angles:
        return target_rad
    max_step_rad = math.radians(max_step_deg)
    diff = target_rad - last_angles[name]
    if abs(diff) > max_step_rad:
        return last_angles[name] + math.copysign(max_step_rad, diff)
    return target_rad


MAX_SPEED_DEG_PER_SEC = 55.0  # 초당 최대 회전 속도 제한 (확확 튐 원천 차단)


def step_toward(current, target, max_step):
    diff = target - current
    if abs(diff) <= max_step:
        return target
    return current + math.copysign(max_step, diff)



# ==============================

# 손가락 개수 계산 (원본 동일)

# ==============================



def count_fingers(landmarks):

    count = 0



    palm_width = math.dist(

        [landmarks[5].x, landmarks[5].y, landmarks[5].z],

        [landmarks[17].x, landmarks[17].y, landmarks[17].z]

    )



    thumb_distance = math.dist(
        [landmarks[4].x, landmarks[4].y, landmarks[4].z],
        [landmarks[5].x, landmarks[5].y, landmarks[5].z]
    )

    thumb_tip_to_pinky = math.dist(
        [landmarks[4].x, landmarks[4].y],
        [landmarks[17].x, landmarks[17].y]
    )

    thumb_ip_to_pinky = math.dist(
        [landmarks[3].x, landmarks[3].y],
        [landmarks[17].x, landmarks[17].y]
    )

    # 엄지가 바깥쪽으로 확실히 펼쳐진 경우에만 카운트 (1, 2 제스처 시 엄지 오인식 방지)
    if palm_width > 0 and thumb_distance / palm_width > 0.78 and thumb_tip_to_pinky > thumb_ip_to_pinky * 1.05:
        count += 1



    for tip in [8, 12, 16, 20]:

        if landmarks[tip].y < landmarks[tip - 2].y:

            count += 1



    return count





def update_gesture(fingers, joint4_mode='wrist'):

    global target_joint4

    global target_gripper

    global current_gesture

    global gesture_candidate

    global gesture_count



    if fingers not in [0, 2, 5]:

        gesture_candidate = None

        gesture_count = 0

        return



    if fingers == gesture_candidate:

        gesture_count += 1

    else:

        gesture_candidate = fingers

        gesture_count = 1



    if gesture_count < 6:

        return



    if current_gesture == fingers:

        return



    current_gesture = fingers



    if fingers == 5:

        if joint4_mode == 'gesture':

            target_joint4 = 0.0

        target_gripper = GRIPPER_OPEN_DEG

    elif fingers == 2:

        if joint4_mode == 'gesture':

            target_joint4 = -25.0

        target_gripper = GRIPPER_OPEN_DEG

    elif fingers == 0:

        if joint4_mode == 'gesture':

            target_joint4 = -25.0

        target_gripper = GRIPPER_CLOSE_DEG



    print(

        f"Gesture: {fingers} fingers | "

        f"Joint4: {target_joint4:.1f} | "

        f"Gripper: {target_gripper:.1f}"

    )





# ==============================

# 팔꿈치 / 손목 각도 계산

# ==============================



def calculate_angle(a, b, c):

    ba = [a.x - b.x, a.y - b.y]

    bc = [c.x - b.x, c.y - b.y]



    dot = ba[0] * bc[0] + ba[1] * bc[1]

    norm_ba = math.hypot(*ba)

    norm_bc = math.hypot(*bc)



    if norm_ba == 0 or norm_bc == 0:

        return 0



    cosine = dot / (norm_ba * norm_bc)

    cosine = max(-1.0, min(1.0, cosine))

    angle = math.degrees(math.acos(cosine))

    return 180 - angle



def calculate_angle_3d(a, b, c):
    """3D 월드 좌표(m) 기반 팔꿈치 굽힘각 계산 (카메라 앞뒤 움직임 왜곡 방지)"""
    ba = [a.x - b.x, a.y - b.y, a.z - b.z]
    bc = [c.x - b.x, c.y - b.y, c.z - b.z]

    dot = ba[0] * bc[0] + ba[1] * bc[1] + ba[2] * bc[2]
    norm_ba = math.sqrt(ba[0] ** 2 + ba[1] ** 2 + ba[2] ** 2)
    norm_bc = math.sqrt(bc[0] ** 2 + bc[1] ** 2 + bc[2] ** 2)

    if norm_ba < 1e-6 or norm_bc < 1e-6:
        return 0.0

    cosine = clamp(dot / (norm_ba * norm_bc), -1.0, 1.0)
    return 180.0 - math.degrees(math.acos(cosine))





def calculate_signed_angle(v1, v2):

    """두 2D 벡터 사이의 부호 있는 사잇각(deg, -180 ~ +180) 반환"""

    if math.hypot(*v1) < 1e-6 or math.hypot(*v2) < 1e-6:

        return 0.0

    cross = v1[0] * v2[1] - v1[1] * v2[0]

    dot = v1[0] * v2[0] + v1[1] * v2[1]

    return math.degrees(math.atan2(cross, dot))





def parse_args():

    parser = argparse.ArgumentParser(

        description="Windows 웹캠 + MediaPipe → ArmPi FPV (ROS 1 Noetic rosbridge) 실물 제어"

    )

    parser.add_argument(

        "--host",

        default="192.168.100.2",

        help="라즈베리파이 IP 주소 (기본값: 192.168.100.2)"

    )

    parser.add_argument(

        "--gripper-open",

        type=float,

        default=GRIPPER_OPEN_DEG,

        help="그리퍼 열림 각도 deg (더 음수일수록 더 벌림)"

    )

    parser.add_argument(

        "--gripper-close",

        type=float,

        default=GRIPPER_CLOSE_DEG,

        help="그리퍼 닫힘 각도 deg (더 양수일수록 더 오므림)"

    )

    parser.add_argument(

        "--port",

        type=int,

        default=9090,

        help="rosbridge 포트 (기본값: 9090)"

    )

    parser.add_argument(

        "--camera",

        type=int,

        default=0,

        help="OpenCV 웹캠 인덱스 (기본값: 0)"

    )

    parser.add_argument(

        "--rate",

        type=float,

        default=20.0,

        help="서보 명령 최대 전송 주기 Hz (기본값: 20Hz )"

    )

    parser.add_argument(

        "--duration",

        type=float,

        default=0.13,

        help="추적 중 서보 이동 시간(초) (기본값: 0.13s)"

    )

    parser.add_argument(

        "--only-joint",

        choices=['all', 'joint2', 'joint3', 'joint4', 'r_joint'],

        default='all',

        help="특정 관절 1개만 테스트할 때 지정 (기본값: all)"

    )

    parser.add_argument(

        "--joint4-mode",

        choices=['wrist', 'gesture'],

        default='wrist',

        help="joint4 제어 방식: wrist(실제 손목 굽힘 추적, 기본값) / gesture(손가락 5·2·0개)"

    )

    parser.add_argument(

        "--dry-run",

        action="store_true",

        help="실제 서보 명령을 보내지 않고 전송될 값만 콘솔에 출력"

    )

    parser.add_argument(

        "--home",

        action="store_true",

        help="웹캠을 켜지 않고 로봇을 부팅 기본(대기) 자세로 복귀 후 종료"

    )

    return parser.parse_args()





# ArmPi FPV 부팅 초기(대기) 자세 (rostopic echo /joint_states 실측값)

REST_HOME_RAD = {

    'joint1': 0.0,

    'joint2': 0.5236,    # +30°

    'joint3': -1.3614,   # -78°

    'joint4': -1.7593,   # -100.8°

    'joint5': 0.0,

    'r_joint': -1.5708,  # -90°

}



last_sent_dir = {}  # 관절별 직전 이동 방향 (+1, -1)


def send_exact_pose(publishers, pose_rad, duration_sec=1.5, dry_run=False):
    global last_sent_angles
    for name, rad in pose_rad.items():
        if not dry_run:
            publishers[name].publish(roslibpy.Message({
                'data': float(rad),
                'duration': float(duration_sec)
            }))
    last_sent_angles.update(pose_rad)
    last_sent_dir.clear()
    if dry_run:
        summary = ", ".join(f"{k}:{math.degrees(v):.1f}deg" for k, v in pose_rad.items())
        print(f"[DRY-RUN POSE dur={duration_sec:.2f}s] {summary}")


def send_joint_commands(publishers, joint_angles_rad, duration_sec,
                        only_joint='all', dry_run=False, force_send=False):
    global last_sent_angles
    if only_joint == 'all':
        targets = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'r_joint']
    else:
        targets = [only_joint]

    sent = {}
    for name in targets:
        low, high = JOINT_LIMITS_RAD[name]
        rad = clamp(joint_angles_rad[name], low, high)

        if not force_send and name in last_sent_angles:
            diff_deg = abs(math.degrees(rad - last_sent_angles[name]))
            if diff_deg < JOINT_DEADBAND_DEG[name]:
                continue

        sent[name] = rad
        last_sent_angles[name] = rad
        cmd_dur = float(duration_sec)

        if not dry_run:
            publishers[name].publish(roslibpy.Message({
                'data': float(rad),
                'duration': cmd_dur
            }))

    if dry_run and sent:
        summary = ", ".join(f"{k}:{math.degrees(v):.1f}deg" for k, v in sent.items())
        print(f"[DRY-RUN dur={duration_sec:.2f}s] {summary}")






def main():

    global filtered_angle

    global filtered_joint3

    global filtered_joint4

    global filtered_gripper

    global target_joint4

    global target_gripper

    global baseline_upper_arm_angle

    global GRIPPER_OPEN_DEG

    global GRIPPER_CLOSE_DEG



    args = parse_args()

    GRIPPER_OPEN_DEG = args.gripper_open

    GRIPPER_CLOSE_DEG = args.gripper_close

    filtered_gripper = GRIPPER_OPEN_DEG

    target_gripper = GRIPPER_OPEN_DEG



    print(f"ArmPi FPV rosbridge 연결 시도 중... ws://{args.host}:{args.port}")

    ros_client = roslibpy.Ros(host=args.host, port=args.port)

    try:

        ros_client.run(timeout=5)

    except Exception as e:

        print(f"[오류] rosbridge 연결 실패: {e}")

        print("라즈베리파이 IP와 9090 포트(방화벽/네트워크)를 확인하세요.")

        return



    if not ros_client.is_connected:

        print("[오류] rosbridge에 연결되지 않았습니다.")

        return



    print("rosbridge 연결 성공!")

    latest_robot_frame = None

    def on_robot_cam(msg):
        nonlocal latest_robot_frame
        raw = base64.b64decode(msg['data'])
        arr = np.frombuffer(raw, dtype=np.uint8)
        img = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if img is not None:
            latest_robot_frame = img

    robot_cam_sub = roslibpy.Topic(
        ros_client, '/gesture_pick/image_result/compressed', 'sensor_msgs/CompressedImage'
    )
    robot_cam_sub.subscribe(on_robot_cam)

    rclpy.init()
    ros2_node = rclpy.create_node('human_tracking_client')
    mode_action_client = ActionClient(ros2_node, SetMode, '/armpi/set_mode')
    pick_srv_client = ros2_node.create_client(PickObject, '/armpi/pick_object')
    abort_pub = ros2_node.create_publisher(String, '/armpi/abort_pick', 10)

    current_mode = 'TRACKING'
    auto_digit_candidate = None
    auto_digit_count = 0
    fist_count = 0          # AUTO 모드 주먹(0) 연속 프레임 수 (숫자 선택 카운트와 분리)
    trigger_locked = False

    def on_mode_msg(msg):
        nonlocal current_mode, armed, trigger_locked, auto_digit_count, auto_digit_candidate, fist_count
        prev_mode = current_mode
        current_mode = msg.data
        if current_mode != 'TRACKING':
            armed = False
        if current_mode == 'AUTO':
            auto_digit_count = 0
            auto_digit_candidate = None
            fist_count = 0
            # 작업이 끝나 AUTO_BUSY -> AUTO 로 돌아온 경우에는 잠금 유지 (같은 숫자를 들고 있어도 반복 집기 방지)
            # 다음 선택은 주먹(0)으로 잠금을 해제한 뒤 가능 / 모드 전환으로 AUTO 에 들어온 경우만 바로 해제
            if not prev_mode.startswith('AUTO_BUSY'):
                trigger_locked = False

    ros2_node.create_subscription(String, '/armpi/current_mode', on_mode_msg, 10)

    def request_mode_switch(target_mode):
        if not mode_action_client.wait_for_server(timeout_sec=0.5):
            print("[경고] 모드 전환 Action 서버가 준비되지 않았습니다.")
            return
        goal = SetMode.Goal()
        goal.target_mode = target_mode
        mode_action_client.send_goal_async(goal)
        print(f">>> [MODE 전환 요청] -> {target_mode}")


    publishers = {}

    for name, topic_name in JOINT_TOPICS.items():

        pub = roslibpy.Topic(

            ros_client,

            topic_name,

            'hiwonder_servo_msgs/CommandDuration'

        )

        pub.advertise()

        publishers[name] = pub



    if args.home:

        print(">>> [HOME] ArmPi FPV 부팅 기본 자세로 1.5초 동안 복귀합니다...")

        time.sleep(0.2)

        send_exact_pose(publishers, REST_HOME_RAD, duration_sec=1.5, dry_run=args.dry_run)

        time.sleep(1.8)

        for pub in publishers.values():

            pub.unadvertise()

        ros_client.terminate()

        print("기본 자세 복귀 완료!")

        return



    pose_options = vision.PoseLandmarkerOptions(

        base_options=python.BaseOptions(model_asset_path=POSE_MODEL),

        running_mode=vision.RunningMode.VIDEO

    )

    hand_options = vision.HandLandmarkerOptions(

        base_options=python.BaseOptions(model_asset_path=HAND_MODEL),

        running_mode=vision.RunningMode.VIDEO,

        num_hands=2

    )



    cap = cv2.VideoCapture(args.camera)

    if not cap.isOpened():

        print(f"[오류] 웹캠(인덱스 {args.camera}) 연결 실패")

        for pub in publishers.values():

            pub.unadvertise()

        ros_client.terminate()

        return



    print("==============================================")

    print("ArmPi FPV 실물 제어 준비 완료 (초기 상태: PAUSED)")

    print(f" - 제어 대상: {args.only_joint} | 주기: {args.rate}Hz | duration: {args.duration}s")

    print(" - [SPACE] : 제어 시작 / 일시정지 (비상정지)")

    print(" - [H]     : 일시정지 + 로봇 부팅 기본(대기) 자세로 복귀 (1.5초)")

    print(" - [0]     : 일시정지 + 일자 중립 자세(0°)로 이동 (1.5초)")

    print(" - [R]     : joint2 기준 상완 각도 초기화")

    print(" - [ESC]   : 종료")

    print("==============================================")


    armed = False
    initial_transition_pending = False
    cmd_joint2 = 0.0
    cmd_joint3 = 0.0
    last_traj_time = time.monotonic()
    send_interval = 1.0 / max(args.rate, 1.0)
    last_send_time = 0.0
    last_timestamp_ms = 0
    last_pose_seen = time.monotonic()
    cam_fail_count = 0


    try:

        with vision.PoseLandmarker.create_from_options(pose_options) as pose_detector, \
             vision.HandLandmarker.create_from_options(hand_options) as hand_detector:



            while ros_client.is_connected:

                rclpy.spin_once(ros2_node, timeout_sec=0.0)

                ret, frame = cap.read()
                if not ret:
                    cam_fail_count += 1
                    if cam_fail_count >= 10:
                        print("[오류] 웹캠 프레임 연속 수신 실패로 종료합니다.")
                        break
                    continue
                cam_fail_count = 0

                frame = cv2.flip(frame, 1)
                rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
                mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

                now_ms = int(time.monotonic() * 1000)
                timestamp_ms = max(last_timestamp_ms + 1, now_ms)
                last_timestamp_ms = timestamp_ms



                pose_result = pose_detector.detect_for_video(mp_image, timestamp_ms)

                hand_result = hand_detector.detect_for_video(mp_image, timestamp_ms)



                pose_elbow = None

                pose_wrist = None



                # Hand 인식 (오른손 제스처 및 손목 굽힘 계산)

                if pose_result.pose_landmarks:

                    pose_lms = pose_result.pose_landmarks[0]

                    pose_elbow = pose_lms[13]

                    pose_wrist = pose_lms[15]



                if hand_result.hand_landmarks:

                    h, w, _ = frame.shape

                    for i, hand_lms in enumerate(hand_result.hand_landmarks):

                        fingers = count_fingers(hand_lms)

                        raw_handedness = hand_result.handedness[i][0].category_name

                        handedness = "Right" if raw_handedness == "Left" else "Left"



                        if handedness == "Right":

                            if current_mode == 'TRACKING':
                                update_gesture(fingers, joint4_mode=args.joint4_mode)
                            elif current_mode.startswith('AUTO'):
                                if fingers == 0:
                                    auto_digit_candidate = None
                                    auto_digit_count = 0
                                    fist_count += 1
                                    cv2.putText(
                                        frame, f"ABORT / RESET: {min(fist_count, 8)}/8",
                                        (20, 220), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 0, 255), 2
                                    )
                                    if fist_count == 8:
                                        trigger_locked = False
                                        abort_pub.publish(String(data='STOP'))
                                        print(">>> [AUTO] 주먹(0) 확인 -> 현재 작업 즉시 중단 및 잠금 해제!")
                                elif fingers in (1, 2, 3) and not trigger_locked and current_mode == 'AUTO':
                                    fist_count = 0
                                    
                                    if fingers == auto_digit_candidate:
                                        auto_digit_count += 1
                                    else:
                                        auto_digit_candidate = fingers
                                        auto_digit_count = 1
                                    cv2.putText(
                                        frame, f"SELECT OBJ {fingers}: {auto_digit_count}/20",
                                        (20, 220), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 255), 2
                                    )
                                    if auto_digit_count >= 20 and pick_srv_client.service_is_ready():
                                        trigger_locked = True
                                        req = PickObject.Request()
                                        req.object_id = fingers
                                        pick_srv_client.call_async(req)
                                        print(f">>> [AUTO SERVICE] {fingers}번 물체 파지 요청 전송")
                                else:
                                    auto_digit_candidate = None
                                    auto_digit_count = 0
                                    fist_count = 0



                            # wrist 모드: 전완(팔꿈치->손목) vs 손(손목->중지 뿌리) 사잇각으로 joint4 제어

                            if args.joint4_mode == 'wrist' and pose_elbow is not None and pose_wrist is not None:

                                v_forearm = (

                                    pose_wrist.x - pose_elbow.x,

                                    pose_wrist.y - pose_elbow.y

                                )

                                v_hand = (

                                    hand_lms[9].x - hand_lms[0].x,

                                    hand_lms[9].y - hand_lms[0].y

                                )

                                wrist_bend_deg = calculate_signed_angle(v_forearm, v_hand)

                                target_joint4 = clamp(

                                    wrist_bend_deg * WRIST_GAIN,

                                    -WRIST_MAX_DEG,

                                    WRIST_MAX_DEG

                                )



                                cv2.line(

                                    frame,

                                    (int(hand_lms[0].x * w), int(hand_lms[0].y * h)),

                                    (int(hand_lms[9].x * w), int(hand_lms[9].y * h)),

                                    (0, 165, 255),

                                    3

                                )

                                cv2.putText(

                                    frame,

                                    f"Wrist Bend: {wrist_bend_deg:.1f} deg",

                                    (20, 185),

                                    cv2.FONT_HERSHEY_SIMPLEX,

                                    0.7,

                                    (0, 165, 255),

                                    2

                                )



                        for connection in vision.HandLandmarksConnections.HAND_CONNECTIONS:

                            s = hand_lms[connection.start]

                            e = hand_lms[connection.end]

                            cv2.line(

                                frame,

                                (int(s.x * w), int(s.y * h)),

                                (int(e.x * w), int(e.y * h)),

                                (0, 255, 0),

                                2

                            )



                        cv2.putText(

                            frame,

                            f"{handedness}: {fingers}",

                            (20, 80 + i * 35),

                            cv2.FONT_HERSHEY_SIMPLEX,

                            0.8,

                            (255, 0, 0),

                            2

                        )



                # Pose 인식 및 각도 계산 / 명령 발행

                if pose_result.pose_landmarks:

                    last_pose_seen = time.monotonic()

                    landmarks = pose_result.pose_landmarks[0]

                    shoulder = landmarks[11]

                    elbow = landmarks[13]

                    wrist = landmarks[15]



                    now = time.monotonic()
                    dt = clamp(now - last_traj_time, 0.005, 0.1)
                    last_traj_time = now
                    max_step = MAX_SPEED_DEG_PER_SEC * dt

                    # 3D 월드 좌표 우선 사용 (카메라 앞뒤 움직임 시 각도 튐 방지)
                    if pose_result.pose_world_landmarks:
                        w_lms = pose_result.pose_world_landmarks[0]
                        w_shoulder, w_elbow, w_wrist = w_lms[11], w_lms[13], w_lms[15]
                        elbow_angle = calculate_angle_3d(w_shoulder, w_elbow, w_wrist)
                        dx = w_elbow.x - w_shoulder.x
                        dy = w_elbow.y - w_shoulder.y
                        min_arm_len = 0.06
                    else:
                        elbow_angle = calculate_angle(shoulder, elbow, wrist)
                        dx = elbow.x - shoulder.x
                        dy = elbow.y - shoulder.y
                        min_arm_len = 0.03

                    # joint3: 1차 노이즈 평활 + 속도 제한 연속 램프
                    target_joint3 = clamp(elbow_angle * 90.0 / 150.0, 0.0, 90.0)
                    filtered_joint3 += 0.18 * (target_joint3 - filtered_joint3)
                    cmd_joint3 = step_toward(cmd_joint3, filtered_joint3, max_step)

                    # joint2: 1차 노이즈 평활 + 속도 제한 연속 램프
                    if math.hypot(dx, dy) > min_arm_len:
                        upper_arm_angle = math.degrees(math.atan2(dx, -dy))

                        if baseline_upper_arm_angle is None:
                            baseline_upper_arm_angle = upper_arm_angle
                            print(f"joint2 기준 상완 각도: {baseline_upper_arm_angle:.1f}")

                        relative_upper_arm = (
                            upper_arm_angle - baseline_upper_arm_angle + 180
                        ) % 360 - 180

                        target_joint2 = clamp(-relative_upper_arm, -60.0, 60.0)
                        filtered_angle += 0.18 * (target_joint2 - filtered_angle)
                    cmd_joint2 = step_toward(cmd_joint2, filtered_angle, max_step)

                    j4_alpha = WRIST_FILTER_ALPHA if args.joint4_mode == 'wrist' else 0.08
                    filtered_joint4 += j4_alpha * (target_joint4 - filtered_joint4)
                    filtered_gripper += 0.08 * (target_gripper - filtered_gripper)

                    if current_mode == 'TRACKING' and armed and (now - last_send_time >= send_interval):
                        joint_angles_rad = {
                            'joint1': 0.0,
                            'joint2': math.radians(JOINT_SIGN['joint2'] * cmd_joint2),
                            'joint3': math.radians(JOINT_SIGN['joint3'] * cmd_joint3),
                            'joint4': math.radians(JOINT_SIGN['joint4'] * filtered_joint4),
                            'joint5': 0.0,
                            'r_joint': math.radians(filtered_gripper),
                        }

                        for k in joint_angles_rad:
                            joint_angles_rad[k] = limit_step_rad(
                                k, joint_angles_rad[k], last_sent_angles
                            )

                        if initial_transition_pending:
                            send_joint_commands(
                                publishers,
                                joint_angles_rad,
                                1.5,
                                only_joint=args.only_joint,
                                dry_run=args.dry_run,
                                force_send=True
                            )
                            initial_transition_pending = False
                            last_send_time = now + 1.5
                        else:
                            last_send_time = now
                            send_joint_commands(
                                publishers,
                                joint_angles_rad,
                                args.duration,
                                only_joint=args.only_joint,
                                dry_run=args.dry_run
                            )



                    cv2.putText(

                        frame,

                        f"J2:{filtered_angle:.1f}  J3:{filtered_joint3:.1f}  J4({args.joint4_mode}):{filtered_joint4:.1f}  Grip:{filtered_gripper:.1f}",

                        (20, 150),

                        cv2.FONT_HERSHEY_SIMPLEX,

                        0.6,

                        (0, 255, 0),

                        2

                    )



                    h, w, _ = frame.shape

                    for idx in [11, 12, 13, 14, 15, 16]:

                        lm = landmarks[idx]

                        cv2.circle(frame, (int(lm.x * w), int(lm.y * h)), 6, (0, 255, 255), -1)

                else:
                    lost_sec = time.monotonic() - last_pose_seen
                    cv2.putText(
                        frame,
                        f"POSE LOST - HOLDING ({lost_sec:.1f}s)",
                        (20, 150),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (0, 165, 255),
                        2
                    )
                    if armed and lost_sec > 3.0:
                        armed = False
                        initial_transition_pending = False
                        print(">>> [AUTO-PAUSED] 3초 이상 인식 유실로 안전 일시정지")



                # 상태 표시 배너

                status_text = f"[{current_mode}] " + (

                    f"ARMED ({args.only_joint}) - SPACE to PAUSE"

                    if armed else

                    f"PAUSED ({args.only_joint}) - 1:Track / 2:Auto / SPACE:Start"

                )

                status_color = (0, 0, 255) if armed else (0, 200, 255)

                cv2.putText(

                    frame,

                    status_text,

                    (20, 35),

                    cv2.FONT_HERSHEY_SIMPLEX,

                    0.75,

                    status_color,

                    2

                )



                cv2.imshow("ArmPi FPV Real Robot Control", frame)

                if latest_robot_frame is not None:
                    cv2.imshow("ArmPi Wrist Camera", latest_robot_frame)



                key = cv2.waitKey(1) & 0xFF

                if key == 27:  # ESC

                    break

                elif key == ord('1'):
                    armed = False
                    request_mode_switch('TRACKING')
                elif key == ord('2'):
                    armed = False
                    request_mode_switch('AUTO')

                elif key in (32, ord('h'), ord('H'), ord('0')) and current_mode != 'TRACKING':
                    # AUTO / 모드 전환 중에는 자동 집기 동작과 충돌하므로 직접 모터 명령 키를 막는다
                    print(f">>> [무시] {current_mode} 상태에서는 SPACE/H/0 키를 사용할 수 없습니다. "
                          "(AUTO 작업 중단은 주먹, 수동 제어는 '1' 로 TRACKING 전환)")
                elif key == 32:  # SPACE
                    armed = not armed
                    if armed:
                        initial_transition_pending = True
                        print(">>> [ARMED] 실물 로봇 제어 시작! (초기 1.5초 저속 전환)")
                    else:
                        initial_transition_pending = False
                        if last_sent_angles:
                            send_exact_pose(
                                publishers, last_sent_angles,
                                duration_sec=0.1, dry_run=args.dry_run
                            )
                        print(">>> [PAUSED] 실물 로봇 제어 일시정지 (현재 위치 고정)")
                elif key in (ord('h'), ord('H')):
                    armed = False
                    initial_transition_pending = False
                    print(">>> [HOME / PAUSED] 부팅 기본(대기) 자세로 1.5초 동안 복귀")
                    send_exact_pose(publishers, REST_HOME_RAD, duration_sec=1.5, dry_run=args.dry_run)
                    filtered_angle = math.degrees(REST_HOME_RAD['joint2']) * JOINT_SIGN['joint2']
                    filtered_joint3 = math.degrees(REST_HOME_RAD['joint3']) * JOINT_SIGN['joint3']
                    filtered_joint4 = math.degrees(REST_HOME_RAD['joint4']) * JOINT_SIGN['joint4']
                    filtered_gripper = math.degrees(REST_HOME_RAD['r_joint'])
                    target_joint4 = filtered_joint4
                    target_gripper = filtered_gripper
                    cmd_joint2 = filtered_angle
                    cmd_joint3 = filtered_joint3
                elif key == ord('0'):
                    armed = False
                    initial_transition_pending = False
                    print(">>> [ZERO / PAUSED] 일자 중립 자세(0°)로 1.5초 동안 이동")
                    zero_rad = {
                        'joint1': 0.0,
                        'joint2': 0.0,
                        'joint3': 0.0,
                        'joint4': 0.0,
                        'joint5': 0.0,
                        'r_joint': math.radians(GRIPPER_OPEN_DEG),
                    }
                    send_exact_pose(publishers, zero_rad, duration_sec=1.5, dry_run=args.dry_run)
                    filtered_angle = 0.0
                    filtered_joint3 = 0.0
                    filtered_joint4 = 0.0
                    filtered_gripper = GRIPPER_OPEN_DEG
                    target_joint4 = 0.0
                    target_gripper = GRIPPER_OPEN_DEG
                    cmd_joint2 = 0.0
                    cmd_joint3 = 0.0

                elif key in (ord('r'), ord('R')):

                    baseline_upper_arm_angle = None

                    print("joint2 기준 상완 각도 초기화")



    except KeyboardInterrupt:
        print("\n>>> Ctrl+C 입력 -> 프로그램 종료")

    finally:

        signal.signal(signal.SIGINT, signal.SIG_IGN)  # 정리 중 두 번째 Ctrl+C 무시

        cap.release()

        cv2.destroyAllWindows()

        for pub in publishers.values():

            pub.unadvertise()

        ros_client.terminate()

        ros2_node.destroy_node()

        rclpy.try_shutdown()  # Ctrl+C 시 이미 종료된 경우에도 오류 없이 처리

        print("ArmPi FPV 실물 제어 종료")





if __name__ == "__main__":

    main()


