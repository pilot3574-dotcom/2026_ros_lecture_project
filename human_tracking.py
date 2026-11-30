import cv2
import mediapipe as mp
import time
import math
import rclpy

from sensor_msgs.msg import JointState
from mediapipe.tasks import python
from mediapipe.tasks.python import vision


# ==============================
# ROS 2 설정
# ==============================

rclpy.init()

node = rclpy.create_node('human_arm_controller')

publisher = node.create_publisher(
    JointState,
    '/joint_states',
    10
)

joint_names = [
    'joint1',
    'joint2',
    'joint3',
    'joint4',
    'joint5',
    'r_joint'
]

filtered_angle = 0.0          # joint2 필터값
filtered_joint3 = 0.0
filtered_joint4 = 0.0
filtered_gripper = -40.0
target_joint4 = 0.0
target_gripper = -40.0

current_gesture = None
gesture_candidate = None
gesture_count = 0
baseline_upper_arm_angle = None

# ==============================
# MediaPipe 모델 설정
# ==============================

POSE_MODEL = "models/pose_landmarker_lite.task"
HAND_MODEL = "models/hand_landmarker.task"

pose_options = vision.PoseLandmarkerOptions(
    base_options=python.BaseOptions(
        model_asset_path=POSE_MODEL
    ),
    running_mode=vision.RunningMode.VIDEO
)

hand_options = vision.HandLandmarkerOptions(
    base_options=python.BaseOptions(
        model_asset_path=HAND_MODEL
    ),
    running_mode=vision.RunningMode.VIDEO,
    num_hands=2
)


# ==============================
# 손가락 개수 계산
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

    if palm_width > 0 and thumb_distance / palm_width > 0.65:
        count += 1

    for tip in [8, 12, 16, 20]:
        if landmarks[tip].y < landmarks[tip - 2].y:
            count += 1

    return count

def update_gesture(fingers):

    global target_joint4
    global target_gripper
    global current_gesture
    global gesture_candidate
    global gesture_count

    # 제어할 제스처만 허용
    if fingers not in [0, 2, 5]:
        gesture_candidate = None
        gesture_count = 0
        return

    # 연속 인식 횟수 확인
    if fingers == gesture_candidate:
        gesture_count += 1
    else:
        gesture_candidate = fingers
        gesture_count = 1

    # 6프레임 연속 인식 시 확정
    if gesture_count < 6:
        return

    # 이미 처리한 동작이면 무시
    if current_gesture == fingers:
        return

    current_gesture = fingers

    if fingers == 5:
        target_joint4 = 0.0
        target_gripper = -40.0

    elif fingers == 2:
        target_joint4 = -25.0
        target_gripper = -40.0

    elif fingers == 0:
        target_joint4 = -25.0
        target_gripper = 0.0

    print(
        f"Gesture: {fingers} fingers | "
        f"Joint4: {target_joint4} | "
        f"Gripper: {target_gripper}"
    )

# ==============================
# 팔꿈치 각도 계산
# ==============================

def calculate_angle(a, b, c):

    ba = [
        a.x - b.x,
        a.y - b.y
    ]

    bc = [
        c.x - b.x,
        c.y - b.y
    ]

    dot = ba[0] * bc[0] + ba[1] * bc[1]

    norm_ba = math.hypot(*ba)
    norm_bc = math.hypot(*bc)

    if norm_ba == 0 or norm_bc == 0:
        return 0

    cosine = dot / (norm_ba * norm_bc)
    cosine = max(-1.0, min(1.0, cosine))

    angle = math.degrees(math.acos(cosine))

    return 180 - angle


# ==============================
# ROS 2 관절값 발행
# ==============================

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

cap = cv2.VideoCapture(0)

if not cap.isOpened():
    print("웹캠 연결 실패")
    node.destroy_node()
    rclpy.shutdown()
    exit()

print("Human Tracking + ROS 2 시작!")


timestamp_ms = 0


try:

    with vision.PoseLandmarker.create_from_options(pose_options) as pose_detector, \
         vision.HandLandmarker.create_from_options(hand_options) as hand_detector:

        while rclpy.ok():

            ret, frame = cap.read()

            if not ret:
                break

            frame = cv2.flip(frame, 1)

            rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

            mp_image = mp.Image(
                image_format=mp.ImageFormat.SRGB,
                data=rgb
            )

            timestamp_ms += 33

            pose_result = pose_detector.detect_for_video(
                mp_image,
                timestamp_ms
            )

            hand_result = hand_detector.detect_for_video(
                mp_image,
                timestamp_ms
            )

            # ==============================
            # Pose 인식 및 관절 제어
            # ==============================

            if pose_result.pose_landmarks:

                landmarks = pose_result.pose_landmarks[0]

                # 3차원 Pose 좌표 추출
                world_landmarks = pose_result.pose_world_landmarks[0]

                # 사람 팔 관절 좌표
                shoulder = landmarks[11]
                elbow = landmarks[13]
                wrist = landmarks[15]

                # =================================
                # joint3: 팔꿈치 굽힘 각도 제어
                # =================================

                elbow_angle = calculate_angle(
                    shoulder,
                    elbow,
                    wrist
                )

                target_joint3 = max(
                    0.0,
                    min(90.0, elbow_angle * 90.0 / 150.0)
                )

                filtered_joint3 += 0.2 * (
                    target_joint3 - filtered_joint3
                )

                # =================================
                # joint2: 상완(어깨~팔꿈치) 방향 제어
                # =================================

                dx = elbow.x - shoulder.x
                dy = elbow.y - shoulder.y

                upper_arm_angle = math.degrees(
                    math.atan2(dx, -dy)
                )

                if baseline_upper_arm_angle is None:
                    baseline_upper_arm_angle = upper_arm_angle
                    print(f"joint2 기준 상완 각도: {baseline_upper_arm_angle:.1f}")

                relative_upper_arm = (
                    upper_arm_angle - baseline_upper_arm_angle + 180
                ) % 360 - 180

                target_joint2 = max(
                    -60.0,
                    min(60.0, -relative_upper_arm)
                )

                filtered_angle += 0.15 * (
                    target_joint2 - filtered_angle
                )

                filtered_joint4 += 0.08 * (
                    target_joint4 - filtered_joint4
                )

                filtered_gripper += 0.08 * (
                    target_gripper - filtered_gripper
                )

                publish_joint(
                    filtered_angle,
                    filtered_joint3,
                    filtered_joint4,
                    filtered_gripper
                )
 
                cv2.putText(
                    frame,
                    f"Human Elbow: {elbow_angle:.1f}",
                    (20, 150),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 255),
                    2
                )

                cv2.putText(
                    frame,
                    f"Robot Joint2: {filtered_angle:.1f}",
                    (20, 190),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (0, 255, 0),
                    2
                )

                cv2.putText(
                    frame,
                    f"Robot Joint3: {filtered_joint3:.1f}",
                    (20, 230),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (255, 0, 255),
                    2
                )

                h, w, _ = frame.shape

                keypoints = {
                    "Right Shoulder": 11,
                    "Left Shoulder": 12,
                    "Right Elbow": 13,
                    "Left Elbow": 14,
                    "Right Wrist": 15,
                    "Left Wrist": 16
                }

                for name, idx in keypoints.items():

                    lm = landmarks[idx]

                    x = int(lm.x * w)
                    y = int(lm.y * h)

                    cv2.circle(
                        frame,
                        (x, y),
                        7,
                        (0, 255, 255),
                        -1
                    )

                    cv2.putText(
                        frame,
                        name,
                        (x + 10, y),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 255),
                        2
                    )

            # ==============================
            # Hand 인식
            # ==============================

            if hand_result.hand_landmarks:

                for i, landmarks in enumerate(hand_result.hand_landmarks):

                    fingers = count_fingers(landmarks)

                    # MediaPipe의 손 좌우 판별
                    raw_handedness = hand_result.handedness[i][0].category_name
                    handedness = "Right" if raw_handedness == "Left" else "Left"

                    # 오른손만 로봇 제어
                    if handedness == "Right":
                        update_gesture(fingers)

                    for connection in vision.HandLandmarksConnections.HAND_CONNECTIONS:

                        start = landmarks[connection.start]
                        end = landmarks[connection.end]

                        h, w, _ = frame.shape

                        x1, y1 = int(start.x * w), int(start.y * h)
                        x2, y2 = int(end.x * w), int(end.y * h)

                        cv2.line(
                            frame,
                            (x1, y1),
                            (x2, y2),
                            (0, 255, 0),
                            2
                        )

                    for lm in landmarks:

                        x = int(lm.x * w)
                        y = int(lm.y * h)

                        cv2.circle(
                            frame,
                            (x, y),
                            4,
                            (0, 0, 255),
                            -1
                        )

                    cv2.putText(
                        frame,
                        f"{handedness}: {fingers}",
                        (20, 50 + i * 40),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.8,
                        (255, 0, 0),
                        2
                    )

            # ROS 콜백 처리
            rclpy.spin_once(node, timeout_sec=0)

            cv2.imshow("Human Tracking", frame)

            if cv2.waitKey(1) & 0xFF == 27:
                break


finally:

    cap.release()
    cv2.destroyAllWindows()

    node.destroy_node()
    rclpy.shutdown()

    print("Human Tracking 종료")