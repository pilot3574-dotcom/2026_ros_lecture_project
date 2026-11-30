import cv2
import mediapipe as mp
import time

from mediapipe.tasks import python
from mediapipe.tasks.python import vision

# 모델 경로
MODEL_PATH = "models/pose_landmarker_lite.task"

# MediaPipe 설정
base_options = python.BaseOptions(
    model_asset_path=MODEL_PATH
)

options = vision.PoseLandmarkerOptions(
    base_options=base_options,
    running_mode=vision.RunningMode.VIDEO,
    num_poses=1,
    min_pose_detection_confidence=0.5,
    min_tracking_confidence=0.5
)

# 웹캠 연결
cap = cv2.VideoCapture(0)

if not cap.isOpened():
    print("웹캠 연결 실패")
    exit()

print("웹캠 연결 성공!")

# FPS 계산용
prev_time = time.time()
timestamp_ms = 0

with vision.PoseLandmarker.create_from_options(options) as detector:

    while True:
        ret, frame = cap.read()

        if not ret:
            print("영상 읽기 실패")
            break

        frame = cv2.flip(frame, 1)

        # BGR -> RGB
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        # MediaPipe 이미지 생성
        mp_image = mp.Image(
            image_format=mp.ImageFormat.SRGB,
            data=rgb
        )

        timestamp_ms += 33

        # 관절 추론
        result = detector.detect_for_video(
            mp_image,
            timestamp_ms
        )

        # 관절 표시
        if result.pose_landmarks:

            landmarks = result.pose_landmarks[0]

            h, w, _ = frame.shape

            # 관절 연결선
            connections = vision.PoseLandmarksConnections.POSE_LANDMARKS

            for connection in connections:
                start = landmarks[connection.start]
                end = landmarks[connection.end]

                x1, y1 = int(start.x * w), int(start.y * h)
                x2, y2 = int(end.x * w), int(end.y * h)

                cv2.line(frame, (x1, y1), (x2, y2), (0, 255, 0), 2)

            # 주요 관절 표시
            important_points = {
                "Left Shoulder": 11,
                "Right Shoulder": 12,
                "Left Elbow": 13,
                "Right Elbow": 14,
                "Left Wrist": 15,
                "Right Wrist": 16
            }

            for name, idx in important_points.items():
                lm = landmarks[idx]

                x = int(lm.x * w)
                y = int(lm.y * h)

                cv2.circle(frame, (x, y), 7, (0, 0, 255), -1)

        # FPS 표시
        current_time = time.time()
        fps = 1.0 / max(current_time - prev_time, 1e-6)
        prev_time = current_time

        cv2.putText(
            frame,
            f"FPS: {fps:.1f}",
            (20, 40),
            cv2.FONT_HERSHEY_SIMPLEX,
            1,
            (255, 0, 0),
            2
        )

        cv2.imshow("ArmPi Human Motion Tracking", frame)

        if cv2.waitKey(1) & 0xFF == 27:
            break

cap.release()
cv2.destroyAllWindows()