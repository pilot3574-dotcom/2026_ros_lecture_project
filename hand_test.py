import cv2
import mediapipe as mp
import time
import math

from mediapipe.tasks import python
from mediapipe.tasks.python import vision

# 모델 경로
MODEL_PATH = "models/hand_landmarker.task"

# MediaPipe 설정
base_options = python.BaseOptions(
    model_asset_path=MODEL_PATH
)

options = vision.HandLandmarkerOptions(
    base_options=base_options,
    running_mode=vision.RunningMode.VIDEO,
    num_hands=2,
    min_hand_detection_confidence=0.5,
    min_hand_presence_confidence=0.5,
    min_tracking_confidence=0.5
)

# 손가락 관절 인덱스
FINGER_TIPS = [4, 8, 12, 16, 20]

# 손가락 개수 계산
def count_fingers(landmarks, handedness):

    count = 0

    # 엄지: 손바닥 너비로 정규화한 거리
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

    # 나머지 네 손가락
    for tip in [8, 12, 16, 20]:
        if landmarks[tip].y < landmarks[tip - 2].y:
            count += 1

    return count

# 웹캠 연결
cap = cv2.VideoCapture(0)

if not cap.isOpened():
    print("웹캠 연결 실패")
    exit()

print("Hand Tracking 시작! ESC를 누르면 종료됩니다.")

timestamp_ms = 0
prev_time = time.time()

with vision.HandLandmarker.create_from_options(options) as detector:

    while True:

        ret, frame = cap.read()

        if not ret:
            print("영상 읽기 실패")
            break

        # 좌우 반전
        frame = cv2.flip(frame, 1)

        # RGB 변환
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        mp_image = mp.Image(
            image_format=mp.ImageFormat.SRGB,
            data=rgb
        )

        timestamp_ms += 33

        result = detector.detect_for_video(
            mp_image,
            timestamp_ms
        )

        if result.hand_landmarks:

            for i, landmarks in enumerate(result.hand_landmarks):

                raw_handedness = result.handedness[i][0].category_name

                handedness = "Left" if raw_handedness == "Right" else "Right"

                # 손가락 관절 연결선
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

                # 관절 점 표시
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

                # 손가락 개수
                fingers = count_fingers(landmarks, handedness)

                cv2.putText(
                    frame,
                    f"{handedness}: {fingers} fingers",
                    (20, 50 + i * 50),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.8,
                    (255, 0, 0),
                    2
                )

        # FPS 계산
        current_time = time.time()

        fps = 1.0 / max(current_time - prev_time, 1e-6)

        prev_time = current_time

        cv2.putText(
            frame,
            f"FPS: {fps:.1f}",
            (20, frame.shape[0] - 20),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.7,
            (255, 255, 0),
            2
        )

        cv2.imshow("ArmPi Hand Tracking", frame)

        if cv2.waitKey(1) & 0xFF == 27:
            break

cap.release()
cv2.destroyAllWindows()