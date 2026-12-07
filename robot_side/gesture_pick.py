#!/usr/bin/python3
# coding=utf8
# ArmPi FPV 제스처 연동 픽앤플레이스 테스트 노드 (Hiwonder object_pallezting 기반)
# - /gesture (std_msgs/String) 구독: "red", "blue", "green", "cancel"
# - 해당 색 블록 1개를 손목 카메라로 인식 → 집기 → place_position에 놓기 → 대기
# - 동작 중 "cancel" 수신 시 안전 복귀 후 정지
# - /gesture_pick/status (std_msgs/String) 발행: 진행 상태를 PC(pick_place_node.py)에 알림
#     busy:<색>   작업 시작
#     done:<색>   집기·놓기 완료
#     failed:<색> 놓기 실패
#     canceled    cancel 수신으로 중단
#     rejected:busy  이미 작업 중이라 요청 무시
# 실행 위치: 로봇(Raspberry Pi 5)의 ROS1 Noetic Docker 컨테이너 안 (Hiwonder 워크스페이스 source 필요)

import cv2
import copy
import math
import queue
import rospy
import signal
import threading
import numpy as np
import base64

from sensor_msgs.msg import CompressedImage

from sensor_msgs.msg import Image
from std_msgs.msg import String

from warehouse.msg import Grasp
from hiwonder_servo_msgs.msg import MultiRawIdPosDur
from ros_robot_controller.msg import RGBState, RGBsState, BuzzerState

from armpi_fpv_common import pid, misc, common
from hiwonder_servo_controllers import bus_servo_control
from armpi_fpv_kinematics.kinematics_control import set_pose_target

# ---------------- 사용자 설정 ----------------
STACK_MODE = False  # False: 같은 높이에 1개씩 놓기, True: 위로 탑쌓기

# 놓을 위치 x, y, z (m)
place_position = {
    'red':   [0.14, 0.0, 0.01],
    'green': [0.14, 0.0, 0.01],
    'blue':  [0.14, 0.0, 0.01],
}
# --------------------------------------------

d_color_map = 30
color_z_min = 0.003   # 집기 높이 하한(m) - 덜 내려가면 0.005(5mm)씩 더 낮추기 (예: 0.0, -0.005)
color_z_max = 0.008   # 집기 높이 상한(m) - 기존 0.015에서 7mm 낮춤
d_color_y = 20
color_y_adjust = 400
center_x = 320

# 초기에는 대기 상태 (tag 미사용)
target_data = ((), ())
running = False
lock = threading.RLock()
status_pub = None  # main에서 생성


def publish_status(text):
    if status_pub is not None:
        status_pub.publish(String(data=text))
    rospy.loginfo(f"[STATUS] {text}")

mask1 = cv2.imread('/home/ubuntu/armpi_fpv/src/object_sorting/scripts/mask1.jpg', 0)
mask2 = cv2.imread('/home/ubuntu/armpi_fpv/src/object_sorting/scripts/mask2.jpg', 0)
rows, cols = mask1.shape


def initMove(delay=True):
    with lock:
        bus_servo_control.set_servos(
            joints_pub, 1.5, ((1, 200), (2, 500), (3, 80), (4, 825), (5, 625), (6, 500))
        )
    if delay:
        rospy.sleep(2)


def set_rgb(r, g, b):
    rgb1 = RGBState()
    rgb1.id = 1
    rgb1.r, rgb1.g, rgb1.b = r, g, b
    rgb2 = RGBState()
    rgb2.id = 2
    rgb2.r, rgb2.g, rgb2.b = r, g, b
    msg = RGBsState()
    msg.data = [rgb1, rgb2]
    rgb_pub.publish(msg)


x_dis = 500
Y_DIS = 0
y_dis = Y_DIS
last_x_dis = x_dis
last_y_dis = y_dis
x_pid = pid.PID(P=0.01, I=0.001, D=0)
y_pid = pid.PID(P=0.000008, I=0, D=0)

stop_state = 0
move_state = 1
adjust = False
approach = False
rotation_angle = 0
start_move = False
adjust_error = False
box_rotation_angle = 0
last_box_rotation_angle = 0
detect_color = ()

count = 0
count_d = 0
count_timeout = 0
X = 0
Y = 0


def reset():
    global X, Y
    global adjust, approach, move_state, start_move, adjust_error
    global detect_color
    global x_dis, y_dis, last_x_dis, last_y_dis
    global rotation_angle, box_rotation_angle, last_box_rotation_angle
    global count, count_d, count_timeout

    with lock:
        X = 0
        Y = 0

        x_dis = 500
        y_dis = Y_DIS
        x_pid.clear()
        y_pid.clear()
        last_x_dis = x_dis
        last_y_dis = y_dis

        adjust = False
        approach = False
        start_move = False
        adjust_error = False

        move_state = 1
        set_rgb(0, 0, 0)
        rotation_angle = 0
        box_rotation_angle = 0
        last_box_rotation_angle = 0

        count = 0
        count_d = 0
        count_timeout = 0
        detect_color = target_data[0]


color_range = {}


def init():
    global stop_state, color_range

    rospy.loginfo("gesture_pick Init")
    color_range = rospy.get_param('/lab_config_manager/color_range_list', {})
    rospy.loginfo(f"로드된 LAB 색상 목록: {list(color_range.keys())}")
    initMove()
    stop_state = 0
    reset_position()
    reset()


place_z_color = copy.deepcopy(place_position['red'][2])


def reset_position():
    global place_z_color
    place_z_color = copy.deepcopy(place_position['red'][2])


roll_angle = 0
gripper_rotation = 0
F = 1000 / 240.0


def pick(grasps, have_adjust=False):
    global roll_angle, last_x_dis
    global adjust, x_dis, y_dis, adjust_error, gripper_rotation

    position = grasps.grasp_pos.position
    rotation = grasps.grasp_pos.rotation
    approach_vec = grasps.grasp_approach
    retreat = grasps.grasp_retreat

    target1 = set_pose_target(
        (position.y + approach_vec.y, position.x + approach_vec.x, position.z + approach_vec.z),
        rotation.r, [-90, 90], 0
    )
    target2 = set_pose_target((position.y, position.x, position.z), rotation.r, [-90, 90], 0)
    target3 = set_pose_target((position.y, position.x, position.z + grasps.up), rotation.r, [-90, 90], 0)
    target4 = set_pose_target(
        (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
        rotation.r, [-90, 90], 0
    )

    if not running:
        return False
    if target1[1] and target2[1] and target3[1] and target4[1]:
        if not have_adjust:
            servo_data = target1[1]
            bus_servo_control.set_servos(joints_pub, 1.8, ((3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1])))
            rospy.sleep(2)
            if not running:
                return False

            target2 = set_pose_target((position.y, position.x, position.z), rotation.r, [-90, 90], 0)
            servo_data = target2[1]
            bus_servo_control.set_servos(joints_pub, 1.5, ((3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1])))
            rospy.sleep(2)
            if not running:
                target4 = set_pose_target(
                    (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
                    rotation.r, [-90, 90], 0
                )
                servo_data = target4[1]
                bus_servo_control.set_servos(
                    joints_pub, 1, ((1, 200), (3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]))
                )
                rospy.sleep(1)
                return False

            roll_angle = target2[3][1]
            gripper_rotation = box_rotation_angle
            x_dis = last_x_dis = 1000 - target2[1][0]
            y_dis = 0

            if not adjust:
                adjust = True
                return True
        else:
            bus_servo_control.set_servos(joints_pub, 0.5, ((2, 500 + int(F * gripper_rotation)),))
            rospy.sleep(0.8)
            if not running:
                target4 = set_pose_target(
                    (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
                    rotation.r, [-90, 90], 0
                )
                servo_data = target4[1]
                bus_servo_control.set_servos(
                    joints_pub, 1, ((1, 200), (3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]))
                )
                rospy.sleep(1)
                return False

            bus_servo_control.set_servos(joints_pub, 0.5, ((1, grasps.grasp_posture),))
            rospy.sleep(0.8)
            if not running:
                bus_servo_control.set_servos(joints_pub, 0.5, ((1, grasps.pre_grasp_posture),))
                target4 = set_pose_target(
                    (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
                    rotation.r, [-90, 90], 0
                )
                rospy.sleep(0.5)
                servo_data = target4[1]
                bus_servo_control.set_servos(
                    joints_pub, 1, ((1, 200), (3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]))
                )
                rospy.sleep(1)
                return False

            if grasps.up != 0:
                target3 = set_pose_target((position.y, position.x, position.z + grasps.up), rotation.r, [-90, 90], 0)
                servo_data = target3[1]
                bus_servo_control.set_servos(joints_pub, 0.5, ((3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1])))
                rospy.sleep(0.6)
            if not running:
                bus_servo_control.set_servos(joints_pub, 0.5, ((1, grasps.pre_grasp_posture),))
                target4 = set_pose_target(
                    (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
                    rotation.r, [-90, 90], 0
                )
                rospy.sleep(0.5)
                servo_data = target4[1]
                bus_servo_control.set_servos(
                    joints_pub, 1, ((1, 200), (3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]))
                )
                rospy.sleep(1)
                return False

            target4 = set_pose_target(
                (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
                rotation.r, [-90, 90], 0
            )
            servo_data = target4[1]
            if servo_data != target3[1]:
                bus_servo_control.set_servos(joints_pub, 1, ((3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1])))
                rospy.sleep(1)
                if not running:
                    bus_servo_control.set_servos(joints_pub, 0.5, ((1, grasps.pre_grasp_posture),))
                    rospy.sleep(0.5)
                    return False

            bus_servo_control.set_servos(joints_pub, 1.5, ((2, 500), (3, 80), (4, 825), (5, 625)))
            rospy.sleep(1.5)
            if not running:
                bus_servo_control.set_servos(joints_pub, 0.5, ((1, grasps.pre_grasp_posture),))
                rospy.sleep(0.5)
                return False

            return target2[3][1]
    else:
        rospy.loginfo('pick failed')
        return False


def place(places):
    position = places.grasp_pos.position
    rotation = places.grasp_pos.rotation
    approach_vec = places.grasp_approach
    retreat = places.grasp_retreat

    target1 = set_pose_target(
        (position.y + approach_vec.y, position.x + approach_vec.x, position.z + approach_vec.z),
        rotation.r, [-90, 90], 0
    )
    target2 = set_pose_target((position.y, position.x, position.z), rotation.r, [-90, 90], 0)
    target3 = set_pose_target((position.y, position.x, position.z + places.up), rotation.r, [-90, 90], 0)
    target4 = set_pose_target(
        (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
        rotation.r, [-90, 90], 0
    )
    if not running:
        return False
    if target1[1] and target2[1] and target3[1] and target4[1]:
        servo_data = target1[1]
        bus_servo_control.set_servos(
            joints_pub, 1,
            ((1, places.pre_grasp_posture), (2, int(F * rotation.y)), (3, 150), (4, 825), (5, 625), (6, servo_data[0]))
        )
        rospy.sleep(1)
        if not running:
            bus_servo_control.set_servos(joints_pub, 0.5, ((1, places.grasp_posture),))
            rospy.sleep(0.5)
            return False

        target1 = set_pose_target(
            (position.y + approach_vec.y, position.x + approach_vec.x, position.z + approach_vec.z),
            rotation.r, [-90, 90], 0
        )
        servo_data = target1[1]
        bus_servo_control.set_servos(
            joints_pub, 1.5, ((3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]), (6, servo_data[0]))
        )
        rospy.sleep(1.6)
        if not running:
            bus_servo_control.set_servos(joints_pub, 0.5, ((1, places.grasp_posture),))
            rospy.sleep(0.5)
            return False

        target2 = set_pose_target((position.y, position.x, position.z), rotation.r, [-90, 90], 0)
        servo_data = target2[1]
        bus_servo_control.set_servos(
            joints_pub, 1, ((3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]), (6, servo_data[0]))
        )
        rospy.sleep(1.5)
        if not running:
            bus_servo_control.set_servos(joints_pub, 0.5, ((1, places.grasp_posture),))
            target4 = set_pose_target(
                (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
                rotation.r, [-90, 90], 0
            )
            rospy.sleep(0.5)
            servo_data = target4[1]
            bus_servo_control.set_servos(
                joints_pub, 1, ((1, 200), (3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]), (6, servo_data[0]))
            )
            rospy.sleep(1)
            return False

        if places.up != 0:
            target3 = set_pose_target((position.y, position.x, position.z + places.up), rotation.r, [-90, 90], 0)
            servo_data = target3[1]
            bus_servo_control.set_servos(
                joints_pub, 0.8, ((3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]), (6, servo_data[0]))
            )
            rospy.sleep(0.8)
        if not running:
            bus_servo_control.set_servos(joints_pub, 0.5, ((1, places.grasp_posture),))
            target4 = set_pose_target(
                (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
                rotation.r, [-90, 90], 0
            )
            rospy.sleep(0.5)
            servo_data = target4[1]
            bus_servo_control.set_servos(
                joints_pub, 1, ((1, 200), (3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]), (6, servo_data[0]))
            )
            rospy.sleep(1)
            return False

        bus_servo_control.set_servos(joints_pub, 0.4, ((1, places.pre_grasp_posture - 40),))
        rospy.sleep(0.8)
        bus_servo_control.set_servos(joints_pub, 0.5, ((1, places.grasp_posture),))
        rospy.sleep(1)
        if not running:
            target4 = set_pose_target(
                (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
                rotation.r, [-90, 90], 0
            )
            servo_data = target4[1]
            bus_servo_control.set_servos(
                joints_pub, 1, ((1, 200), (3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]), (6, servo_data[0]))
            )
            rospy.sleep(1)
            return False

        target4 = set_pose_target(
            (position.y + retreat.y, position.x + retreat.x, position.z + retreat.z),
            rotation.r, [-90, 90], 0
        )
        servo_data = target4[1]
        if servo_data != target3[1]:
            bus_servo_control.set_servos(
                joints_pub, 0.6, ((3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]), (6, servo_data[0]))
            )
            rospy.sleep(0.6)
            if not running:
                return False

        target1 = set_pose_target(
            (position.y + approach_vec.y, position.x + approach_vec.x, position.z + approach_vec.z),
            rotation.r, [-90, 90], 0
        )
        servo_data = target1[1]
        bus_servo_control.set_servos(
            joints_pub, 1, ((2, 500), (3, 80), (4, 825), (5, 625), (6, servo_data[0]))
        )
        rospy.sleep(1)
        if not running:
            return False

        return True
    else:
        rospy.loginfo('place failed')
        return False


grasps = Grasp()


def move():
    global grasps, approach, move_state, place_z_color, running, target_data

    dz = 0.027
    init_z = copy.deepcopy(place_position['red'][2])
    result = False

    while not rospy.is_shutdown():
        if running:
            if approach:
                if not adjust and move_state == 1:
                    grasps.grasp_pos.position.x = X
                    grasps.grasp_pos.position.y = Y
                    grasps.grasp_pos.position.z = misc.map(Y - 0.15, 0, 0.15, color_z_min, color_z_max)
                    grasps.grasp_pos.rotation.r = -175
                    grasps.up = 0
                    grasps.grasp_approach.y = -0.01
                    grasps.grasp_approach.z = 0.02
                    grasps.grasp_retreat.z = 0.04
                    grasps.grasp_posture = 570
                    grasps.pre_grasp_posture = 200

                    msg = BuzzerState()
                    msg.freq = 1900
                    msg.on_time = 0.1
                    msg.off_time = 0.9
                    msg.repeat = 1
                    buzzer_pub.publish(msg)

                    result = pick(grasps)
                    if result:
                        move_state = 2
                    else:
                        reset()
                        if running:
                            initMove(delay=False)
                elif not adjust and move_state == 2:
                    result = pick(grasps, have_adjust=True)
                    if not result:
                        reset()
                        if running:
                            initMove(delay=False)
                    else:
                        move_state = 3

                elif not adjust and move_state == 3:
                    if result:
                        position = copy.deepcopy(place_position[pick_color])
                        if STACK_MODE:
                            position[2] = place_z_color
                            place_z_color += dz
                            if round(position[2], 4) >= round(init_z + 2 * dz, 4):
                                place_z_color = init_z

                        if position[0] < 0:
                            yaw = int(120 + (90 + math.degrees(math.atan2(position[0], position[1]))))
                        else:
                            yaw = int(120 - (90 - math.degrees(math.atan2(position[0], position[1]))))

                        places = Grasp()
                        places.grasp_pos.position.x = position[0]
                        places.grasp_pos.position.y = position[1]
                        places.grasp_pos.position.z = position[2]
                        places.grasp_pos.rotation.r = result
                        places.grasp_pos.rotation.y = yaw
                        places.up = 0.0
                        places.grasp_approach.z = 0.02
                        places.grasp_retreat.z = 0.04
                        places.grasp_posture = 200
                        places.pre_grasp_posture = 570
                        placed = place(places)
                    else:
                        placed = False

                    with lock:
                      was_running = running
                      running = False
                      target_data = ((), ())
                    if was_running:
                        initMove(delay=False)
                    reset()
                    if placed:
                        publish_status(f"done:{pick_color}")
                    elif was_running:
                        # cancel로 멈춘 경우는 stop_running()이 이미 'canceled'를 보냄
                        publish_status(f"failed:{pick_color}")
                    rospy.loginfo("[GESTURE] 1회 작업 완료! 다음 제스처 대기 중...")
                else:
                    rospy.sleep(0.01)
            else:
                rospy.sleep(0.01)
        else:
            rospy.sleep(0.01)


th = threading.Thread(target=move)
th.setDaemon(True)
th.start()


def getROI(rot_angle):
    rotate1 = cv2.getRotationMatrix2D((rows * 0.5, cols * 0.5), int(rot_angle), 1)
    rotate_rotate1 = cv2.warpAffine(mask2, rotate1, (cols, rows))
    mask_and = cv2.bitwise_and(rotate_rotate1, mask1)
    rotate2 = cv2.getRotationMatrix2D((rows * 0.5, cols * 0.5), int(-rot_angle), 1)
    rotate_rotate2 = cv2.warpAffine(mask_and, rotate2, (cols, rows))
    frame_resize = cv2.resize(rotate_rotate2, (710, 710), interpolation=cv2.INTER_NEAREST)
    roi = frame_resize[40:280, 184:504]
    return roi


size = (320, 240)
last_x = 0
last_y = 0
pick_color = ''


def color_sort(img, target):
    global X, Y, count, adjust, approach, pick_color, adjust_error
    global x_dis, y_dis, detect_color, count_timeout, rotation_angle
    global box_rotation_angle, last_x_dis, last_y_dis, last_box_rotation_angle
    global last_x, last_y, count_d, start_move

    img_h, img_w = img.shape[:2]
    frame_resize = cv2.resize(img, size, interpolation=cv2.INTER_NEAREST)
    frame_lab = cv2.cvtColor(frame_resize, cv2.COLOR_BGR2LAB)

    max_area = 0
    color_area_max = None
    areaMaxContour_max = 0
    roi = getROI(rotation_angle)

    for i in color_range:
        if i in target and i in detect_color:
            target_color_range = color_range[i]
            frame_mask1 = cv2.inRange(frame_lab, tuple(target_color_range['min']), tuple(target_color_range['max']))
            frame_mask2 = cv2.bitwise_and(roi, frame_mask1)
            eroded = cv2.erode(frame_mask2, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
            dilated = cv2.dilate(eroded, cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3)))
            contours = cv2.findContours(dilated, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[-2]
            areaMaxContour, area_max = common.get_area_max_contour(contours)
            if areaMaxContour is not None and area_max > max_area and area_max > 100:
                max_area = area_max
                color_area_max = i
                areaMaxContour_max = areaMaxContour

    if max_area > 100:
        rect = cv2.minAreaRect(areaMaxContour_max)
        box_rotation_angle = rect[2]
        if box_rotation_angle > 45:
            box_rotation_angle = box_rotation_angle - 90

        box = np.int0(cv2.boxPoints(rect))
        for j in range(4):
            box[j, 0] = int(misc.map(box[j, 0], 0, size[0], 0, img_w))
            box[j, 1] = int(misc.map(box[j, 1], 0, size[1], 0, img_h))

        cv2.drawContours(img, [box], -1, common.range_rgb[color_area_max], 2)

        centerX = int(misc.map(
            ((areaMaxContour_max[areaMaxContour_max[:, :, 0].argmin()][0])[0] +
             (areaMaxContour_max[areaMaxContour_max[:, :, 0].argmax()][0])[0]) / 2,
            0, size[0], 0, img_w
        ))
        centerY = int(misc.map(
            (areaMaxContour_max[areaMaxContour_max[:, :, 1].argmin()][0])[1],
            0, size[1], 0, img_h
        ))

        # 검출 중심점(초록 원)과 목표 조준점(빨간 십자) 표시
        cv2.circle(img, (centerX, centerY), 6, (0, 255, 0), -1)
        cv2.drawMarker(img, (center_x, color_y_adjust), (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
        state_txt = "ADJUST" if adjust else ("APPROACH" if approach else "LOCK")
        cv2.putText(img, f"{color_area_max} [{state_txt}] ({centerX},{centerY}) Y:{Y:.3f}",
                    (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 255, 0), 2)

        if abs(centerX - last_x) <= 5 and abs(centerY - last_y) <= 5 and not start_move:
            count_d += 1
            if count_d > 5:
                count_d = 0
                start_move = True
                set_rgb(
                    common.range_rgb[color_area_max][2],
                    common.range_rgb[color_area_max][1],
                    common.range_rgb[color_area_max][0]
                )
                rospy.sleep(0.1)

                if 298 + d_color_map < centerY <= 424 + d_color_map:
                    Y = misc.map(centerY, 298 + d_color_map, 424 + d_color_map, 0.12, 0.12 - 0.04)
                elif 198 + d_color_map < centerY <= 298 + d_color_map:
                    Y = misc.map(centerY, 198 + d_color_map, 298 + d_color_map, 0.12 + 0.04, 0.12)
                elif 114 + d_color_map < centerY <= 198 + d_color_map:
                    Y = misc.map(centerY, 114 + d_color_map, 198 + d_color_map, 0.12 + 0.08, 0.12 + 0.04)
                elif 50 + d_color_map < centerY <= 114 + d_color_map:
                    Y = misc.map(centerY, 50 + d_color_map, 114 + d_color_map, 0.12 + 0.12, 0.12 + 0.08)
                elif 0 + d_color_map < centerY <= 50 + d_color_map:
                    Y = misc.map(centerY, 0 + d_color_map, 50 + d_color_map, 0.12 + 0.16, 0.12 + 0.12)
                else:
                    Y = 1
        else:
            count_d = 0

        last_x = centerX
        last_y = centerY
        if (not approach or adjust) and start_move:
            detect_color = (color_area_max,)
            x_pid.SetPoint = center_x
            x_pid.update(centerX)
            dx = x_pid.output
            x_dis += dx
            x_dis = max(0, min(1000, x_dis))

            if adjust:
                y_pid.SetPoint = color_y_adjust
                start_move = True
                centerY += (
                    abs(misc.map(70 * math.sin(math.pi / 4) / 2, 0, size[0], 0, img_w) *
                        math.sin(math.radians(abs(gripper_rotation) + 45)))
                    + 65 * math.sin(math.radians(abs(roll_angle)))
                )
                if Y < 0.12 + 0.04:
                    centerY += d_color_y
                if 0 < centerY - color_y_adjust <= 5:
                    centerY = color_y_adjust
                y_pid.update(centerY)

                dy = y_pid.output
                y_dis = max(-0.1, min(0.1, y_dis + dy))
            else:
                dy = 0

            if abs(dx) < 0.1 and abs(dy) < 0.0001 and (
                abs(last_box_rotation_angle - rect[2]) <= 10 or abs(last_box_rotation_angle - rect[2]) >= 80
            ):
                count += 1
                if (adjust and count > 10) or (not adjust and count >= 10):
                    count = 0
                    if adjust:
                        adjust = False
                    else:
                        rotation_angle = 240 * (x_dis - 500) / 1000.0
                        X = round(-Y * math.tan(math.radians(rotation_angle)), 4)
                        pick_color = detect_color[0]
                        adjust_error = False
                        approach = True
            else:
                count = 0

            if adjust and (abs(last_x_dis - x_dis) >= 2 or abs(last_y_dis - y_dis) > 0.002):
                position = grasps.grasp_pos.position
                rotation = grasps.grasp_pos.rotation
                target = set_pose_target((position.y + y_dis, position.x, position.z), rotation.r, [-90, 90], 0)
                if target:
                    servo_data = target[1]
                    bus_servo_control.set_servos(
                        joints_pub, 0.1,
                        ((3, servo_data[3]), (4, servo_data[2]), (5, servo_data[1]), (6, int(x_dis)))
                    )
                    rospy.sleep(0.1)
                    last_x_dis = x_dis
                    last_y_dis = y_dis
                else:
                    bus_servo_control.set_servos(joints_pub, 0.02, ((6, int(x_dis)),))
            else:
                bus_servo_control.set_servos(joints_pub, 0.02, ((6, int(x_dis)),))

            last_box_rotation_angle = rect[2]

    else:
        count_timeout += 1
        if count_timeout > 20:
            adjust_error = True
            count_timeout = 0
            detect_color = target_data[0]
    return img


def run():
    global stop_state
    try:
        image = image_queue.get(block=True, timeout=1)
    except queue.Empty:
        return

    if running and len(target_data[0]) != 0:
        image = color_sort(image, target_data[0])
    else:
        if stop_state:
            stop_state = 0
            initMove(delay=False)
            cv2.putText(image, "IDLE - Waiting /gesture", (15, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

    img_h, img_w = image.shape[:2]
    cv2.line(image, (int(img_w / 2 - 10), int(img_h / 2)), (int(img_w / 2 + 10), int(img_h / 2)), (0, 255, 255), 2)
    cv2.line(image, (int(img_w / 2), int(img_h / 2 - 10)), (int(img_w / 2), int(img_h / 2 + 10)), (0, 255, 255), 2)
    image_pub.publish(common.cv2_image2ros(image))
    ok, buf = cv2.imencode('.jpg', image, [int(cv2.IMWRITE_JPEG_QUALITY), 60])
    if ok:
        cmsg = CompressedImage()
        cmsg.format = 'jpeg'
        cmsg.data = buf.tobytes()
        image_comp_pub.publish(cmsg)


image_queue = queue.Queue(maxsize=2)


def image_callback(ros_image):
    rgb_image = np.ndarray(shape=(ros_image.height, ros_image.width, 3), dtype=np.uint8, buffer=ros_image.data)
    bgr_image = cv2.cvtColor(rgb_image, cv2.COLOR_RGB2BGR)
    if image_queue.full():
        image_queue.get()
    image_queue.put(bgr_image)


def start_running():
    global running
    with lock:
        running = True


def stop_running():
    global stop_state, running, target_data
    rospy.loginfo("[GESTURE] 작업 취소 / 정지")
    publish_status("canceled")
    with lock:
        running = False
        target_data = ((), ())
        if (not approach and start_move) or adjust:
            stop_state = 1
        reset_position()
        reset()


# ---------------- 제스처 콜백 ----------------
def gesture_cb(msg):
    global target_data, detect_color
    cmd = msg.data.strip()

    if cmd == 'cancel':
        stop_running()
        return

    if cmd in ('red', 'green', 'blue'):
        if running:
            rospy.loginfo(f"[GESTURE] 현재 작업 중이라 '{cmd}' 무시 (취소하려면 주먹)")
            publish_status("rejected:busy")
            return
        rospy.loginfo(f"[GESTURE] '{cmd}' 블록 탐색 및 집기 시작!")
        with lock:
            target_data = ((cmd,), ())
            detect_color = (cmd,)
        reset()
        start_running()
        publish_status(f"busy:{cmd}")
    else:
        rospy.logwarn(f"[GESTURE] 알 수 없는 command: {cmd}")


def shutdown(sig, frame):
    stop_running()
    rospy.signal_shutdown('shutdown')


if __name__ == '__main__':
    rospy.init_node('gesture_pick', log_level=rospy.INFO)

    joints_pub = rospy.Publisher('/servo_controllers/port_id_1/multi_id_pos_dur', MultiRawIdPosDur, queue_size=1)
    image_pub = rospy.Publisher('/gesture_pick/image_result', Image, queue_size=1)
    image_comp_pub = rospy.Publisher('/gesture_pick/image_result/compressed', CompressedImage, queue_size=1)
    buzzer_pub = rospy.Publisher('/ros_robot_controller/set_buzzer', BuzzerState, queue_size=1)
    rgb_pub = rospy.Publisher('/ros_robot_controller/set_rgb', RGBsState, queue_size=1)
    status_pub = rospy.Publisher('/gesture_pick/status', String, queue_size=10)

    signal.signal(signal.SIGINT, shutdown)

    init()
    rospy.Subscriber('/usb_cam/image_raw', Image, image_callback)
    rospy.Subscriber('/gesture', String, gesture_cb)

    rospy.loginfo("==========================================")
    rospy.loginfo("gesture_pick 준비 완료! /gesture 대기 중...")
    rospy.loginfo("==========================================")

    while not rospy.is_shutdown():
        run()
