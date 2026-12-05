import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_path = get_package_share_directory('armpi_fpv_description')
    urdf_file = os.path.join(pkg_path, 'urdf', 'armpi_fpv.urdf')
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    venv_python = os.path.expanduser('~/mediapipe_env/bin/python3')
    tracking_script = os.path.expanduser('~/armpi_ros2_ws/human_tracking.py')

    use_rviz = LaunchConfiguration('use_rviz')

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='false'),

        # 1. Action/Service 서버 노드
        ExecuteProcess(
            cmd=[venv_python, os.path.expanduser('~/armpi_ros2_ws/pick_place_node.py')],
            output='screen'
        ),

        # 2. 웹캠 인식 및 제어 클라이언트 노드
        ExecuteProcess(
            cmd=[venv_python, os.path.expanduser('~/armpi_ros2_ws/human_tracking.py')],
            output='screen'
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_desc}],
            condition=IfCondition(use_rviz),
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            condition=IfCondition(use_rviz),
            output='screen'
        ),
    ])