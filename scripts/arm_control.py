import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import math


class ArmControl(Node):

    def __init__(self):
        super().__init__('arm_control')

        self.publisher = self.create_publisher(
            JointState,
            '/joint_states',
            10
        )

        self.timer = self.create_timer(0.05, self.publish_joint)

        self.angle = 30.0

    def publish_joint(self):
        msg = JointState()

        msg.header.stamp = self.get_clock().now().to_msg()

        msg.name = [
            'joint1',
            'joint2',
            'joint3',
            'joint4',
            'joint5'
        ]

        msg.position = [
            0.0,
            math.radians(self.angle),
            0.0,
            0.0,
            0.0
        ]

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)

    node = ArmControl()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
