#!/usr/bin/env python3

import math
import time
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, String
from yolov8_msgs.msg import TargetArray3D
from pymoveit2 import MoveIt2
from pymoveit2.moveit2_gripper import MoveIt2Gripper


class Controller(Node):

    def __init__(self):
        super().__init__('commander')
        self.targets = []

        self.subscription = self.create_subscription(
            TargetArray3D, '/targets', self.targets_callback, 10)

        self.pick_sub = self.create_subscription(
            Int32, '/pick_target', self.pick_callback, 10)

        self.info_pub = self.create_publisher(String, '/targets_info', 10)

        self.arm_joint_names = [
            'panda_joint1', 'panda_joint2', 'panda_joint3',
            'panda_joint4', 'panda_joint5', 'panda_joint6', 'panda_joint7',
        ]

        self.arm = MoveIt2(
            node=self,
            joint_names=self.arm_joint_names,
            base_link_name='panda_link0',
            end_effector_name='panda_link8',
            group_name='panda_arm',
        )

        self.gripper = MoveIt2Gripper(
            node=self,
            gripper_joint_names=['panda_finger_joint1', 'panda_finger_joint2'],
            open_gripper_joint_positions=[0.04, 0.04],
            closed_gripper_joint_positions=[0.005, 0.005],
            gripper_group_name='panda_hand',
            skip_planning=False,
        )

        self.approach_offset = 0.10
        self.grasp_offset = 0.01
        self.carry_offset = 0.20

        self.get_logger().info('Controller ready.')

    def _yaw_to_quat(self, yaw):
        """Pointing-down orientation rotated by yaw around world Z."""
        # roll=pi, pitch=0, yaw=yaw  →  quat (cos(y/2), sin(y/2), 0, 0)
        cy = math.cos(yaw / 2.0)
        sy = math.sin(yaw / 2.0)
        return (cy, sy, 0.0, 0.0)

    def _move_to(self, x, y, z, yaw):
        quat = self._yaw_to_quat(yaw)
        self.get_logger().info(f'Moving to ({x:.3f}, {y:.3f}, {z:.3f})')
        self.arm.move_to_pose(
            position=(x, y, z),
            quat_xyzw=quat,
            frame_id='panda_link0',
        )
        self.arm.wait_until_executed()

    def targets_callback(self, msg):
        self.targets = list(msg.targets)

        lines = []
        for i, t in enumerate(self.targets):
            lines.append(
                f'{i}: {t.class_name} '
                f'({t.x:.3f}, {t.y:.3f}, {t.z:.3f}) '
                f'angle={t.angle:.2f}')
        info = String()
        info.data = '\n'.join(lines)
        self.info_pub.publish(info)
        self.get_logger().info(f'Received {len(self.targets)} targets:\n{info.data}')

    def pick_callback(self, msg):
        index = msg.data
        if index < 0 or index >= len(self.targets):
            self.get_logger().error(
                f'Invalid pick index {index}, have {len(self.targets)} targets')
            return

        t = self.targets[index]
        self._execute_pick(t)

    def _execute_pick(self, t):
        approach_z = t.z + self.approach_offset
        grasp_z = t.z + self.grasp_offset
        carry_z = t.z + self.carry_offset

        self.get_logger().info(
            f'Picking {t.class_name} at ({t.x:.3f}, {t.y:.3f}, {t.z:.3f})')

        self._move_to(t.x, t.y, approach_z, t.angle)
        self.gripper.open()
        self._move_to(t.x, t.y, grasp_z, t.angle)
        self.gripper.close()
        self._move_to(t.x, t.y, carry_z, t.angle)
        self._move_to(0.3, -0.3, carry_z, t.angle)
        self.gripper.open()
        self.get_logger().info('Pick-and-place complete.')


def main():
    rclpy.init(args=None)

    controller = Controller()

    executor = rclpy.executors.MultiThreadedExecutor()
    executor.add_node(controller)
    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()

    rate = controller.create_rate(2)
    try:
        while rclpy.ok():
            rate.sleep()
    except KeyboardInterrupt:
        pass

    rclpy.shutdown()
    executor_thread.join()


if __name__ == '__main__':
    main()
