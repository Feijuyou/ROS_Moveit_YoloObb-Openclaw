#!/usr/bin/env python3
"""
Convert YOLOv8-OBB 2D detections to 3D world coordinates.

Projects pixel-space OBB centers onto the table plane (z=table_height)
using camera intrinsics and TF transforms.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from yolov8_msgs.msg import Yolov8Inference, Target3D, TargetArray3D
import tf2_ros
import numpy as np


class DetectionTo3D(Node):

    def __init__(self):
        super().__init__('detection_to_3d')

        self.fx = 253.94
        self.fy = 253.94
        self.cx = 320.0
        self.cy = 240.0

        self.declare_parameter('table_height', 1.05)
        self.table_height = self.get_parameter('table_height').value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.sub = self.create_subscription(
            Yolov8Inference, '/Yolov8_Inference', self.callback, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/target_point', 10)
        self.pub_targets = self.create_publisher(TargetArray3D, '/targets', 10)

        self.get_logger().info(f'DetectionTo3D ready. Table height: {self.table_height}')

    def callback(self, msg):
        if not msg.yolov8_inference:
            return

        try:
            t = self.tf_buffer.lookup_transform(
                'world', 'camera_link', rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f'TF lookup failed: {e}')
            return

        cam_x = t.transform.translation.x
        cam_y = t.transform.translation.y
        cam_z = t.transform.translation.z

        # Extract camera yaw from TF quaternion
        qx = t.transform.rotation.x
        qy = t.transform.rotation.y
        qz = t.transform.rotation.z
        qw = t.transform.rotation.w
        cam_yaw = np.arctan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz))

        dist = cam_z - self.table_height
        if dist <= 0:
            self.get_logger().warn(f'Camera below table: cam_z={cam_z:.3f}')
            return

        # Camera looks down (pitch=PI/2).
        # Image u (right) → world +y,  image v (down) → world +x
        scale = dist / self.fx

        targets_msg = TargetArray3D()

        for det in msg.yolov8_inference:
            coords = det.coordinates
            xs = coords[0::2]
            ys = coords[1::2]
            u = sum(xs) / len(xs)
            v = sum(ys) / len(ys)

            # Pixel offset → world offset (camera rotated pitch=PI/2)
            dx = (v - self.cy) * scale
            dy = (u - self.cx) * scale

            wx = cam_x + dx
            wy = cam_y + dy
            wz = self.table_height

            # OBB edge in pixel space → world angle
            p0 = np.array([coords[0], coords[1]])
            p1 = np.array([coords[2], coords[3]])
            edge = p1 - p0
            # Camera looks down: img-x→world+y, img-y→world+x
            angle = np.arctan2(edge[0], edge[1]) + cam_yaw

            self.get_logger().info(
                f'{det.class_name} at world '
                f'({wx:.3f}, {wy:.3f}, {wz:.3f}) '
                f'angle={angle:.2f}')

            result = Float64MultiArray()
            result.data = [float(wx), float(wy), float(wz), float(angle)]
            self.pub.publish(result)

            t3d = Target3D()
            t3d.class_name = det.class_name
            t3d.x = float(wx)
            t3d.y = float(wy)
            t3d.z = float(wz)
            t3d.angle = float(angle)
            targets_msg.targets.append(t3d)

        self.pub_targets.publish(targets_msg)



def main():
    rclpy.init()
    node = DetectionTo3D()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
