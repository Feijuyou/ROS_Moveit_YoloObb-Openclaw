#!/usr/bin/env python3
import cv2
import numpy as np
from ultralytics import YOLO
import os
import copy
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from yolov8_msgs.msg import InferenceResult
from yolov8_msgs.msg import Yolov8Inference

bridge = CvBridge()

class Camera_subscriber(Node):

    def __init__(self):
        super().__init__('camera_subscriber')

        from ament_index_python.packages import get_package_share_directory
        model_path = os.path.join(
            get_package_share_directory('yolov8_obb'), 'scripts', 'best.pt')
        self.model = YOLO(model_path)

        self.declare_parameter('image_topic', '/robot_camera/image_raw')
        image_topic = self.get_parameter('image_topic').value

        self.yolov8_inference = Yolov8Inference()

        self.subscription = self.create_subscription(
            Image,
            image_topic,
            self.camera_callback,
            10)
        self.subscription

        self.yolov8_pub = self.create_publisher(Yolov8Inference, "/Yolov8_Inference", 1)
        self.img_pub = self.create_publisher(Image, "/inference_result", 1)

        self.get_logger().info(f'Subscribing to {image_topic}')

    def camera_callback(self, data):

        img = bridge.imgmsg_to_cv2(data, "bgr8")
        results = self.model(img, conf=0.50)

        self.yolov8_inference.header.frame_id = "inference"
        self.yolov8_inference.header.stamp = self.get_clock().now().to_msg()

        # 复制原始图像用于画框
        annotated = img.copy()

        for r in results:
            if r.obb is not None:
                for box in r.obb:
                    self.inference_result = InferenceResult()
                    b = box.xyxyxyxy[0].to('cpu').detach().numpy().copy()
                    c = box.cls
                    self.inference_result.class_name = self.model.names[int(c)]
                    a = b.reshape(1, 8)
                    self.inference_result.coordinates = copy.copy(a[0].tolist())
                    self.yolov8_inference.yolov8_inference.append(self.inference_result)

                    # 在图像上画 OBB 框
                    pts = b.reshape(4, 2).astype(np.int32)
                    cv2.polylines(annotated, [pts], isClosed=True,
                                  color=(0, 255, 0), thickness=2)
                    # 画类别标签
                    cv2.putText(annotated,
                                f'{self.model.names[int(c)]} {box.conf[0]:.2f}',
                                tuple(pts[0]),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
            else:
                self.get_logger().info("no_results")

        self.yolov8_pub.publish(self.yolov8_inference)
        self.yolov8_inference.yolov8_inference.clear()

        # 手动构造 Image 消息（完全绕过 cv_bridge，避免编码问题）
        img_msg = Image()
        img_msg.header = data.header
        img_msg.height = annotated.shape[0]
        img_msg.width = annotated.shape[1]
        img_msg.encoding = "bgr8"
        img_msg.is_bigendian = 0
        img_msg.step = annotated.shape[1] * 3
        img_msg.data = annotated.flatten().tolist()
        self.img_pub.publish(img_msg)


if __name__ == '__main__':
    rclpy.init(args=None)
    camera_subscriber = Camera_subscriber()
    rclpy.spin(camera_subscriber)
    rclpy.shutdown()
