"""模拟数据发布器:无相机硬件时用于验证 UI 全流程。

发布与真实驱动同名的话题:
  /cam0/image_raw  /cam1/image_raw  (752x480 mono8, 20 Hz, 带移动图案与噪声)
  /imu0                              (50 Hz, 正弦波形)
"""

import math
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, Imu


class MockPublisher(Node):

    def __init__(self):
        super().__init__('mock_publisher')
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=4,
        )
        self.cam0_pub = self.create_publisher(Image, '/cam0/image_raw', qos)
        self.cam1_pub = self.create_publisher(Image, '/cam1/image_raw', qos)
        imu_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
        )
        self.imu_pub = self.create_publisher(Imu, '/imu0', imu_qos)
        self.w = 752
        self.h = 480
        self.t0 = time.time()
        self.create_timer(0.05, self._pub_images)
        self.create_timer(0.02, self._pub_imu)
        self.get_logger().info(
            '模拟发布器运行中: /cam0 /cam1 (20Hz) /imu0 (50Hz)')

    def _make_frame(self, phase):
        img = np.full((self.h, self.w), 40, dtype=np.uint8)
        t = time.time() - self.t0
        # 移动亮块 + 网格,便于观察画面是否刷新
        cx = int((self.w // 2 + 200 * math.sin(t + phase)) % self.w)
        cy = int((self.h // 2 + 120 * math.cos(0.7 * t + phase)) % self.h)
        cv2.circle(img, (cx, cy), 60, 220, -1)
        cv2.rectangle(img, (cx - 90, cy - 90), (cx + 90, cy + 90), 160, 3)
        for gx in range(0, self.w, 94):
            cv2.line(img, (gx, 0), (gx, self.h), 80, 1)
        cv2.putText(img, f'{t:6.1f}s', (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, 255, 2)
        noise = np.empty_like(img)
        cv2.randu(noise, 0, 28)
        img = cv2.add(img, noise)
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = self.h
        msg.width = self.w
        msg.encoding = 'mono8'
        msg.is_bigendian = 0
        msg.step = self.w
        msg.data = img.tobytes()
        return msg

    def _pub_images(self):
        m0 = self._make_frame(0.0)
        m0.header.frame_id = 'cam0'
        m1 = self._make_frame(1.2)
        m1.header.frame_id = 'cam1'
        self.cam0_pub.publish(m0)
        self.cam1_pub.publish(m1)

    def _pub_imu(self):
        t = time.time() - self.t0
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu0'
        msg.linear_acceleration.x = 9.7887 * math.sin(0.7 * t)
        msg.linear_acceleration.y = 0.4 * math.sin(2.3 * t)
        msg.linear_acceleration.z = 9.7887 * math.cos(0.7 * t)
        msg.angular_velocity.x = 0.5 * math.sin(1.1 * t)
        msg.angular_velocity.y = 0.8 * math.sin(0.9 * t + 1.0)
        msg.angular_velocity.z = 0.3 * math.sin(1.7 * t + 2.0)
        self.imu_pub.publish(msg)


def main():
    rclpy.init()
    node = MockPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
