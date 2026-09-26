#!/usr/bin/env python3
"""Grab one camera frame to a PNG so a human (or a vision model) can look at it."""

# 为什么需要它：M8 端到端跑到 SEARCHING 时，感知服务报"视野内未找到匹配的蓝色目标"，
# 而 M6 在**同一站位**上检测一直正常。这时候读日志已经没用 —— 需要直接看相机里是什么：
# 是黑屏（桥接停了）、是对着墙（朝向不对）、还是箱子确实不在视场里（站位/俯角问题）。
# 把一帧写成 PNG，就能用看图工具确认，而不是继续猜。

import sys

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class CameraGrab(Node):
    """Save the first color frame that arrives."""

    def __init__(self) -> None:
        super().__init__('camera_grab')
        self.bridge = CvBridge()
        self.frame = None
        self.create_subscription(Image, '/camera/color/image_raw', self._on_image,
                                 qos_profile_sensor_data)

    def _on_image(self, message: Image) -> None:
        if self.frame is None:
            self.frame = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')


def main() -> int:
    """Entry point: wait for one frame, write it, and report basic statistics."""
    output = sys.argv[1] if len(sys.argv) > 1 else '/tmp/camera_frame.png'
    timeout_s = float(sys.argv[2]) if len(sys.argv) > 2 else 30.0
    rclpy.init()
    node = CameraGrab()
    deadline = node.get_clock().now().nanoseconds / 1e9 + timeout_s
    while rclpy.ok() and node.frame is None:
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.get_clock().now().nanoseconds / 1e9 > deadline:
            break
    if node.frame is None:
        print('FAIL  30s 内没有收到相机图像')
        return 1
    frame = node.frame
    cv2.imwrite(output, frame)
    # 顺带给出"整幅图有多蓝"的量化指标，便于与 HSV 阈值比对
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (100, 100, 60), (130, 255, 255))     # 与 perception.yaml 的蓝色阈值一致
    blue_ratio = float(mask.mean()) / 255.0
    print(f'已保存 {output}  分辨率={frame.shape[1]}x{frame.shape[0]}  '
          f'平均亮度={frame.mean():.1f}  蓝色像素占比={blue_ratio * 100:.3f}%')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
