"""Compare the perception topic message with the service response side by side."""

# 为什么要写这个探针：M8 实测出现"感知话题报 base_link z≈0.27（箱竖直侧面，抓取正确），
# 而抓取动作服务收到的目标 z≈0.48（箱顶面，抓取必失败）"。两者都自称来自同一个
# /perception/detections 消息，所以必须**同一时刻取两份**才能判定是谁在改数据：
#   话题 /perception/detections  vs  服务 /perception/detect_object
# 判定口径：两者不一致 -> 服务实现有问题；一致 -> 问题在时序（采样窗口）或下游。

import rclpy
from rclpy.node import Node

from warehouse_msgs.msg import BoxDetection
from warehouse_msgs.srv import DetectObject


def describe(message) -> str:
    """Format one BoxDetection as a single comparable line."""
    point = message.pose.pose.position
    return (f'frame={message.pose.header.frame_id} x={point.x:+.4f} y={point.y:+.4f} '
            f'z={point.z:+.4f} distance={message.distance_m:.4f} '
            f'valid={message.pose_valid} confidence={message.confidence:.2f}')


class Compare(Node):
    """Subscribe to the topic and call the service, then print both."""

    def __init__(self) -> None:
        super().__init__('perception_compare')
        self.latest = None
        self.create_subscription(BoxDetection, '/perception/detections', self._on_detection, 10)
        self.client = self.create_client(DetectObject, '/perception/detect_object')

    def _on_detection(self, message) -> None:
        self.latest = message


def main() -> int:
    """Run the comparison once and print the verdict."""
    rclpy.init()
    node = Compare()
    if not node.client.wait_for_service(timeout_sec=10.0):
        print('FAIL  /perception/detect_object 不可用')
        rclpy.shutdown()
        return 1

    for _ in range(30):
        rclpy.spin_once(node, timeout_sec=0.1)

    request = DetectObject.Request()
    request.target_class = 'blue_tote'
    request.return_all = True
    request.min_confidence = 0.5
    future = node.client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    response = future.result()

    topic = node.latest
    print('话题 /perception/detections :', describe(topic) if topic else '（无输出）')
    if response is None:
        print('服务 /perception/detect_object : 无响应')
    elif not response.detections:
        print(f'服务 /perception/detect_object : found={response.found} msg={response.message}')
    else:
        print('服务 /perception/detect_object :', describe(response.detections[0]))

    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
