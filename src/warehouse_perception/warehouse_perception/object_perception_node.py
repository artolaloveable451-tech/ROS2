"""ROS 2 node: RGB-D object perception, publishing 3D poses in base_link (PDF section 6)."""

# 结构：color_detector（像素级检测）+ depth_projector（3D 数学）都是纯函数，
# 本文件只做 ROS 接线：订阅、TF 查询、消息与服务、可视化 marker。
#
# 语义约定（与 warehouse_msgs/BoxDetection 及 architecture.md 一致）：
#   输出的 pose.header.frame_id 固定为 base_link；相机系到基坐标系的变换在这里用 TF 完成，
#   下游（抓取节点）不需要知道相机装在哪。

import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Point32, Polygon, PoseStamped, Vector3
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from warehouse_msgs.msg import BoxDetection
from warehouse_msgs.srv import DetectObject
from warehouse_perception.color_detector import (
    HsvRange,
    largest_detection,
    mask_from_hsv,
)
from warehouse_perception.depth_projector import (
    apply_transform,
    back_project,
    effective_depth_scale,
    grasp_orientation,
    masked_median_depth,
    quaternion_to_rotation,
)

TOTE_HEIGHT_M = 0.15
TOTE_WIDTH_M = 0.20
TOTE_DEPTH_M = 0.30
# 抓取取样点优先取检测框中心往下 0.38 框高处（落在竖直侧面）；若该处贴近边缘或图像底边，
# 边缘拒判会沿中线向内退选，防止米级深度翻面（详见 _pose_from_detection）。
FRONT_FACE_SAMPLE_FRACTIONS = (0.38, 0.30, 0.22, 0.14, 0.0)
DETECTION_STALE_S = 2.0


class ObjectPerceptionNode(Node):
    """Detect the blue tote in RGB-D and publish its pose in base_link."""

    def __init__(self) -> None:
        super().__init__('object_perception_node')

        self.declare_parameter('label', 'blue_tote')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('camera_frame', 'camera_optical_frame')
        self.declare_parameter('colour_topic', '/camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/depth/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('min_area_px', 250.0)
        self.declare_parameter('depth_patch', 7)
        self.declare_parameter('min_mask_ratio', 0.75)
        self.declare_parameter('depth_scale', 0.001)
        self.declare_parameter('tf_timeout_s', 0.2)
        self.declare_parameter('detections_topic', '/perception/detections')
        self.declare_parameter('markers_topic', '/perception/markers')
        self.declare_parameter('service_name', '/perception/detect_object')
        self.declare_parameter('hsv_h_min', 100)
        self.declare_parameter('hsv_h_max', 130)
        self.declare_parameter('hsv_s_min', 120)
        self.declare_parameter('hsv_s_max', 255)
        self.declare_parameter('hsv_v_min', 60)
        self.declare_parameter('hsv_v_max', 255)

        self._label = str(self.get_parameter('label').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._camera_frame = str(self.get_parameter('camera_frame').value)
        self._depth_patch = int(self.get_parameter('depth_patch').value)
        self._min_mask_ratio = float(self.get_parameter('min_mask_ratio').value)
        self._depth_scale = float(self.get_parameter('depth_scale').value)
        self._min_area = float(self.get_parameter('min_area_px').value)
        self._tf_timeout = float(self.get_parameter('tf_timeout_s').value)
        self._hsv = HsvRange(
            h_min=int(self.get_parameter('hsv_h_min').value),
            h_max=int(self.get_parameter('hsv_h_max').value),
            s_min=int(self.get_parameter('hsv_s_min').value),
            s_max=int(self.get_parameter('hsv_s_max').value),
            v_min=int(self.get_parameter('hsv_v_min').value),
            v_max=int(self.get_parameter('hsv_v_max').value),
        )

        self._bridge = CvBridge()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._camera_info = None
        self._stamp = None
        self._frame_id = ''
        self._last_detection = None
        self._last_detection_mono = 0.0

        self._detection_publisher = self.create_publisher(
            BoxDetection, str(self.get_parameter('detections_topic').value), 10)
        self._marker_publisher = self.create_publisher(
            MarkerArray, str(self.get_parameter('markers_topic').value), 10)
        self._depth_publisher = None  # 延迟到收到深度图后再建，避免多余话题

        self.create_subscription(Image, str(self.get_parameter('colour_topic').value),
                                 self._on_colour, qos_profile_sensor_data)
        self.create_subscription(Image, str(self.get_parameter('depth_topic').value),
                                 self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, str(self.get_parameter('camera_info_topic').value),
                                 self._on_camera_info, qos_profile_sensor_data)
        self.create_service(DetectObject, str(self.get_parameter('service_name').value),
                            self._on_detect_request)

        self._colour = None
        self._depth = None
        self._depth_scale_effective = self._depth_scale
        self.create_timer(0.1, self._process)   # 10 Hz 检测循环，低于相机帧率以避免堆积
        self.get_logger().info(
            f'object_perception_node 已启动：label={self._label} '
            f'base_frame={self._base_frame} min_area={self._min_area}px')

    # ------------------------------------------------------------------ 订阅
    def _on_colour(self, message: Image) -> None:
        try:
            self._colour = self._bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            self._stamp = message.header.stamp
            self._frame_id = message.header.frame_id
        except Exception as exc:
            self.get_logger().warn(f'彩色图转换失败: {exc}')

    def _on_depth(self, message: Image) -> None:
        try:
            encoding = '16UC1' if message.encoding in ('16UC1', 'mono16') else '32FC1'
            self._depth_scale_effective = effective_depth_scale(
                message.encoding, self._depth_scale)
            self._depth = self._bridge.imgmsg_to_cv2(message, desired_encoding=encoding)
        except Exception as exc:
            self.get_logger().warn(f'深度图转换失败: {exc}')

    def _on_camera_info(self, message: CameraInfo) -> None:
        self._camera_info = message

    # ------------------------------------------------------------------ 检测主循环
    def _process(self) -> None:
        if self._colour is None or self._camera_info is None:
            return
        mask = mask_from_hsv(self._colour, self._hsv)
        detection = largest_detection(mask, self._min_area)
        if detection is None:
            self._last_detection = None
            return

        valid, pose, distance = self._pose_from_detection(detection, mask)
        if not valid:
            self._last_detection = None
            return
        target = self._base_frame
        source = self._frame_id or self._camera_frame
        try:
            transform = self._tf_buffer.lookup_transform(
                target, source, self._stamp, Duration(seconds=self._tf_timeout))
        except TransformException as exc:
            self.get_logger().warn(f'TF {source} -> {target} 不可用: {exc}', once=True)
            return

        translation = np.array([transform.transform.translation.x,
                                transform.transform.translation.y,
                                transform.transform.translation.z])
        rotation = quaternion_to_rotation(
            transform.transform.rotation.x, transform.transform.rotation.y,
            transform.transform.rotation.z, transform.transform.rotation.w)
        point_base = apply_transform(pose, rotation, translation)
        self.get_logger().info(
            f'{self._base_frame} 下的目标点=({point_base[0]:.3f}, {point_base[1]:.3f}, '
            f'{point_base[2]:.3f})',
            throttle_duration_sec=1.0)

        message = self._build_message(detection, point_base, distance, valid)
        self._detection_publisher.publish(message)
        self._marker_publisher.publish(self._build_markers(message))
        self._last_detection = message
        self._last_detection_mono = time.monotonic()

    def _pose_from_detection(self, detection, mask):
        """
        Return (valid, point_in_camera_frame, distance_m).

        优先在检测框中心往下 0.38 框高处做 7x7 掩膜内中值取深；若该点落在边界或图像边缘外，
        按边缘拒判原则沿中线向内退选，确保采样窗口完整位于箱体竖直侧面内部。
        """
        if self._depth is None:
            return False, np.zeros(3), float('nan')

        sample_v = None
        distance = None
        for fraction in FRONT_FACE_SAMPLE_FRACTIONS:
            candidate_v = detection.v + fraction * detection.height
            candidate_depth = masked_median_depth(
                self._depth, mask, detection.u, candidate_v,
                patch=self._depth_patch, scale=self._depth_scale_effective,
                min_mask_ratio=self._min_mask_ratio)
            if candidate_depth is not None:
                sample_v = candidate_v
                distance = candidate_depth
                break
        if distance is None or sample_v is None:
            return False, np.zeros(3), float('nan')

        info = self._camera_info
        point = back_project(detection.u, sample_v, distance,
                             fx=info.k[0], fy=info.k[4], cx=info.k[2], cy=info.k[5])
        self.get_logger().info(
            f'取样：blob 中心=({detection.u:.0f}, {detection.v:.0f}) 框高={detection.height:.0f}px '
            f'采样 v={sample_v:.0f} 深度={distance:.3f} m '
            f'相机系=({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f})',
            throttle_duration_sec=1.0)
        return True, point, distance

    def _build_message(self, detection, point_base, distance, valid) -> BoxDetection:
        message = BoxDetection()
        stamp = self._stamp
        if stamp is None:
            stamp = self.get_clock().now().to_msg()
        message.header.stamp = stamp
        message.header.frame_id = self._base_frame
        message.box_id = f'{self._label}_01'      # M7 会在这里加跟踪，保持同一物理箱同名
        message.label = self._label
        message.confidence = float(detection.confidence)

        pose = PoseStamped()
        pose.header = message.header
        pose.pose.position.x = float(point_base[0])
        pose.pose.position.y = float(point_base[1])
        pose.pose.position.z = float(point_base[2])
        # 位置是**可见表面中心**（深度取自 ROI 中心像素），不是箱子几何中心；
        # 下游抓取节点按"从表面往后退"计算工具位姿，所以两者语义必须一致。
        quaternion = grasp_orientation(point_base) if valid else (0.0, 0.0, 0.0, 1.0)
        pose.pose.orientation.x = quaternion[0]
        pose.pose.orientation.y = quaternion[1]
        pose.pose.orientation.z = quaternion[2]
        pose.pose.orientation.w = quaternion[3]
        message.pose = pose

        message.dimensions = Vector3(x=TOTE_DEPTH_M, y=TOTE_WIDTH_M, z=TOTE_HEIGHT_M)

        # 注意：Polygon.points 要求 Point32（float32），传 Point 会让 rclpy 触发原生断言并把节点打死
        roi = Polygon()
        for du, dv in ((-detection.width / 2.0, -detection.height / 2.0),
                       (detection.width / 2.0, -detection.height / 2.0),
                       (detection.width / 2.0, detection.height / 2.0),
                       (-detection.width / 2.0, detection.height / 2.0)):
            roi.points.append(Point32(x=float(detection.u + du),
                                      y=float(detection.v + dv), z=0.0))
        message.roi_pixels = roi
        message.distance_m = float(distance) if valid else float('nan')
        message.pose_valid = bool(valid)
        return message

    def _build_markers(self, message: BoxDetection) -> MarkerArray:
        array = MarkerArray()
        cube = Marker()
        cube.header = message.header
        cube.ns = 'perception'
        cube.id = 0
        cube.type = Marker.CUBE
        cube.action = Marker.ADD
        cube.pose = message.pose.pose
        cube.scale = message.dimensions
        cube.color.r = 0.1
        cube.color.g = 0.3
        cube.color.b = 0.9
        cube.color.a = 0.6
        array.markers.append(cube)

        label = Marker()
        label.header = message.header
        label.ns = 'perception'
        label.id = 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = message.pose.pose.position.x
        label.pose.position.y = message.pose.pose.position.y
        # 必须**逐字段**赋值：`label.pose = message.pose.pose` 在 rclpy 里是引用共享，
        # 紧接着的 `+= 0.2`（只为把文字标签抬高）会把 +0.2 **写回原消息对象**；而
        # `self._last_detection = message` 是在发布 marker 之后赋值的，于是
        # 话题 /perception/detections 里 z=0.2477（干净）而服务 /perception/detect_object
        # 返回 z=0.4477（被污染）—— 抓取端拿到高 0.20 m 的目标，预抓取规划必然不可达。
        # M8 实测由 tools/perception_compare.py 同时取两份对照出来的。
        label.pose.position.z = message.pose.pose.position.z + 0.2
        label.pose.orientation.x = message.pose.pose.orientation.x
        label.pose.orientation.y = message.pose.pose.orientation.y
        label.pose.orientation.z = message.pose.pose.orientation.z
        label.pose.orientation.w = message.pose.pose.orientation.w
        label.scale.z = 0.08
        label.color.r = label.color.g = label.color.b = 1.0
        label.color.a = 1.0
        label.text = (f'{message.label} d={message.distance_m:.2f}m '
                      f'valid={message.pose_valid}')
        array.markers.append(label)
        return array

    # ------------------------------------------------------------------ 服务
    def _on_detect_request(self, request, response):
        started = time.monotonic()
        if request.target_class and request.target_class != self._label:
            response.found = False
            response.message = f'不支持的目标类别 {request.target_class}（当前 {self._label}）'
            response.detections = []
            response.elapsed_ms = float((time.monotonic() - started) * 1000.0)
            return response

        mask = mask_from_hsv(self._colour, self._hsv) if self._colour is not None else None
        detection = largest_detection(mask, self._min_area) if mask is not None else None
        if detection is None:
            response.found = False
            response.message = '视野内未找到匹配的蓝色目标'
            response.detections = []
            response.elapsed_ms = float((time.monotonic() - started) * 1000.0)
            return response

        fresh = (self._last_detection is not None and
                 (time.monotonic() - self._last_detection_mono) <= DETECTION_STALE_S)
        min_conf = float(request.min_confidence)
        if fresh and self._last_detection.pose_valid and \
                self._last_detection.confidence >= min_conf:
            response.found = True
            response.message = 'ok'
            response.detections = [self._last_detection]
        elif fresh and self._last_detection.pose_valid:
            response.found = False
            response.message = (f'目标置信度 {self._last_detection.confidence:.2f} '
                                f'低于阈值 {min_conf:.2f}')
            response.detections = []
        else:
            response.found = False
            response.message = '检测到颜色目标但深度/位姿无效（边缘拒判、遮挡或深度空洞）'
            response.detections = []
        response.elapsed_ms = float((time.monotonic() - started) * 1000.0)
        return response


def main(args=None) -> None:
    """Entry point: run the perception node until interrupted."""
    rclpy.init(args=args)
    node = ObjectPerceptionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
