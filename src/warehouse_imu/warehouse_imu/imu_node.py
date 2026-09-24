"""ROS 2 node publishing warehouse IMU data from a serial link or the mock."""

# 结构说明（PDF §3 的"教科书式清晰"要求）：
#   imu_protocol.py  —— 字节 -> ImuSample（纯函数，可脱离 ROS 测试）
#   imu_conversions.py —— ImuSample -> ROS 消息（纯函数，可脱离硬件测试）
#   imu_transport.py —— 字节来源（真串口 / mock，含故障注入）
#   imu_node.py      —— 只做 ROS 接线：参数、话题、诊断、线程与重连
#
# 线程模型：订阅/诊断定时器跑在 executor 线程；串口读取跑在独立 daemon 线程。
# rclpy 的 publish 是线程安全的，因此读线程可以直接发布，避免再多一级队列。

from __future__ import annotations

import math
import threading
import time

import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

from warehouse_imu.imu_conversions import Covariances, SampleStats, build_imu_messages
from warehouse_imu.imu_protocol import ImuScaling, ImuStreamParser
from warehouse_imu.imu_transport import TransportError, make_transport

READ_CHUNK = 512
NS_PER_SECOND = 1_000_000_000


class MonotonicStampSource:
    """Wall-clock-anchored monotonic stamp source."""

    # 为什么不直接用 node.get_clock().now() 发时间戳：实测在 WSL2 上系统时钟会**向后跳**
    # （一次抓到 -1.1268 s，301 条消息里 1 次）。tf2 与 EKF 都不能接受时间倒流，
    # 而用"回退就 +1ns"兜底会让时间戳实际冻住一秒多——更糟。
    # 这里把时间锚在启动瞬间的挂钟时间，再用单调时钟推进：既跟挂钟一致，又不可能回退。
    # 仿真时（use_sim_time）必须改用 /clock，见 ImuNode._now_stamp。

    def __init__(self, wall_ns: int | None = None, mono_ns: int | None = None) -> None:
        self._wall_ns = time.time_ns() if wall_ns is None else wall_ns
        self._mono_ns = time.monotonic_ns() if mono_ns is None else mono_ns

    def now_ns(self) -> int:
        """Return the current stamp in nanoseconds since the Unix epoch."""
        return self._wall_ns + (time.monotonic_ns() - self._mono_ns)

    def skew_ns(self, reference_ns: int) -> int:
        """Return how far a reference clock (e.g. ROS clock) is ahead of this source."""
        return reference_ns - self.now_ns()


class ImuNode(Node):
    """Read IMU frames and publish /imu/data and /imu/data_raw."""

    def __init__(self) -> None:
        super().__init__('imu_node')
        self._declare_parameters()

        self._frame_id = self.get_parameter('frame_id').value
        self._publish_raw = bool(self.get_parameter('publish_raw').value)
        self._stale_timeout = float(self.get_parameter('stale_timeout_s').value)
        self._reconnect_interval = float(self.get_parameter('reconnect_interval_s').value)
        self._diagnostics_period = float(self.get_parameter('diagnostics_period_s').value)

        self._use_sim_time = (bool(self.get_parameter('use_sim_time').value)
                              if self.has_parameter('use_sim_time') else False)
        stamp_source = str(self.get_parameter('timestamp_source').value)
        if self._use_sim_time:
            stamp_source = 'ros_clock'      # 仿真时间必须来自 /clock，不能被本地时钟覆盖
        self._stamp_source_name = stamp_source
        self._monotonic = MonotonicStampSource()
        self._clock_skew_warn = float(self.get_parameter('clock_skew_warn_s').value)

        self._scaling = ImuScaling(
            accel_lsb_g=float(self.get_parameter('accel_lsb_g').value),
            gyro_lsb_dps=float(self.get_parameter('gyro_lsb_dps').value),
            quat_lsb=float(self.get_parameter('quat_lsb').value),
            temperature_lsb_c=float(self.get_parameter('temperature_lsb_c').value),
        )
        self._covariances = Covariances(
            orientation=tuple(self.get_parameter('orientation_covariance_diagonal').value),
            angular_velocity=tuple(
                self.get_parameter('angular_velocity_covariance_diagonal').value),
            linear_acceleration=tuple(
                self.get_parameter('linear_acceleration_covariance_diagonal').value),
        )

        self._data_publisher = self.create_publisher(Imu, 'imu/data', qos_profile_sensor_data)
        self._raw_publisher = self.create_publisher(Imu, 'imu/data_raw', qos_profile_sensor_data)
        self._diagnostics_publisher = self.create_publisher(
            DiagnosticArray, '/diagnostics', 10)

        self._stats = SampleStats()
        self._parser = ImuStreamParser(self._scaling)
        self._transport = None
        self._transport_description = 'not-connected'
        self._last_frame_monotonic = None
        self._reconnects = 0
        self._stop_event = threading.Event()
        self._thread = threading.Thread(target=self._reader_loop, name='imu_reader', daemon=True)
        self._thread.start()

        self.create_timer(self._diagnostics_period, self._publish_diagnostics)
        self.get_logger().info(
            f'imu_node 已启动：frame_id={self._frame_id} '
            f'mock={bool(self.get_parameter("mock").value)} 时间戳源={self._stamp_source_name}')

    def _declare_parameters(self) -> None:
        defaults = [
            ('port', '/dev/ttyUSB0'),
            ('baudrate', 115200),
            ('read_timeout', 0.2),
            ('frame_id', 'imu_link'),
            ('publish_raw', True),
            ('mock', False),
            ('mock_rate_hz', 100.0),
            ('mock_checksum_error_every', 0),
            ('mock_drop_every', 0),
            ('mock_seed', 20260924),
            ('reconnect_interval_s', 2.0),
            ('stale_timeout_s', 0.5),
            ('diagnostics_period_s', 1.0),
            ('timestamp_source', 'monotonic'),
            ('clock_skew_warn_s', 0.1),
            ('orientation_covariance_diagonal', [0.001, 0.001, 0.001]),
            ('angular_velocity_covariance_diagonal', [4.0e-4, 4.0e-4, 4.0e-4]),
            ('linear_acceleration_covariance_diagonal', [2.0e-2, 2.0e-2, 2.0e-2]),
            ('accel_lsb_g', 1.0 / 2048.0),
            ('gyro_lsb_dps', 1.0 / 16.4),
            ('quat_lsb', 1.0 / 32768.0),
            ('temperature_lsb_c', 0.01),
        ]
        for name, default in defaults:
            self.declare_parameter(name, default)

    # ------------------------------------------------------------------ 时间戳
    def _now_stamp(self) -> Time:
        """Build the stamp for the next sample according to the configured source."""
        if self._stamp_source_name == 'ros_clock':
            return self.get_clock().now().to_msg()
        now_ns = self._monotonic.now_ns()
        stamp = Time()
        stamp.sec = now_ns // NS_PER_SECOND
        stamp.nanosec = now_ns % NS_PER_SECOND
        return stamp

    # ------------------------------------------------------------------ 读取线程
    def _reader_loop(self) -> None:
        while not self._stop_event.is_set():
            try:
                self._transport = self._open_transport()
            except TransportError as exc:
                self._transport_description = 'error'
                self.get_logger().warning(
                    f'打开 IMU 链路失败：{exc}；{self._reconnect_interval:.1f}s 后重试')
                self._stop_event.wait(self._reconnect_interval)
                continue

            self._transport_description = self._transport.description
            self._parser.reset_stats()
            self.get_logger().info(f'IMU 链路已打开：{self._transport_description}')

            try:
                while not self._stop_event.is_set():
                    chunk = self._transport.read(READ_CHUNK)
                    for sample in self._parser.feed(chunk):
                        self._publish_sample(sample)
            except TransportError as exc:
                self._reconnects += 1
                self.get_logger().warning(f'IMU 链路中断：{exc}；准备重连')
            finally:
                self._close_transport()
            self._stop_event.wait(self._reconnect_interval)

    def _open_transport(self):
        return make_transport(
            mock=bool(self.get_parameter('mock').value),
            port=str(self.get_parameter('port').value),
            baudrate=int(self.get_parameter('baudrate').value),
            read_timeout=float(self.get_parameter('read_timeout').value),
            mock_rate_hz=float(self.get_parameter('mock_rate_hz').value),
            mock_checksum_error_every=int(self.get_parameter('mock_checksum_error_every').value),
            mock_drop_every=int(self.get_parameter('mock_drop_every').value),
            mock_seed=int(self.get_parameter('mock_seed').value),
        )

    def _close_transport(self) -> None:
        if self._transport is not None:
            try:
                self._transport.close()
            except Exception as exc:
                self.get_logger().debug(f'关闭链路时出错（已忽略）：{exc}')
            finally:
                self._transport = None

    # ------------------------------------------------------------------ 发布
    def _publish_sample(self, sample) -> None:
        self._stats.observe(sample)
        self._last_frame_monotonic = time.monotonic()
        data, raw = build_imu_messages(
            sample, frame_id=self._frame_id, stamp=self._now_stamp(),
            covariances=self._covariances)
        self._data_publisher.publish(data)
        if self._publish_raw:
            self._raw_publisher.publish(raw)

    def _stale_age(self) -> float:
        if self._last_frame_monotonic is None:
            return math.inf
        return time.monotonic() - self._last_frame_monotonic

    def _publish_diagnostics(self) -> None:
        age = self._stale_age()
        skew_s = self._monotonic.skew_ns(self.get_clock().now().nanoseconds) / 1e9
        status = DiagnosticStatus()
        status.name = 'warehouse_imu: imu_node'
        status.hardware_id = self._transport_description

        if age > self._stale_timeout:
            status.level = DiagnosticStatus.WARN
            status.message = f'超过 {age:.2f}s 未收到有效帧（阈值 {self._stale_timeout:.2f}s）'
        elif self._stamp_source_name == 'monotonic' and abs(skew_s) > self._clock_skew_warn:
            status.level = DiagnosticStatus.WARN
            status.message = (
                f'系统时钟与单调时间戳源相差 {skew_s:+.3f}s'
                f'（阈值 {self._clock_skew_warn:.3f}s）；时间基可能跳变，M3 接入 EKF 时需对齐')
        elif self._parser.checksum_errors > 0:
            status.level = DiagnosticStatus.WARN
            status.message = f'存在校验和错误 {self._parser.checksum_errors} 次'
        else:
            status.level = DiagnosticStatus.OK
            status.message = 'IMU 正常'

        skew_ms = skew_s * 1e3
        status.values = [
            KeyValue(key='link', value=self._transport_description),
            KeyValue(key='stamp_source', value=self._stamp_source_name),
            KeyValue(key='clock_skew_ms', value=f'{skew_ms:.3f}'),
            KeyValue(key='frames_ok', value=str(self._parser.frames_ok)),
            KeyValue(key='checksum_errors', value=str(self._parser.checksum_errors)),
            KeyValue(key='length_errors', value=str(self._parser.length_errors)),
            KeyValue(key='resyncs', value=str(self._parser.resyncs)),
            KeyValue(key='ignored_types', value=str(self._parser.ignored_types)),
            KeyValue(key='reconnects', value=str(self._reconnects)),
            KeyValue(key='invalid_orientation', value=str(self._stats.invalid_orientation)),
            KeyValue(key='non_finite', value=str(self._stats.non_finite)),
            KeyValue(key='mean_temperature_c', value=f'{self._stats.mean_temperature_c:.2f}'),
            KeyValue(key='last_frame_age_s',
                     value=('inf' if math.isinf(age) else f'{age:.3f}')),
        ]

        array = DiagnosticArray()
        array.header.stamp = self._now_stamp()
        array.status = [status]
        self._diagnostics_publisher.publish(array)

    # ------------------------------------------------------------------ 生命周期
    def destroy_node(self) -> bool:
        self._stop_event.set()
        self._thread.join(timeout=2.0)
        self._close_transport()
        return super().destroy_node()


def main(args=None) -> None:
    """Entry point: run the node until interrupted."""
    rclpy.init(args=args)
    node = ImuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
