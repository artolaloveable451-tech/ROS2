#!/usr/bin/env python3
"""Runtime acceptance check for the IMU chain (run inside WSL with ROS sourced)."""

# 为什么用脚本而不是 grep `ros2 topic echo` 的 YAML：
#   1. NaN / inf 检查用 grep 做不干净；
#   2. 协方差语义（/imu/data 有姿态、/imu/data_raw 标 -1）需要看数组首元素，YAML 抓取很脆；
#   3. 频率要按窗口内实际收到的条数算，而不是解析某行文本。
# 断言必须"可能为假"才是有效断言——这里每条检查都对着真实数据。

import math
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

LEVEL_NAMES = {
    DiagnosticStatus.OK: 'OK',
    DiagnosticStatus.WARN: 'WARN',
    DiagnosticStatus.ERROR: 'ERROR',
    DiagnosticStatus.STALE: 'STALE',
}

EXPECTED_FRAME_ID = 'imu_link'
MIN_RATE_HZ = 20.0
GRAVITY_MIN = 8.5
GRAVITY_MAX = 11.0


class ImuChecker(Node):
    """Collect IMU and diagnostics messages for a fixed window."""

    def __init__(self, duration_s: float) -> None:
        super().__init__('imu_check')
        self._duration_s = duration_s
        self.data_messages: list = []
        self.raw_messages: list = []
        self.diagnostics: list = []
        self.create_subscription(
            Imu, 'imu/data', self._on_data, qos_profile_sensor_data)
        self.create_subscription(
            Imu, 'imu/data_raw', self._on_raw, qos_profile_sensor_data)
        self.create_subscription(
            DiagnosticArray, '/diagnostics', self._on_diagnostics, 10)

    def _on_data(self, message: Imu) -> None:
        self.data_messages.append(message)

    def _on_raw(self, message: Imu) -> None:
        self.raw_messages.append(message)

    def _on_diagnostics(self, message: DiagnosticArray) -> None:
        self.diagnostics.append(message)

    def collect(self) -> None:
        """Spin until the observation window closes."""
        deadline = time.monotonic() + self._duration_s
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)

    def rate_hz(self, messages: list) -> float:
        """Average rate over the observation window."""
        return len(messages) / self._duration_s


def finite_message(message: Imu) -> bool:
    """Return True when every numeric field of an Imu message is finite."""
    values = [
        message.orientation.x, message.orientation.y, message.orientation.z,
        message.orientation.w,
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z,
        message.linear_acceleration.x, message.linear_acceleration.y,
        message.linear_acceleration.z,
        *message.orientation_covariance,
        *message.angular_velocity_covariance,
        *message.linear_acceleration_covariance,
    ]
    return all(math.isfinite(value) for value in values)


def check_imu_stream(problems: list, checker: ImuChecker) -> None:
    """Run every IMU assertion and append failures to `problems`."""
    raw = checker.raw_messages
    data = checker.data_messages

    if not raw:
        problems.append('/imu/data_raw 一条消息都没收到')
    if not data:
        problems.append('/imu/data 一条消息都没收到')
    if problems:
        return

    raw_rate = checker.rate_hz(raw)
    data_rate = checker.rate_hz(data)
    print(f'  /imu/data_raw 频率: {raw_rate:.1f} Hz（{len(raw)} 条）')
    print(f'  /imu/data     频率: {data_rate:.1f} Hz（{len(data)} 条）')
    if raw_rate < MIN_RATE_HZ:
        problems.append(f'/imu/data_raw 频率过低: {raw_rate:.1f} < {MIN_RATE_HZ}')
    if data_rate < MIN_RATE_HZ:
        problems.append(f'/imu/data 频率过低: {data_rate:.1f} < {MIN_RATE_HZ}')

    for label, messages in (('/imu/data', data), ('/imu/data_raw', raw)):
        frame_ids = {message.header.frame_id for message in messages}
        if frame_ids != {EXPECTED_FRAME_ID}:
            problems.append(f'{label} frame_id 应为 {EXPECTED_FRAME_ID}，实际 {sorted(frame_ids)}')
        stamps = [message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
                  for message in messages]
        if any(stamp <= 0 for stamp in stamps):
            problems.append(f'{label} 存在零时间戳（use_sim_time 配错时会这样）')
        if stamps != sorted(stamps):
            problems.append(f'{label} 时间戳非单调递增')
        drift_s = (time.time_ns() - stamps[-1]) / 1e9
        print(f'  {label} 最新时间戳与挂钟相差 {drift_s:+.3f}s')
        if abs(drift_s) > 10.0:
            problems.append(
                f'{label} 时间戳与挂钟相差 {drift_s:+.3f}s（检查 timestamp_source 与 use_sim_time）')
        non_finite = [index for index, message in enumerate(messages)
                      if not finite_message(message)]
        if non_finite:
            problems.append(f'{label} 有 {len(non_finite)} 条消息含 NaN/inf')

    accel_z = [message.linear_acceleration.z for message in raw]
    if not all(GRAVITY_MIN < value < GRAVITY_MAX for value in accel_z):
        problems.append(
            f'/imu/data_raw 的 accel.z 未落在重力区间 [{GRAVITY_MIN}, {GRAVITY_MAX}]: '
            f'min={min(accel_z):.3f} max={max(accel_z):.3f}')

    if data[0].orientation_covariance[0] <= 0.0:
        problems.append('/imu/data 的 orientation_covariance[0] 应大于 0（表示带姿态）')

    raw_cov = raw[0].orientation_covariance[0]
    if abs(raw_cov + 1.0) > 1e-9:
        problems.append(f'/imu/data_raw 的 orientation_covariance[0] 应为 -1，实际 {raw_cov}')

    norms = [math.sqrt(message.orientation.w ** 2 + message.orientation.x ** 2
                       + message.orientation.y ** 2 + message.orientation.z ** 2)
             for message in data]
    if not all(0.9 < norm < 1.1 for norm in norms):
        problems.append(f'/imu/data 四元数范数异常: {min(norms):.4f} ~ {max(norms):.4f}')

    print(f'  accel.z 区间: {min(accel_z):.3f} ~ {max(accel_z):.3f} m/s^2')
    print(f'  四元数范数区间: {min(norms):.4f} ~ {max(norms):.4f}')


def check_diagnostics(problems: list, checker: ImuChecker) -> None:
    """Assert the IMU node reports healthy diagnostics."""
    if not checker.diagnostics:
        problems.append('未收到任何 /diagnostics 消息')
        return

    imu_statuses = [status
                    for array in checker.diagnostics
                    for status in array.status
                    if 'warehouse_imu' in status.name]
    if not imu_statuses:
        problems.append('/diagnostics 中没有 warehouse_imu 的条目')
        return

    latest = imu_statuses[-1]
    values = {item.key: item.value for item in latest.values}
    print(f'  诊断: level={LEVEL_NAMES.get(latest.level, latest.level)} message="{latest.message}" '
          f'frames_ok={values.get("frames_ok")} crc_errors={values.get("checksum_errors")}')

    if latest.level == DiagnosticStatus.ERROR:
        problems.append(f'IMU 诊断级别为 ERROR: {latest.message}')
    if latest.level == DiagnosticStatus.WARN and 'checksum' in latest.message:
        problems.append(f'mock 不应产生校验和错误: {latest.message}')
    if int(values.get('frames_ok', '0')) <= 0:
        problems.append('诊断中的 frames_ok 为 0')
    if int(values.get('non_finite', '0')) != 0:
        problems.append('诊断报告了非有限数值样本')


def main() -> int:
    """Entry point: collect for a window, then report PASS/FAIL."""
    duration_s = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
    rclpy.init()
    checker = ImuChecker(duration_s)
    try:
        checker.collect()
    finally:
        problems: list = []
        check_imu_stream(problems, checker)
        check_diagnostics(problems, checker)
        checker.destroy_node()
        rclpy.shutdown()

    if problems:
        print('IMU 运行期验收: FAIL')
        for problem in problems:
            print(f'  - {problem}')
        return 1

    print('IMU 运行期验收: PASS（频率 / 语义 / NaN / 时间戳 / 诊断 全部通过）')
    return 0


if __name__ == '__main__':
    sys.exit(main())
