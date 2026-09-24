"""Convert decoded IMU samples into ROS messages (pure functions)."""

# 语义约定（REP 145 / robot_localization 的习惯用法）：
#   /imu/data      —— 带姿态（设备端已解算四元数）
#   /imu/data_raw  —— 不带姿态（orientation_covariance[0] = -1 表示"此路无姿态"）
# 两个话题出自同一帧数据，只是语义不同；融合节点按需要订阅，避免"有的模块拿到 -1 却当成有效姿态"。

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Iterable, Tuple

from sensor_msgs.msg import Imu

from warehouse_imu.imu_protocol import ImuSample


@dataclass(frozen=True)
class Covariances:
    """Diagonal covariances (variances) for the three measurement groups."""

    orientation: Tuple[float, float, float] = (0.001, 0.001, 0.001)
    angular_velocity: Tuple[float, float, float] = (4.0e-4, 4.0e-4, 4.0e-4)
    linear_acceleration: Tuple[float, float, float] = (2.0e-2, 2.0e-2, 2.0e-2)


# 固定长度 9 的协方差数组：对角占位，非对角为 0
NO_ORIENTATION = (-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def diagonal_covariance(diagonal: Iterable[float]) -> list:
    """Expand three variances into a 3x3 row-major covariance list."""
    values = list(diagonal)
    if len(values) != 3:
        raise ValueError(f'需要 3 个方差，实际 {len(values)}')
    return [
        values[0], 0.0, 0.0,
        0.0, values[1], 0.0,
        0.0, 0.0, values[2],
    ]


def build_imu_messages(sample: ImuSample, frame_id: str, stamp,
                       covariances: Covariances | None = None) -> Tuple[Imu, Imu]:
    """Build the (data, data_raw) message pair for one sample."""
    cov = covariances or Covariances()

    data = Imu()
    raw = Imu()

    for message in (data, raw):
        message.header.stamp = stamp
        message.header.frame_id = frame_id
        message.angular_velocity.x = sample.gyro_x
        message.angular_velocity.y = sample.gyro_y
        message.angular_velocity.z = sample.gyro_z
        message.angular_velocity_covariance = diagonal_covariance(cov.angular_velocity)
        message.linear_acceleration.x = sample.accel_x
        message.linear_acceleration.y = sample.accel_y
        message.linear_acceleration.z = sample.accel_z
        message.linear_acceleration_covariance = diagonal_covariance(cov.linear_acceleration)

    if sample.orientation_valid:
        data.orientation.w = sample.quat_w
        data.orientation.x = sample.quat_x
        data.orientation.y = sample.quat_y
        data.orientation.z = sample.quat_z
        data.orientation_covariance = diagonal_covariance(cov.orientation)
    else:
        # 设备尚未收敛（四元数无效）：明确标注"本帧无姿态"，而不是塞一个假的单位四元数
        data.orientation.w = 1.0
        data.orientation_covariance = list(NO_ORIENTATION)

    raw.orientation.w = 1.0
    raw.orientation_covariance = list(NO_ORIENTATION)

    return data, raw


def sample_to_dict(sample: ImuSample) -> dict:
    """Flatten a sample for logging / diagnostics."""
    return {
        'accel_x': sample.accel_x, 'accel_y': sample.accel_y, 'accel_z': sample.accel_z,
        'gyro_x': sample.gyro_x, 'gyro_y': sample.gyro_y, 'gyro_z': sample.gyro_z,
        'quat_w': sample.quat_w, 'quat_x': sample.quat_x,
        'quat_y': sample.quat_y, 'quat_z': sample.quat_z,
        'temperature_c': sample.temperature_c,
        'orientation_valid': sample.orientation_valid,
    }


@dataclass
class SampleStats:
    """Rolling counters the node reports through diagnostics."""

    frames: int = 0
    invalid_orientation: int = 0
    non_finite: int = 0
    last_temperature_c: float = 0.0
    _temperature_sum: float = field(default=0.0, repr=False)

    def observe(self, sample: ImuSample) -> None:
        """Update counters with one sample."""
        self.frames += 1
        if not sample.orientation_valid:
            self.invalid_orientation += 1
        if not sample.is_finite():
            self.non_finite += 1
        self.last_temperature_c = sample.temperature_c
        self._temperature_sum += sample.temperature_c

    @property
    def mean_temperature_c(self) -> float:
        """Mean temperature over the observed samples."""
        if self.frames == 0:
            return 0.0
        return self._temperature_sum / self.frames
