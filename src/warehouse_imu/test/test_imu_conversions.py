"""Conversion layer tests: message semantics and covariance handling."""

import pytest
from builtin_interfaces.msg import Time

from warehouse_imu.imu_conversions import (
    Covariances,
    SampleStats,
    build_imu_messages,
    diagonal_covariance,
    sample_to_dict,
)
from warehouse_imu.imu_protocol import ImuSample


def make_sample(**overrides) -> ImuSample:
    """Build a finite, converged sample with optional field overrides."""
    fields = dict(
        accel_x=0.1, accel_y=0.2, accel_z=9.8,
        gyro_x=0.01, gyro_y=0.02, gyro_z=0.03,
        quat_w=1.0, quat_x=0.0, quat_y=0.0, quat_z=0.0,
        temperature_c=24.0, orientation_valid=True,
    )
    fields.update(overrides)
    return ImuSample(**fields)


def test_diagonal_covariance_layout():
    assert diagonal_covariance((1.0, 2.0, 3.0)) == [
        1.0, 0.0, 0.0,
        0.0, 2.0, 0.0,
        0.0, 0.0, 3.0,
    ]


def test_diagonal_covariance_requires_three_values():
    with pytest.raises(ValueError):
        diagonal_covariance((1.0, 2.0))


def test_data_message_carries_orientation_and_raw_marks_none():
    data, raw = build_imu_messages(make_sample(), 'imu_link', Time(sec=7))

    assert data.orientation.w == pytest.approx(1.0)
    assert data.orientation_covariance[0] > 0.0

    # REP 145：-1 表示"本话题不提供姿态"，融合节点据此忽略该字段
    assert raw.orientation_covariance[0] == pytest.approx(-1.0)
    assert raw.orientation.w == pytest.approx(1.0)


def test_invalid_orientation_marks_data_as_no_orientation():
    sample = make_sample(quat_w=0.0, quat_x=0.0, quat_y=0.0, quat_z=0.0,
                         orientation_valid=False)
    data, raw = build_imu_messages(sample, 'imu_link', Time(sec=1))

    assert data.orientation_covariance[0] == pytest.approx(-1.0)
    assert raw.orientation_covariance[0] == pytest.approx(-1.0)
    # 无效姿态时给单位四元数，绝不把 0 当姿态发出去
    assert data.orientation.w == pytest.approx(1.0)


def test_values_and_metadata_are_preserved():
    sample = make_sample()
    data, raw = build_imu_messages(sample, 'imu_link', Time(sec=12, nanosec=345))

    for message in (data, raw):
        assert message.header.frame_id == 'imu_link'
        assert message.header.stamp.sec == 12
        assert message.header.stamp.nanosec == 345
        assert message.angular_velocity.z == pytest.approx(sample.gyro_z)
        assert message.linear_acceleration.z == pytest.approx(sample.accel_z)
        assert message.angular_velocity_covariance[4] > 0.0
        assert message.linear_acceleration_covariance[8] > 0.0


def test_custom_covariances_are_used():
    covariances = Covariances(
        orientation=(0.5, 0.5, 0.5),
        angular_velocity=(0.25, 0.25, 0.25),
        linear_acceleration=(1.5, 1.5, 1.5),
    )
    data, _ = build_imu_messages(make_sample(), 'imu_link', Time(sec=0),
                                 covariances=covariances)

    assert data.orientation_covariance[0] == pytest.approx(0.5)
    assert data.angular_velocity_covariance[4] == pytest.approx(0.25)
    assert data.linear_acceleration_covariance[8] == pytest.approx(1.5)
    assert data.orientation_covariance[1] == pytest.approx(0.0)


def test_sample_to_dict_round_trip_keys():
    payload = sample_to_dict(make_sample())
    assert set(payload) == {
        'accel_x', 'accel_y', 'accel_z',
        'gyro_x', 'gyro_y', 'gyro_z',
        'quat_w', 'quat_x', 'quat_y', 'quat_z',
        'temperature_c', 'orientation_valid',
    }


def test_sample_stats_counts_invalid_and_non_finite():
    stats = SampleStats()
    stats.observe(make_sample())
    stats.observe(make_sample(orientation_valid=False))
    stats.observe(make_sample(accel_x=float('nan')))

    assert stats.frames == 3
    assert stats.invalid_orientation == 1
    assert stats.non_finite == 1
    assert stats.last_temperature_c == pytest.approx(24.0)
    assert stats.mean_temperature_c == pytest.approx(24.0)


def test_sample_stats_mean_is_zero_before_any_sample():
    assert SampleStats().mean_temperature_c == pytest.approx(0.0)


def test_non_finite_sample_is_detected():
    assert make_sample(gyro_y=float('inf')).is_finite() is False
