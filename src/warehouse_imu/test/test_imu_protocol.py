"""Protocol layer tests: framing, checksum, resync and SI scaling."""

# 这里用的是**手算的黄金字节向量**，不是用实现自己的编码器生成的数据。
# 原因：如果测试用 encode_frame() 造数据再让 decode_payload() 解，
# 编码和解码同时错也能"通过"——那是最典型的自欺欺人测试。

import struct

import pytest

from warehouse_imu.imu_protocol import (
    GRAVITY,
    IMU_PAYLOAD_LEN,
    ImuSample,
    ImuScaling,
    ImuStreamParser,
    decode_payload,
    encode_frame,
)

# 手算向量：accel=(0,0,2048) gyro=(0,164,-164) quat=(32767,0,0,0) temp=2500
#   1 g = 9.80665 m/s^2；164 LSB / 16.4 = 10 deg/s；32767/32768；2500*0.01 = 25 degC
# 校验和 = (0x16 + 0x01 + 负载各字节之和) & 0xFF = 0x69
GOLDEN_FRAME = bytes([
    0xAA, 0x55, 0x16, 0x01,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x08,
    0x00, 0x00, 0xA4, 0x00, 0x5C, 0xFF,
    0xFF, 0x7F, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC4, 0x09,
    0x69,
])


def test_golden_frame_layout_is_consistent():
    assert len(GOLDEN_FRAME) == 4 + IMU_PAYLOAD_LEN + 1
    assert GOLDEN_FRAME[0:2] == b'\xaa\x55'


def test_golden_frame_decodes_to_hand_computed_values():
    samples = ImuStreamParser().feed(GOLDEN_FRAME)

    assert len(samples) == 1
    sample = samples[0]
    assert sample.accel_x == pytest.approx(0.0)
    assert sample.accel_y == pytest.approx(0.0)
    assert sample.accel_z == pytest.approx(GRAVITY)
    assert sample.gyro_x == pytest.approx(0.0)
    assert sample.gyro_y == pytest.approx(10.0 * 3.141592653589793 / 180.0)
    assert sample.gyro_z == pytest.approx(-10.0 * 3.141592653589793 / 180.0)
    assert sample.quat_w == pytest.approx(32767.0 / 32768.0)
    assert sample.quat_x == pytest.approx(0.0)
    assert sample.temperature_c == pytest.approx(25.0)
    assert sample.orientation_valid is True
    assert sample.is_finite() is True


def test_checksum_error_is_counted_and_parser_recovers():
    parser = ImuStreamParser()
    corrupted = bytearray(GOLDEN_FRAME)
    corrupted[-1] ^= 0xFF

    assert parser.feed(bytes(corrupted)) == []
    assert parser.checksum_errors == 1
    assert parser.frames_ok == 0

    # 坏帧之后仍然必须能吃掉下一个好帧（工业现场最常见的场景）
    assert len(parser.feed(GOLDEN_FRAME)) == 1
    assert parser.frames_ok == 1


def test_partial_frame_is_buffered_until_complete():
    parser = ImuStreamParser()
    assert parser.feed(GOLDEN_FRAME[:10]) == []
    assert parser.feed(GOLDEN_FRAME[10:]) != []
    assert parser.frames_ok == 1


def test_header_split_across_feeds_is_handled():
    parser = ImuStreamParser()
    assert parser.feed(b'\xaa') == []
    assert len(parser.feed(b'\x55' + GOLDEN_FRAME[2:])) == 1


def test_garbage_prefix_is_dropped_and_counted_as_resync():
    parser = ImuStreamParser()
    samples = parser.feed(b'\x01\x02\x03\x04' + GOLDEN_FRAME)
    assert len(samples) == 1
    assert parser.resyncs >= 1


def test_two_frames_in_one_feed():
    parser = ImuStreamParser()
    assert len(parser.feed(GOLDEN_FRAME + GOLDEN_FRAME)) == 2
    assert parser.frames_ok == 2


def test_zero_quaternion_marks_orientation_invalid():
    payload = struct.pack('<11h', 0, 0, 2048, 0, 0, 0, 0, 0, 0, 0, 2500)
    sample = decode_payload(payload)
    assert sample.orientation_valid is False


def test_invalid_payload_length_raises():
    with pytest.raises(ValueError):
        decode_payload(b'\x00' * (IMU_PAYLOAD_LEN - 1))


def test_zero_payload_length_is_counted_not_crashing():
    parser = ImuStreamParser()
    assert parser.feed(b'\xaa\x55\x00\x01') == []
    assert parser.length_errors == 1


def test_unknown_message_type_is_ignored_and_counted():
    body = bytes([4, 0x7F, 1, 2, 3, 4])
    frame = b'\xaa\x55' + body + bytes([sum(body) & 0xFF])
    parser = ImuStreamParser()
    assert parser.feed(frame) == []
    assert parser.ignored_types == 1
    assert parser.checksum_errors == 0


def test_encode_decode_round_trip_within_one_lsb():
    scaling = ImuScaling()
    original = ImuSample(
        accel_x=0.5, accel_y=-1.25, accel_z=9.80665,
        gyro_x=0.1, gyro_y=-0.2, gyro_z=0.3,
        quat_w=0.70710678, quat_x=0.0, quat_y=0.0, quat_z=0.70710678,
        temperature_c=30.5,
    )
    decoded = ImuStreamParser(scaling).feed(encode_frame(original, scaling))[0]

    assert decoded.accel_x == pytest.approx(original.accel_x, abs=scaling.accel_lsb_g * GRAVITY)
    assert decoded.accel_z == pytest.approx(original.accel_z, abs=scaling.accel_lsb_g * GRAVITY)
    assert decoded.gyro_z == pytest.approx(original.gyro_z, abs=0.01)
    assert decoded.quat_z == pytest.approx(original.quat_z, abs=scaling.quat_lsb)
    assert decoded.temperature_c == pytest.approx(original.temperature_c, abs=0.01)


def test_custom_scaling_is_respected():
    scaling = ImuScaling(accel_lsb_g=1.0 / 1024.0)
    payload = struct.pack('<11h', 0, 0, 1024, 0, 0, 0, 32767, 0, 0, 0, 0)
    sample = decode_payload(payload, scaling)
    assert sample.accel_z == pytest.approx(GRAVITY)


def test_reset_stats_clears_counters():
    parser = ImuStreamParser()
    parser.feed(b'\x01\x02\x03')
    assert parser.resyncs > 0
    parser.reset_stats()
    assert parser.resyncs == 0
    assert parser.frames_ok == 0
