"""Binary frame protocol for the warehouse IMU (protocol v1)."""

# 帧格式（WAREHOUSE_IMU_V1，全部小端）：
#
#   offset  size  field
#   ------  ----  --------------------------------------------------------
#   0       1     0xAA        帧头 1
#   1       1     0x55        帧头 2
#   2       1     payload_len 负载长度（不含帧头、类型与校验和）
#   3       1     msg_type    0x01 = IMU 数据帧；其他类型本节点忽略
#   4       N     payload
#   4+N     1     checksum    = (offset 2 .. 4+N-1 的字节和) & 0xFF
#
# 0x01 负载（payload_len = 22）：
#   offset  size  field                     LSB（可由 ImuScaling 覆盖）
#   0       2     accel_x   int16 LE        1/2048 g
#   2       2     accel_y   int16 LE
#   4       2     accel_z   int16 LE
#   6       2     gyro_x    int16 LE        1/16.4 deg/s
#   8       2     gyro_y    int16 LE
#   10      2     gyro_z    int16 LE
#   12      8     quat w,x,y,z int16 LE     1/32768（设备端解算的姿态四元数）
#   20      2     temperature int16 LE      0.01 degC
#
# 为什么自己定协议：M2 阶段没有确定型号的 IMU 硬件。协议层因此被设计成**可替换**的：
# 换硬件时只需提供同样接口的解析器，节点、测试与上层逻辑都不动。

from __future__ import annotations

import math
import struct
from dataclasses import dataclass

HEADER = b'\xaa\x55'
MSG_TYPE_IMU = 0x01
IMU_PAYLOAD_LEN = 22
MAX_PAYLOAD_LEN = 64
INT16_MIN = -32768
INT16_MAX = 32767

GRAVITY = 9.80665
DEG_TO_RAD = math.pi / 180.0


@dataclass(frozen=True)
class ImuScaling:
    """Raw-to-SI scaling factors of the device (LSB sizes)."""

    accel_lsb_g: float = 1.0 / 2048.0
    gyro_lsb_dps: float = 1.0 / 16.4
    quat_lsb: float = 1.0 / 32768.0
    temperature_lsb_c: float = 0.01


@dataclass(frozen=True)
class ImuSample:
    """One decoded sample; all values already converted to SI units."""

    accel_x: float
    accel_y: float
    accel_z: float
    gyro_x: float
    gyro_y: float
    gyro_z: float
    quat_w: float
    quat_x: float
    quat_y: float
    quat_z: float
    temperature_c: float
    orientation_valid: bool = True

    def is_finite(self) -> bool:
        """Return True when every field is finite (guards NaN from bad devices)."""
        values = (
            self.accel_x, self.accel_y, self.accel_z,
            self.gyro_x, self.gyro_y, self.gyro_z,
            self.quat_w, self.quat_x, self.quat_y, self.quat_z,
            self.temperature_c,
        )
        return all(math.isfinite(value) for value in values)


def _clamp_int16(value: float) -> int:
    """Clamp a float to the int16 range before encoding."""
    return max(INT16_MIN, min(INT16_MAX, int(round(value))))


def quaternion_is_valid(w: float, x: float, y: float, z: float) -> bool:
    """Return True when the quaternion has a sane norm (device has converged)."""
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    return 0.5 < norm < 1.5


def decode_payload(payload: bytes, scaling: ImuScaling | None = None) -> ImuSample:
    """Decode one IMU payload into SI units; raises ValueError when malformed."""
    scale = scaling or ImuScaling()
    if len(payload) != IMU_PAYLOAD_LEN:
        raise ValueError(f'IMU 负载长度应为 {IMU_PAYLOAD_LEN}，实际 {len(payload)}')

    raw = struct.unpack('<7h4h', payload)
    accel = [value * scale.accel_lsb_g * GRAVITY for value in raw[0:3]]
    gyro = [value * scale.gyro_lsb_dps * DEG_TO_RAD for value in raw[3:6]]
    quat_wxyz = [value * scale.quat_lsb for value in raw[6:10]]
    temperature = raw[10] * scale.temperature_lsb_c

    return ImuSample(
        accel_x=accel[0], accel_y=accel[1], accel_z=accel[2],
        gyro_x=gyro[0], gyro_y=gyro[1], gyro_z=gyro[2],
        quat_w=quat_wxyz[0], quat_x=quat_wxyz[1],
        quat_y=quat_wxyz[2], quat_z=quat_wxyz[3],
        temperature_c=temperature,
        orientation_valid=quaternion_is_valid(*quat_wxyz),
    )


def encode_frame(sample: ImuSample, scaling: ImuScaling | None = None) -> bytes:
    """Encode one sample into a protocol frame (used by the mock and tests)."""
    scale = scaling or ImuScaling()
    raw = (
        _clamp_int16(sample.accel_x / (scale.accel_lsb_g * GRAVITY)),
        _clamp_int16(sample.accel_y / (scale.accel_lsb_g * GRAVITY)),
        _clamp_int16(sample.accel_z / (scale.accel_lsb_g * GRAVITY)),
        _clamp_int16(sample.gyro_x / (scale.gyro_lsb_dps * DEG_TO_RAD)),
        _clamp_int16(sample.gyro_y / (scale.gyro_lsb_dps * DEG_TO_RAD)),
        _clamp_int16(sample.gyro_z / (scale.gyro_lsb_dps * DEG_TO_RAD)),
        _clamp_int16(sample.quat_w / scale.quat_lsb),
        _clamp_int16(sample.quat_x / scale.quat_lsb),
        _clamp_int16(sample.quat_y / scale.quat_lsb),
        _clamp_int16(sample.quat_z / scale.quat_lsb),
        _clamp_int16(sample.temperature_c / scale.temperature_lsb_c),
    )
    payload = struct.pack('<11h', *raw)
    body = bytes([len(payload), MSG_TYPE_IMU]) + payload
    checksum = sum(body) & 0xFF
    return HEADER + body + bytes([checksum])


class ImuStreamParser:
    """Streaming parser: feed raw bytes, get decoded samples back."""

    def __init__(self, scaling: ImuScaling | None = None) -> None:
        self._scaling = scaling or ImuScaling()
        self._buffer = bytearray()
        self.frames_ok = 0
        self.checksum_errors = 0
        self.length_errors = 0
        self.resyncs = 0
        self.ignored_types = 0

    def reset_stats(self) -> None:
        """Reset all counters (used when the link is reopened)."""
        self.frames_ok = 0
        self.checksum_errors = 0
        self.length_errors = 0
        self.resyncs = 0
        self.ignored_types = 0

    def feed(self, data: bytes) -> list[ImuSample]:
        """Append bytes and return every complete sample found."""
        if data:
            self._buffer.extend(data)
        return self._extract()

    def _extract(self) -> list[ImuSample]:
        samples: list[ImuSample] = []
        while True:
            index = self._buffer.find(HEADER)
            if index < 0:
                # 没有帧头：只保留最后 1 字节（可能是被截断的帧头）
                if len(self._buffer) > 1:
                    self.resyncs += 1
                    del self._buffer[:-1]
                return samples
            if index > 0:
                self.resyncs += 1
                del self._buffer[:index]
            if len(self._buffer) < 4:
                return samples

            payload_len = self._buffer[2]
            msg_type = self._buffer[3]
            if payload_len == 0 or payload_len > MAX_PAYLOAD_LEN:
                self.length_errors += 1
                del self._buffer[:2]
                continue

            total = 4 + payload_len + 1
            if len(self._buffer) < total:
                return samples

            frame = bytes(self._buffer[:total])
            expected = frame[total - 1]
            actual = sum(frame[2:4 + payload_len]) & 0xFF
            if expected != actual:
                self.checksum_errors += 1
                # 丢掉帧头重新同步：坏帧可能只是起点错位
                del self._buffer[:2]
                continue

            if msg_type != MSG_TYPE_IMU:
                self.ignored_types += 1
                del self._buffer[:total]
                continue

            try:
                samples.append(decode_payload(frame[4:4 + payload_len], self._scaling))
                self.frames_ok += 1
            except ValueError:
                self.length_errors += 1
            del self._buffer[:total]
