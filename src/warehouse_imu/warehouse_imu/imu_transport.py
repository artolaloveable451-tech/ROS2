"""Byte sources for the IMU node: a real serial port and an in-process mock."""

# 分层的意义在这里体现：节点只依赖 `read()/close()` 这两个方法。
# 于是"没有硬件"不再是借口——mock 传输层能造出真实字节流（含故障注入），
# 真机换 SerialTransport，上层逻辑一行不改。

from __future__ import annotations

import math
import random
import struct
import time
from typing import Optional

from warehouse_imu.imu_protocol import HEADER, ImuSample, ImuScaling, encode_frame


class TransportError(RuntimeError):
    """Raised when the byte source fails and the node must reconnect."""


class SerialTransport:
    """Read frames from a real serial port (pyserial)."""

    def __init__(self, port: str, baudrate: int = 115200,
                 read_timeout: float = 0.2) -> None:
        self._port = port
        self._baudrate = baudrate
        self._read_timeout = read_timeout
        self._serial = None
        self._open()

    def _open(self) -> None:
        try:
            import serial  # 延迟导入：mock 模式完全不需要 pyserial
        except ImportError as exc:  # pragma: no cover - 环境缺失时才会走到
            raise TransportError(f'未安装 pyserial: {exc}') from exc
        try:
            self._serial = serial.Serial(
                port=self._port, baudrate=self._baudrate, timeout=self._read_timeout)
        except Exception as exc:  # pyserial 的异常类型很杂，统一收口
            raise TransportError(f'打开串口失败 {self._port}: {exc}') from exc

    def read(self, size: int) -> bytes:
        """Read up to `size` bytes; raise TransportError when the link breaks."""
        if self._serial is None:
            raise TransportError('串口未打开')
        try:
            return self._serial.read(size)
        except Exception as exc:
            raise TransportError(f'读取串口失败: {exc}') from exc

    def close(self) -> None:
        """Close the port; safe to call twice."""
        if self._serial is not None:
            try:
                self._serial.close()
            finally:
                self._serial = None

    @property
    def description(self) -> str:
        """Human-readable link description for logs and diagnostics."""
        return f'serial:{self._port}@{self._baudrate}'


class MockTransport:
    """Generate protocol frames in process for hardware-free runs and tests."""

    def __init__(self, rate_hz: float = 100.0, scaling: Optional[ImuScaling] = None,
                 seed: int = 20260924, checksum_error_every: int = 0,
                 drop_every: int = 0, accel_noise: float = 0.02,
                 gyro_noise: float = 0.002, yaw_rate_dps: float = 0.0) -> None:
        self._rate_hz = max(1.0, rate_hz)
        self._scaling = scaling or ImuScaling()
        self._random = random.Random(seed)
        self._checksum_error_every = max(0, checksum_error_every)
        self._drop_every = max(0, drop_every)
        self._accel_noise = accel_noise
        self._gyro_noise = gyro_noise
        self._yaw_rate_dps = yaw_rate_dps
        self._buffer = bytearray()
        self._frames_generated = 0
        self._next_frame_time = time.monotonic()

    @property
    def frames_generated(self) -> int:
        """How many frames the mock has produced so far."""
        return self._frames_generated

    def _sample(self) -> ImuSample:
        yaw = math.radians(self._yaw_rate_dps) * self._frames_generated / self._rate_hz
        return ImuSample(
            accel_x=self._random.gauss(0.0, self._accel_noise),
            accel_y=self._random.gauss(0.0, self._accel_noise),
            accel_z=9.80665 + self._random.gauss(0.0, self._accel_noise),
            gyro_x=self._random.gauss(0.0, self._gyro_noise),
            gyro_y=self._random.gauss(0.0, self._gyro_noise),
            gyro_z=math.radians(self._yaw_rate_dps) + self._random.gauss(0.0, self._gyro_noise),
            quat_w=math.cos(yaw / 2.0),
            quat_x=0.0,
            quat_y=0.0,
            quat_z=math.sin(yaw / 2.0),
            temperature_c=25.0 + self._random.gauss(0.0, 0.05),
        )

    def _emit(self) -> None:
        self._frames_generated += 1
        if self._drop_every and self._frames_generated % self._drop_every == 0:
            return
        frame = bytearray(encode_frame(self._sample(), self._scaling))
        if self._checksum_error_every and self._frames_generated % self._checksum_error_every == 0:
            frame[-1] ^= 0xFF          # 故意破坏校验和，验证解析器的重同步与计数
        self._buffer.extend(frame)

    def read(self, size: int) -> bytes:
        """Return at most `size` bytes, generating frames as the clock advances."""
        now = time.monotonic()
        # 一次最多补 4 帧，避免长时间挂起后瞬间灌入几千帧
        produced = 0
        while self._next_frame_time <= now and produced < 4:
            self._emit()
            produced += 1
            self._next_frame_time += 1.0 / self._rate_hz
        if self._next_frame_time < now:
            self._next_frame_time = now + 1.0 / self._rate_hz

        if not self._buffer:
            time.sleep(1.0 / (self._rate_hz * 2.0))
            return b''

        chunk = bytes(self._buffer[:size])
        del self._buffer[:size]
        return chunk

    def close(self) -> None:
        """Drop buffered bytes (kept for interface symmetry)."""
        self._buffer.clear()

    @property
    def description(self) -> str:
        """Human-readable link description for logs and diagnostics."""
        return f'mock:{self._rate_hz:.0f}Hz'


def make_transport(mock: bool, port: str, baudrate: int, read_timeout: float,
                   mock_rate_hz: float, mock_checksum_error_every: int,
                   mock_drop_every: int, mock_seed: int) -> object:
    """Build the transport described by the node parameters."""
    if mock:
        return MockTransport(
            rate_hz=mock_rate_hz,
            checksum_error_every=mock_checksum_error_every,
            drop_every=mock_drop_every,
            seed=mock_seed,
        )
    return SerialTransport(port=port, baudrate=baudrate, read_timeout=read_timeout)


def count_header_occurrences(data: bytes) -> int:
    """Count how many frame headers appear in a byte string (test helper)."""
    return data.count(HEADER)


def pack_raw_frame(accel_raw, gyro_raw, quat_raw, temperature_raw) -> bytes:
    """Build a frame from raw int16 counts; used by golden-vector tests."""
    payload = struct.pack('<11h', *(list(accel_raw) + list(gyro_raw)
                                    + list(quat_raw) + [temperature_raw]))
    body = bytes([len(payload), 0x01]) + payload
    return HEADER + body + bytes([sum(body) & 0xFF])
