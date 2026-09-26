"""Transport layer tests: mock generation, fault injection and the real serial path."""

# 真串口在开发机上不存在，但"串口读取这段代码没有被测过"是不能接受的。
# 这里用 pty（伪终端）造一个真实字符设备，让 pyserial 真的去 open/read —— 走的是真路径。

import os
import threading
import time

import pytest

from warehouse_imu.imu_protocol import ImuStreamParser
from warehouse_imu.imu_transport import (
    MockTransport,
    SerialTransport,
    TransportError,
    count_header_occurrences,
    pack_raw_frame,
)


def drain(transport, parser, seconds=1.0, chunk=512):
    """Read from a transport for a while and return decoded samples."""
    samples = []
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        samples.extend(parser.feed(transport.read(chunk)))
    return samples


def test_mock_transport_produces_decodable_frames():
    transport = MockTransport(rate_hz=200.0)
    parser = ImuStreamParser()
    samples = drain(transport, parser, seconds=0.3)
    transport.close()

    assert len(samples) >= 10
    assert parser.checksum_errors == 0
    assert all(sample.is_finite() for sample in samples)


def test_mock_transport_is_deterministic_for_a_seed():
    first = drain(MockTransport(rate_hz=100.0, seed=42), ImuStreamParser(), seconds=0.2)
    second = drain(MockTransport(rate_hz=100.0, seed=42), ImuStreamParser(), seconds=0.2)

    # 样本数由**墙钟**决定（drain 读满 0.2 s），两次运行会差 1 个 —— 这是时序抖动，不是不确定。
    # 本测试要保证的是"同种子 => 同样的数值序列"，所以数量容许 ±1，但**整段重叠序列**必须逐点相同
    # （比原来只比较首个样本更强）。原先写死 len(first) == len(second) 会偶发失败（实测 21 vs 20）。
    assert abs(len(first) - len(second)) <= 1
    assert len(first) >= 10
    for index in range(min(len(first), len(second))):
        assert first[index].accel_x == pytest.approx(second[index].accel_x)
        assert first[index].gyro_z == pytest.approx(second[index].gyro_z)


def test_mock_transport_injects_checksum_errors():
    transport = MockTransport(rate_hz=200.0, checksum_error_every=3)
    parser = ImuStreamParser()
    samples = drain(transport, parser, seconds=0.4)
    transport.close()

    assert parser.checksum_errors >= 1
    assert len(samples) >= 5


def test_mock_transport_injects_frame_drops():
    transport = MockTransport(rate_hz=200.0, drop_every=4)
    parser = ImuStreamParser()
    drain(transport, parser, seconds=0.4)
    generated = transport.frames_generated
    transport.close()

    # 丢帧意味着"产生的帧数"严格多于"收到的帧数"
    assert generated > parser.frames_ok


def test_mock_transport_accel_is_gravity_dominated():
    samples = drain(MockTransport(rate_hz=200.0), ImuStreamParser(), seconds=0.2)
    assert samples
    assert all(9.0 < sample.accel_z < 10.5 for sample in samples)


def test_mock_transport_description_is_reported():
    assert MockTransport(rate_hz=50.0).description == 'mock:50Hz'


def test_serial_transport_raises_on_missing_port():
    with pytest.raises(TransportError):
        SerialTransport(port='/dev/definitely-not-a-port-warehouse-robot')


@pytest.mark.skipif(not hasattr(os, 'openpty'), reason='平台不支持 pty')
def test_serial_transport_reads_real_bytes_over_pty():
    """Open a pty with pyserial and feed it a real frame."""
    master_fd, slave_fd = os.openpty()
    slave_name = os.ttyname(slave_fd)
    frame = pack_raw_frame((0, 0, 2048), (0, 164, -164), (32767, 0, 0, 0), 2500)

    transport = SerialTransport(port=slave_name, baudrate=115200, read_timeout=0.5)
    try:
        def writer():
            time.sleep(0.05)
            os.write(master_fd, frame)

        thread = threading.Thread(target=writer, daemon=True)
        thread.start()
        parser = ImuStreamParser()
        samples = drain(transport, parser, seconds=0.8)
        thread.join(timeout=1.0)
    finally:
        transport.close()
        os.close(master_fd)
        os.close(slave_fd)

    assert len(samples) == 1
    assert samples[0].temperature_c == pytest.approx(25.0)


def test_count_header_occurrences_helper():
    assert count_header_occurrences(b'\xaa\x55\x00\xaa\x55') == 2
    assert count_header_occurrences(b'\xaa') == 0
