"""Timestamp source tests: the fix for the observed clock-step defect."""

# 这一组测试直接盯着一个真实事故：WSL2 上系统时钟向后跳了 1.1268 s，
# 导致 IMU 时间戳非单调。测试用注入的时钟值复现该场景，证明当前实现免疫。

import time

import pytest

from warehouse_imu.imu_node import NS_PER_SECOND, MonotonicStampSource


def test_stamp_starts_at_the_anchor_wall_time():
    # mono_ns 必须锚在当前单调时钟上：它从系统启动开始计时，不是从 0 开始
    source = MonotonicStampSource(
        wall_ns=10 * NS_PER_SECOND, mono_ns=time.monotonic_ns())
    assert source.now_ns() == pytest.approx(10 * NS_PER_SECOND, abs=5_000_000)


def test_stamp_advances_with_the_monotonic_clock(monkeypatch):
    import warehouse_imu.imu_node as node_module

    ticks = iter([0, 1_000_000, 2_000_000])
    monkeypatch.setattr(node_module.time, 'monotonic_ns', lambda: next(ticks))
    source = MonotonicStampSource(wall_ns=10 * NS_PER_SECOND, mono_ns=0)

    first = source.now_ns()
    second = source.now_ns()
    third = source.now_ns()

    assert first == 10 * NS_PER_SECOND
    assert second - first == 1_000_000
    assert third - second == 1_000_000


def test_stamp_is_immune_to_a_backwards_wall_clock_step(monkeypatch):
    """A -1.13 s wall-clock step must not move the stamp backwards."""
    import warehouse_imu.imu_node as node_module

    ticks = iter([0, 1_000_000])
    monkeypatch.setattr(node_module.time, 'monotonic_ns', lambda: next(ticks))
    source = MonotonicStampSource(wall_ns=10 * NS_PER_SECOND, mono_ns=0)
    before = source.now_ns()

    # 模拟系统时钟回跳：时间戳源不再读取挂钟，因此结果只由单调时钟决定
    monkeypatch.setattr(node_module.time, 'time_ns', lambda: 8_870_000_000)
    after = source.now_ns()

    assert after == before + 1_000_000
    assert after > before


def test_skew_reports_reference_minus_source():
    source = MonotonicStampSource(wall_ns=5 * NS_PER_SECOND, mono_ns=time.monotonic_ns())
    assert source.skew_ns(source.now_ns()) == pytest.approx(0.0, abs=2_000_000)


def test_skew_is_positive_when_reference_is_ahead():
    source = MonotonicStampSource(wall_ns=5 * NS_PER_SECOND, mono_ns=time.monotonic_ns())
    ahead = source.now_ns() + 250_000_000
    assert source.skew_ns(ahead) == pytest.approx(250_000_000, abs=2_000_000)
