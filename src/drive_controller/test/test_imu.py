import json
import math
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest
import yaml
from builtin_interfaces.msg import Time
from drive_controller.imu import Attitude, G, decode
from drive_controller.imu_node import ImuPublisher, messages
from tf_transformations import euler_from_quaternion


def sample(t, axes=(0, 0, 16384, 0, 0, 131), boot=1):
    return decode(json.dumps([1, boot, t & 0xFFFFFFFF, 0x71, *axes]))


def test_units_bias_rollover_and_relative_turn():
    config = Path(__file__).resolve().parents[1] / "config/imu.yaml"
    params = yaml.safe_load(config.read_text())["imu_preview"]["ros__parameters"]
    period = int(1000 / params.pop("poll_hz"))
    f = Attitude(
        params["tilt_gain"],
        params["settle_samples"],
        params["max_bias_dps"],
        params["max_accel_std"],
    )
    for i in range(params["settle_samples"]):
        result = f.update(sample((i - params["settle_samples"]) * period))
    q, rate = result
    assert q == pytest.approx([0, 0, 0, 1])
    assert rate == pytest.approx([0, 0, 0])
    for t in range(0, 1000, period):
        reading = sample(t, (0, 0, 16384, 0, 0, 91 * 131))
        q, rate = f.update(reading)
    assert np.linalg.norm(q) == pytest.approx(1)
    assert euler_from_quaternion(q)[2] == pytest.approx(math.pi / 2, abs=0.001)
    msg, tf = messages(Time(sec=5), reading[2], q, rate)
    assert msg.header.stamp == tf.header.stamp
    assert msg.header.frame_id == "imu_link"
    assert msg.angular_velocity.z == pytest.approx(math.pi / 2)
    assert msg.linear_acceleration.z == pytest.approx(G)
    assert tf.header.frame_id == "imu_world" and tf.child_frame_id == "base_link"
    assert tf.transform.rotation == msg.orientation
    assert f.update(reading) is None
    assert f.update(sample(1300)) is None and f.q is None


def test_tilt_converges_and_reboot_requires_new_stationary_window():
    f = Attitude(2, 10, 9.5, 0.4)
    for t in range(0, 500, 25):
        assert f.update(sample(t, (0, 0, 16384, 0, 0, 1310))) is None
    for t in range(500, 750, 25):
        f.update(sample(t))
    for t in range(750, 3750, 25):
        q, _ = f.update(sample(t, (0, 8192, 14189, 0, 0, 131)))
    assert euler_from_quaternion(q)[0] == pytest.approx(math.pi / 6, abs=0.005)
    assert f.update(sample(0, boot=2)) is None and f.q is None


@pytest.mark.parametrize(
    "bad",
    [
        [],
        [1, 1, 0, 100, 0, 0, 0, 0, 0, 0],
        [1, 1, 0, 113, 0, 0, 0, 0, 0, 32768],
        [1, True, 0, 113, 0, 0, 0, 0, 0, 0],
    ],
)
def test_invalid_samples(bad):
    assert decode("null") is None
    with pytest.raises(ValueError):
        decode(json.dumps(bad))


def test_unknown_chip_reports_the_observed_id():
    with pytest.raises(ValueError, match="WHO_AM_I=0x68"):
        decode('{"unsupported":104}')


@pytest.mark.parametrize("preview", [True, False])
def test_cached_imu_suppresses_duplicate_and_missing_data(preview):
    node = Mock(last=None, filter=Attitude(2, 10, 9.5, 0.4))
    if not preview:
        node.tf = None
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=2)
    payloads = [json.dumps([1, 3, t, 0x70, 0, 0, 16384, 0, 0, 0]) for t in range(0, 250, 25)]
    node.transport.call.side_effect = [*payloads, payloads[-1], "null"]
    for _ in range(12):
        ImuPublisher.poll(node)
    assert all(call.args == ("robot_imu",) for call in node.transport.call.call_args_list)
    node.publisher.publish.assert_called_once()
    if preview:
        node.tf.sendTransform.assert_called_once()


def test_bench_bias_and_accel_noise_settle_but_motion_does_not():
    config = Path(__file__).resolve().parents[1] / "config/imu.yaml"
    params = yaml.safe_load(config.read_text())["imu_preview"]["ros__parameters"]
    f = Attitude(2, 10, params["max_bias_dps"], params["max_accel_std"])
    for i in range(30):
        sign = (-1) ** i
        # First two windows exceed the acceleration spread limit.
        z = 16460 + sign * (900 if i < 20 else 490)
        axes = (-550, -50, z, 360 + sign * 40, 998 - sign * 40, 72)
        result = f.update(sample(i * 25, axes))
        if i < 29:
            assert result is None
    _, rate = result
    assert np.linalg.norm(rate) < math.radians(0.5)
