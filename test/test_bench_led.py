import socket

import pytest
from senses.audio_feedback import BenchLed

from tools.bench_led import forward


class Router:
    def __init__(self):
        self.calls = []
        self.state = dict(
            protocol=1, boot=1, session=0, ticks_ms=0, left=0, right=0, enabled=False, fault=""
        )

    def call(self, name, *args):
        self.calls.append((name, args))
        return self.state if name == "robot_state" else True


def test_brightness_only(tmp_path):
    router = Router()
    path = str(tmp_path / "led")
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as receiver:
        receiver.bind(path)
        receiver.settimeout(1)
        client = BenchLed(path)
        try:
            with pytest.raises(ValueError):
                client.call("robot_drive", 1)
            forward(router, b"robot_begin")
            assert not router.calls
            for level in (0.5, 1.0, 0.0):
                client.call("robot_led", level)
                forward(router, receiver.recv(2))
                assert router.calls[-2] == ("robot_state", ())
                assert router.calls[-1] == ("robot_led", (round(level * 255) / 255,))
        finally:
            client.close()


@pytest.mark.parametrize(
    "bad", [dict(enabled=True), dict(session=1), dict(fault="x"), dict(protocol=2)]
)
def test_reject_non_idle(bad):
    router = Router()
    router.state.update(bad)
    with pytest.raises((ValueError, RuntimeError)):
        forward(router, b"\xff")
    assert router.calls == [("robot_state", ())]
