"""Isolate Router from the bench ROS container. Accept one brightness byte only."""

import socket
from pathlib import Path

from drive_controller.mcu_backend import RouterTransport, Snapshot


def idle(router):
    state = Snapshot.parse(router.call("robot_state"))
    if state.enabled or state.session or state.fault:
        raise RuntimeError("Bench LED requires idle robot firmware")


def forward(router, data):
    if len(data) != 1:
        return
    idle(router)
    if not router.call("robot_led", data[0] / 255.0):
        raise RuntimeError("Firmware rejected LED brightness")


def main():
    path = Path("/led/brightness.sock")
    router = RouterTransport()
    try:
        idle(router)
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as listener:
            path.unlink(missing_ok=True)
            listener.bind(str(path))
            path.chmod(0o600)
            while True:
                forward(router, listener.recv(2))
    finally:
        # Firmware expires brightness independently within one second on disconnect.
        router.close()


if __name__ == "__main__":
    main()
