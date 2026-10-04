#!/usr/bin/env python3
"""Read only robot_state through Router; never claim a session or drive outputs.

Run in the ROS image with only the Router socket mounted and no ROS launch.
"""

import argparse
import json
import time
from dataclasses import asdict

from drive_controller.mcu_backend import RouterTransport, Snapshot


def check(wait_seconds, require_idle):
    deadline = time.monotonic() + wait_seconds
    while True:
        transport = None
        try:
            transport = RouterTransport()
            state = Snapshot.parse(transport.call("robot_state"))
            if state.fault or (require_idle and (state.session or state.enabled)):
                raise ValueError("MCU reports a fault or non-idle outputs/session")
            print(json.dumps(asdict(state)), flush=True)
            return
        except Exception:
            if time.monotonic() >= deadline:
                raise
            time.sleep(0.5)
        finally:
            if transport is not None:
                transport.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wait-seconds", type=float, default=0)
    parser.add_argument("--require-idle", action="store_true")
    args = parser.parse_args()
    if not 0 <= args.wait_seconds <= 60:
        parser.error("--wait-seconds must be between 0 and 60")
    check(args.wait_seconds, args.require_idle)
