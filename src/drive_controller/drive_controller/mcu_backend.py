"""Versioned MCU contract, synchronous Router transport and hardware-free simulator.

No command is replayed after transport failure, reset or lease expiry. Reconnection
requires construction of a new backend while the ROS node's command is zero.
"""

import json
import math
import os
import secrets
import select
import socket
import time
from dataclasses import dataclass

PROTOCOL = 1
LEASE_MS = 250


@dataclass(frozen=True)
class Snapshot:
    boot: int
    session: int
    ticks_ms: int
    left: int
    right: int
    enabled: bool
    fault: str

    @classmethod
    def parse(cls, payload):
        data = json.loads(payload) if isinstance(payload, str) else payload
        if (
            not isinstance(data, dict)
            or type(data.get("protocol")) is not int
            or data.get("protocol") != PROTOCOL
        ):
            raise ValueError("Unsupported MCU protocol")
        fields = ("boot", "session", "ticks_ms", "left", "right")
        if any(type(data.get(k)) is not int for k in fields):
            raise ValueError("Malformed MCU counters")
        if not (0 < data["boot"] <= 0x7FFFFFFF and 0 <= data["session"] <= 0x7FFFFFFF):
            raise ValueError("Malformed MCU identity")
        if not 0 <= data["ticks_ms"] <= 0xFFFFFFFF:
            raise ValueError("Malformed MCU clock")
        if any(not -(2**31) <= data[k] < 2**31 for k in ("left", "right")):
            raise ValueError("Malformed encoder count")
        if type(data.get("enabled")) is not bool or not isinstance(data.get("fault"), str):
            raise ValueError("Malformed MCU status")
        return cls(**{k: data[k] for k in cls.__dataclass_fields__})


def counter_delta(current, previous):
    """Signed modular delta for MCU uint32 clocks/int32 encoder counters."""
    return (current - previous + 2**31) % 2**32 - 2**31


def _encode_mcu_request(payload):
    """Keep STM32 uint32 arguments unsigned across Arduino Router re-encoding."""
    import msgpack

    request = msgpack.unpackb(payload, raw=False)
    if len(request) != 4 or request[0] != 0:
        return payload
    kind, ident, method, args = request
    # Firmware signatures have a uint32 prefix followed by optional doubles.
    count = {"robot_begin": 1, "robot_drive": 4, "robot_stop": 2}.get(method)
    if count is None:
        return payload
    if len(args) < count or any(
        type(v) is not int or not 0 <= v <= 0xFFFFFFFF for v in args[:count]
    ):
        raise ValueError("Invalid MCU unsigned argument")
    # Positive fixints (0..127) become signed int8 on the serial link.
    # Explicit MessagePack uint32 preserves the type even at clock rollover.
    packer = msgpack.Packer()
    return b"".join(
        [
            packer.pack_array_header(4),
            packer.pack(kind),
            packer.pack(ident),
            packer.pack(method),
            packer.pack_array_header(len(args)),
            *(b"\xce" + v.to_bytes(4, "big") for v in args[:count]),
            *(packer.pack(v) for v in args[count:]),
        ]
    )


class RouterTransport:
    def __init__(self):
        from drive_controller.router_bridge.bridge import _ClientServer

        class OneShotClient(_ClientServer):
            # Retain Arduino RPC encoding/dispatch, but fail promptly instead of
            # retrying connection forever or waiting three seconds before a send.
            def _connect(self):
                if self.socket_type != "unix":
                    raise ValueError("Robot Bridge requires a local Unix socket")
                connection = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                try:
                    connection.settimeout(0.15)
                    connection.connect(self._peer_addr)
                    connection.settimeout(None)
                except BaseException:
                    connection.close()
                    raise
                self._conn = connection
                self._is_connected_flag.set()

            def _conn_manager(self):
                try:
                    self._read_loop()
                finally:
                    self._is_connected_flag.clear()

            def _send_bytes(self, payload):
                if not self._is_connected_flag.is_set():
                    raise ConnectionError("Router connection unavailable; no automatic reconnect")
                deadline = time.monotonic() + 0.15
                with self._conn_lock:
                    pending = memoryview(_encode_mcu_request(payload))
                    while pending:
                        remaining = deadline - time.monotonic()
                        if remaining <= 0 or not select.select([], [self._conn], [], remaining)[1]:
                            raise TimeoutError("Router send timed out")
                        try:
                            sent = self._conn.send(pending, socket.MSG_DONTWAIT)
                        except BlockingIOError:
                            continue
                        if not sent:
                            raise ConnectionError("Router send closed")
                        pending = pending[sent:]

        self.client = OneShotClient(
            "unix://" + os.environ.get("ROUTER_SOCKET", "/var/run/arduino-router.sock")
        )
        try:
            self.client.start()
        except BaseException:
            self.client.stop()
            raise

    def call(self, method, *args):
        return self.client.call(method, *args, timeout=0.15)

    def close(self):
        self.client.stop()


class McuBackend:
    def __init__(self, transport=None, clock=time.monotonic, max_ticks_per_second=5000):
        if not math.isfinite(max_ticks_per_second) or max_ticks_per_second <= 0:
            raise ValueError("max_ticks_per_second must be finite and positive")
        self.transport = transport if transport is not None else RouterTransport()
        self.clock = clock
        self.max_ticks_per_second = max_ticks_per_second
        self.session = secrets.randbelow(0x7FFFFFFE) + 1
        self.seq = 0
        self.failed = False
        try:
            self.snapshot = Snapshot.parse(self.transport.call("robot_begin", self.session))
            if (
                self.snapshot.session != self.session
                or self.snapshot.enabled
                or self.snapshot.fault
            ):
                raise ValueError("MCU refused zero-output handshake")
            self.received = clock()
        except BaseException:
            self.transport.close()
            raise

    def poll(self):
        if self.failed:
            raise ConnectionError("MCU fault latched; restart with zero command after inspection")
        try:
            state = Snapshot.parse(self.transport.call("robot_state"))
            dt_ms = counter_delta(state.ticks_ms, self.snapshot.ticks_ms)
            if state.boot != self.snapshot.boot or state.session != self.session or state.fault:
                raise ConnectionError("MCU reset, ownership change or firmware fault")
            if (
                dt_ms < 0
                or self.clock() - self.received > 0.2
                or (dt_ms == 0 and self.clock() - self.received > 0.02)
            ):
                raise ConnectionError("MCU telemetry stale")
            limit = self.max_ticks_per_second * dt_ms / 1000 + 20
            if any(
                abs(counter_delta(getattr(state, k), getattr(self.snapshot, k))) > limit
                for k in ("left", "right")
            ):
                raise ConnectionError("Encoder discontinuity; odometry was not integrated")
            self.snapshot, self.received = state, self.clock()
            return state
        except Exception:
            self.failed = True
            self.stop()
            raise

    def drive(self, left, right):
        if self.failed:
            raise ConnectionError("MCU backend fault latched")
        if any(not math.isfinite(x) or abs(x) > 1 for x in (left, right)):
            self.stop()
            raise ValueError("Motor duty must be finite and within [-1, 1]")
        elapsed = self.clock() - self.received
        if elapsed > 0.15:
            self.failed = True
            self.stop()
            raise ConnectionError("No fresh MCU clock for command deadline")
        self.seq += 1
        try:
            # A zero-duty drive still leases the outputs. On deadman release,
            # stop explicitly so idle time cannot expire the current session.
            if left == 0 and right == 0:
                ok = self.transport.call("robot_stop", self.session, self.seq)
            else:
                deadline = (self.snapshot.ticks_ms + int(elapsed * 1000) + LEASE_MS) & 0xFFFFFFFF
                ok = self.transport.call(
                    "robot_drive", self.snapshot.boot, self.session, self.seq, deadline, left, right
                )
            if ok is not True:
                raise ConnectionError("MCU rejected motor command")
        except Exception:
            self.failed = True
            self.stop()
            raise

    def led(self, value):
        if not math.isfinite(value):
            raise ValueError("LED brightness must be finite")
        self.transport.call("robot_led", max(0.0, min(1.0, value)))

    def stop(self):
        try:
            self.seq += 1
            self.transport.call("robot_stop", self.session, self.seq)
        except Exception:
            pass  # Independent MCU watchdog expires even when the Router is unavailable.

    def close(self):
        self.stop()
        self.transport.close()


class SimulatedTransport:
    """Contract simulator: no GPIO, inferred odometry, background threads or sockets."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.boot = 1
        self.session = 0
        self.seq = 0
        self.left = self.right = 0
        self.pwm = (0.0, 0.0)
        self.deadline = None
        self.fault = ""

    def call(self, method, *args):
        now = int(self.clock() * 1000) & 0xFFFFFFFF
        if self.deadline is not None and counter_delta(now, self.deadline) >= 0:
            self.pwm = (0.0, 0.0)
            self.session = 0
            self.deadline = None
        if method == "robot_begin":
            self.pwm = (0.0, 0.0)
            self.session, self.seq, self.deadline = args[0], 0, None
            return self.call("robot_state")
        if method == "robot_state":
            return dict(
                protocol=PROTOCOL,
                boot=self.boot,
                session=self.session,
                ticks_ms=now,
                left=self.left,
                right=self.right,
                enabled=any(self.pwm),
                fault=self.fault,
            )
        if method == "robot_stop":
            if args[0] != self.session or args[1] <= self.seq:
                return False
            self.seq = args[1]
            self.pwm, self.deadline = (0.0, 0.0), None
            return True
        if method == "robot_led":
            return True
        if method == "robot_drive":
            boot, session, seq, deadline, left, right = args
            remaining = counter_delta(deadline, now)
            if (
                boot != self.boot
                or not session
                or session != self.session
                or seq <= self.seq
                or not 0 < remaining <= LEASE_MS
                or self.fault
                or any(not math.isfinite(x) or abs(x) > 1 for x in (left, right))
            ):
                return False
            self.seq, self.deadline, self.pwm = seq, deadline, (left, right)
            return True
        raise ValueError("Unknown RPC method")

    def close(self):
        self.pwm = (0.0, 0.0)
