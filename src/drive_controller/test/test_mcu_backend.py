"""Motor safety contract: expiry, reset, discontinuity, malformed data and replay."""

import math

import pytest
from drive_controller.mcu_backend import McuBackend, SimulatedTransport, Snapshot, counter_delta


class Clock:
    value = 1.0

    def __call__(self):
        return self.value


def fixture():
    clock = Clock()
    transport = SimulatedTransport(clock)
    return clock, transport, McuBackend(transport, clock)


def test_independent_expiry_rejects_old_session_and_does_not_replay():
    clock, transport, backend = fixture()
    backend.drive(0.3, -0.4)
    assert transport.pwm == (0.3, -0.4)
    clock.value += 0.251
    assert transport.call("robot_state")["enabled"] is False
    assert transport.pwm == (0, 0)
    assert transport.call("robot_drive", 1, backend.session, 2, 1500, 1, 1) is False
    with pytest.raises(ConnectionError):
        backend.poll()
    assert backend.failed
    fresh = McuBackend(transport, clock)
    assert transport.pwm == (0, 0)
    assert fresh.session != backend.session


@pytest.mark.parametrize("change", ["reset", "ownership", "discontinuity", "clock"])
def test_fault_is_latched_and_never_integrates_bad_counts(change):
    clock, transport, backend = fixture()
    backend.drive(0.5, 0.5)
    clock.value += 0.03
    if change == "reset":
        transport.boot += 1
    elif change == "ownership":
        transport.session += 1
    elif change == "discontinuity":
        transport.left = 10000
    else:
        clock.value = 0
    with pytest.raises(ConnectionError):
        backend.poll()
    assert backend.snapshot.left == 0
    with pytest.raises(ConnectionError):
        backend.drive(0.5, 0.5)


@pytest.mark.parametrize("value", [math.nan, math.inf, -math.inf, 1.1, -1.1])
def test_nonfinite_or_out_of_range_motor_commands_stop(value):
    _, transport, backend = fixture()
    backend.drive(0.5, 0.5)
    with pytest.raises(ValueError):
        backend.drive(value, 0)
    assert transport.pwm == (0, 0)


def test_stale_telemetry_and_modular_counters():
    clock, transport, backend = fixture()
    clock.value += 0.16
    with pytest.raises(ConnectionError):
        backend.drive(1, 1)
    assert transport.pwm == (0, 0)
    assert counter_delta(-2147483648, 2147483647) == 1
    assert counter_delta(0, 0xFFFFFFFF) == 1


def test_sequence_deadline_and_identity_are_checked():
    clock, transport, backend = fixture()
    backend.drive(0.1, 0.2)
    for args in [
        (1, backend.session, 1, 1100, 1, 1),
        (1, backend.session, 2, 1000, 1, 1),
        (1, backend.session, 2, 1251, 1, 1),
        (2, backend.session, 2, 1100, 1, 1),
    ]:
        assert transport.call("robot_drive", *args) is False
    backend.close()
    assert transport.pwm == (0, 0)


def test_protocol_and_counter_types_are_validated():
    _, transport, _ = fixture()
    state = transport.call("robot_state")
    for key, value in [
        ("protocol", 9),
        ("left", True),
        ("ticks_ms", -1),
        ("enabled", "false"),
        ("boot", 0),
    ]:
        with pytest.raises(ValueError):
            Snapshot.parse(dict(state, **{key: value}))


def test_real_router_client_handles_fragmented_rpc_reply(tmp_path, monkeypatch):
    import json
    import socket
    import threading

    import msgpack
    from drive_controller.mcu_backend import RouterTransport

    path = str(tmp_path / "router.sock")
    monkeypatch.setenv("ROUTER_SOCKET", path)
    server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    server.bind(path)
    server.listen(1)
    errors = []

    def serve():
        try:
            connection, _ = server.accept()
            with connection:
                unpacker = msgpack.Unpacker(raw=False)
                while data := connection.recv(4096):
                    unpacker.feed(data)
                    for kind, ident, method, params in unpacker:
                        assert kind == 0 and method == "robot_state" and params == []
                        reply = msgpack.packb([1, ident, None, json.dumps({"protocol": 1})])
                        connection.sendall(reply[:3])
                        connection.sendall(reply[3:])
        except Exception as exc:
            errors.append(exc)

    thread = threading.Thread(target=serve, daemon=True)
    thread.start()
    transport = RouterTransport()
    try:
        assert json.loads(transport.call("robot_state")) == {"protocol": 1}
    finally:
        transport.close()
        thread.join(timeout=2)
        server.close()
    assert not thread.is_alive() and not errors


def test_missing_router_fails_promptly_without_reconnect(tmp_path, monkeypatch):
    import time

    from drive_controller.mcu_backend import RouterTransport

    monkeypatch.setenv("ROUTER_SOCKET", str(tmp_path / "absent.sock"))
    started = time.monotonic()
    with pytest.raises(FileNotFoundError):
        RouterTransport()
    assert time.monotonic() - started < 1


@pytest.mark.parametrize("number", [0, 1, 127, 128, 255, 256, 65536, 0xFFFFFFFF])
def test_unsigned_router_fields_survive_fixint_boundary(number):
    import msgpack
    from drive_controller.mcu_backend import _encode_mcu_request

    for method, count, tail in [
        ("robot_begin", 1, []),
        ("robot_drive", 4, [-0.25, 0.75]),
        ("robot_stop", 2, []),
    ]:
        request = [0, 42, method, [number] * count + tail]
        encoded = _encode_mcu_request(msgpack.packb(request))
        assert msgpack.unpackb(encoded) == request
        assert encoded.endswith(
            (b"\xce" + number.to_bytes(4, "big")) * count
            + b"".join(msgpack.packb(value) for value in tail)
        )


def test_router_preserves_other_messages_and_rejects_bad_counters():
    import msgpack
    from drive_controller.mcu_backend import _encode_mcu_request

    for request in ([0, 1, "robot_led", [0.25]], [0, 2, "robot_state", []], [1, 3, None, True]):
        payload = msgpack.packb(request)
        assert _encode_mcu_request(payload) == payload
    for bad in (-1, 2**32, True, 0.5):
        with pytest.raises(ValueError):
            _encode_mcu_request(msgpack.packb([0, 4, "robot_stop", [1, bad]]))


@pytest.mark.parametrize("before", [(0, 0), (0.2, 0), (0, -0.2), (0.1, -0.1)])
def test_zero_command_stops_without_expiring_idle_session(before):
    clock, transport, backend = fixture()
    backend.drive(*before)
    assert transport.pwm == before
    backend.drive(0.0, -0.0)
    assert transport.pwm == (0, 0)
    assert transport.deadline is None
    assert transport.seq == backend.seq == 2
    for _ in range(30):
        clock.value += 0.02
        state = backend.poll()
        assert state.session == backend.session and not state.enabled
    backend.drive(0.1, 0)
    assert transport.pwm == (0.1, 0)
    clock.value += 0.26
    assert transport.call("robot_state")["session"] == 0
    assert transport.pwm == (0, 0)


def test_zero_command_rejection_latches_fault():
    _, transport, backend = fixture()
    transport.session = 0
    with pytest.raises(ConnectionError, match="rejected"):
        backend.drive(0, 0)
    assert backend.failed
    with pytest.raises(ConnectionError, match="latched"):
        backend.drive(0.1, 0)
    assert transport.pwm == (0, 0)
