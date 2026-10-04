# Arduino Router Bridge client provenance

`bridge.py` and `logger.py` are unmodified copies of the installed
`arduino.app_utils` modules in the digest-pinned Arduino Python apps image
`ghcr.io/arduino/app-bricks/python-apps-base:0.11.0@sha256:87a7ff27cc6cf381593e7a2a7b98cc9fcde4b16235e76e5e3f56fb4057335273`.
They retain Arduino copyright and MPL-2.0 SPDX headers. They implement the actual
Router MessagePack RPC transport, avoiding a guessed protocol or the unrelated
App/Brick lifecycle in the ROS container. No host Python package is required.

`McuBackend` owns an explicit `_ClientServer` instance, starts/stops it, uses
bounded synchronous `call` replies and never uses fire-and-forget motor commands.
The upstream client supports reconnecting; the robot adapter uses a small
subclass to bound initial Unix connection and disable automatic reconnection and
send waits. RPC encoding/dispatch is unchanged. Faults latch and restoring the
Router never restores an old motor command.

Imported file SHA-256 values:

- `bridge.py`: `c74dd8085403df7947f64d3a764ae08dfe5a9548e6b510610836c212e07dacaa`
- `logger.py`: `59eacf3f2f974c35394503ba0aeeb4575caba60052eb00c7a95806a7b10f413f`
