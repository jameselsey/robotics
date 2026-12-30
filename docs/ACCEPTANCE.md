# Acceptance: from bench to a moving robot

Software tests establish contracts, not real wiring behavior. Work through these
stages in order, recording observations below. Left-side bench observations are recorded below.
Keep motor power disconnected until the electrical and hand-turned encoder checks pass.

## Evidence so far

| Check | Status | Evidence |
| --- | --- | --- |
| Five ROS packages, production imports and resources | Passed | Phase-5 ARM64 container build/test |
| Compose isolation, launch selection and saved-map/SLAM exclusivity | Passed | Isolated deployment/launch tests |
| Cancellation, audio readiness/resampling, MCU expiry/reset/no replay | Passed in fixtures | Package and native firmware tests |
| MCU firmware starts from flash after MCU-only reset | Passed on unwired board | Read-only Router state: disabled, no fault, no session |
| Local API and streamed Strands tool/result round trip | Passed with harmless fixture | Phase-4 live probe |
| Bench speaker replies and acknowledgement timing | User confirmed | Live bench conversation |
| British English CPU Piper contractions | User confirmed | Spoken preview on the USB speaker |
| Brio still frame and local VLM | Passed as a direct fixture | Existing GenieX described a real JPEG from the board |
| Full Linux reboot/power cycle | Pending | Must be operator-run |
| Camera, LiDAR, Xbox, loaded IO and navigation | Pending | Connected hardware acceptance below |
| Hosted CI workflow | See GitHub checks | Review the current revision before merging. |

## 1. USB devices and visualization

With motor power disconnected, confirm camera, Brio microphone, speaker, LiDAR
and controller paths/names in `.env`. Run bench voice first; check audible replies,
transcript logging and Foxglove voice panels. Follow the [camera bench check](CAMERA.md)
for a spoken visual question. Camera bench permits D11 LED feedback through the relay. Drive IO stays disabled.

For the no-LiDAR setup, use [drive commissioning](OPERATION.md#drive-commissioning-without-lidar)
with the motor supply physically isolated while testing controller and encoder inputs.

After wiring/electrical checks, launch the full robot with mapping/navigation
disabled for initial inspection:

```bash
make launch ARGS='enable_mapping:=false enable_navigation:=false'
```

Use [Foxglove's topic table](OPERATION.md#connect-foxglove). Confirm live camera and
scan data, controller button/axis mapping, robot model orientation and transforms.
A/button 0 starts voice; B/button 1 ends it. Drive enable is button 6, turbo button
5 in the retained [joystick YAML](../src/joystick/config/joystick.yaml): verify actual
`/joy` values before enabling motor power. Voice stop/deadman release do not cancel
a Nav2 goal; navigation has a separate cancel action.

## 2. Wiring, LED and encoder inputs

Follow [the pin table and electrical prerequisites](VENTUNO_WIRING.md).
Confirm encoder voltage/output type, motor-driver logic thresholds, enable
pull-downs, common grounds and LED transistor/current limiting before connection.

Hand-turn each side with motor power still disconnected. Confirm only that side's
encoder count changes, forward movement has the intended sign after configured
inversion, and counts return consistently for repeated rotations. Recheck counts
per revolution: the retained Pi calibration is a starting point, not a VENTUNO
measurement. In full robot mode, the acknowledgement and spoken reply should
produce LED feedback through its driver. Audio-only bench skips LED IO. Never power the
load directly from D11.

## 3. Wheels-raised motor and watchdog checks

Secure the chassis with tracks clear, use low commands and keep a physical
motor-power disconnect in reach. Check each side's direction independently,
then positive linear velocity and positive angular velocity. Forward is the
red-drive-wheel end; positive yaw is counterclockwise viewed from above.

Check that outputs stop on zero command, stale command, controller release,
communication loss, launch shutdown and MCU reset. Measure stopping time and
compare with the configured 250 ms command lease plus physical response. Reconnect
must remain stopped until a fresh command; never replay a previous one. Do not
change watchdog limits to hide a failing test.

These tests intentionally disturb motion/control: perform them from your terminal,
with the robot secured. Restore any deliberately disconnected link before proceeding.

## 4. Power-cycle startup and manual driving

Stop the launch from its terminal and disconnect motor power before rebooting or
cycling board power. Confirm Router and firmware return with outputs disabled,
no fault and no active session; an Arduino default App must not replace the sketch.
The read-only check needs only the Router socket:

```bash
docker run --rm --network none \
  -v /var/run/arduino-router.sock:/var/run/arduino-router.sock \
  -v "$PWD/tools/check-mcu.py:/check-mcu.py:ro" \
  --entrypoint /opt/robot/bin/entrypoint.sh robotics-ros:jazzy \
  python /check-mcu.py --wait-seconds 30 --require-idle
```

Then validate low-speed manual driving in clear space. Recheck encoder distance,
yaw, wheelbase, scan orientation and TF using [the calibration guide](slam-mapping-guide.md).
Record measured values before editing drive YAML. Preserve a copy of prior calibration.

## 5. Mapping, localization and navigation

Follow [mapping](MAPPING.md), then [navigation](NAVIGATION.md). Verify loop closure,
save a map, restart in saved-map mode, set an initial pose and confirm scan/wall
alignment. Inspect footprint/costmaps and test a nearby manual goal plus cancellation.
SLAM and AMCL must never both publish `map → odom`.

## 6. Agent tools

Only after manual hardware/navigation acceptance, enable `local_tools_enabled`
in voice YAML and relaunch. The runtime must pass its structured-call probe.
Start with room/status questions and camera inspection, then a reviewed nearby
goal and explicit cancellation. Validate Xbox voice cancellation separately from
Nav2 cancellation. The tool probe alone is not physical acceptance.

## Record physical results

| Stage | Date / observer | Result and measured evidence |
| --- | --- | --- |
| USB/Foxglove | Pending | |
| Camera bench D11 feedback | Operator confirmed | LED followed the spoken reply through the MOSFET board |
| Xbox and left drive | Operator, tracks removed | Controller opened and left motor turned both ways. No loaded test. |
| Left encoder | Intermittent | Initially stalled. After cable movement, the MCU count changed from −1 to −5031. Secure the connector and verify direction and repeatability. |
| Right drive and encoder | Unconnected | Right encoder warnings during two-sided commands were expected. |
| Driver levels, enable pull-downs and sensor rails | Pending | Check both modules before further powered tests. |
| Wheels-raised motors/watchdogs | Pending | |
| Power cycle/manual drive/calibration | Pending | |
| Mapping/localization/Nav2 | Pending | |
| Local tools | Pending | |

Update this table and the [migration checkpoint](VENTUNO_MIGRATION.md) as checks
are observed. Physical deployment remains incomplete until these stages pass.
