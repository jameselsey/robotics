# Robot IMU and tabletop preview

## Full robot

`make launch`, `make launch-navigation` and `make launch-localized` publish
`/imu/data` to ROS and Foxglove. Keep the board still until the log says
`IMU ready`. In Foxglove, select `/imu/data` in Raw Messages or plot
`/imu/data.angular_velocity.z` and check that timestamps advance.
The node retains the name `imu_preview` for compatibility with the filter YAML.
Use `make launch ARGS='enable_imu:=false'` to omit the sensor.

The full robot publishes measurements in the sensor's own `imu_link` frame.
Its mounting pose is unmeasured, so this mode adds no transform. Wheel
odometry owns `odom → base_link`. The IMU does not change the model pose,
SLAM or navigation. Bench and drive commissioning omit the IMU.

### Live 3D tilt panel

With the normal robot running, import [imu-tilt.json](../src/bringup/config/imu-tilt.json)
as a separate Foxglove layout. The embedded script reads `/imu/data` and
creates a display-only child frame `imu_level` under `base_link`. Looking
from that frame shows the existing robot model tilting against a level grid.
The script removes yaw drift and assumes aligned sensor and chassis axes.
It sends nothing to ROS. Check the IMU message rate if the model freezes.

### Lift and lower with relative heading

For a stable view use [imu-lift.json](../src/bringup/config/imu-lift.json).
Start at rest on a level surface. The script uses the full IMU orientation,
including relative yaw. It watches for upward acceleration followed by braking,
then smoothly raises the model 16 cm and holds it there. After a brief pause,
a downward movement followed by braking returns the model to the grid.
This is a two-position display. Small or very slow movements can be missed
and large shocks can trigger a false change. Reopen the layout at rest to
reset the initial position. The script runs only in Foxglove.

### Relative turns and lift

Import [imu-motion.json](../src/bringup/config/imu-motion.json) for full
orientation. The model turns with the gyro's relative yaw, which drifts
and has no magnetic north reference. Hold still for the first second
after loading or reconnecting so the script can estimate gravity and bias.
The script projects acceleration onto world up and integrates short movements.
It limits displayed lift to ±25 cm, holds for three quiet seconds, then
recentres. Slow lifts can be missed and bumps or off-axis turns can look
like lift. This is a visual cue only. Use a separate reference sensor for
true height. Like the tilt panel, it assumes aligned axes and runs in Foxglove.

## Tabletop IMU preview

Use this mode to tilt the assembled robot or just the loose breakout and see
the existing tank model move in Foxglove. **Disconnect motor power and keep
it isolated.** The preview needs no joystick, camera, LiDAR or inference services.
It takes the normal exclusive lock, checks for idle firmware with no drive
session and runs no motor controller. Stop any previous launch yourself first.

## Identify and connect the breakout

The bench module marked MPU-92.65 returned `WHO_AM_I = 0x70` at register
`0x75`, consistent with an MPU-6500. This ID is distinct from its I²C bus
address. Firmware also accepts 0x71 (MPU-9250) and 0x73 (MPU-9255). It uses
three accelerometer and three gyro axes. No magnetometer is required.

### PCB wiring

This table is for the **ten-pin breakout** in the photo. Viewed from the
component side with the header across the top and the two mounting holes
below, the rows run left to right. **NCS is the second pad from the left,
between FSYNC and INT. Connect it to the VENTUNO Q 3.3 V pin.** This assumes
a compatible 3.3 V I/O rail powered together with the module.

| Breakout label | VENTUNO Q / carrier net | Design notes |
| --- | --- | --- |
| FSYNC | GND if not already grounded on the module | Unused synchronization input. Check the module strap. |
| **NCS** | **VENTUNO Q 3.3 V power pin (3V3)** | Hold active-low chip select high for I²C. No GPIO or 5 V connection. Verify the module uses compatible 3.3 V logic. |
| INT | Leave open | Firmware polls data-ready status over I²C. |
| AD0 | GND | Selects 7-bit address `0x68`. Firmware also probes `0x69` for modules strapped high. |
| ECL | Leave open | Auxiliary clock. |
| EDA | Leave open | Auxiliary data. |
| SDA | MCU digital header **SDA**, PH12 | STM32 I2C4 data, Arduino `Wire`. |
| SCL | MCU digital header **SCL**, PH11 | STM32 I2C4 clock, Arduino `Wire`. |
| GND | VENTUNO GND | Common logic ground. |
| VCC | Breakout supply, verify before routing | Use 3V3 only if the module regulator and I/O rail support it. VCC is separate from the NCS strap. |

Use the printed **SDA/SCL** nets. The [Arduino manual](https://docs.arduino.cc/tutorials/ventuno-q/user-manual/)
labels PH12 as D20 and PH11 as D21. The pinned Zephyr 1.0.0 variant reverses
those digital numbers, but its `Wire` device tree selects I2C4 on PH12/SDA
and PH11/SCL. Verify continuity from header to footprint. A4/A5, Qwiic and
EDA/ECL are different connections.

**Before fabrication**, check the actual breakout's pad spacing, pin order,
mounting holes, voltage regulator, logic rail and existing straps. Check
the combined SDA/SCL pull-ups to 3.3 V before fitting additional resistors.
Do not feed a powered NCS or bus into an unpowered sensor. Mark the VCC end
and +X direction on the carrier. Orient +X forward, +Y left and +Z up for
the current preview. The table specifies intended connections. Successful
sensor reads do not establish electrical margins or the actual strap wiring.

For a bare IC design, use the [TDK MPU-6500 product specification, sections 4.1–4.2](https://product.tdk.com/system/files/dam/doc/product/sensor/mortion-inertial/imu/data_sheet/mpu-6500-datasheet2.pdf#page=19)
for the package pinout, supply bypassing and application circuit. The chip's
nCS connects to VDDIO. The breakout header order is not an IC footprint.

### Provision and connect

1. Build the updated ROS image with `make build`. Compile the sketch with
   `make firmware-build` and check it with `make firmware-check`. The motor PR
   firmware alone lacks `robot_imu`. Follow the [operator provisioning procedure](VENTUNO_WIRING.md#firmware-and-safety-contract)
   with all MCU headers and motor power disconnected before attaching the IMU.
2. Power down before wiring. Verify the actual module's regulator input range,
   pull-up rail and polarity. The photo does **not** establish a safe VCC supply.
   Confirm 3.3 V bus logic and suitable pull-ups on both lines. Never expose
   the MCU signals to 5 V. Leave power disconnected until these checks pass.
3. Wire the module according to the [PCB wiring table](#pcb-wiring).
   Confirm NCS is high and AD0 has a defined level before powering up.

## View and check motion

From your SSH terminal run `make launch-imu`. Hold still until the log prints
the chip ID and preview readiness. The first 60 stationary samples estimate
gyro bias and set relative yaw zero, about 1.5 seconds at 40 Hz. A sustained
slow turn during startup will bias this estimate. If the chip ID appears but
readiness does not, place the board on a steady surface. The filter waits for
a full window below the gyro magnitude and acceleration noise limits in
`imu.yaml`. Until then the bridge can advertise `/imu/data` without samples
and the `imu_world` frame will be absent.

### Show the moving tank

Connect using **Foxglove WebSocket** at `ws://ventunoq.local:8765` (or your
configured `FOXGLOVE_PORT`). In Foxglove's Layouts menu, import
[imu-preview.json](../src/bringup/config/imu-preview.json) once and select it.
On the VENTUNO the file is in `~/dev/robotics/src/bringup/config/`. From a
laptop, copy it first by running this in your laptop terminal.

```bash
scp arduino@ventunoq.local:/home/arduino/dev/robotics/src/bringup/config/imu-preview.json .
```

The bridge supplies the model and transforms. Each Foxglove client chooses
its own layout. You can switch layouts while the preview is running.
The layout uses a fixed camera, a 10 cm grid and one visual URDF layer
controlled by transforms. It hides the coordinate arrows.

To adapt your existing 3D panel instead, set **Fixed frame** and **Display
frame** to `imu_world`, choose **Follow mode → None**, hide **Transforms**,
and enable **Topics → /robot_description** with transform control. If your
client lacks that toggle, add a URDF layer sourced from that topic. Use a camera distance of about 0.85 m. Following the pose of
`base_link` turns the camera with the tank and hides the rotation.

The preview fuses gyro and accelerometer readings into one orientation.
It rotates `base_link` relative to `imu_world`. The other robot links inherit
that rotation from the URDF. The axes at `imu_link` and `base_link` overlap
because the tabletop mount is assumed aligned. There is no translation.

### Check the axes

- Flat and still, look for about +9.81 m/s² on Z and near-zero angular velocity.
- Raise the left edge. The model should roll left edge up. Raise the front
  and check that the red drive wheels rise.
- Turn counterclockwise viewed from above. Z rate should be positive and the
  model should follow. Return to level and observe yaw drift over time.
- Stop with Ctrl-C. Record the ID, observed axes, rate, drift and any dropouts.

If the preview waits for data, check power, straps, supported ID and bus wiring
with power isolated before changing connections. Missing firmware methods or
Router loss require correcting the problem and relaunching. A stationary model
can be the last displayed transform. Check that timestamps are advancing.

## Data and limits

Both full robot and preview request `robot_imu`. This additive RPC returns JSON
`[1, boot, ticks_ms, chip_id, ax, ay, az, gx, gy, gz]` or `null` when unavailable.
An unknown ID returns `{"unsupported":N}` and ends the preview with the ID in the log.
The STM32 reads a data-ready burst, caches the latest sample and rejects data
older than 50 ms. It stops sampling after one second without requests.
The sketch uses ±2 g and ±250 °/s. Move slowly to avoid clipping.

Linux uses MCU time differences for quaternion integration and gravity for
tilt correction. ROS receipt time stamps `/imu/data` (sensor_msgs/Imu,
imu_link, m/s² including gravity, rad/s and orientation) and, in preview only, the rotation-only
`imu_world → base_link` transform. Gaps over 200 ms and MCU resets require a
fresh stationary window. The preview assumes an identity base_link → imu_link
mount. The normal odometry publisher is absent. [Filter settings](../src/drive_controller/config/imu.yaml)
are mounted read-only and applied on the next launch.

Yaw has no absolute reference. Covariance is unknown. This preview leaves
wheel odometry, mapping and Nav2 untouched. Before fusion, measure the mount,
sample timing, noise and bias, then compare gyro turns against encoder turns
under load. An IMU alone cannot measure steady straight-line track slip.
