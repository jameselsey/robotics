# Tabletop IMU preview

Use this mode to tilt the assembled robot or just the loose breakout and see
the existing tank model move in Foxglove. **Disconnect motor power and keep
it isolated.** The preview needs no joystick, camera, LiDAR or inference services.
It takes the normal exclusive lock, checks for idle firmware with no drive
session and runs no motor controller. Stop any previous launch yourself first.

## Identify and connect the breakout

The photographed PCB is marked MPU-92.65. The printing alone cannot identify
the silicon or confirm a magnetometer. The sketch checks WHO_AM_I at register
0x75 before configuration. It accepts 0x70 (MPU-6500), 0x71 (MPU-9250) and
0x73 (MPU-9255) and uses only the three accelerometer and three gyro axes.
See the [InvenSense register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-9250-Register-Map.pdf).

1. Build the updated ROS image with `make build`. Compile the sketch with
   `make firmware-build` and check it with `make firmware-check`. The motor PR
   firmware alone lacks `robot_imu`. Follow the [operator provisioning procedure](VENTUNO_WIRING.md#firmware-and-safety-contract)
   with all MCU headers and motor power disconnected before attaching the IMU.
2. Power down before wiring. Verify the actual module's regulator input range,
   pull-up rail and polarity. The photo does **not** establish a safe VCC supply.
   Confirm 3.3 V bus logic and suitable pull-ups on both lines. Never expose
   the MCU signals to 5 V. Leave power disconnected until these checks pass.
3. Use common GND and the module's primary SDA and SCL. Match **SDA to SDA
   (PH12)** and **SCL to SCL (PH11)** on the MCU digital header. The pinned
   Zephyr 1.0.0 device tree maps the first Wire bus to I2C4 on those nets,
   consistent with the [Arduino manual](https://docs.arduino.cc/tutorials/ventuno-q/user-manual/).
   Use the printed signal names and verify continuity given the
   [digital numbering discrepancy](VENTUNO_WIRING.md#future-jst-shield).
   A4/A5, Qwiic and EDA/ECL are different connections.
4. Verify NCS is held high for I²C and AD0 has a defined level using the
   module's own logic rail and strap provisions. AD0 low selects 0x68, high
   selects 0x69. Use one module on a dedicated bus. INT and FSYNC are unused.
   Align the printed +X forward, +Y left and +Z up for the model.

## View and check motion

From your SSH terminal run `make launch-imu`. Hold still until the log prints
the chip ID and preview readiness. The first 60 stationary samples estimate
gyro bias and set relative yaw zero, about 1.5 seconds at 40 Hz. A sustained
slow turn during startup will bias this estimate.

Connect Foxglove to `ws://ventunoq.local:8765` (or your configured
`FOXGLOVE_PORT`). In a 3D panel choose **imu_world** as the fixed display
frame, keep the camera fixed in that frame and add the URDF from
`/robot_description`. Choosing base_link as the camera frame hides the motion.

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

Only the preview requests `robot_imu`. This additive RPC returns JSON
`[1, boot, ticks_ms, chip_id, ax, ay, az, gx, gy, gz]` or `null` when unavailable.
An unknown ID returns `{"unsupported":N}` and ends the preview with the ID in the log.
The STM32 reads a data-ready burst, caches the latest sample and rejects data
older than 50 ms. It stops sampling after one second without requests.
The sketch uses ±2 g and ±250 °/s. Move slowly to avoid clipping.

Linux uses MCU time differences for quaternion integration and gravity for
tilt correction. ROS receipt time stamps both `/imu/data` (sensor_msgs/Imu,
imu_link, m/s² including gravity, rad/s and orientation) and the rotation-only
`imu_world → base_link` transform. Gaps over 200 ms and MCU resets require a
fresh stationary window. The preview assumes an identity base_link → imu_link
mount. The normal odometry publisher is absent. [Filter settings](../src/drive_controller/config/imu.yaml)
are mounted read-only and applied on the next preview launch.

Yaw has no absolute reference. Covariance is unknown. This preview leaves
wheel odometry, mapping and Nav2 untouched. Before fusion, measure the mount,
sample timing, noise and bias, then compare gyro turns against encoder turns
under load. An IMU alone cannot measure steady straight-line track slip.
