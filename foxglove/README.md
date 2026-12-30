# Foxglove layouts

In Foxglove, open **Layouts**, import one JSON file and select the saved layout.
The bridge streams ROS data. Each layout configures a 3D panel in the client.
You can switch layouts without restarting the robot.

| Layout | When to use it |
| --- | --- |
| [Tilt](imu-tilt.json) | View roll and pitch without heading changes during a full launch. |
| [Lift](imu-lift.json) | View relative heading and tilt during a full launch. A fixed 16 cm rise indicates pickup, independent of actual height. |
| [Motion](imu-motion.json) | Estimate short vertical movements during a full launch. Height can drift. |
| [Preview](imu-preview.json) | View the standalone tabletop preview in the `imu_world` frame with `make launch-imu`. |

See the [IMU guide](../docs/IMU.md) for connection details and tabletop precautions.
