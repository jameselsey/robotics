---
name: robotics-robot-description
description: Edit the canonical URDF/Xacro model and validate generated description resources and sensor frame geometry.
---

# robotics-robot-description

Read [package architecture](../../../src/README.md), tank_description/CMakeLists.txt, its tests, bringup launch files and [operating rules](../../../AGENTS.md).

- src/tank_description/urdf/robot.urdf.xacro is canonical. CMake generates build/tank_description/urdf/robot.urdf and installs both resources. Never hand-edit or track a generated URDF, or write generated output into source.
- Preserve existing link/joint/frame names and coordinate conventions. Check origins, axes, units, visual/collision geometry and physically meaningful inertial values for the assigned change.
- Put adjustable dimensions/extrinsics in documented Xacro properties/arguments where useful; add a preceding XML comment for each configuration item. Do not introduce a separate source of truth that silently disagrees with drive calibration.
- For a new camera/GPS/LiDAR, establish measured mounting geometry and required driver frames. Mark unknown measurements pending rather than guessing production values.
- Check launch-time static transforms and robot_state_publisher ownership so the same child frame is not published twice. Continuous joints require real joint-state input; fixed joints do not.
- Update CMake dependencies if Xacro starts including new files, so changing an include triggers regeneration. Install required included files/assets and keep lookup valid from the installed package share.

Use the existing description tests/container build to expand and parse the generated model. If available, use check_urdf as an additional targeted check. Verify installed resources, unique links/joints, valid references and intended geometry. Foxglove visual inspection and physical alignment must be reported separately from static validation; do not start the robot to perform them.
