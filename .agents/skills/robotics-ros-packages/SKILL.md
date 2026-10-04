---
name: robotics-ros-packages
description: Create or extend ROS 2 packages and Python nodes using this repository's packaging and dependency conventions.
---

# robotics-ros-packages

Read [package architecture](../../../src/README.md), the closest existing package, and root [operating rules](../../../AGENTS.md).

- Prefer Python for application nodes unless driver support, latency, or measured performance warrants C++. Keep resource-only packages on ament_cmake; that build type does not imply C++.
- bringup owns orchestration and health/localization helpers; drive_controller owns motor commands, measured odometry and MCU IO; joystick owns teleoperation; senses owns voice, camera integration and perception tools; tank_description owns the model. Extend the appropriate owner before adding a package.
- Reuse maintained external sensor drivers where suitable. Pin source-built vendor drivers in vendor.repos rather than depending on a host vendor workspace.
- For ament_python, install package.xml, the resource-index marker, launch/config resources through data_files, and executable console entry points. Match setup.cfg so ros2 run resolves executables. Preserve included audio assets and Router license/provenance.
- For ament_cmake, install resources and helper executables into the proper package share/lib locations; register relevant tests under BUILD_TESTING.
- Declare direct ROS dependencies in package.xml. Put non-ROS Python application dependencies in requirements.txt and refresh docker/ros/requirements.lock through the existing lock workflow; keep test dependencies separate. Never install application libraries on the board host.
- Declare typed ROS parameters and put tunable defaults in package configuration with a preceding comment per item. Use installed package-share lookup rather than checkout-relative resource paths.
- Preserve public topic/action names, message types, frame IDs and calibration. Separate IO adapters from testable behavior; clean up resources on shutdown.
- Validate installation/imports and changed behavior using the container checks described in [container operation](../../../docs/CONTAINERS.md). Include new code in incremental lint coverage when appropriate.

Deliver the package ownership decision, changed interfaces/configuration, checks, and any operator acceptance needed.
