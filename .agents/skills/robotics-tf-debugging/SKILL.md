---
name: robotics-tf-debugging
description: Diagnose ROS transform topology, ownership and timing failures affecting odometry, localization, sensors or Foxglove.
---

# robotics-tf-debugging

Read [operating rules](../../../AGENTS.md), [navigation guidance](../../../docs/NAVIGATION.md), bringup launch/configuration and the canonical tank_description Xacro.

- Identify the relevant frame chain from source and runtime. Preserve map, odom and base_link contracts; discover actual sensor frame names rather than inventing replacements.
- drive_controller owns measured odometry and its odom/base transform. Inspect whether SLAM or localization owns map/odom in the selected mode. robot_state_publisher owns description-derived transforms; inspect any separately launched static sensor publisher before adding another.
- In the observed existing ROS service, use entrypoint.sh with bounded tf2_ros tf2_echo or tf2_monitor observations and /tf, /tf_static and sensor/odom topic inspection. Optional view_frames writes an artifact; use a disposable diagnostic directory and only an available tool.
- Check disconnected frames, duplicate authorities, reversed parent/child relationships, stale timestamps, clock/use_sim_time mismatch, lookup direction, publication rates and QoS durability. Compare sensor header.frame_id and timestamps to the available transforms.
- Diagnose delayed scans and Foxglove reconnect behavior using actual TF history and QoS. The existing Foxglove max_qos_depth of 100 was introduced to retain useful transform history; preserve it unless evidence supports a change.
- Bench intentionally omits drive/joint-state/laser publishers. Missing full-robot chains there may be expected.
- Distinguish wrong physical extrinsics from transport/timing faults. Never compensate for bad timestamps by inventing geometry, or publish a diagnostic static transform over an existing authority.

Report the expected and observed chain, owning publishers, evidence, and the smallest justified correction. Validate model/topology changes with hardware-independent checks; physical alignment remains operator verification.
