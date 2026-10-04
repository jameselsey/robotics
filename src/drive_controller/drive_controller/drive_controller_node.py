import json
import math
import time
from types import SimpleNamespace

import rclpy
import tf2_ros
import tf_transformations
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

from drive_controller.kinematics import (
    Pose2D,
    encoder_delta_metres,
    integrate_differential_drive,
    metres_per_tick,
)
from drive_controller.mcu_backend import McuBackend, SimulatedTransport, counter_delta


class DriveController(Node):
    def __init__(self):
        super().__init__("drive_controller")
        self.get_logger().info("Drive controller with encoders starting (BTS7960 mode)...")

        # ---- Parameters ----
        self.declare_parameter("hardware_backend", "mcu")
        self.declare_parameter("command_timeout_seconds", 0.25)
        self.declare_parameter("max_encoder_ticks_per_second", 5000.0)
        # Kinematics
        self.declare_parameter("wheel_radius_m", 0.026)
        self.declare_parameter("wheel_base_m", 0.19)
        self.declare_parameter("counts_per_rev", 230)
        self.declare_parameter("left_distance_scale", 0.81)
        self.declare_parameter("right_distance_scale", 0.81)

        # Odom / frames
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("odom_rate_hz", 50.0)

        # Motion mapping & tuning
        self.declare_parameter("vmax", 0.5)  # m/s -> 100% PWM at this speed
        self.declare_parameter("linear_gain", 1.0)
        self.declare_parameter("angular_gain", 1.0)
        self.declare_parameter("left_motor_trim", 1.0)
        self.declare_parameter("right_motor_trim", 1.0)
        self.declare_parameter("left_enc_invert", True)
        self.declare_parameter("right_enc_invert", False)
        self.declare_parameter("log_steps", False)
        self.declare_parameter("diagnostics_enabled", True)
        self.declare_parameter("diagnostics_rate_hz", 2.0)
        self.declare_parameter("encoder_stall_ticks_per_sec", 1.0)
        self.declare_parameter("encoder_command_deadband", 0.05)
        self.declare_parameter("max_angular_for_full_spin", 0.5)

        p = self.get_parameter

        backend = str(p("hardware_backend").value)
        if backend not in {"mcu", "sim"}:
            raise ValueError("hardware_backend must be mcu or sim")
        self.hardware = McuBackend(
            transport=SimulatedTransport() if backend == "sim" else None,
            max_ticks_per_second=float(p("max_encoder_ticks_per_second").value),
        )
        self.command_timeout = float(p("command_timeout_seconds").value)
        if not 0 < self.command_timeout <= 0.25:
            self.hardware.close()
            raise ValueError("command_timeout_seconds must be within (0, 0.25]")
        self.last_command_time = None
        self.hardware_fault = ""
        # Encoders & kinematics
        self.wheel_radius = float(p("wheel_radius_m").value)
        self.wheel_base = float(p("wheel_base_m").value)
        self.counts_per_rev = float(p("counts_per_rev").value)
        self.left_distance_scale = float(p("left_distance_scale").value)
        self.right_distance_scale = float(p("right_distance_scale").value)
        self.m_per_tick = metres_per_tick(self.wheel_radius, self.counts_per_rev)

        self.left_invert = bool(p("left_enc_invert").value)
        self.right_invert = bool(p("right_enc_invert").value)
        self.log_steps = bool(p("log_steps").value)
        self.diagnostics_enabled = bool(p("diagnostics_enabled").value)
        self.encoder_stall_ticks_per_sec = float(p("encoder_stall_ticks_per_sec").value)
        self.encoder_command_deadband = float(p("encoder_command_deadband").value)
        self.left_enc = SimpleNamespace(steps=self.hardware.snapshot.left)
        self.right_enc = SimpleNamespace(steps=self.hardware.snapshot.right)
        # State
        self.last_left_steps = self.left_enc.steps
        self.last_right_steps = self.right_enc.steps
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.last_time = self.get_clock().now()
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.odom_frame = p("odom_frame").value
        self.base_frame = p("base_frame").value

        self.current_cmd = Twist()
        self.current_pwm_left = 0.0
        self.current_pwm_right = 0.0
        self.last_diag_left_steps = self.left_enc.steps
        self.last_diag_right_steps = self.right_enc.steps
        self.last_diag_time = self.get_clock().now()
        self.sub = self.create_subscription(Twist, "/cmd_vel", self.cmd_callback, 1)
        self.diagnostics_pub = self.create_publisher(String, "/wheel_diagnostics", 10)

        rate_hz = float(p("odom_rate_hz").value)
        self.timer = self.create_timer(1.0 / rate_hz, self.update)
        diagnostics_rate_hz = float(p("diagnostics_rate_hz").value)
        if self.diagnostics_enabled and diagnostics_rate_hz > 0.0:
            self.diagnostics_timer = self.create_timer(
                1.0 / diagnostics_rate_hz, self.publish_wheel_diagnostics
            )
        else:
            self.diagnostics_timer = None

        self.get_logger().info(
            f"Drive backend={backend}; m_per_tick={self.m_per_tick:.6e}; MCU command lease=250ms"
        )

    # ----------------- Control -----------------
    def cmd_callback(self, msg: Twist):
        if self.hardware_fault:
            return
        if not all(math.isfinite(x) for x in (msg.linear.x, msg.angular.z)):
            self.hardware.stop()
            self.current_cmd = Twist()
            self.current_pwm_left = self.current_pwm_right = 0.0
            self.last_command_time = None
            return
        self.last_command_time = time.monotonic()
        self.current_cmd = msg

        vmax = float(self.get_parameter("vmax").value)
        gL = float(self.get_parameter("linear_gain").value)
        # Auto angular gain so full-stick spin hits full PWM
        max_w_param = self.get_parameter("max_angular_for_full_spin")
        if max_w_param.type_ is not None:
            max_w = float(max_w_param.value)
            half_track = self.wheel_base / 2.0
            gA = (vmax / (half_track * max_w)) if max_w > 0 and half_track > 0 else 1.0
        else:
            gA = float(self.get_parameter("angular_gain").value)

        linear = gL * msg.linear.x
        angular = gA * msg.angular.z

        half_track = self.wheel_base / 2.0
        left_speed = linear - (angular * half_track)
        right_speed = linear + (angular * half_track)

        left_trim = float(self.get_parameter("left_motor_trim").value)
        right_trim = float(self.get_parameter("right_motor_trim").value)
        left_speed *= left_trim
        right_speed *= right_trim

        left_speed = max(min(left_speed, vmax), -vmax)
        right_speed = max(min(right_speed, vmax), -vmax)

        pwm_left = 0.0 if vmax <= 0 else left_speed / vmax
        pwm_right = 0.0 if vmax <= 0 else right_speed / vmax

        self.current_pwm_left = pwm_left
        self.current_pwm_right = pwm_right

        try:
            self.hardware.drive(pwm_left, pwm_right)
        except Exception as exc:
            self._hardware_failure(exc)

    # ----------------- Odometry -----------------
    def _hardware_failure(self, exc):
        self.hardware_fault = str(exc)
        self.current_cmd = Twist()
        self.current_pwm_left = self.current_pwm_right = 0.0
        self.last_command_time = None
        self.hardware.stop()
        self.get_logger().error(f"MCU fault latched: {exc}; inspect before restarting")

    def update(self):
        if self.hardware_fault:
            return
        if (
            self.last_command_time is not None
            and time.monotonic() - self.last_command_time > self.command_timeout
        ):
            self.hardware.stop()
            self.current_cmd = Twist()
            self.current_pwm_left = self.current_pwm_right = 0.0
            self.last_command_time = None
        try:
            state = self.hardware.poll()
            self.left_enc.steps, self.right_enc.steps = state.left, state.right
        except Exception as exc:
            self._hardware_failure(exc)
            return
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        self.last_time = now

        left_steps = self.left_enc.steps if self.left_enc else None
        right_steps = self.right_enc.steps if self.right_enc else None

        d_left = 0.0
        d_right = 0.0
        if left_steps is not None:
            dl = counter_delta(left_steps, self.last_left_steps)
            self.left_distance_scale = float(self.get_parameter("left_distance_scale").value)
            d_left = encoder_delta_metres(
                dl, self.m_per_tick, self.left_distance_scale, self.left_invert
            )
            self.last_left_steps = left_steps
        if right_steps is not None:
            dr = counter_delta(right_steps, self.last_right_steps)
            self.right_distance_scale = float(self.get_parameter("right_distance_scale").value)
            d_right = encoder_delta_metres(
                dr, self.m_per_tick, self.right_distance_scale, self.right_invert
            )
            self.last_right_steps = right_steps

        pose, d_center, d_theta = integrate_differential_drive(
            Pose2D(self.x, self.y, self.theta),
            d_left,
            d_right,
            self.wheel_base,
        )
        self.x = pose.x
        self.y = pose.y
        self.theta = pose.theta

        v_meas = d_center / dt
        w_meas = d_theta / dt
        self.publish_odom(now, v_meas, w_meas)
        self.broadcast_tf(now)

        if self.log_steps:
            self.get_logger().info(
                f"steps L={left_steps} R={right_steps}  dL={d_left:.4f} dR={d_right:.4f}  v={v_meas:.3f} w={w_meas:.3f}"
            )

    def publish_wheel_diagnostics(self):
        now = self.get_clock().now()
        dt = (now - self.last_diag_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return
        self.last_diag_time = now

        left_steps = self.left_enc.steps if self.left_enc else None
        right_steps = self.right_enc.steps if self.right_enc else None
        left_delta = (
            None if left_steps is None else counter_delta(left_steps, self.last_diag_left_steps)
        )
        right_delta = (
            None if right_steps is None else counter_delta(right_steps, self.last_diag_right_steps)
        )
        if left_steps is not None:
            self.last_diag_left_steps = left_steps
        if right_steps is not None:
            self.last_diag_right_steps = right_steps

        left_ticks_per_sec = None if left_delta is None else left_delta / dt
        right_ticks_per_sec = None if right_delta is None else right_delta / dt
        left_mps = (
            None
            if left_delta is None
            else encoder_delta_metres(
                left_delta,
                self.m_per_tick,
                self.left_distance_scale,
                self.left_invert,
            )
            / dt
        )
        right_mps = (
            None
            if right_delta is None
            else encoder_delta_metres(
                right_delta,
                self.m_per_tick,
                self.right_distance_scale,
                self.right_invert,
            )
            / dt
        )

        warnings = [self.hardware_fault] if self.hardware_fault else []
        if abs(self.current_pwm_left) > self.encoder_command_deadband:
            if left_ticks_per_sec is None:
                warnings.append("left encoder missing")
            elif abs(left_ticks_per_sec) < self.encoder_stall_ticks_per_sec:
                warnings.append("left encoder not counting while left motor commanded")
        if abs(self.current_pwm_right) > self.encoder_command_deadband:
            if right_ticks_per_sec is None:
                warnings.append("right encoder missing")
            elif abs(right_ticks_per_sec) < self.encoder_stall_ticks_per_sec:
                warnings.append("right encoder not counting while right motor commanded")

        payload = {
            "left_steps": left_steps,
            "right_steps": right_steps,
            "left_delta": left_delta,
            "right_delta": right_delta,
            "left_ticks_per_sec": left_ticks_per_sec,
            "right_ticks_per_sec": right_ticks_per_sec,
            "left_mps": left_mps,
            "right_mps": right_mps,
            "left_distance_scale": self.left_distance_scale,
            "right_distance_scale": self.right_distance_scale,
            "cmd_linear_x": self.current_cmd.linear.x,
            "left_motor_trim": float(self.get_parameter("left_motor_trim").value),
            "right_motor_trim": float(self.get_parameter("right_motor_trim").value),
            "cmd_angular_z": self.current_cmd.angular.z,
            "pwm_left": self.current_pwm_left,
            "pwm_right": self.current_pwm_right,
            "warnings": warnings,
        }
        msg = String()
        msg.data = json.dumps(payload, sort_keys=True)
        self.diagnostics_pub.publish(msg)
        if warnings:
            self.get_logger().warn("; ".join(warnings))
        elif self.log_steps:
            self.get_logger().info(msg.data)

    # ----------------- Publishing -----------------
    def publish_odom(self, stamp, v, w):
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        q = tf_transformations.quaternion_from_euler(0, 0, self.theta)
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

    def broadcast_tf(self, stamp):
        q = tf_transformations.quaternion_from_euler(0, 0, self.theta)
        t = TransformStamped()
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.tf_broadcaster.sendTransform(t)

    def destroy_node(self):
        self.get_logger().info("Stopping motors and cleaning up...")
        self.hardware.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = DriveController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
