"""Publish IMU samples, with an optional attitude transform for tabletop preview only."""

import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from drive_controller.imu import Attitude, decode
from drive_controller.mcu_backend import RouterTransport


def messages(stamp, acceleration, orientation, rate):
    msg = Imu()
    msg.header.stamp = stamp
    msg.header.frame_id = "imu_link"
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = map(
        float, orientation
    )
    msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = map(
        float, acceleration
    )
    msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = map(float, rate)
    # Zero covariance means unknown. This preview has no measured noise model.
    tf = TransformStamped()
    tf.header.stamp = stamp
    tf.header.frame_id = "imu_world"
    tf.child_frame_id = "base_link"
    tf.transform.rotation = msg.orientation
    return msg, tf


class ImuPublisher(Node):
    def __init__(self):
        super().__init__("imu_preview")
        hz = self.declare_parameter("poll_hz", Parameter.Type.DOUBLE).value
        if not 10 <= hz <= 50:
            raise ValueError("poll_hz must be 10 to 50")
        self.filter = Attitude(
            self.declare_parameter("tilt_gain", Parameter.Type.DOUBLE).value,
            self.declare_parameter("settle_samples", Parameter.Type.INTEGER).value,
            self.declare_parameter("max_bias_dps", Parameter.Type.DOUBLE).value,
            self.declare_parameter("max_accel_std", Parameter.Type.DOUBLE).value,
        )
        self.publisher = self.create_publisher(Imu, "/imu/data", 5)
        # Only the standalone preview may own the transform into base_link.
        preview = self.declare_parameter("preview_tf", False).value
        self.tf = TransformBroadcaster(self) if preview else None
        self.last = None
        self.transport = RouterTransport()
        self.create_timer(1 / hz, self.poll)

    def poll(self):
        start = time.monotonic()
        sample = decode(self.transport.call("robot_imu"))
        now = time.monotonic()
        if self.last is not None and now - self.last > 0.2:
            self.filter.reset()
            self.last = None
        if sample is None or now - start > 0.1:
            self.get_logger().warning(
                "Waiting for fresh MPU data. Check Wire and chip ID.",
                throttle_duration_sec=5,
            )
            return
        if self.filter.identity != sample[0]:
            self.get_logger().info(f"WHO_AM_I={sample[0][1]:#04x}. Hold still for gyro bias.")
        ready = self.filter.q is not None
        result = self.filter.update(sample)
        self.last = now
        if result is None:
            if self.filter.q is None and not self.filter.stationary:
                self.get_logger().warning(
                    "Startup motion or noise exceeds IMU limits. Hold the board still.",
                    throttle_duration_sec=5,
                )
            return
        if not ready:
            self.get_logger().info("IMU ready. Yaw is relative and will drift.")
        msg, tf = messages(self.get_clock().now().to_msg(), sample[2], *result)
        self.publisher.publish(msg)
        if self.tf is not None:
            self.tf.sendTransform(tf)


def main():
    rclpy.init()
    node = ImuPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.transport.close()
        node.destroy_node()
        rclpy.try_shutdown()
