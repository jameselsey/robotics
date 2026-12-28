"""Six-axis bench attitude in the breakout's printed XYZ axes (ROS xyzw)."""

import json
import math

import numpy as np
from tf_transformations import quaternion_from_euler, quaternion_matrix, quaternion_multiply

G = 9.80665


def decode(payload):
    data = json.loads(payload)
    if isinstance(data, dict) and type(data.get("unsupported")) is int:
        raise ValueError(f"Unsupported IMU WHO_AM_I={data['unsupported']:#04x}")
    if data is None:
        return None
    if not isinstance(data, list) or len(data) != 10 or any(type(x) is not int for x in data):
        raise ValueError("Malformed robot_imu sample")
    version, boot, ticks, chip, *counts = data
    if (
        version != 1
        or not 0 < boot <= 0x7FFFFFFF
        or not 0 <= ticks <= 0xFFFFFFFF
        or chip not in (0x70, 0x71, 0x73)
        or any(not -32768 <= x <= 32767 for x in counts)
    ):
        raise ValueError("Invalid robot_imu identity, timestamp or counts")
    accel = np.array(counts[:3]) * (G / 16384)
    gyro = np.radians(np.array(counts[3:]) / 131)
    return (boot, chip), ticks, accel, gyro


class Attitude:
    def __init__(self, gain, settle_samples, max_bias_dps, max_accel_std):
        if not 0 < gain <= 5 or not 10 <= settle_samples <= 500:
            raise ValueError("Invalid IMU gain or stationary sample count")
        if not 0 < max_bias_dps <= 20 or not 0 < max_accel_std <= 0.5:
            raise ValueError("Invalid IMU stationary thresholds")
        self.max_bias = math.radians(max_bias_dps)
        self.max_accel_std = max_accel_std
        self.gain = gain
        self.settle_samples = settle_samples
        self.reset()

    def reset(self):
        self.identity = self.ticks = self.q = None
        self.stationary = []

    def update(self, sample):
        identity, ticks, accel, gyro = sample
        if self.identity != identity:
            self.reset()
        dt = 0 if self.ticks is None else ((ticks - self.ticks) & 0xFFFFFFFF) / 1000
        if self.ticks is not None and dt == 0:
            return None
        # Never integrate through an outage, reversed clock or a reboot.
        if dt > 0.2:
            self.reset()
        self.identity, self.ticks = identity, ticks
        magnitude = np.linalg.norm(accel)
        if self.q is None:
            if abs(magnitude - G) > 0.08 * G or np.linalg.norm(gyro) > self.max_bias:
                self.stationary.clear()
                return None
            self.stationary.append((accel, gyro))
            if len(self.stationary) < self.settle_samples:
                return None
            window = np.array(self.stationary)
            if np.any(window.std(axis=0) > [[self.max_accel_std], [0.012]]):
                self.stationary.clear()
                return None
            (x, y, z), self.bias = window.mean(axis=0)
            self.q = quaternion_from_euler(math.atan2(y, z), math.atan2(-x, math.hypot(y, z)), 0)
        else:
            rate = gyro - self.bias
            # Predicted world up in body coordinates. Ignore strong linear acceleration.
            if abs(magnitude - G) < 0.15 * G:
                up = quaternion_matrix(self.q)[2, :3]
                rate += self.gain * np.cross(accel / magnitude, up)
            delta = np.append(rate * (dt / 2), 1.0)
            self.q = quaternion_multiply(self.q, delta)
            self.q /= np.linalg.norm(self.q)
        return self.q, gyro - self.bias
