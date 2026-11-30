#!/usr/bin/env python3
"""
SPIKE pilsbot/pilsbot_simulation#19: sim-only relay that turns Fortress's
noise-free NavSat and IMU into robot-like /fix and /imu/data.

/gz/navsat (NavSatFix, bridged) -> /fix (frame gps, DIAGONAL_KNOWN, STATUS_FIX)
  Horizontal error per axis = first-order Gauss-Markov drift (sigma_drift,
  correlation time tau) + white jitter (sigma_jitter). Defaults from the
  u-blox NEO-M8 data sheet (UBX-15031086 R14, table 1): 2.5 m CEP (GPS +
  GLONASS, 50 %, 24 h static) -> sigma per axis = CEP / 1.1774 = 2.12 m.
  Vertical: twice the horizontal (the data sheet gives none; nmea_navsat_driver
  also uses 2x).
/gz/imu (Imu, bridged) -> /imu/data (frame imu_link)
  Gyro: + constant bias (|b| = heading drift of the game rotation vector,
  0.5 deg/min, BNO08X data sheet 1000-3927 v1.17 fig. 6-14) + white noise.
  The orientation's yaw drifts with the bias, as the game rotation vector's.
  Covariances from the same table: gyro 3.1 deg/s, accelerometer 0.3 m/s^2,
  non-heading error 2.5 deg; yaw has no reference (variance pi^2).
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

# WGS84
A = 6378137.0
E2 = 6.69437999014e-3


def metres_per_degree(lat_deg):
    lat = math.radians(lat_deg)
    s = 1.0 - E2 * math.sin(lat) ** 2
    m = A * (1.0 - E2) / s ** 1.5          # meridian radius
    n = A / math.sqrt(s)                   # prime vertical radius
    return math.radians(1.0) * m, math.radians(1.0) * n * math.cos(lat)  # north, east


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


class GnssImuRelay(Node):
    def __init__(self):
        super().__init__('gnss_imu_relay')
        p = self.declare_parameter
        self.seed = p('seed', 0).value
        self.sigma_drift = p('gnss.sigma_drift', 2.10).value    # m per axis
        self.tau = p('gnss.tau', 120.0).value                   # s
        self.sigma_jitter = p('gnss.sigma_jitter', 0.30).value  # m per axis
        self.vertical_factor = p('gnss.vertical_factor', 2.0).value
        self.gps_frame = p('gnss.frame_id', 'gps').value
        self.gyro_sigma = p('imu.gyro_sigma', 0.01).value         # rad/s, white, per sample
        self.gyro_bias = p('imu.gyro_bias', math.radians(0.5) / 60.0).value  # rad/s
        self.accel_sigma = p('imu.accel_sigma', 0.05).value      # m/s^2, white
        self.imu_frame = p('imu.frame_id', 'imu_link').value
        self.gyro_var = p('imu.gyro_variance', math.radians(3.1) ** 2).value
        self.accel_var = p('imu.accel_variance', 0.3 ** 2).value
        self.tilt_var = p('imu.tilt_variance', math.radians(2.5) ** 2).value
        self.yaw_var = p('imu.yaw_variance', math.pi ** 2).value

        # Separate streams: the GNSS error must not depend on how many IMU messages came first.
        self.rng = np.random.default_rng([self.seed, 0])
        self.imu_rng = np.random.default_rng([self.seed, 1])
        self.sigma_h = math.hypot(self.sigma_drift, self.sigma_jitter)
        # Stationary start of the drift; per axis e, n, u.
        self.drift = self.rng.normal(0.0, self.sigma_drift, 3)
        self.drift[2] *= self.vertical_factor
        self.last_fix_t = None
        # Bias: the data sheet's drift, sign and axis direction random.
        self.bias = self.imu_rng.choice([-1.0, 1.0], 3) * self.gyro_bias
        self.yaw_drift = 0.0
        self.last_imu_t = None

        self.fix_pub = self.create_publisher(NavSatFix, '/fix', 10)
        # Reliable, depth 10: as bno08x_driver publishes.
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.create_subscription(NavSatFix, '/gz/navsat', self.on_fix, 10)
        self.create_subscription(Imu, '/gz/imu', self.on_imu, qos_profile_sensor_data)
        self.get_logger().info(
            f'seed {self.seed}: GNSS drift {self.sigma_drift} m tau {self.tau} s jitter '
            f'{self.sigma_jitter} m (sigma_h {self.sigma_h:.2f} m); gyro {self.gyro_sigma} rad/s '
            f'bias {self.bias[2]:+.2e} rad/s')

    @staticmethod
    def stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_fix(self, msg):
        t = self.stamp(msg)
        if self.last_fix_t is not None and t > self.last_fix_t:
            a = math.exp(-(t - self.last_fix_t) / self.tau)
            sig = np.array([1.0, 1.0, self.vertical_factor]) * self.sigma_drift
            self.drift = a * self.drift + math.sqrt(1.0 - a * a) * sig * self.rng.normal(size=3)
        self.last_fix_t = t
        jitter = self.rng.normal(0.0, self.sigma_jitter, 3)
        jitter[2] *= self.vertical_factor
        e, n, u = self.drift + jitter
        m_north, m_east = metres_per_degree(msg.latitude)
        out = NavSatFix()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.gps_frame
        out.status.status = NavSatStatus.STATUS_FIX
        out.status.service = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS
        out.latitude = msg.latitude + n / m_north
        out.longitude = msg.longitude + e / m_east
        out.altitude = msg.altitude + u
        var_h = self.sigma_h ** 2
        out.position_covariance = [var_h, 0.0, 0.0, 0.0, var_h, 0.0,
                                   0.0, 0.0, (self.vertical_factor * self.sigma_h) ** 2]
        out.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix_pub.publish(out)

    def on_imu(self, msg):
        t = self.stamp(msg)
        dt = 0.0 if self.last_imu_t is None else max(0.0, t - self.last_imu_t)
        self.last_imu_t = t
        self.yaw_drift += self.bias[2] * dt
        out = Imu()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.imu_frame
        g = self.imu_rng.normal(0.0, self.gyro_sigma, 3) + self.bias
        out.angular_velocity.x = msg.angular_velocity.x + g[0]
        out.angular_velocity.y = msg.angular_velocity.y + g[1]
        out.angular_velocity.z = msg.angular_velocity.z + g[2]
        acc = self.imu_rng.normal(0.0, self.accel_sigma, 3)
        out.linear_acceleration.x = msg.linear_acceleration.x + acc[0]
        out.linear_acceleration.y = msg.linear_acceleration.y + acc[1]
        out.linear_acceleration.z = msg.linear_acceleration.z + acc[2]
        q = msg.orientation
        h = 0.5 * self.yaw_drift
        x, y, z, w = quat_mul((0.0, 0.0, math.sin(h), math.cos(h)), (q.x, q.y, q.z, q.w))
        out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w = x, y, z, w
        out.orientation_covariance = [self.tilt_var, 0.0, 0.0, 0.0, self.tilt_var, 0.0,
                                      0.0, 0.0, self.yaw_var]
        out.angular_velocity_covariance = [self.gyro_var, 0.0, 0.0, 0.0, self.gyro_var, 0.0,
                                           0.0, 0.0, self.gyro_var]
        out.linear_acceleration_covariance = [self.accel_var, 0.0, 0.0, 0.0, self.accel_var,
                                              0.0, 0.0, 0.0, self.accel_var]
        self.imu_pub.publish(out)


def main():
    rclpy.init()
    node = GnssImuRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
