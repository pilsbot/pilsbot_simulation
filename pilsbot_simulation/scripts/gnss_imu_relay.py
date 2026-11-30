#!/usr/bin/env python3
"""
Sim only: the robot's /fix and /imu/data, with the u-blox M8's and the BNO085's errors.

Fortress's NavSat and IMU sensors (pilsbot_description) run without noise:
gz applies NavSat noise in degrees (gz-sensors#325), and the bridged fix has
covariance 0 and type UNKNOWN. config/bridge.yaml bridges them to /gz/navsat
and /gz/imu; this node adds the errors and publishes under the robot's
names, frames and QoS (nmea_navsat_driver's /fix in gps, bno08x_driver's
/imu/data in imu_link). Stamps stay; one output per input, so the rates are
the sensors' (1 Hz, 100 Hz).

GNSS, u-blox NEO-M8 data sheet UBX-15031086 R14, table 1 (GPS + GLONASS):
2.5 m CEP (50 %, 24 h static), so sigma per axis = 2.5 / 1.1774 = 2.12 m.
Split into
- a first-order Gauss-Markov drift, sigma 2.10 m per axis, correlation time
  120 s (the minute-scale wander of an uncorrected fix), and
- white jitter of 0.30 m per fix.
The data sheet gives no vertical accuracy: vertical is twice the horizontal,
as nmea_navsat_driver assumes. Covariance DIAGONAL_KNOWN [4.5, 4.5, 18] m^2
(the total sigma). STATUS_FIX, service GPS | GLONASS.

IMU, CEVA BNO08X data sheet 1000-3927 v1.17, fig. 6-14 (game rotation vector):
- gyro: white noise 0.01 rad/s per sample plus a constant bias of 1.45e-4
  rad/s per axis, random sign: the data sheet's heading drift of 0.5 deg/min;
  the orientation's yaw drifts with it, as the game rotation vector's does;
- accelerometer: white noise 0.05 m/s^2;
- covariances: angular velocity (3.1 deg/s)^2 = 2.93e-3 (the dynamic
  accuracy, which includes scale errors in fast turns, so larger than the
  noise), linear acceleration (0.3 m/s^2)^2 = 0.09, roll and pitch
  (2.5 deg)^2 = 1.90e-3, yaw pi^2 = 9.87 (no heading reference).
The sim's orientation stays relative to the spawn pose (Fortress default),
like the game rotation vector.

seed: GNSS and IMU draw from separate random streams of it, so a run is
deterministic per seed, and the GNSS error does not depend on how many IMU
messages came first. errors: false passes the values through unchanged
(covariances as above), for debugging.

Values agreed after the M3 spike (pilsbot/pilsbot_simulation#19, #21).
"""
import math
import numbers

import numpy as np
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

# Gazebo's noise-free sensors (bridge.yaml) -> the robot's names.
RELAYED = {
    '/gz/navsat': '/fix',
    '/gz/imu': '/imu/data',
}

# WGS84
SEMI_MAJOR_AXIS = 6378137.0
ECCENTRICITY_SQUARED = 6.69437999014e-3

# Defaults (module docstring for the sources).
GNSS_SIGMA_DRIFT = 2.10                    # m per axis
GNSS_TAU = 120.0                           # s
GNSS_SIGMA_JITTER = 0.30                   # m per axis
GNSS_VERTICAL_FACTOR = 2.0
GYRO_SIGMA = 0.01                          # rad/s per sample
GYRO_BIAS = math.radians(0.5) / 60.0       # rad/s, 0.5 deg/min
ACCEL_SIGMA = 0.05                         # m/s^2
ANGULAR_VELOCITY_VARIANCE = math.radians(3.1) ** 2
LINEAR_ACCELERATION_VARIANCE = 0.3 ** 2
ORIENTATION_VARIANCE = [math.radians(2.5) ** 2, math.radians(2.5) ** 2, math.pi ** 2]


def metres_per_degree(lat_deg):
    """(north, east): metres per degree of latitude and of longitude at lat_deg (WGS84)."""
    lat = math.radians(lat_deg)
    s = 1.0 - ECCENTRICITY_SQUARED * math.sin(lat) ** 2
    meridian = SEMI_MAJOR_AXIS * (1.0 - ECCENTRICITY_SQUARED) / s ** 1.5
    prime_vertical = SEMI_MAJOR_AXIS / math.sqrt(s)
    return math.radians(1.0) * meridian, math.radians(1.0) * prime_vertical * math.cos(lat)


def random_streams(seed):
    """Independent (GNSS, IMU) generators of a seed, a non-negative integer."""
    if isinstance(seed, bool) or not isinstance(seed, numbers.Integral) or seed < 0:
        raise ValueError(f'seed must be a non-negative integer, not {seed!r}')
    return np.random.default_rng([int(seed), 0]), np.random.default_rng([int(seed), 1])


class GnssError:
    """The M8-like position error [m] east, north, up, at sim times t."""

    def __init__(self, rng, sigma_drift=GNSS_SIGMA_DRIFT, tau=GNSS_TAU,
                 sigma_jitter=GNSS_SIGMA_JITTER, vertical_factor=GNSS_VERTICAL_FACTOR):
        self.rng = rng
        self.tau = tau
        self.drift_sigma = np.array([1.0, 1.0, vertical_factor]) * sigma_drift
        self.jitter_sigma = np.array([1.0, 1.0, vertical_factor]) * sigma_jitter
        # Stationary from the start.
        self.drift = self.rng.normal(0.0, 1.0, 3) * self.drift_sigma
        self.last_t = None

    def sample(self, t):
        """Return the error of a fix at sim time t [s]."""
        if self.last_t is not None and t > self.last_t:
            a = math.exp(-(t - self.last_t) / self.tau)
            self.drift = a * self.drift + \
                math.sqrt(1.0 - a * a) * self.drift_sigma * self.rng.normal(0.0, 1.0, 3)
        # A step back in time (a world reset): carry on from the current drift.
        self.last_t = t
        return self.drift + self.jitter_sigma * self.rng.normal(0.0, 1.0, 3)


class ImuError:
    """The BNO085-like IMU error at sim times t: gyro, accelerometer and the yaw's drift."""

    def __init__(self, rng, gyro_sigma=GYRO_SIGMA, gyro_bias=GYRO_BIAS, accel_sigma=ACCEL_SIGMA):
        self.rng = rng
        self.gyro_sigma = gyro_sigma
        self.accel_sigma = accel_sigma
        self.bias = self.rng.choice([-1.0, 1.0], 3) * gyro_bias
        self.yaw_drift = 0.0
        self.last_t = None

    def sample(self, t):
        """Return (gyro error [rad/s], accelerometer error [m/s^2], yaw drift [rad]) at t."""
        if self.last_t is not None and t > self.last_t:
            self.yaw_drift += self.bias[2] * (t - self.last_t)
        self.last_t = t
        gyro = self.rng.normal(0.0, self.gyro_sigma, 3) + self.bias
        accel = self.rng.normal(0.0, self.accel_sigma, 3)
        return gyro, accel, self.yaw_drift


def stamp_of(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def diagonal(values):
    return [values[0], 0.0, 0.0, 0.0, values[1], 0.0, 0.0, 0.0, values[2]]


def yaw_rotated(q, angle):
    """Quaternion q (x, y, z, w) turned by angle [rad] about the world's z axis."""
    s, c = math.sin(0.5 * angle), math.cos(0.5 * angle)
    x, y, z, w = q
    return (c * x - s * y, c * y + s * x, c * z + s * w, c * w - s * z)


class GnssImuRelay(Node):

    def __init__(self, **kwargs):
        super().__init__('gnss_imu_relay', **kwargs)

        def parameter(name, default, description):
            return self.declare_parameter(
                name, default, ParameterDescriptor(description=description, read_only=True)
            ).value

        seed = parameter('seed', 0, 'Seed of the GNSS and IMU errors (separate streams).')
        self.errors = parameter('errors', True, 'false: pass the values through unchanged.')
        sigma_drift = parameter('gnss.sigma_drift', GNSS_SIGMA_DRIFT,
                                'Gauss-Markov drift [m] per horizontal axis.')
        tau = parameter('gnss.tau', GNSS_TAU, 'Correlation time of the drift [s].')
        sigma_jitter = parameter('gnss.sigma_jitter', GNSS_SIGMA_JITTER,
                                 'White jitter [m] per horizontal axis.')
        vertical_factor = parameter('gnss.vertical_factor', GNSS_VERTICAL_FACTOR,
                                    'Vertical error over horizontal.')
        self.gps_frame = parameter('gnss.frame_id', 'gps', 'frame_id of /fix.')
        gyro_sigma = parameter('imu.gyro_sigma', GYRO_SIGMA,
                               'Gyro white noise [rad/s] per sample.')
        gyro_bias = parameter('imu.gyro_bias', GYRO_BIAS,
                              'Gyro bias [rad/s] per axis, random sign.')
        accel_sigma = parameter('imu.accel_sigma', ACCEL_SIGMA,
                                'Accelerometer white noise [m/s^2].')
        self.imu_frame = parameter('imu.frame_id', 'imu_link', 'frame_id of /imu/data.')
        angular_velocity_variance = parameter(
            'imu.angular_velocity_variance', ANGULAR_VELOCITY_VARIANCE,
            'Published angular velocity variance [(rad/s)^2] per axis.')
        linear_acceleration_variance = parameter(
            'imu.linear_acceleration_variance', LINEAR_ACCELERATION_VARIANCE,
            'Published linear acceleration variance [(m/s^2)^2] per axis.')
        orientation_variance = parameter(
            'imu.orientation_variance', ORIENTATION_VARIANCE,
            'Published orientation variances [rad^2] roll, pitch, yaw.')

        gnss_rng, imu_rng = random_streams(seed)
        self.gnss_error = GnssError(gnss_rng, sigma_drift, tau, sigma_jitter, vertical_factor)
        self.imu_error = ImuError(imu_rng, gyro_sigma, gyro_bias, accel_sigma)
        horizontal = sigma_drift ** 2 + sigma_jitter ** 2
        self.fix_covariance = diagonal([horizontal, horizontal, vertical_factor ** 2 * horizontal])
        self.angular_velocity_covariance = diagonal([angular_velocity_variance] * 3)
        self.linear_acceleration_covariance = diagonal([linear_acceleration_variance] * 3)
        self.orientation_covariance = diagonal(list(orientation_variance))

        # Default QoS (reliable, depth 10), as nmea_navsat_driver and bno08x_driver.
        self.fix_publisher = self.create_publisher(NavSatFix, RELAYED['/gz/navsat'], 10)
        self.imu_publisher = self.create_publisher(Imu, RELAYED['/gz/imu'], 10)
        # Sensor-data subscriptions match any publisher.
        self.create_subscription(NavSatFix, '/gz/navsat', self.on_navsat, qos_profile_sensor_data)
        self.create_subscription(Imu, '/gz/imu', self.on_imu, qos_profile_sensor_data)
        self.get_logger().info(
            f'seed {seed}, errors {"on" if self.errors else "off"}: GNSS drift '
            f'{sigma_drift} m (tau {tau} s) + jitter {sigma_jitter} m per axis; gyro '
            f'{gyro_sigma} rad/s, bias {self.imu_error.bias[2]:+.2e} rad/s about z')

    def on_navsat(self, message):
        fix = NavSatFix()
        fix.header.stamp = message.header.stamp
        fix.header.frame_id = self.gps_frame
        fix.status.status = NavSatStatus.STATUS_FIX
        fix.status.service = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS
        fix.latitude, fix.longitude, fix.altitude = \
            message.latitude, message.longitude, message.altitude
        if self.errors:
            east, north, up = self.gnss_error.sample(stamp_of(message))
            metres_north, metres_east = metres_per_degree(message.latitude)
            fix.latitude += north / metres_north
            fix.longitude += east / metres_east
            fix.altitude += up
        fix.position_covariance = self.fix_covariance
        fix.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.fix_publisher.publish(fix)

    def on_imu(self, message):
        imu = Imu()
        imu.header.stamp = message.header.stamp
        imu.header.frame_id = self.imu_frame
        q = message.orientation
        rate, accel = message.angular_velocity, message.linear_acceleration
        orientation = (q.x, q.y, q.z, q.w)
        rate_error = accel_error = (0.0, 0.0, 0.0)
        if self.errors:
            rate_error, accel_error, yaw_drift = self.imu_error.sample(stamp_of(message))
            orientation = yaw_rotated(orientation, yaw_drift)
        (imu.orientation.x, imu.orientation.y, imu.orientation.z,
         imu.orientation.w) = orientation
        imu.angular_velocity.x = rate.x + rate_error[0]
        imu.angular_velocity.y = rate.y + rate_error[1]
        imu.angular_velocity.z = rate.z + rate_error[2]
        imu.linear_acceleration.x = accel.x + accel_error[0]
        imu.linear_acceleration.y = accel.y + accel_error[1]
        imu.linear_acceleration.z = accel.z + accel_error[2]
        imu.orientation_covariance = self.orientation_covariance
        imu.angular_velocity_covariance = self.angular_velocity_covariance
        imu.linear_acceleration_covariance = self.linear_acceleration_covariance
        self.imu_publisher.publish(imu)


def main():
    rclpy.init()
    node = GnssImuRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
