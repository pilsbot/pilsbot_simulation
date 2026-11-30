# Shared by the headless launch tests that check /fix and /imu/data
# (test_sim_gnss_imu.launch.py on flat, test_sim_citysim.launch.py on
# citysim_block): a mixin of test methods for a unittest.TestCase.
#
# The checks run while the robot stands at its spawn point (named test_0*,
# so they run before a test class's test_1*):
# - /fix and /imu/data arrive, from the relay alone, in the robot's frames,
#   with the agreed covariances, at the sensors' rates (sim time);
# - gz's noise-free fix (/gz/navsat) is the antenna's ground-truth position at
#   the world's origin, Bremen Marktplatz, x east, y north;
# - /fix lies within the M8 error of it, and /imu/data within the BNO085's of
#   /gz/imu (sim.launch.py's fixed sensor_seed); the yaw drifts at the seed's
#   gyro bias, with its sign.
#
# Ground truth: sim_test_support.ground_truth_bridge in the test's launch.
from collections import deque
import importlib.util
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_prefix
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
import tf2_ros
from tf2_msgs.msg import TFMessage

from sim_test_support import GROUND_TRUTH_TOPIC

# The worlds' origin (pilsbot/pilsbot_vscode_ws#41).
LAT0, LON0, ALT0 = 53.0758, 8.8072, 0.0
MODEL = 'pilsbot'

# Agreed relay values (pilsbot/pilsbot_simulation#21).
FIX_COVARIANCE = [4.5, 0.0, 0.0, 0.0, 4.5, 0.0, 0.0, 0.0, 18.0]
ANGULAR_VELOCITY_COVARIANCE = [2.93e-3, 0.0, 0.0, 0.0, 2.93e-3, 0.0, 0.0, 0.0, 2.93e-3]
LINEAR_ACCELERATION_COVARIANCE = [0.09, 0.0, 0.0, 0.0, 0.09, 0.0, 0.0, 0.0, 0.09]
ORIENTATION_COVARIANCE = [1.90e-3, 0.0, 0.0, 0.0, 1.90e-3, 0.0, 0.0, 0.0, 9.87]
SIGMA_PER_AXIS = math.hypot(2.10, 0.30)
GYRO_SIGMA, GYRO_BIAS = 0.01, math.radians(0.5) / 60.0
ACCEL_SIGMA = 0.05
# sim.launch.py's default sensor_seed, which the launch tests keep.
SENSOR_SEED = 0

# Wall-clock limit for the first messages: the robot spawns only once the
# world has loaded (citysim: up to minutes with a cold Fuel cache).
FIRST_TIMEOUT = 600.0
TIMEOUT = 120.0


def ecef(lat_deg, lon_deg, height):
    a, e2 = 6378137.0, 6.69437999014e-3
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return np.array([(n + height) * math.cos(lat) * math.cos(lon),
                     (n + height) * math.cos(lat) * math.sin(lon),
                     (n * (1 - e2) + height) * math.sin(lat)])


def enu(lat, lon, alt, lat0=LAT0, lon0=LON0, alt0=ALT0):
    """East, north, up [m] of a WGS84 point in the local tangent plane at lat0, lon0, alt0."""
    d = ecef(lat, lon, alt) - ecef(lat0, lon0, alt0)
    phi, lam = math.radians(lat0), math.radians(lon0)
    east = -math.sin(lam) * d[0] + math.cos(lam) * d[1]
    north = -math.sin(phi) * math.cos(lam) * d[0] - math.sin(phi) * math.sin(lam) * d[1] + \
        math.cos(phi) * d[2]
    up = math.cos(phi) * math.cos(lam) * d[0] + math.cos(phi) * math.sin(lam) * d[1] + \
        math.sin(phi) * d[2]
    return np.array([east, north, up])


def rotate(q, v):
    """Vector v rotated by quaternion q (x, y, z, w)."""
    x, y, z, w = q
    u = np.array([x, y, z])
    v = np.asarray(v, float)
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def stamp_of(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def gyro_bias_about_z(seed):
    """Return the installed relay's gyro bias about z [rad/s] for a seed, with its sign."""
    script = Path(get_package_prefix('pilsbot_simulation')) / 'lib' / 'pilsbot_simulation' / \
        'gnss_imu_relay.py'
    spec = importlib.util.spec_from_file_location('gnss_imu_relay', script)
    relay = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(relay)
    return float(relay.ImuError(relay.random_streams(seed)[1]).bias[2])


class GnssImuChecks:
    """Mixin: call setup_gnss_imu(node) in setUpClass; node uses sim time."""

    @classmethod
    def setup_gnss_imu(cls, node):
        cls.gnss_imu_node = node
        cls.fixes = deque(maxlen=100)
        cls.gz_fixes = deque(maxlen=100)
        cls.imus = deque(maxlen=1000)
        cls.gz_imus = deque(maxlen=1000)
        cls.truth = None
        node.create_subscription(NavSatFix, '/fix', cls.fixes.append, 10)
        node.create_subscription(NavSatFix, '/gz/navsat', cls.gz_fixes.append,
                                 qos_profile_sensor_data)
        # Reliable, depth 100: no message lost at 100 Hz.
        node.create_subscription(Imu, '/imu/data', cls.imus.append, 100)
        node.create_subscription(Imu, '/gz/imu', cls.gz_imus.append, 100)
        node.create_subscription(TFMessage, GROUND_TRUTH_TOPIC, cls.on_truth, 10)
        cls.tf_buffer = tf2_ros.Buffer()
        cls.tf_listener = tf2_ros.TransformListener(cls.tf_buffer, node)

    @classmethod
    def on_truth(cls, message):
        for transform in message.transforms:
            if transform.child_frame_id == MODEL:
                cls.truth = transform.transform

    def gnss_spin_until(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.gnss_imu_node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def wait_for(self, messages, count, timeout, name):
        self.assertTrue(self.gnss_spin_until(lambda: len(messages) >= count, timeout),
                        f'{len(messages)} of {count} messages on {name} within {timeout} s')

    def pairs(self, outputs, inputs):
        """(relay output, gz input) with the same stamp."""
        by_stamp = {stamp_of(m): m for m in inputs}
        return [(m, by_stamp[stamp_of(m)]) for m in outputs if stamp_of(m) in by_stamp]

    def test_0a_fix_and_imu_arrive_from_the_relay_alone(self):
        self.wait_for(self.fixes, 1, FIRST_TIMEOUT, '/fix')
        self.wait_for(self.imus, 1, TIMEOUT, '/imu/data')

        self.assertEqual(self.gnss_imu_node.count_publishers('/fix'), 1)
        self.assertEqual(self.gnss_imu_node.count_publishers('/imu/data'), 1)

    def test_0b_fix_is_in_gps_with_the_agreed_diagonal_known_covariance(self):
        self.wait_for(self.fixes, 1, FIRST_TIMEOUT, '/fix')
        fix = self.fixes[-1]

        self.assertEqual(fix.header.frame_id, 'gps')
        self.assertEqual(fix.status.status, NavSatStatus.STATUS_FIX)
        self.assertEqual(fix.status.service,
                         NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS)
        self.assertEqual(fix.position_covariance_type, NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN)
        np.testing.assert_allclose(fix.position_covariance, FIX_COVARIANCE, atol=1e-3)

    def test_0c_imu_is_in_imu_link_with_the_data_sheets_covariances(self):
        self.wait_for(self.imus, 1, FIRST_TIMEOUT, '/imu/data')
        imu = self.imus[-1]

        self.assertEqual(imu.header.frame_id, 'imu_link')
        np.testing.assert_allclose(imu.angular_velocity_covariance,
                                   ANGULAR_VELOCITY_COVARIANCE, atol=1e-5)
        np.testing.assert_allclose(imu.linear_acceleration_covariance,
                                   LINEAR_ACCELERATION_COVARIANCE, atol=1e-4)
        np.testing.assert_allclose(imu.orientation_covariance, ORIENTATION_COVARIANCE,
                                   atol=1e-2)

    def test_0d_fix_at_1_hz_and_imu_at_100_hz_in_sim_time(self):
        self.fixes.clear()
        self.imus.clear()
        self.wait_for(self.imus, 300, TIMEOUT, '/imu/data')
        self.wait_for(self.fixes, 4, TIMEOUT, '/fix')
        fix_stamps = [stamp_of(m) for m in self.fixes]
        imu_stamps = [stamp_of(m) for m in self.imus]

        # The fixes: exactly 1 s apart. The IMU: 10 ms on average (gz updates
        # a sensor on the first physics step at or after its due time).
        np.testing.assert_allclose(np.diff(fix_stamps), 1.0, atol=0.005)
        self.assertAlmostEqual((imu_stamps[-1] - imu_stamps[0]) / (len(imu_stamps) - 1),
                               0.01, delta=0.0005)

    def antenna_truth(self):
        """Return the gps link's ground-truth position in the world [m], or None."""
        if self.truth is None:
            return None
        try:
            offset = self.tf_buffer.lookup_transform(
                'base_footprint', 'gps', Time(), timeout=Duration(seconds=0.0))
        except tf2_ros.TransformException:
            return None
        t, r = self.truth.translation, self.truth.rotation
        o = offset.transform.translation
        return np.array([t.x, t.y, t.z]) + rotate((r.x, r.y, r.z, r.w), (o.x, o.y, o.z))

    def test_0e_gazebos_fix_is_the_antennas_true_position_at_bremen_marktplatz(self):
        # The robot stands still: the latest truth and the latest fix agree in time.
        self.assertTrue(self.gnss_spin_until(lambda: self.antenna_truth() is not None, TIMEOUT),
                        f'no ground truth of {MODEL} on {GROUND_TRUTH_TOPIC}, or no tf '
                        'base_footprint -> gps')
        self.gz_fixes.clear()
        self.wait_for(self.gz_fixes, 2, TIMEOUT, '/gz/navsat')
        fix = self.gz_fixes[-1]
        antenna = self.antenna_truth()

        position = enu(fix.latitude, fix.longitude, fix.altitude)
        self.assertLess(math.hypot(*(position[:2] - antenna[:2])), 0.1,
                        f'gz fix at ENU {position.round(3)}, antenna at {antenna.round(3)}')
        self.assertAlmostEqual(position[2], antenna[2], delta=0.1)

    def test_0f_fix_lies_within_the_m8_error_of_gazebos_fix(self):
        self.fixes.clear()
        self.gz_fixes.clear()
        self.wait_for(self.fixes, 5, TIMEOUT, '/fix')
        pairs = self.pairs(self.fixes, self.gz_fixes)
        self.assertGreaterEqual(len(pairs), 3, 'no /fix with the stamp of a /gz/navsat')

        for fix, gz_fix in pairs:
            error = enu(fix.latitude, fix.longitude, fix.altitude,
                        gz_fix.latitude, gz_fix.longitude, gz_fix.altitude)
            # 4 sigma; the error is the seed's, and never none.
            self.assertGreater(math.hypot(*error[:2]), 0.0)
            self.assertLess(math.hypot(*error[:2]), 4 * SIGMA_PER_AXIS)
            self.assertLess(abs(error[2]), 8 * SIGMA_PER_AXIS)

    def test_0g_imu_lies_within_the_bno085s_error_of_gazebos_imu(self):
        self.imus.clear()
        self.gz_imus.clear()
        self.wait_for(self.imus, 100, TIMEOUT, '/imu/data')
        pairs = self.pairs(self.imus, self.gz_imus)
        self.assertGreaterEqual(len(pairs), 50, 'no /imu/data with the stamp of a /gz/imu')

        rate_errors = np.array([[m.angular_velocity.x - g.angular_velocity.x,
                                 m.angular_velocity.y - g.angular_velocity.y,
                                 m.angular_velocity.z - g.angular_velocity.z]
                                for m, g in pairs])
        accel_errors = np.array([m.linear_acceleration.z - g.linear_acceleration.z
                                 for m, g in pairs])
        self.assertTrue(np.all(rate_errors != 0.0))
        self.assertLess(np.abs(rate_errors).max(), 5 * GYRO_SIGMA + GYRO_BIAS)
        self.assertLess(np.abs(accel_errors).max(), 5 * ACCEL_SIGMA)
        # The yaw drifts with the gyro bias (0.5 deg/min) from the relay's
        # first IMU message on, at or after sim time 0.
        yaw_errors = np.array([
            math.remainder(yaw_of(m.orientation) - yaw_of(g.orientation), math.tau)
            for m, g in pairs])
        stamps = np.array([stamp_of(m) for m, _ in pairs])
        self.assertTrue(np.all(np.abs(yaw_errors) <= GYRO_BIAS * stamps + 1e-6))
        # With the bias, not against it: the drift's rate is the seed's bias.
        bias = gyro_bias_about_z(SENSOR_SEED)
        self.assertAlmostEqual(abs(bias), GYRO_BIAS, delta=1e-9)
        rate = (yaw_errors[-1] - yaw_errors[0]) / (stamps[-1] - stamps[0])
        self.assertAlmostEqual(rate, bias, delta=0.01 * GYRO_BIAS,
                               msg=f'yaw drifts at {rate:+.3e} rad/s, the bias is {bias:+.3e}')
