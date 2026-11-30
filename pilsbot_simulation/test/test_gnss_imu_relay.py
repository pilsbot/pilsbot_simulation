# scripts/gnss_imu_relay.py: Fortress's NavSat and IMU sensors are noise-free
# (pilsbot_description). The relay adds the u-blox M8's and the BNO085's
# errors and publishes /fix and /imu/data under the robot's names, frames and
# covariances. Values agreed after the M3 spike (pilsbot/pilsbot_simulation#21):
#
# - GNSS: first-order Gauss-Markov drift sigma 2.10 m per axis, tau 120 s,
#   plus white jitter 0.30 m; vertical x2. Together sigma 2.12 m per axis, the
#   M8 data sheet's 2.5 m CEP (UBX-15031086 R14). Covariance [4.5, 4.5, 18].
# - IMU: gyro white 0.01 rad/s per sample plus a constant bias of
#   +-1.45e-4 rad/s (0.5 deg/min), which the orientation's yaw drifts with;
#   accelerometer white 0.05 m/s^2. Covariances from the BNO08X data sheet:
#   angular velocity 2.93e-3, linear acceleration 0.09, orientation
#   [1.90e-3, 1.90e-3, 9.87].
#
# The error models are checked over long synthetic runs with a fixed seed;
# the node runs in this process for frames, covariances, QoS and rates.
import importlib.util
import math
from pathlib import Path
import time

import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'gnss_imu_relay.py'

SEED = 7
# Bremen Marktplatz, the sim worlds' origin.
LAT0, LON0 = 53.0758, 8.8072

# Agreed values (issue #21).
SIGMA_PER_AXIS = math.hypot(2.10, 0.30)   # 2.12 m
DATA_SHEET_CEP = 2.5                      # m, 50 %
GYRO_BIAS = math.radians(0.5) / 60.0      # 1.45e-4 rad/s
FIX_COVARIANCE = [4.5, 0.0, 0.0, 0.0, 4.5, 0.0, 0.0, 0.0, 18.0]
ANGULAR_VELOCITY_COVARIANCE = [2.93e-3, 0.0, 0.0, 0.0, 2.93e-3, 0.0, 0.0, 0.0, 2.93e-3]
LINEAR_ACCELERATION_COVARIANCE = [0.09, 0.0, 0.0, 0.0, 0.09, 0.0, 0.0, 0.0, 0.09]
ORIENTATION_COVARIANCE = [1.90e-3, 0.0, 0.0, 0.0, 1.90e-3, 0.0, 0.0, 0.0, 9.87]


def load_relay():
    spec = importlib.util.spec_from_file_location('gnss_imu_relay', SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


relay = load_relay()


# --- Error models -------------------------------------------------------------

def acf(x, lag):
    x = x - x.mean()
    return float((x[:-lag] * x[lag:]).mean() / x.var())


@pytest.fixture(scope='module')
def gnss_day():
    """Run the GNSS error for a day at 1 Hz, seed SEED: (n, 3) east, north, up [m]."""
    gnss_rng, _ = relay.random_streams(SEED)
    model = relay.GnssError(gnss_rng)
    return np.array([model.sample(float(t)) for t in range(24 * 3600)])


def test_gnss_error_per_axis_is_the_m8s_sigma(gnss_day):
    east, north = gnss_day[:, 0], gnss_day[:, 1]

    assert east.std() == pytest.approx(SIGMA_PER_AXIS, rel=0.08)
    assert north.std() == pytest.approx(SIGMA_PER_AXIS, rel=0.08)
    assert abs(east.mean()) < 0.3
    assert abs(north.mean()) < 0.3


def test_gnss_horizontal_cep_is_the_data_sheets(gnss_day):
    radius = np.hypot(gnss_day[:, 0], gnss_day[:, 1])

    assert np.percentile(radius, 50) == pytest.approx(DATA_SHEET_CEP, rel=0.1)
    # Circular Gaussian: 95 % within 2.45 sigma.
    assert np.percentile(radius, 95) == pytest.approx(2.4477 * SIGMA_PER_AXIS, rel=0.12)


def test_gnss_published_covariance_matches_the_error(gnss_day):
    assert gnss_day[:, 0].var() == pytest.approx(FIX_COVARIANCE[0], rel=0.16)
    assert gnss_day[:, 1].var() == pytest.approx(FIX_COVARIANCE[4], rel=0.16)
    assert gnss_day[:, 2].var() == pytest.approx(FIX_COVARIANCE[8], rel=0.16)


def test_gnss_vertical_error_is_twice_the_horizontal(gnss_day):
    assert gnss_day[:, 2].std() == pytest.approx(2.0 * SIGMA_PER_AXIS, rel=0.08)


@pytest.mark.parametrize('axis', [0, 1])
def test_gnss_error_drifts_with_a_correlation_time_of_two_minutes(gnss_day, axis):
    # Drift share of the variance 2.10^2 / 4.5 = 0.98, times exp(-lag / 120 s).
    drift_share = 2.10 ** 2 / SIGMA_PER_AXIS ** 2
    error = gnss_day[:, axis]

    assert acf(error, 1) == pytest.approx(drift_share * math.exp(-1 / 120), abs=0.02)
    assert acf(error, 120) == pytest.approx(drift_share * math.exp(-1), abs=0.08)
    assert abs(acf(error, 720)) < 0.08


def test_gnss_fix_to_fix_jitter(gnss_day):
    # White jitter twice, plus the drift's step over 1 s: 0.50 m (the spike: 0.50).
    expected = math.sqrt(2 * 0.30 ** 2 + 2 * 2.10 ** 2 * (1 - math.exp(-1 / 120)))
    steps = np.diff(gnss_day[:, :2], axis=0)

    assert steps[:, 0].std() == pytest.approx(expected, rel=0.1)
    assert steps[:, 1].std() == pytest.approx(expected, rel=0.1)


def test_gnss_error_follows_the_time_between_fixes_not_their_count():
    # Fixes 10 s apart decorrelate as much as ten fixes 1 s apart.
    gnss_rng, _ = relay.random_streams(SEED)
    model = relay.GnssError(gnss_rng, sigma_jitter=0.0)
    error = np.array([model.sample(10.0 * k) for k in range(20000)])[:, 0]

    assert acf(error, 12) == pytest.approx(math.exp(-1), abs=0.08)


@pytest.fixture(scope='module')
def imu_ten_minutes():
    """Run the IMU error for ten minutes at 100 Hz, seed SEED: (model, gyro, accel, yaw)."""
    _, imu_rng = relay.random_streams(SEED)
    model = relay.ImuError(imu_rng)
    gyro, accel, yaw = [], [], []
    for k in range(60000):
        g, a, y = model.sample(0.01 * k)
        gyro.append(g)
        accel.append(a)
        yaw.append(y)
    return model, np.array(gyro), np.array(accel), np.array(yaw)


def test_gyro_bias_is_the_data_sheets_heading_drift(imu_ten_minutes):
    model, gyro, _, _ = imu_ten_minutes

    assert np.abs(model.bias) == pytest.approx([GYRO_BIAS] * 3)
    assert gyro.mean(axis=0) == pytest.approx(model.bias, abs=1e-4)


def test_gyro_white_noise_per_sample(imu_ten_minutes):
    _, gyro, _, _ = imu_ten_minutes

    assert gyro.std(axis=0) == pytest.approx([0.01] * 3, rel=0.03)
    assert abs(acf(gyro[:, 2], 1)) < 0.02


def test_accelerometer_white_noise(imu_ten_minutes):
    _, _, accel, _ = imu_ten_minutes

    assert accel.std(axis=0) == pytest.approx([0.05] * 3, rel=0.03)
    assert np.abs(accel.mean(axis=0)).max() < 0.002


def test_orientation_yaw_drifts_with_the_gyro_bias(imu_ten_minutes):
    # 0.5 deg/min: 5 deg after ten minutes.
    model, _, _, yaw = imu_ten_minutes

    assert yaw[-1] == pytest.approx(model.bias[2] * 0.01 * (len(yaw) - 1))
    assert abs(yaw[-1]) == pytest.approx(math.radians(5.0), rel=0.01)


def test_the_same_seed_gives_the_same_errors():
    def run(seed):
        gnss_rng, imu_rng = relay.random_streams(seed)
        gnss, imu = relay.GnssError(gnss_rng), relay.ImuError(imu_rng)
        return ([gnss.sample(float(t)) for t in range(5)],
                [imu.sample(0.01 * k)[0] for k in range(5)])

    assert np.array_equal(run(3)[0], run(3)[0])
    assert np.array_equal(run(3)[1], run(3)[1])
    assert not np.array_equal(run(3)[0], run(4)[0])
    assert not np.array_equal(run(3)[1], run(4)[1])


@pytest.mark.parametrize('seed', [-1, 1.5, 'one'])
def test_a_seed_that_is_no_non_negative_integer_is_refused(seed):
    with pytest.raises(ValueError, match='seed'):
        relay.random_streams(seed)


def ecef(lat_deg, lon_deg, height=0.0):
    a, e2 = 6378137.0, 6.69437999014e-3
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
    return np.array([(n + height) * math.cos(lat) * math.cos(lon),
                     (n + height) * math.cos(lat) * math.sin(lon),
                     (n * (1 - e2) + height) * math.sin(lat)])


def test_metres_per_degree_at_the_origin_match_wgs84():
    north, east = relay.metres_per_degree(LAT0)
    step = 1e-4  # degrees: about 11 m north, 7 m east

    assert north * step == pytest.approx(
        np.linalg.norm(ecef(LAT0 + step, LON0) - ecef(LAT0, LON0)), rel=1e-5)
    assert east * step == pytest.approx(
        np.linalg.norm(ecef(LAT0, LON0 + step) - ecef(LAT0, LON0)), rel=1e-5)


# --- The node -----------------------------------------------------------------

class Harness:
    """The relay and a test node in one executor."""

    def __init__(self, **parameters):
        self.executor = SingleThreadedExecutor()
        self.relay = relay.GnssImuRelay(parameter_overrides=[
            Parameter(name, value=value) for name, value in parameters.items()])
        self.node = rclpy.create_node('gnss_imu_relay_test')
        self.executor.add_node(self.relay)
        self.executor.add_node(self.node)
        self.fixes, self.imus = [], []
        self.node.create_subscription(NavSatFix, '/fix', self.fixes.append, 100)
        self.node.create_subscription(Imu, '/imu/data', self.imus.append, 100)
        self.navsat = self.node.create_publisher(NavSatFix, '/gz/navsat', 10)
        self.imu = self.node.create_publisher(Imu, '/gz/imu', 10)
        # Discovery before the first message.
        self.spin_until(lambda: self.navsat.get_subscription_count() > 0 and
                        self.imu.get_subscription_count() > 0)

    def close(self):
        if self.executor is None:
            return
        self.executor.shutdown()
        self.relay.destroy_node()
        self.node.destroy_node()
        self.executor = None

    def spin_until(self, condition, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
        return condition()

    def fix(self, t, lat=LAT0, lon=LON0, alt=5.0):
        """Send one gz fix at sim time t [s]; the relay's /fix, or None."""
        message = NavSatFix()
        message.header.stamp.sec, message.header.stamp.nanosec = int(t), int(t % 1 * 1e9)
        message.header.frame_id = 'pilsbot/base_footprint/navsat'
        message.latitude, message.longitude, message.altitude = lat, lon, alt
        count = len(self.fixes)
        self.navsat.publish(message)
        return self.fixes[-1] if self.spin_until(lambda: len(self.fixes) > count) else None

    def imu_sample(self, t, yaw_rate=0.2):
        """Send one gz IMU message at sim time t [s]; the relay's /imu/data, or None."""
        message = gz_imu(t, yaw_rate)
        count = len(self.imus)
        self.imu.publish(message)
        return self.imus[-1] if self.spin_until(lambda: len(self.imus) > count) else None


def gz_imu(t, yaw_rate=0.2):
    message = Imu()
    message.header.stamp.sec, message.header.stamp.nanosec = int(t), int(round(t % 1 * 1e9))
    message.header.frame_id = 'pilsbot/base_footprint/imu'
    message.orientation.w = 1.0
    message.angular_velocity.z = yaw_rate
    message.linear_acceleration.z = 9.8
    return message


@pytest.fixture
def ros():
    rclpy.init()
    harnesses = []

    def make(**parameters):
        harness = Harness(**parameters)
        harnesses.append(harness)
        return harness
    try:
        yield make
        for harness in harnesses:
            harness.close()
    finally:
        rclpy.shutdown()


def enu_offset(fix, lat=LAT0, lon=LON0):
    north, east = relay.metres_per_degree(lat)
    return (fix.longitude - lon) * east, (fix.latitude - lat) * north


def test_fix_is_in_the_gps_frame_with_status_fix_and_gps_glonass(ros):
    fix = ros(seed=SEED).fix(10.0)

    assert fix is not None, 'nothing on /fix'
    assert fix.header.frame_id == 'gps'
    assert fix.status.status == NavSatStatus.STATUS_FIX
    assert fix.status.service == NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS


def test_fix_has_the_agreed_diagonal_known_covariance(ros):
    fix = ros(seed=SEED).fix(10.0)

    assert fix.position_covariance_type == NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
    assert list(fix.position_covariance) == pytest.approx(FIX_COVARIANCE, abs=1e-3)


def test_fix_keeps_the_stamp_and_lies_within_the_m8s_error(ros):
    harness = ros(seed=SEED)
    for t in range(30):
        fix = harness.fix(100.0 + t)
        assert (fix.header.stamp.sec, fix.header.stamp.nanosec) == (100 + t, 0)
        east, north = enu_offset(fix)
        # 4 sigma: 1 in 3000 fixes beyond it.
        assert 0.0 < math.hypot(east, north) < 4 * SIGMA_PER_AXIS
        assert abs(fix.altitude - 5.0) < 8 * SIGMA_PER_AXIS


def test_one_fix_per_gz_fix(ros):
    # The relay keeps the sensor's rate (1 Hz): no output of its own.
    harness = ros(seed=SEED)
    for t in range(10):
        harness.fix(float(t))
    harness.spin_until(lambda: False, timeout=0.5)

    assert len(harness.fixes) == 10


def test_fix_error_is_the_gnss_models_east_north_and_up(ros):
    # The model's east goes to the longitude, its north to the latitude.
    harness = ros(seed=SEED)
    model = relay.GnssError(relay.random_streams(SEED)[0])
    for t in range(5):
        fix = harness.fix(100.0 + t)
        east, north, up = model.sample(100.0 + t)

        assert abs(east - north) > 0.01, 'the seed cannot tell east from north'
        assert enu_offset(fix) == pytest.approx((east, north), abs=1e-6)
        assert fix.altitude - 5.0 == pytest.approx(up, abs=1e-9)


def test_imu_error_is_the_imu_models_per_axis(ros):
    harness = ros(seed=SEED)
    model = relay.ImuError(relay.random_streams(SEED)[1])
    for k in range(5):
        imu = harness.imu_sample(10.0 + 0.01 * k)
        gyro, accel, _ = model.sample(10.0 + 0.01 * k)
        rate, acceleration = imu.angular_velocity, imu.linear_acceleration

        assert (rate.x, rate.y, rate.z - 0.2) == pytest.approx(tuple(gyro), abs=1e-12)
        assert (acceleration.x, acceleration.y, acceleration.z - 9.8) == \
            pytest.approx(tuple(accel), abs=1e-12)


def test_fix_error_is_the_seeds(ros):
    def fixes(seed):
        harness = ros(seed=seed)
        result = [enu_offset(harness.fix(float(t))) for t in range(5)]
        harness.close()
        return result

    assert fixes(3) == pytest.approx(fixes(3), abs=1e-6)
    assert fixes(3) != pytest.approx(fixes(4), abs=1e-3)


def test_fix_error_does_not_depend_on_the_imu_messages_in_between(ros):
    # Separate random streams for GNSS and IMU.
    def fixes(imu_per_fix):
        harness = ros(seed=SEED)
        result = []
        for t in range(5):
            for k in range(imu_per_fix):
                harness.imu_sample(t + 0.01 * k)
            result.append(enu_offset(harness.fix(float(t))))
        harness.close()
        return result

    assert fixes(0) == pytest.approx(fixes(20), abs=1e-6)


def test_imu_is_in_imu_link_with_the_data_sheets_covariances(ros):
    imu = ros(seed=SEED).imu_sample(10.0)

    assert imu is not None, 'nothing on /imu/data'
    assert imu.header.frame_id == 'imu_link'
    assert (imu.header.stamp.sec, imu.header.stamp.nanosec) == (10, 0)
    assert list(imu.angular_velocity_covariance) == \
        pytest.approx(ANGULAR_VELOCITY_COVARIANCE, abs=1e-5)
    assert list(imu.linear_acceleration_covariance) == \
        pytest.approx(LINEAR_ACCELERATION_COVARIANCE, abs=1e-4)
    assert list(imu.orientation_covariance) == pytest.approx(ORIENTATION_COVARIANCE, abs=1e-2)
    assert list(imu.orientation_covariance)[:8] == \
        pytest.approx(ORIENTATION_COVARIANCE[:8], abs=1e-5)


@pytest.mark.parametrize('topic, publisher', [
    ('/fix', 'fix_publisher'),         # as nmea_navsat_driver
    ('/imu/data', 'imu_publisher'),    # as bno08x_driver
])
def test_published_reliable_with_depth_10_as_the_robots_drivers(ros, topic, publisher):
    harness = ros(seed=SEED)

    [info] = harness.node.get_publishers_info_by_topic(topic)
    assert info.qos_profile.reliability == ReliabilityPolicy.RELIABLE
    # The graph does not carry the depth: the relay's own publisher does.
    assert getattr(harness.relay, publisher).qos_profile.depth == 10


def test_imu_adds_small_errors_to_the_rates_and_accelerations(ros):
    harness = ros(seed=SEED)
    errors = []
    for k in range(50):
        imu = harness.imu_sample(10.0 + 0.01 * k)
        errors.append([imu.angular_velocity.z - 0.2, imu.linear_acceleration.z - 9.8])
    errors = np.array(errors)

    assert np.all(errors != 0.0)
    assert np.abs(errors[:, 0]).max() < 5 * 0.01 + GYRO_BIAS
    assert np.abs(errors[:, 1]).max() < 5 * 0.05


def test_orientation_yaw_drifts_with_sim_time(ros):
    # The input's orientation stays identity; after 100 s of IMU stamps the
    # yaw is off by bias * 100 s (0.83 deg), as the game rotation vector drifts.
    harness = ros(seed=SEED)
    harness.imu_sample(0.0)
    imu = harness.imu_sample(100.0)
    q = imu.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    # With the bias, not against it.
    assert yaw == pytest.approx(harness.relay.imu_error.bias[2] * 100.0, rel=1e-6)
    assert abs(yaw) == pytest.approx(GYRO_BIAS * 100.0, rel=1e-6)
    assert math.hypot(q.x, q.y) < 1e-9


def test_one_imu_message_per_gz_imu_message(ros):
    harness = ros(seed=SEED)
    for k in range(20):
        harness.imu_sample(0.01 * k)
    harness.spin_until(lambda: False, timeout=0.5)

    assert len(harness.imus) == 20
    assert [m.header.stamp.nanosec for m in harness.imus] == \
        [int(round(0.01 * k * 1e9)) for k in range(20)]


def test_without_errors_the_values_pass_unchanged_with_the_same_covariances(ros):
    # errors:=false (sim.launch.py sensor_errors:=false), for debugging.
    harness = ros(seed=SEED, errors=False)
    fix = harness.fix(10.0)
    harness.imu_sample(10.0)
    imu = harness.imu_sample(100.0)

    assert (fix.latitude, fix.longitude, fix.altitude) == (LAT0, LON0, 5.0)
    assert list(fix.position_covariance) == pytest.approx(FIX_COVARIANCE, abs=1e-3)
    assert imu.angular_velocity.z == 0.2
    assert imu.linear_acceleration.z == 9.8
    assert (imu.orientation.z, imu.orientation.w) == (0.0, 1.0)
    assert list(imu.angular_velocity_covariance) == \
        pytest.approx(ANGULAR_VELOCITY_COVARIANCE, abs=1e-5)
