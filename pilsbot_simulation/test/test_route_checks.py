# route_checks.RouteChecks without Gazebo: do the route checks of the drive
# launch tests pass a robot that tracks, and do they tell a collision and a
# stall apart (pilsbot/pilsbot_simulation#22)? A kinematic stand-in for the
# sim (FakeRobot) answers the route's commands on the sim's topics with its
# own /clock; the checks run as they do in test_sim_drive.launch.py. Then the
# checks' edges on hand-made samples: the yaw-rate check leaves out the
# steering's settling time (pilsbot/pils_control#8), the end-stop check allows
# OVERSHOOT, and the route's helpers turn across +-pi.
import math
from pathlib import Path
import re
import sys
import threading
import time
import unittest

from ackermann_msgs.msg import AckermannDriveStamped
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
import route_checks  # noqa: E402, I100
from route_checks import COMMAND_TOPIC, END_STOP, MODEL, OVERSHOOT, Phase, RouteChecks, \
    path_length, Sample, SETTLE_TIME, STEERING_JOINT, STRAIGHT, TURN, turned, WAIT, wrap, \
    yaw_of  # noqa: E402, I100
from sim_test_support import GROUND_TRUTH_TOPIC  # noqa: E402, I100

CHECKS = sorted(name for name in dir(RouteChecks) if name.startswith('test_4'))

# The stand-in moves at the commanded speed along its heading and turns at
# speed * sin(steering) / WHEELBASE [m], finite up to the end stops, like the
# robot's driven front axle. It steps its own sim time at SPEEDUP times real
# time.
WHEELBASE = 0.6
STEP = 0.01
SPEEDUP = 2.0
STEERING_RATE = 1.0  # rad/s, the controller at STEERING_AUTHORITY 1
COMMAND_TIMEOUT = 0.5  # s of sim time, as the controller's
# Ground truth starts here, odometry at its own origin: the checks compare
# changes only. The yaw near pi makes the route's yaw cross +-pi.
START_YAW = 3.0

# About 17 s of sim time: a straight, a turn each way at 0.3 rad (the first
# across +-pi), standing at both ends.
ROUTE = [
    (WAIT, 3.0),
    (STRAIGHT, 4.0, 1.0, 0.0),
    (TURN, 90, 1.0, 0.3),
    (TURN, 90, 1.0, -0.3),
    (WAIT, 3.0),
]
# A wall 3 m along the first straight: the chassis stops, the driven front
# axle swings to an end stop and the wheels spin on (the #22 signature).
COLLISION_ROUTE = [
    (WAIT, 3.0),
    (STRAIGHT, 6.0, 1.0, 0.0),
    (TURN, 90, 1.0, 0.3),
    (WAIT, 3.0),
]
WALL = 3.0


def stamp(seconds):
    return Time(sec=int(seconds), nanosec=int(round(seconds % 1 * 1e9)) % 1000000000)


class FakeRobot:
    """
    A kinematic stand-in for the sim on the sim's topics, in a thread.

    It takes AckermannDriveStamped on COMMAND_TOPIC and publishes /clock,
    /odom, /joint_states, /gz/imu and ground truth on GROUND_TRUTH_TOPIC.
    wall: the chassis stops at this distance along its start heading, while
    the front axle drives on towards an end stop and the odometry runs on.
    stuck: nothing moves, the odometry neither (a controller that never
    drives).
    """

    def __init__(self, wall=None, stuck=False):
        self.wall, self.stuck = wall, stuck
        self.node = rclpy.create_node('fake_robot')
        self.clock = self.node.create_publisher(Clock, '/clock', 10)
        self.odom = self.node.create_publisher(Odometry, '/odom', 50)
        self.joints = self.node.create_publisher(JointState, '/joint_states', 50)
        self.imu = self.node.create_publisher(Imu, '/gz/imu', 100)
        self.truth = self.node.create_publisher(TFMessage, GROUND_TRUTH_TOPIC, 10)
        self.node.create_subscription(AckermannDriveStamped, COMMAND_TOPIC, self.on_command, 10)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.t = 0.0
        self.command, self.command_time = (0.0, 0.0), -math.inf
        self.steering = 0.0
        self.true = [0.0, 0.0, START_YAW]
        self.odom_pose = [0.0, 0.0, 0.0]
        self.distance = 0.0
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def close(self):
        self.running = False
        self.thread.join(10.0)
        self.executor.shutdown()
        self.node.destroy_node()

    def on_command(self, message):
        self.command = (message.drive.speed, message.drive.steering_angle)
        self.command_time = self.t

    def run(self):
        next_wall = time.monotonic()
        while self.running:
            self.executor.spin_once(timeout_sec=0.0)
            self.step()
            next_wall += STEP / SPEEDUP
            time.sleep(max(0.0, next_wall - time.monotonic()))

    def step(self):
        speed, target = self.command
        if self.t - self.command_time > COMMAND_TIMEOUT:
            speed = 0.0
        blocked = self.wall is not None and self.distance >= self.wall
        if blocked and speed != 0.0:
            target = -END_STOP  # jackknifed: the front axle swings about the pivot
        change = max(-STEERING_RATE * STEP, min(STEERING_RATE * STEP, target - self.steering))
        self.steering = max(-END_STOP, min(END_STOP, self.steering + change))
        odom_speed = 0.0 if self.stuck else speed
        true_speed = 0.0 if self.stuck or blocked else speed
        odom_rate = self.integrate(self.odom_pose, odom_speed)
        true_rate = self.integrate(self.true, true_speed)
        self.distance += abs(true_speed) * STEP
        self.t += STEP
        self.publish(odom_speed, odom_rate, true_rate)

    def integrate(self, pose, speed):
        """Move pose (x, y, yaw) by one step at speed; return the yaw rate."""
        rate = speed * math.sin(self.steering) / WHEELBASE
        pose[0] += speed * math.cos(pose[2]) * STEP
        pose[1] += speed * math.sin(pose[2]) * STEP
        pose[2] = wrap(pose[2] + rate * STEP)
        return rate

    def publish(self, odom_speed, odom_rate, true_rate):
        now = stamp(self.t)
        self.clock.publish(Clock(clock=now))
        truth = TransformStamped()
        truth.header.frame_id = 'world'
        truth.child_frame_id = MODEL
        truth.transform.translation.x, truth.transform.translation.y = self.true[:2]
        truth.transform.rotation.z = math.sin(self.true[2] / 2)
        truth.transform.rotation.w = math.cos(self.true[2] / 2)
        self.truth.publish(TFMessage(transforms=[truth]))
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_footprint'
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.odom_pose[:2]
        odom.pose.pose.orientation.z = math.sin(self.odom_pose[2] / 2)
        odom.pose.pose.orientation.w = math.cos(self.odom_pose[2] / 2)
        odom.twist.twist.linear.x = odom_speed
        odom.twist.twist.angular.z = odom_rate
        self.odom.publish(odom)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = now, 'imu_link'
        imu.angular_velocity.z = true_rate
        self.imu.publish(imu)
        joints = JointState()
        joints.header.stamp = now
        joints.name, joints.position = [STEERING_JOINT], [self.steering]
        self.joints.publish(joints)


def route_case(route, free_radius=50.0):
    """Return a test case class with RouteChecks on route, like the launch tests'."""

    class Case(RouteChecks, unittest.TestCase):
        ROUTE = route

        @classmethod
        def setUpClass(cls):
            cls.node = rclpy.create_node(
                'route_checks_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
            cls.setup_route(cls.node)

        @classmethod
        def tearDownClass(cls):
            cls.node.destroy_node()

        def assert_in_free_area(self, x, y, z):
            self.assertLessEqual(math.hypot(x, y), free_radius,
                                 f'base_footprint {math.hypot(x, y):.2f} m from the start')

    return Case


def run_checks(case):
    """Run the route checks in order; return the case and {check: [failure messages]}."""
    suite = unittest.TestSuite(case(name) for name in CHECKS)
    result = unittest.TestResult()
    suite.run(result)
    failures = {}
    for test, trace in result.failures + result.errors:
        name = getattr(test, 'test_case', test)._testMethodName
        failures.setdefault(name, []).append(trace)
    return failures


@pytest.fixture(scope='module', autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def robot(request):
    robot = FakeRobot(**getattr(request, 'param', {}))
    yield robot
    robot.close()


def test_a_robot_that_tracks_passes_every_check(robot):
    case = route_case(ROUTE)

    failures = run_checks(case)

    assert failures == {}
    assert [p.completed for p in case.route_phases] == [True] * len(ROUTE)
    assert len(case.route_samples) > 500
    true_yaws = [s.true_yaw for s in case.route_samples]
    assert max(true_yaws) - min(true_yaws) > math.pi, 'the route did not cross +-pi'


@pytest.mark.parametrize('robot', [{'wall': WALL}], indirect=True)
def test_a_collision_fails_the_checks_that_tell_it_apart(robot):
    case = route_case(COLLISION_ROUTE)

    failures = run_checks(case)

    # The odometry completes the route; the chassis stays at the wall, inside
    # the free area. Everything else tells it is no runaway of the steering.
    assert set(failures) == set(CHECKS) - {'test_4a_the_route_is_driven',
                                           'test_4g_the_route_stays_in_the_worlds_free_area'}
    assert 'steering joint -1.580 rad against the command +0.000' in \
        failures['test_4b_the_steering_follows_its_command'][0]
    assert f'steering joint at -{END_STOP:.3f} rad' in \
        failures['test_4c_the_steering_never_reaches_an_end_stop'][0]
    assert any(re.search(r'phase 1 \(straight 6.0 m at 1.0 m/s, steering \+0.000\): the chassis '
                         r'moved (2\.9\d|3\.0\d) m, the odometry 6\.\d\d m \(blocked', trace)
               for trace in failures['test_4d_the_chassis_moves_as_far_as_the_odometry_says'])
    assert any('the whole route: odometry turned' in trace for trace in
               failures['test_4e_the_odometry_yaw_matches_ground_truth'])
    assert '/odom yaw rate against /gz/imu' in \
        failures['test_4f_the_odometry_yaw_rate_matches_the_true_yaw_rate'][0]
    assert 'a filter integrating /odom\'s yaw rate is' in failures[INTEGRATED][0]
    true_path = path_length([s.true_x for s in case.route_samples],
                            [s.true_y for s in case.route_samples])
    assert true_path == pytest.approx(WALL, abs=0.05)


@pytest.mark.parametrize('robot', [{'stuck': True}], indirect=True)
def test_a_robot_that_never_drives_fails_every_check_with_the_reason(robot, monkeypatch):
    # Longer than the first phase's wait, short enough to keep the test short.
    monkeypatch.setattr(route_checks, 'PHASE_SIM_TIMEOUT', 3.5)
    case = route_case(ROUTE)

    failures = run_checks(case)

    assert set(failures) == set(CHECKS)
    for name, [trace] in failures.items():
        assert re.search(r'phase 1 \(straight 4.0 m at 1.0 m/s, steering \+0.000\): not done '
                         r'after 3\.[5-9] s of sim time: odometry travelled 0.00 m', trace), name
    assert [p.completed for p in case.route_phases] == [True, False]


# The checks on hand-made samples, without a robot.
def synthetic_case(samples, odom_rates=(), true_rates=(), free_radius=50.0):
    case = route_case([], free_radius)
    case.route_problem = None
    case.route_samples = samples
    case.route_phases = [Phase(0, TURN, 90, 1.0, 0.3, 0, len(samples) - 1, True)]
    case.route_odom_rates = list(odom_rates)
    case.route_true_rates = list(true_rates)
    return case


def sample(t, command, steering=None, x=0.0, y=0.0):
    steering = command if steering is None else steering
    return Sample(t, 0, 1.0, command, steering, x, y, 0.0, x, y, 0.0, 0.0)


def steering_step(change=5.0, until=10.0):
    """Return samples at 50 Hz: command 0, then 0.3 from change on, the steering at once."""
    return [sample(t, 0.0 if t < change else 0.3) for t in np.arange(0.0, until, 0.02)]


@pytest.mark.parametrize('error_from, error_until, fails', [
    (5.0, 5.0 + SETTLE_TIME - 0.05, False),  # pilsbot/pils_control#8: while the steering moves
    (8.0, 8.5, True),  # settled
])
def test_the_yaw_rate_check_leaves_out_the_steering_settling_after_a_change(
        error_from, error_until, fails):
    stamps = np.arange(0.0, 10.0, 0.01)
    true = [(t, 0.0 if t < 5.0 else 0.5) for t in stamps]
    odom = [(t, rate + (0.75 if error_from <= t < error_until else 0.0)) for t, rate in true]
    case = synthetic_case(steering_step(), odom, true)('test_4f_the_odometry_yaw_rate_matches_'
                                                       'the_true_yaw_rate')

    if fails:
        with pytest.raises(AssertionError, match=r'/odom yaw rate against /gz/imu'):
            case.test_4f_the_odometry_yaw_rate_matches_the_true_yaw_rate()
    else:
        case.test_4f_the_odometry_yaw_rate_matches_the_true_yaw_rate()


def turn_and_back(odom_rate):
    """Return the 4h check on a 0.5 rad/s turn from 5 to 15 s, /odom at odom_rate(t, true)."""
    samples = [sample(t, 0.3 if 5.0 <= t < 15.0 else 0.0) for t in np.arange(0.0, 25.0, 0.02)]
    true = [(t, 0.5 if 5.0 <= t < 15.0 else 0.0) for t in np.arange(0.0, 25.0, 0.01)]
    odom = [(t, odom_rate(t, rate)) for t, rate in true]
    return synthetic_case(samples, odom, true)(INTEGRATED)


INTEGRATED = 'test_4h_the_integrated_odometry_yaw_rate_stays_within_its_lag'


def true_rate_at(t):
    return 0.5 if 5.0 <= t < 15.0 else 0.0


def test_the_integrated_yaw_rate_may_lag_by_the_rolling_mean():
    # pilsbot/pils_control#8: the front axle's yaw rate as a rolling mean over
    # 10 cycles of 20 ms is about 0.09 s late; entering and leaving the turn
    # cancel.
    case = turn_and_back(lambda t, rate: true_rate_at(t - 0.09))

    case.test_4h_the_integrated_odometry_yaw_rate_stays_within_its_lag()


@pytest.mark.parametrize('odom_rate, at', [
    # The steering rate's spike does not cancel: 0.75 rad/s for 0.5 s, 21 deg.
    (lambda t, rate: rate + (0.75 if 5.0 <= t < 5.5 else 0.0), 't 7.'),
    # A bias of 0.01 rad/s: 14 deg over the 25 s.
    (lambda t, rate: rate + 0.01, ''),
], ids=['spike', 'bias'])
def test_the_integrated_yaw_rate_fails_beyond_its_lag(odom_rate, at):
    case = turn_and_back(odom_rate)

    with pytest.raises(AssertionError,
                       match=r'integrating /odom.s yaw rate is .* deg off at ' + at):
        case.test_4h_the_integrated_odometry_yaw_rate_stays_within_its_lag()


@pytest.mark.parametrize('beyond, fails', [(OVERSHOOT - 0.001, False), (OVERSHOOT + 0.001, True)])
def test_the_end_stop_check_allows_overshoot_beyond_the_largest_command(beyond, fails):
    samples = steering_step()
    samples[300] = sample(samples[300].stamp, 0.3, 0.3 + beyond)
    case = synthetic_case(samples)('test_4c_the_steering_never_reaches_an_end_stop')

    if fails:
        with pytest.raises(AssertionError, match='commands up to 0.300'):
            case.test_4c_the_steering_never_reaches_an_end_stop()
    else:
        case.test_4c_the_steering_never_reaches_an_end_stop()


def test_the_steering_check_waits_for_the_settling_time_after_a_change():
    samples = steering_step()
    # Still 0.2 rad off 1.9 s after the change: allowed; 2.1 s after: not.
    samples[345] = sample(samples[345].stamp, 0.3, 0.1)
    case = synthetic_case(samples)('test_4b_the_steering_follows_its_command')
    case.test_4b_the_steering_follows_its_command()

    samples[355] = sample(samples[355].stamp, 0.3, 0.1)
    with pytest.raises(AssertionError, match=r'steering joint \+0.100 rad against the command '
                                             r'\+0.300 at 1.0 m/s at t 7.10 s'):
        case.test_4b_the_steering_follows_its_command()


def test_the_free_area_check_runs_on_every_sample():
    samples = steering_step()
    samples[400] = sample(samples[400].stamp, 0.3, x=30.0, y=40.0)
    case = synthetic_case(samples, free_radius=49.0)('test_4g_the_route_stays_in_the_worlds_'
                                                     'free_area')

    with pytest.raises(AssertionError, match='base_footprint 50.00 m from the start'):
        case.test_4g_the_route_stays_in_the_worlds_free_area()


def test_a_route_not_driven_fails_each_check_with_its_reason():
    case = synthetic_case(steering_step())
    case.route_problem = 'phase 3 (wait 2 s): not done'

    for name in CHECKS[1:]:
        with pytest.raises(AssertionError, match=r'phase 3 \(wait 2 s\): not done'):
            getattr(case(name), name)()


def test_turned_sums_the_yaw_changes_across_plus_minus_pi():
    yaws = [wrap(3.0 + 0.1 * i) for i in range(40)]  # +3.9 rad, through +-pi

    assert turned(yaws) == pytest.approx(3.9)
    assert turned(list(reversed(yaws))) == pytest.approx(-3.9)
    assert turned([1.0]) == 0.0


def test_path_length_sums_the_steps():
    assert path_length([0.0, 3.0, 3.0], [0.0, 4.0, 5.0]) == pytest.approx(6.0)
    assert path_length([1.0], [1.0]) == 0.0


def test_wrap_and_yaw_of():
    assert wrap(math.pi + 0.1) == pytest.approx(-math.pi + 0.1)
    assert wrap(-math.pi - 0.1) == pytest.approx(math.pi - 0.1)
    odom = Odometry().pose.pose.orientation
    odom.z, odom.w = math.sin(-2.5 / 2), math.cos(-2.5 / 2)
    assert yaw_of(odom) == pytest.approx(-2.5)
