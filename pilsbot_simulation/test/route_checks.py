# Drives a route with steering changes at speed and checks the passive
# steering and the odometry against Gazebo's ground truth. Shared by
# test_sim_drive.launch.py (flat) and test_sim_citysim.launch.py
# (citysim_block), like gnss_imu_checks.py.
#
# pilsbot/pilsbot_simulation#22: in the M3 spike the steering "ran away" to
# its end stop after steering changes at speed. It was the robot driving into
# the flat world's camera boxes: the blocked chassis stops dead, the driven
# front axle jackknifes about the pivot to the end stop, the wheels spin on
# and the odometry runs away by hundreds of degrees. Without an obstacle the
# same commands track within a few milliradians. The checks below catch
# a runaway, a collision and wheel slip apart: steering against its command,
# end stops, the chassis' true path against the odometry's, the odometry's
# yaw against ground truth and its yaw rate against Gazebo's noise-free IMU,
# and the route's ground truth against the world's free area; and what a
# filter that integrates the odometry's yaw rate makes of it.
#
# The test class supplies ROUTE (phases below), calls setup_route(node) in
# setUpClass (the node uses sim time; sim_test_support.ground_truth_bridge in
# the launch) and implements assert_in_free_area(x, y, z) for its world.
from collections import namedtuple
import math
import time

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from sensor_msgs.msg import Imu, JointState

from sim_test_support import GROUND_TRUTH_TOPIC, GroundTruth

MODEL = 'pilsbot'
COMMAND_TOPIC = '/pilsbot_velocity_controller/cmd_vel'
STEERING_JOINT = 'steering_axle_joint'
STEERING_AUTHORITY = 1.0
# The steering joint's mechanical limit (the robot profile's steering.limit)
# and the controller's soft limit (acker_diff_controller.yaml angle.z.max_angle).
END_STOP = 1.58
SOFT_LIMIT = 1.45

# A route is a list of phases, driven in order:
#   ('wait', seconds of sim time)                       speed 0, steering 0
#   ('straight', metres of odometry, speed, steering)   steering 0 for straight
#   ('turn', degrees of odometry yaw, speed, steering)  either direction
# The odometry ends a phase, as a driver would; ground truth checks it.
WAIT, STRAIGHT, TURN = 'wait', 'straight', 'turn'

# Measured on the flat world without obstacles (pilsbot/pilsbot_simulation#22),
# steering commands up to 0.3 rad: from 2 s after a step of up to 0.6 rad at
# 0.4 to 1.5 m/s the steering stays within 0.007 rad of its command (a
# reversal from -0.3 to +0.3 at 0.4 m/s is still 0.014 rad off after 1.5 s),
# and it overshoots by at most 0.007 rad.
SETTLE_TIME = 2.0
STEERING_TOLERANCE = 0.02
OVERSHOOT = 0.05
# The true path per phase against the odometry's: ground truth is stamped on
# arrival, a few hundredths of a second off at the phase boundaries. Measured
# at most 0.03 m.
DISTANCE_TOLERANCE = 0.15
DISTANCE_TOLERANCE_SHARE = 0.03
# Odometry yaw against ground truth per phase (stamping again; measured at most
# 2.1 deg, in a 45 deg turn out of a reversal at 0.8 m/s in citysim_block),
# and over the whole route from standstill to standstill against the yaw
# ground truth turned through, either way: the odometry loses up to a degree
# in each reversal at speed (measured 2.2 deg over the flat route's 680 deg,
# 3.4 deg over the citysim route's 445 deg). A runaway or a collision costs
# hundreds of degrees.
PHASE_YAW_TOLERANCE = math.radians(3.0)
PHASE_YAW_TOLERANCE_SHARE = 0.03
ROUTE_YAW_TOLERANCE = math.radians(1.0)
ROUTE_YAW_TOLERANCE_SHARE = 0.01
# /odom's yaw rate against /gz/imu (Gazebo's IMU on imu_link, noise-free),
# matched by stamp, from SETTLE_TIME after each steering change on: measured
# rms 0.0075 rad/s, at most 0.029 on both routes (the M3 spike's values; the
# localisation fuses it with sigma 0.01, acker_diff_controller.yaml). While
# the steering moves, /odom's yaw rate is off by up to the steering rate
# (0.75 rad/s, rms 0.24 in the first 0.5 s after a step): the controller adds
# the steering angle's rate at once, but the front axle's from the wheels as
# a rolling mean over 10 cycles (pilsbot/pils_control#8). The pose is not
# affected (test_4e).
YAW_RATE_RMS_TOLERANCE = 0.015
YAW_RATE_MAX_TOLERANCE = 0.06
# A filter that fuses /odom's yaw rate integrates it, spikes and all. The
# rolling mean only delays the front axle's part, by about 0.09 s (10 cycles
# of 20 ms), so the integral is off by about that delay times the change of
# the chassis' yaw rate, and a turn's entry and exit cancel
# (pilsbot/pils_control#8). Checked from SETTLE_TIME after each steering
# change on: the integral against ground truth within YAW_RATE_LAG times the
# true yaw rate, plus the route's yaw tolerance (test_4e) for the yaw turned
# through so far. Measured: a lag of 0.09-0.12 s for each change of 0.2 rad/s
# or more, up to 4.8 deg for one change (the reversal -0.3 -> +0.3 at 0.8 m/s,
# 0.68 rad/s), at most 2.9 / 2.4 deg once settled and -1.1 / +0.2 deg at the
# end of the flat / citysim_block route; at most 0.58 of the allowance.
YAW_RATE_LAG = 0.2

# Limits per phase: sim time (a stuck robot never completes a phase), and
# wall-clock time (a stalled sim).
PHASE_SIM_TIMEOUT = 60.0
PHASE_WALL_TIMEOUT = 300.0
# Commands go out at 20 Hz of sim time; the controller times out after 0.5 s.
COMMAND_PERIOD = 0.05

Sample = namedtuple('Sample', 'stamp phase speed command steering odom_x odom_y odom_yaw '
                              'true_x true_y true_z true_yaw')
Phase = namedtuple('Phase', 'index kind amount speed steering first last completed')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp_of(message):
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def turned(yaws):
    """Sum of the yaw changes along a sequence of yaws [rad], across +-pi."""
    return float(np.sum(wrap(np.diff(yaws)))) if len(yaws) > 1 else 0.0


def path_length(xs, ys):
    return float(np.sum(np.hypot(np.diff(xs), np.diff(ys)))) if len(xs) > 1 else 0.0


def describe(phase):
    if phase.kind == WAIT:
        return f'phase {phase.index} (wait {phase.amount} s)'
    unit = 'deg' if phase.kind == TURN else 'm'
    return (f'phase {phase.index} ({phase.kind} {phase.amount} {unit} at {phase.speed} m/s, '
            f'steering {phase.steering:+.3f})')


class RouteChecks:
    """Mixin: ROUTE, setup_route(node) in setUpClass, assert_in_free_area(x, y, z)."""

    ROUTE = []

    @classmethod
    def setup_route(cls, node):
        cls.route_node = node
        cls.route_odom = None
        cls.route_samples = []
        cls.route_phases = []
        cls.route_odom_rates = []
        cls.route_true_rates = []
        cls.route_problem = 'the route was not driven'
        cls.route_command = (0.0, 0.0)
        cls.route_phase = -1
        if getattr(cls, 'ground_truth', None) is None:
            cls.ground_truth = GroundTruth(node)
        cls.route_publisher = node.create_publisher(AckermannDriveStamped, COMMAND_TOPIC, 10)
        node.create_subscription(Odometry, '/odom', cls.on_route_odom, 50)
        node.create_subscription(JointState, '/joint_states', cls.on_route_joint_states, 50)
        # Reliable, depth 100: no message lost at 100 Hz.
        node.create_subscription(Imu, '/gz/imu', cls.on_route_imu, 100)

    @classmethod
    def on_route_odom(cls, message):
        cls.route_odom = message
        if cls.route_phase >= 0:
            cls.route_odom_rates.append((stamp_of(message), message.twist.twist.angular.z))

    @classmethod
    def on_route_imu(cls, message):
        if cls.route_phase >= 0:
            cls.route_true_rates.append((stamp_of(message), message.angular_velocity.z))

    @classmethod
    def on_route_joint_states(cls, message):
        truth = cls.ground_truth.latest(MODEL)
        if cls.route_phase < 0 or STEERING_JOINT not in message.name or \
                cls.route_odom is None or truth is None:
            return
        pose = cls.route_odom.pose.pose
        t, r = truth.transform.translation, truth.transform.rotation
        cls.route_samples.append(Sample(
            stamp_of(message), cls.route_phase, cls.route_command[0], cls.route_command[1],
            message.position[message.name.index(STEERING_JOINT)],
            pose.position.x, pose.position.y, yaw_of(pose.orientation),
            t.x, t.y, t.z, yaw_of(r)))

    def route_now(self):
        return self.route_node.get_clock().now().nanoseconds * 1e-9

    def send_route_command(self, speed, steering):
        type(self).route_command = (speed, steering)
        message = AckermannDriveStamped()
        message.header.stamp = self.route_node.get_clock().now().to_msg()
        message.drive.speed = float(speed)
        message.drive.steering_angle = float(steering)
        message.drive.steering_angle_velocity = STEERING_AUTHORITY
        self.route_publisher.publish(message)

    def route_odom_pose(self):
        pose = self.route_odom.pose.pose
        return pose.position.x, pose.position.y, yaw_of(pose.orientation)

    def drive_phase(self, index, phase):
        """Drive one phase; return None, or why it did not complete."""
        kind, amount = phase[0], phase[1]
        speed, steering = (phase[2], phase[3]) if kind != WAIT else (0.0, 0.0)
        cls = type(self)
        cls.route_phase = index
        first = len(cls.route_samples)
        last_x, last_y, last_yaw = self.route_odom_pose()
        travelled = yawed = 0.0
        start = self.route_now()
        last_command = -math.inf
        deadline = time.monotonic() + PHASE_WALL_TIMEOUT
        problem = None
        while True:
            now = self.route_now()
            x, y, yaw = self.route_odom_pose()
            travelled += math.hypot(x - last_x, y - last_y)
            yawed += wrap(yaw - last_yaw)
            last_x, last_y, last_yaw = x, y, yaw
            if kind == WAIT and now - start >= amount:
                break
            if kind == STRAIGHT and travelled >= amount:
                break
            if kind == TURN and abs(math.degrees(yawed)) >= abs(amount):
                break
            if now - start > PHASE_SIM_TIMEOUT or time.monotonic() > deadline:
                problem = (f'not done after {now - start:.1f} s of sim time: odometry '
                           f'travelled {travelled:.2f} m and turned {math.degrees(yawed):.1f} deg')
                break
            if now - last_command >= COMMAND_PERIOD or now < last_command:
                self.send_route_command(speed, steering)
                last_command = now
            rclpy.spin_once(self.route_node, timeout_sec=0.02)
        cls.route_phases.append(Phase(index, kind, amount, speed, steering, first,
                                      len(cls.route_samples) - 1, problem is None))
        return problem

    def phase_samples(self, phase):
        return self.route_samples[phase.first:phase.last + 1]

    def assert_route_driven(self):
        """Fail unless the route was driven to its end (test_4a)."""
        if type(self).route_problem is not None:
            self.fail(type(self).route_problem)

    def test_4a_the_route_is_driven(self):
        cls = type(self)
        self.assertTrue(self.route_spin_until(
            lambda: cls.route_odom is not None and
            cls.ground_truth.latest(MODEL) is not None, 60.0),
            f'no /odom, or no ground truth of {MODEL} on {GROUND_TRUTH_TOPIC}')
        problem = None
        try:
            for index, phase in enumerate(self.ROUTE):
                problem = self.drive_phase(index, phase)
                if problem is not None:
                    problem = f'{describe(cls.route_phases[-1])}: {problem}'
                    break
        finally:
            for _ in range(20):
                self.send_route_command(0.0, 0.0)
                rclpy.spin_once(self.route_node, timeout_sec=0.05)
            cls.route_phase = -1
        if problem is None and len(cls.route_samples) < 10:
            problem = f'only {len(cls.route_samples)} samples recorded along the route'
        cls.route_problem = problem
        self.assert_route_driven()

    def route_spin_until(self, condition, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.route_node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def test_4b_the_steering_follows_its_command(self):
        self.assert_route_driven()
        worst, changed, command = None, None, None
        for sample in self.route_samples:
            if sample.command != command:
                changed, command = sample.stamp, sample.command
            if sample.stamp - changed < SETTLE_TIME:
                continue
            error = abs(sample.steering - sample.command)
            if worst is None or error > worst[0]:
                worst = (error, sample)
        self.assertIsNotNone(worst, f'no sample {SETTLE_TIME} s after a steering change')
        error, sample = worst
        phase = self.route_phases[sample.phase]
        self.assertLessEqual(
            error, STEERING_TOLERANCE,
            f'{describe(phase)}: steering joint {sample.steering:+.3f} rad against the command '
            f'{sample.command:+.3f} at {sample.speed} m/s at t {sample.stamp:.2f} s, '
            f'{SETTLE_TIME} s or more after the last steering change')

    def test_4c_the_steering_never_reaches_an_end_stop(self):
        self.assert_route_driven()
        largest_command = max(abs(s.command) for s in self.route_samples)
        sample = max(self.route_samples, key=lambda s: abs(s.steering))
        limit = min(largest_command + OVERSHOOT, SOFT_LIMIT)
        self.assertLessEqual(
            abs(sample.steering), limit,
            f'{describe(self.route_phases[sample.phase])}: steering joint at '
            f'{sample.steering:+.3f} rad at t {sample.stamp:.2f} s, commands up to '
            f'{largest_command:.3f} (end stops at +-{END_STOP})')

    def test_4d_the_chassis_moves_as_far_as_the_odometry_says(self):
        # A collision stops the chassis while the odometry runs on.
        self.assert_route_driven()
        for phase in self.route_phases:
            samples = self.phase_samples(phase)
            odom = path_length([s.odom_x for s in samples], [s.odom_y for s in samples])
            true = path_length([s.true_x for s in samples], [s.true_y for s in samples])
            with self.subTest(phase=phase.index):
                self.assertAlmostEqual(
                    true, odom, delta=DISTANCE_TOLERANCE + DISTANCE_TOLERANCE_SHARE * odom,
                    msg=f'{describe(phase)}: the chassis moved {true:.2f} m, the odometry '
                        f'{odom:.2f} m (blocked or slipping?)')

    def test_4e_the_odometry_yaw_matches_ground_truth(self):
        self.assert_route_driven()
        for phase in self.route_phases:
            samples = self.phase_samples(phase)
            odom = turned([s.odom_yaw for s in samples])
            true = turned([s.true_yaw for s in samples])
            with self.subTest(phase=phase.index):
                self.assertAlmostEqual(
                    odom, true,
                    delta=PHASE_YAW_TOLERANCE + PHASE_YAW_TOLERANCE_SHARE * abs(true),
                    msg=f'{describe(phase)}: odometry turned {math.degrees(odom):+.1f} deg, '
                        f'ground truth {math.degrees(true):+.1f} deg')
        true_yaws = [s.true_yaw for s in self.route_samples]
        odom = turned([s.odom_yaw for s in self.route_samples])
        true = turned(true_yaws)
        through = float(np.sum(np.abs(wrap(np.diff(true_yaws)))))
        self.assertAlmostEqual(
            odom, true, delta=ROUTE_YAW_TOLERANCE + ROUTE_YAW_TOLERANCE_SHARE * through,
            msg=f'the whole route: odometry turned {math.degrees(odom):+.1f} deg, ground truth '
                f'{math.degrees(true):+.1f} deg (through {math.degrees(through):.0f} deg)')

    def steering_changes(self):
        """Stamps [s] at which the steering command changed, the route's start first."""
        changes, command = [], None
        for sample in self.route_samples:
            if sample.command != command:
                changes.append(sample.stamp)
                command = sample.command
        return np.array(changes)

    def test_4f_the_odometry_yaw_rate_matches_the_true_yaw_rate(self):
        self.assert_route_driven()
        true = np.array(sorted(self.route_true_rates))
        odom = np.array(self.route_odom_rates)
        self.assertGreater(len(true), 100, 'too few messages on /gz/imu')
        self.assertGreater(len(odom), 100, 'too few messages on /odom')
        changes = self.steering_changes()
        last = np.maximum(np.searchsorted(changes, odom[:, 0], side='right') - 1, 0)
        settled = odom[:, 0] - changes[last] >= SETTLE_TIME
        inside = (odom[:, 0] >= true[0, 0]) & (odom[:, 0] <= true[-1, 0])
        odom = odom[inside & settled]
        self.assertGreater(len(odom), 100, f'too few /odom messages {SETTLE_TIME} s after a '
                                           'steering change')
        errors = odom[:, 1] - np.interp(odom[:, 0], true[:, 0], true[:, 1])
        rms = float(np.sqrt(np.mean(errors ** 2)))
        worst = int(np.argmax(np.abs(errors)))
        self.assertLessEqual(rms, YAW_RATE_RMS_TOLERANCE,
                             f'/odom yaw rate against /gz/imu: rms {rms:.4f} rad/s, '
                             f'{SETTLE_TIME} s or more after a steering change')
        self.assertLessEqual(abs(errors[worst]), YAW_RATE_MAX_TOLERANCE,
                             f'/odom yaw rate against /gz/imu: {errors[worst]:+.3f} rad/s at '
                             f't {odom[worst, 0]:.2f} s, {SETTLE_TIME} s or more after a steering '
                             'change')

    def test_4g_the_route_stays_in_the_worlds_free_area(self):
        self.assert_route_driven()
        for sample in self.route_samples:
            self.assert_in_free_area(sample.true_x, sample.true_y, sample.true_z)

    def test_4h_the_integrated_odometry_yaw_rate_stays_within_its_lag(self):
        self.assert_route_driven()
        true = np.array(sorted(self.route_true_rates))
        odom = np.array(sorted(self.route_odom_rates))
        self.assertGreater(len(true), 100, 'too few messages on /gz/imu')
        odom = odom[(odom[:, 0] >= true[0, 0]) & (odom[:, 0] <= true[-1, 0])]
        self.assertGreater(len(odom), 100, 'too few messages on /odom')
        stamps = odom[:, 0]
        true_at = np.interp(stamps, true[:, 0], true[:, 1])
        dt = np.diff(stamps)
        # Trapezoids between the /odom messages.
        error = np.concatenate([[0.0], np.cumsum((odom[1:, 1] - true_at[1:] +
                                                  odom[:-1, 1] - true_at[:-1]) / 2 * dt)])
        through = np.concatenate([[0.0], np.cumsum((np.abs(true_at[1:]) +
                                                    np.abs(true_at[:-1])) / 2 * dt)])
        floor = ROUTE_YAW_TOLERANCE + ROUTE_YAW_TOLERANCE_SHARE * through
        allowed = YAW_RATE_LAG * np.abs(true_at) + floor
        changes = self.steering_changes()
        last = np.maximum(np.searchsorted(changes, stamps, side='right') - 1, 0)
        settled = stamps - changes[last] >= SETTLE_TIME
        beyond = np.flatnonzero(settled & (np.abs(error) > allowed))
        if len(beyond):
            first = beyond[0]
            self.fail(f'a filter integrating /odom\'s yaw rate is '
                      f'{math.degrees(error[first]):+.1f} deg off at t {stamps[first]:.2f} s '
                      f'(at most {math.degrees(np.max(np.abs(error[settled]))):.1f}), the true '
                      f'yaw rate {true_at[first]:+.3f} rad/s: more than {YAW_RATE_LAG} s of lag '
                      f'and {math.degrees(floor[first]):.1f} deg allow')
