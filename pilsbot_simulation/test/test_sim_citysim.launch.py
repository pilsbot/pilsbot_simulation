# Headless end-to-end test of world:=citysim_block: the robot spawns on the
# road at its default pose, the controllers come up, and it drives along the
# road on the street, without falling through it or leaving its lane. Before
# that, while the robot stands at its spawn point, the GNSS and IMU checks of
# test_sim_gnss_imu.launch.py (gnss_imu_checks.py) run here too. Then it
# drives a route with steering changes at speed on the streets, through the
# spike's left turn into the north-south street (route_checks.py,
# pilsbot/pilsbot_simulation#22; test_sim_drive.launch.py drives one on the
# flat world). Ground truth comes from the bridged dynamic_pose/info
# (sim_test_support.GroundTruth), never a blocking `ign model -p`
# (pilsbot/pilsbot_simulation#15).
#
# Opt-in: it runs only with PILSBOT_CITYSIM_TESTS=1. citysim's Fuel models
# must be in the Fuel cache (~/.ignition/fuel) or downloadable (about 110 MB,
# two minutes on first launch), and the world takes a while to load, so the
# default test run leaves it out. cameras:=false, so nothing renders. Also
# skipped like test_sim_drive.launch.py (sim_test_support.py); label
# "citysim": `colcon test --ctest-args -L citysim` runs it alone.
import math
import os
from pathlib import Path
import sys
import time
import unittest

from ackermann_msgs.msg import AckermannDriveStamped
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.parameter import Parameter

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gnss_imu_checks import GnssImuChecks  # noqa: E402, I100
from route_checks import RouteChecks, STRAIGHT, TURN, WAIT, yaw_of  # noqa: E402, I100
from sim_test_support import gazebo_unavailable, ground_truth_bridge, NothingLeftBehind, \
    partition_actions, ROBOT_RADIUS, sim_launch_file  # noqa: E402, I100


def citysim_unavailable():
    """Why the citysim test does not run, or None."""
    if os.environ.get('PILSBOT_CITYSIM_TESTS', '') in ('', '0'):
        return 'opt-in: set PILSBOT_CITYSIM_TESTS=1 (needs the citysim Fuel models)'
    return gazebo_unavailable()


CONTROLLERS = {'joint_state_publisher', 'pilsbot_velocity_controller'}
COMMAND_TOPIC = '/pilsbot_velocity_controller/cmd_vel'
# sim.launch.py's default spawn point in citysim: road_x_3, right lane,
# heading +x. Street level 5.01 m (citysim's README).
SPAWN_X, SPAWN_Y = -35.0, -1.8
STREET_LEVEL = 5.01
DISTANCE = 1.0
MODEL = 'pilsbot'

# The street between the sidewalks (citysim_block's sidewalk models): the
# main road along x and the north-south street that crosses it east of the
# spawn point (x0, x1, y0, y1). The block world ends at y = 30.
STREETS = [(-41.3, 41.3, -3.7, 3.7), (-18.7, -11.3, -3.7, 30.0)]

# From where test_3 leaves the robot (about 1.4 m east of the spawn point, in
# the right lane). On the main road, a reversal from -0.3 to +0.3 at 0.8 m/s
# and one from -0.15 to +0.15 at 1 m/s, then the spike's left turn into the
# north-south street (block0: -0.111 at 1 m/s), and +0.3 -> 0 there. Planned
# with a kinematic model and driven in the sim: base_footprint stays 0.7 m or
# more inside STREETS shrunk by the robot's radius.
ROUTE = [
    (WAIT, 3.0),
    (STRAIGHT, 1.5, 1.0, 0.0),
    (TURN, 45, 0.8, -0.3),  # #22: -0.3 at 0.8 m/s
    (TURN, 90, 0.8, 0.3),
    (TURN, 45, 0.8, -0.3),
    (TURN, 15, 1.0, -0.15),  # #22: -0.15 at 1 m/s
    (TURN, 30, 1.0, 0.15),
    (TURN, 15, 1.0, -0.15),
    (TURN, 90, 1.0, -0.111),  # #22: 0 -> -0.111 at 1 m/s; north from here
    (STRAIGHT, 2.0, 1.0, 0.0),
    (STRAIGHT, 1.0, 0.4, 0.0),
    (TURN, 20, 0.4, -0.3),
    (STRAIGHT, 1.0, 0.4, 0.0),
    (TURN, 20, 0.4, 0.3),
    (STRAIGHT, 2.0, 0.4, 0.0),  # #22: +0.3 -> 0 at 0.4 m/s
    (WAIT, 4.0),
]

# Wall-clock limits: the world loads in about 20 s with a warm Fuel cache,
# minutes with a cold one; the sim runs well below real time.
ACTIVE_TIMEOUT = 600.0
MOTION_TIMEOUT = 300.0
# Ground truth arrives at the scene broadcaster's 60 Hz of sim time.
FRESH_TIMEOUT = 10.0


@unittest.skipIf(citysim_unavailable() is not None, citysim_unavailable())
@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription(partition_actions() + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim_launch_file())),
            launch_arguments={'world': 'citysim_block', 'gui': 'false',
                              'foxglove': 'false', 'cameras': 'false'}.items()),
        ground_truth_bridge('citysim_block'),
        launch_testing.actions.ReadyToTest(),
    ])


class TestSimCitysim(GnssImuChecks, RouteChecks, unittest.TestCase):
    """Runs in name order: GNSS and IMU, the controllers come up, on the road, drive, route."""

    ROUTE = ROUTE

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(
            'sim_citysim_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.odom = None
        cls.node.create_subscription(Odometry, '/odom', cls.on_odom, 10)
        cls.command = cls.node.create_publisher(AckermannDriveStamped, COMMAND_TOPIC, 10)
        cls.list_controllers = cls.node.create_client(
            ListControllers, '/controller_manager/list_controllers')
        cls.setup_gnss_imu(cls.node)
        cls.setup_route(cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def on_odom(cls, message):
        cls.odom = message

    def spin_until(self, condition, timeout, every=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if every is not None:
                every()
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def drive(self, speed):
        message = AckermannDriveStamped()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.drive.speed = speed
        message.drive.steering_angle_velocity = 1.0
        self.command.publish(message)

    def active_controllers(self):
        if not self.list_controllers.wait_for_service(timeout_sec=1.0):
            return set()
        future = self.list_controllers.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        if future.result() is None:
            return set()
        return {c.name for c in future.result().controller if c.state == 'active'}

    def model_pose(self):
        """(x, y, z, yaw) of the robot in the world, from ground truth."""
        self.assertTrue(self.spin_until(lambda: self.ground_truth.latest(MODEL) is not None, 30.0),
                        f'no ground truth of {MODEL}')
        # The truth of the moment, not one from before a stop: two more
        # messages, so that one was sent after this call.
        received = self.ground_truth.received
        self.assertTrue(
            self.spin_until(lambda: self.ground_truth.received > received + 1, FRESH_TIMEOUT),
            f'no fresh ground truth of {MODEL} within {FRESH_TIMEOUT} s: '
            f'{self.ground_truth.received - received} message(s) since the last')
        pose = self.ground_truth.latest(MODEL).transform
        t = pose.translation
        return t.x, t.y, t.z, yaw_of(pose.rotation)

    def assert_in_free_area(self, x, y, z):
        self.assertTrue(
            any(x0 + ROBOT_RADIUS <= x <= x1 - ROBOT_RADIUS and
                y0 + ROBOT_RADIUS <= y <= y1 - ROBOT_RADIUS for x0, x1, y0, y1 in STREETS),
            f'base_footprint at ({x:.2f}, {y:.2f}): the robot reaches beyond the street')
        self.assertAlmostEqual(z, STREET_LEVEL, delta=0.05,
                               msg=f'base_footprint at z {z:.3f}, not on the street')

    def assert_on_the_road(self, pose, x_min, x_max):
        x, y, z, yaw = pose
        self.assertTrue(x_min <= x <= x_max, f'x {x:.3f} not in [{x_min}, {x_max}]')
        self.assertAlmostEqual(y, SPAWN_Y, delta=0.2, msg=f'left the lane: y {y:.3f}')
        self.assertAlmostEqual(z, STREET_LEVEL, delta=0.05, msg=f'not on the street: z {z:.3f}')
        self.assertAlmostEqual(yaw, 0.0, delta=0.1, msg=f'heading {yaw:.3f} rad')

    def test_1_both_controllers_become_active(self):
        active = set()

        def all_active():
            nonlocal active
            active = self.active_controllers()
            return CONTROLLERS <= active

        self.assertTrue(self.spin_until(all_active, ACTIVE_TIMEOUT),
                        f'active after {ACTIVE_TIMEOUT} s: {sorted(active)}')

    def test_2_the_robot_stands_on_the_road_at_the_spawn_point(self):
        self.assert_on_the_road(self.model_pose(), SPAWN_X - 0.1, SPAWN_X + 0.1)

    def test_3_it_drives_along_the_road(self):
        self.assertTrue(self.spin_until(lambda: self.odom is not None, 30.0), 'no /odom')
        start = self.odom.pose.pose.position

        def travelled():
            position = self.odom.pose.pose.position
            return math.hypot(position.x - start.x, position.y - start.y)

        try:
            reached = self.spin_until(lambda: travelled() > DISTANCE, MOTION_TIMEOUT,
                                      every=lambda: self.drive(0.5))
        finally:
            for _ in range(20):
                self.drive(0.0)
                rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertTrue(reached, f'odom travelled {travelled():.3f} m')
        self.assert_on_the_road(self.model_pose(),
                                SPAWN_X + 0.5 * DISTANCE, SPAWN_X + 2.0 * DISTANCE)


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):
    pass
