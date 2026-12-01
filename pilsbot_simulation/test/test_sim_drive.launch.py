# Headless end-to-end test: sim.launch.py gui:=false starts Gazebo Fortress
# with the robot stack, the spawners and the hardware activator bring both
# controllers up, and the robot drives and steers. Then it drives a route
# with steering changes at speed, among them the commands that "ran away" in
# the M3 spike (pilsbot/pilsbot_simulation#22): the steering follows its
# command, the chassis its odometry, and the route stays in the flat world's
# free area (route_checks.py; test_sim_citysim.launch.py drives one on the
# street).
#
# Runs with cameras:=false: nothing renders, so the sim runs faster.
#
# Needs Gazebo Fortress (ign), ros_gz and gz_ros2_control and takes a few
# minutes. It is skipped where Gazebo is missing, or with
# PILSBOT_SKIP_GAZEBO_TESTS=1; `colcon test --ctest-args -LE gazebo` leaves it
# out as well.
#
# The controller's odometry starts at the front pivot (pils_control), not at
# base_footprint's spawn pose, so motion is checked relative to the first odom
# message. Steering stays at 0.4 rad: starting or stopping at 1 rad or more
# makes the sim's wheels slip (pilsbot/pilsbot_simulation#1). The route's
# steering commands stay within 0.3 rad for the same reason.
import math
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
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from route_checks import RouteChecks, STRAIGHT, TURN, WAIT  # noqa: E402, I100
from sim_test_support import FLAT_CLEAR_RADIUS, gazebo_unavailable, ground_truth_bridge, \
    NothingLeftBehind, partition_actions, ROBOT_RADIUS, sim_launch_file  # noqa: E402, I100

CONTROLLERS = {'joint_state_publisher', 'pilsbot_velocity_controller'}
COMMAND_TOPIC = '/pilsbot_velocity_controller/cmd_vel'
STEERING_JOINT = 'steering_axle_joint'
# The gamepad's steering authority (teleop_acker_joy): the controller's
# steering loop is passive at 0.
STEERING_AUTHORITY = 1.0

# Wall-clock limits. The sim runs at 0.2-0.6 of real time; the activator's
# period counts in sim time.
ACTIVE_TIMEOUT = 300.0
MOTION_TIMEOUT = 180.0

# sim.launch.py's spawn point on the flat world (FLAT_SPAWN), and the ground's
# height there.
SPAWN_X, SPAWN_Y = 0.0, 0.0
GROUND_LEVEL = 0.0

# From where test_3 leaves the robot (about 0.5 m ahead of the spawn point,
# heading +x). The spike's failing commands (#22) at their speeds, steering
# changes at 1 and 1.5 m/s both ways, and a reversal from -0.3 to +0.3 at
# speed. The first turn comes where the spike's did, after 10 m: there the
# flat world had its camera box until #22. Driven, base_footprint stays
# within 17.3 m of the spawn point (test_4g allows 18.95).
ROUTE = [
    (WAIT, 3.0),
    (STRAIGHT, 10.0, 1.0, 0.0),
    (TURN, 90, 0.8, -0.3),  # #22: -0.3 at 0.8 m/s, out of a straight at 1 m/s
    (TURN, 90, 1.0, -0.15),  # #22: -0.15 at 1 m/s, here out of -0.3 at 0.8
    (STRAIGHT, 2.0, 1.0, 0.0),
    (TURN, 20, 1.0, 0.15),
    (TURN, 40, 1.0, -0.15),
    (TURN, 20, 1.0, 0.15),
    (TURN, 30, 0.8, 0.3),
    (TURN, 60, 0.8, -0.3),
    (TURN, 30, 0.8, 0.3),
    (STRAIGHT, 3.0, 1.0, 0.0),
    (TURN, 90, 1.0, -0.111),  # #22: 0 -> -0.111 at 1 m/s on flat ground
    (STRAIGHT, 2.0, 1.0, 0.0),
    (TURN, 90, 0.4, -0.3),
    (TURN, 30, 0.4, 0.3),
    (STRAIGHT, 3.0, 0.4, 0.0),  # #22: +0.3 -> 0 at 0.4 m/s
    (STRAIGHT, 5.0, 1.5, 0.0),  # the controller's top speed
    (TURN, 15, 1.5, -0.111),
    (TURN, 30, 1.5, 0.111),
    (TURN, 15, 1.5, -0.111),
    (WAIT, 6.0),
]


@unittest.skipIf(gazebo_unavailable() is not None, gazebo_unavailable())
@pytest.mark.launch_test
def generate_test_description():
    return LaunchDescription(partition_actions() + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim_launch_file())),
            launch_arguments={'gui': 'false', 'foxglove': 'false',
                              'cameras': 'false'}.items()),
        ground_truth_bridge('flat'),
        launch_testing.actions.ReadyToTest(),
    ])


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TestSimDrive(RouteChecks, unittest.TestCase):
    """Runs in name order: the controllers come up, drive, steer, then the route."""

    ROUTE = ROUTE

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(
            'sim_drive_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.odom = None
        cls.steering = None
        cls.odom_tf = False
        cls.node.create_subscription(Odometry, '/odom', cls.on_odom, 10)
        cls.node.create_subscription(JointState, '/joint_states', cls.on_joint_states, 10)
        cls.node.create_subscription(TFMessage, '/tf', cls.on_tf, 10)
        cls.command = cls.node.create_publisher(AckermannDriveStamped, COMMAND_TOPIC, 10)
        cls.list_controllers = cls.node.create_client(
            ListControllers, '/controller_manager/list_controllers')
        cls.setup_route(cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def on_odom(cls, message):
        cls.odom = message

    @classmethod
    def on_joint_states(cls, message):
        if STEERING_JOINT in message.name:
            cls.steering = message.position[message.name.index(STEERING_JOINT)]

    @classmethod
    def on_tf(cls, message):
        cls.odom_tf |= any(t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint'
                           for t in message.transforms)

    def assert_in_free_area(self, x, y, z):
        distance = math.hypot(x - SPAWN_X, y - SPAWN_Y)
        self.assertLessEqual(
            distance, FLAT_CLEAR_RADIUS - ROBOT_RADIUS,
            f'base_footprint {distance:.2f} m from the spawn point: the robot leaves the flat '
            f"world's free area ({FLAT_CLEAR_RADIUS} m, worlds/flat.sdf)")
        self.assertAlmostEqual(z, GROUND_LEVEL, delta=0.05,
                               msg=f'base_footprint at z {z:.3f}, not on the ground')

    def spin_until(self, condition, timeout, every=None):
        """Spin until condition() is true; call every() about 20 times a second."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if every is not None:
                every()
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if condition():
                return True
        return False

    def drive(self, speed, steering_angle):
        message = AckermannDriveStamped()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.drive.speed = speed
        message.drive.steering_angle = steering_angle
        message.drive.steering_angle_velocity = STEERING_AUTHORITY
        self.command.publish(message)

    def stop(self):
        for _ in range(20):
            self.drive(0.0, 0.0)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def active_controllers(self):
        if not self.list_controllers.wait_for_service(timeout_sec=1.0):
            return set()
        future = self.list_controllers.call_async(ListControllers.Request())
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        if future.result() is None:
            return set()
        return {c.name for c in future.result().controller if c.state == 'active'}

    def test_1_both_controllers_become_active(self):
        active = set()

        def all_active():
            nonlocal active
            active = self.active_controllers()
            return CONTROLLERS <= active

        self.assertTrue(self.spin_until(all_active, ACTIVE_TIMEOUT),
                        f'active after {ACTIVE_TIMEOUT} s: {sorted(active)}')

    def test_2_a_forward_command_moves_odom_forward(self):
        self.assertTrue(self.spin_until(lambda: self.odom is not None, 30.0), 'no /odom')
        self.assertEqual(self.odom.header.frame_id, 'odom')
        self.assertEqual(self.odom.child_frame_id, 'base_footprint')
        start = self.odom.pose.pose
        heading = yaw_of(start.orientation)

        def moved():
            position = self.odom.pose.pose.position
            dx, dy = position.x - start.position.x, position.y - start.position.y
            return (dx * math.cos(heading) + dy * math.sin(heading),
                    -dx * math.sin(heading) + dy * math.cos(heading))

        try:
            reached = self.spin_until(lambda: moved()[0] > 0.5, MOTION_TIMEOUT,
                                      every=lambda: self.drive(0.4, 0.0))
        finally:
            self.stop()
        forward, sideways = moved()
        self.assertTrue(reached, f'odom moved {forward:.3f} m forward')
        self.assertLess(abs(sideways), 0.15, f'odom moved {sideways:.3f} m sideways')
        self.assertTrue(self.odom_tf, 'no odom -> base_footprint on /tf')

    def test_3_a_steering_command_turns_the_steering_axle(self):
        self.assertTrue(self.spin_until(lambda: self.steering is not None, 30.0),
                        f'no {STEERING_JOINT} on /joint_states')
        start = self.steering
        try:
            reached = self.spin_until(lambda: self.steering - start > 0.3, MOTION_TIMEOUT,
                                      every=lambda: self.drive(0.0, 0.4))
        finally:
            self.stop()
        self.assertTrue(reached, f'{STEERING_JOINT} went from {start:.3f} to '
                                 f'{self.steering:.3f} rad, commanded 0.4')


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):
    pass
