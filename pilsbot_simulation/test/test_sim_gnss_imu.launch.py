# Headless end-to-end test of the GNSS and the IMU on the flat world
# (cameras:=false): /fix and /imu/data arrive from the relay in the robot's
# frames, with the agreed covariances, at 1 Hz and 100 Hz; Gazebo's
# noise-free fix is the antenna's ground truth at Bremen Marktplatz; /fix and
# /imu/data lie within the M8's and the BNO085's errors of it
# (gnss_imu_checks.py). test_sim_citysim.launch.py runs the same checks on
# citysim_block.
#
# Skipped like test_sim_drive.launch.py (sim_test_support.py).
from pathlib import Path
import sys
import unittest

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
import pytest
import rclpy
from rclpy.parameter import Parameter

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gnss_imu_checks import GnssImuChecks  # noqa: E402, I100
from sim_test_support import gazebo_unavailable, ground_truth_bridge, NothingLeftBehind, \
    partition_actions, sim_launch_file  # noqa: E402, I100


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


class TestSimGnssImu(GnssImuChecks, unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node(
            'sim_gnss_imu_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        cls.setup_gnss_imu(cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()


@launch_testing.post_shutdown_test()
class TestNothingLeftBehind(NothingLeftBehind, unittest.TestCase):
    pass
