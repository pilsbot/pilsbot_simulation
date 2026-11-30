# sim_test_support.GroundTruth: gz's dynamic_pose/info, bridged as
# tf2_msgs/TFMessage, carries no stamps. The helper stamps each pose with the
# test node's clock (sim time) on arrival, so that tests that drive can match
# ground truth to estimates in time. No Gazebo here: the test publishes
# /clock and the bridged poses itself.
from pathlib import Path
import sys
import time

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_test_support import GROUND_TRUTH_TOPIC, GroundTruth  # noqa: E402, I100


class Harness:

    def __init__(self):
        self.executor = SingleThreadedExecutor()
        self.node = rclpy.create_node(
            'ground_truth_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.ground_truth = GroundTruth(self.node)
        self.source = rclpy.create_node('ground_truth_source')
        self.clock = self.source.create_publisher(Clock, '/clock', 10)
        self.poses = self.source.create_publisher(TFMessage, GROUND_TRUTH_TOPIC, 10)
        self.executor.add_node(self.node)
        self.executor.add_node(self.source)
        self.spin_until(lambda: self.clock.get_subscription_count() > 0 and
                        self.poses.get_subscription_count() > 0)

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()
        self.source.destroy_node()

    def spin_until(self, condition, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not condition() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.05)
        return condition()

    def set_sim_time(self, seconds):
        stamp = Time(sec=int(seconds), nanosec=int(round(seconds % 1 * 1e9)))
        self.clock.publish(Clock(clock=stamp))
        assert self.spin_until(
            lambda: self.node.get_clock().now().nanoseconds == int(round(seconds * 1e9)))

    def publish(self, **x_by_name):
        """Send unstamped poses, as the bridge does: name -> x [m]."""
        message = TFMessage()
        for name, x in x_by_name.items():
            transform = TransformStamped()
            transform.header.frame_id = 'flat'
            transform.child_frame_id = name
            transform.transform.translation.x = x
            transform.transform.rotation.w = 1.0
            message.transforms.append(transform)
        count = self.ground_truth.received
        self.poses.publish(message)
        assert self.spin_until(lambda: self.ground_truth.received > count)


@pytest.fixture
def harness():
    rclpy.init()
    harness = Harness()
    try:
        yield harness
    finally:
        harness.close()
        rclpy.shutdown()


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def test_no_pose_before_the_first_message(harness):
    assert harness.ground_truth.latest('pilsbot') is None
    assert list(harness.ground_truth.history('pilsbot')) == []


def test_each_pose_is_stamped_with_the_sim_time_of_its_arrival(harness):
    harness.set_sim_time(42.5)
    harness.publish(pilsbot=1.0, other=7.0)

    pose = harness.ground_truth.latest('pilsbot')
    assert seconds(pose.header.stamp) == pytest.approx(42.5)
    assert pose.header.frame_id == 'flat'
    assert pose.transform.translation.x == 1.0
    assert harness.ground_truth.latest('other').transform.translation.x == 7.0


def test_the_history_keeps_the_poses_in_order_of_arrival(harness):
    for t, x in [(10.0, 1.0), (10.5, 1.5), (11.0, 2.0)]:
        harness.set_sim_time(t)
        harness.publish(pilsbot=x)

    history = harness.ground_truth.history('pilsbot')
    assert [(seconds(p.header.stamp), p.transform.translation.x) for p in history] == \
        pytest.approx([(10.0, 1.0), (10.5, 1.5), (11.0, 2.0)])
    assert harness.ground_truth.latest('pilsbot').transform.translation.x == 2.0
