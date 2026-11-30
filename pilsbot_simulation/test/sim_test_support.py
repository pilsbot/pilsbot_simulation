# Shared by the headless Gazebo launch tests (test_sim_*.launch.py): whether
# this machine can run them, the run's own Gazebo partition, and the
# processes it leaves behind.
import os
from pathlib import Path
import shutil
import signal
import time

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

# Keeps this run's Gazebo transport apart from any other Gazebo on the machine
# (ROS_DOMAIN_ID is isolated by the CMake test runner), and finds this run's
# processes after the launch.
PARTITION = f'pilsbot_sim_test_{os.getpid()}'


def gazebo_unavailable():
    """Why this machine cannot run the test, or None."""
    if os.environ.get('PILSBOT_SKIP_GAZEBO_TESTS', '') not in ('', '0'):
        return 'PILSBOT_SKIP_GAZEBO_TESTS is set'
    if shutil.which('ign') is None:
        return 'Gazebo Fortress (ign) is not installed'
    for package in ['ros_gz_sim', 'ros_gz_bridge', 'ros_gz_image', 'gz_ros2_control']:
        try:
            get_package_share_directory(package)
        except PackageNotFoundError:
            return f'{package} is not installed'
    return None


def sim_launch_file():
    return Path(get_package_share_directory('pilsbot_simulation')) / 'launch' / 'sim.launch.py'


def partition_actions():
    """Launch actions that put the run's Gazebo into its own partition."""
    return [SetEnvironmentVariable('IGN_PARTITION', PARTITION),
            SetEnvironmentVariable('GZ_PARTITION', PARTITION)]


# Ground truth for the tests: the poses of the world's models and links
# (gz's dynamic_pose/info, Pose_V) as tf2_msgs/TFMessage, the model's pose
# under child_frame_id = the model's name ("pilsbot", base_footprint). The
# bridged messages carry no stamps: stamp them with the sim clock on arrival.
# Never a blocking `ign model -p` inside a timed run (pilsbot/pilsbot_simulation#15).
GROUND_TRUTH_TOPIC = '/ground_truth/poses'


def ground_truth_bridge(world):
    """A parameter_bridge for the world's (its <world name>) ground truth on GROUND_TRUTH_TOPIC."""
    gz_topic = f'/world/{world}/dynamic_pose/info'
    return Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='ground_truth_bridge',
        output='screen',
        arguments=[f'{gz_topic}@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V'],
        remappings=[(gz_topic, GROUND_TRUTH_TOPIC)],
        parameters=[{'use_sim_time': True}])


def processes_in_partition():
    """Pids of the processes started with this run's IGN_PARTITION."""
    marker = f'IGN_PARTITION={PARTITION}'.encode()
    found = []
    for entry in Path('/proc').iterdir():
        if not entry.name.isdigit() or int(entry.name) == os.getpid():
            continue
        try:
            if marker in (entry / 'environ').read_bytes().split(b'\0'):
                found.append(int(entry.name))
        except OSError:
            pass  # gone, or not ours
    return found


def stop_processes(pids):
    for pid in pids:
        try:
            os.kill(pid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    deadline = time.monotonic() + 10.0
    while processes_in_partition() and time.monotonic() < deadline:
        time.sleep(0.2)
    for pid in processes_in_partition():
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass


def command_line(pid):
    try:
        return (Path('/proc') / str(pid) / 'cmdline').read_bytes() \
            .replace(b'\0', b' ').decode(errors='replace').strip()
    except OSError:
        return '(gone)'


class NothingLeftBehind:
    """
    Post-shutdown check of a launch test: the launch stopped all its processes.

    Mix it into a unittest.TestCase decorated with
    launch_testing.post_shutdown_test().
    """

    def tearDown(self):
        # Cleanup, not a check: whatever the test below finds is stopped, so
        # a failed run does not leave a gz server running on the machine.
        stop_processes(processes_in_partition())

    def test_the_launch_stopped_all_its_processes(self):
        # launch_testing ends the run with a signal to the launch's processes
        # only, as systemd or `kill <pid>` would, not to the process group.
        # The gz server must stop with them (sim.launch.py execs it). A few
        # seconds' grace for anything a launched process forked.
        deadline = time.monotonic() + 5.0
        while processes_in_partition() and time.monotonic() < deadline:
            time.sleep(0.2)
        leftovers = processes_in_partition()
        self.assertEqual(leftovers, [], 'processes still running after the launch ended: ' +
                         ', '.join(f'{pid} {command_line(pid)}' for pid in leftovers))
