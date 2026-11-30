#!/bin/bash
# Usage: sim.sh <logname> [sim.launch.py args...]; runs sim + GT bridge, headless.
source /tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike/env.sh
cd $M
name=$1; shift
WORLD=${WORLD_NAME:-citysim_block}
ros2 run ros_gz_bridge parameter_bridge /world/$WORLD/dynamic_pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V \
  --ros-args -r /world/$WORLD/dynamic_pose/info:=/gt/poses -p use_sim_time:=true > $M/logs/$name.gt.log 2>&1 &
exec ros2 launch pilsbot_simulation sim.launch.py gui:=false world:=$BLOCK foxglove:=false "$@" > $M/logs/$name.launch.log 2>&1
