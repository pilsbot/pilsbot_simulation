#!/bin/bash
# Usage: record_drive.sh <bagname> <route>
source /tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike/env.sh
cd $M; mkdir -p bags
rm -rf bags/$1
ros2 bag record -o bags/$1 /clock /odom /tf /tf_static /gz/navsat /gz/imu /fix /imu/data /gt/pose \
  /pilsbot_velocity_controller/cmd_vel /joint_states /est/rtabmap_map /est/map /rtabmap/info /odometry/filtered /odometry/gps /gps/filtered /rosout > logs/$1.bag.log 2>&1 &
BAG=$!
python3 $M/rtf.py > logs/$1.rtf.log 2>&1 &
RTF=$!
sleep 3
python3 $M/drive.py $2 2>&1 | tee logs/$1.drive.log
kill -INT $BAG; kill -INT $RTF
wait $BAG $RTF
ros2 bag info bags/$1 | head -30
