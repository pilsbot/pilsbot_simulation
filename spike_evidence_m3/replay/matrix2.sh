#!/bin/bash
# Heading from the GNSS track (heading_init.py, reset after 20 m) + EKF with small yaw process noise.
cd /tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike/replay
export LAUNCH=replay2.launch.py
OUT=../res/matrix2.txt
for s in 1 2 3 4 5; do for h in 0 90 180 -135; do
  ./run.sh E_h${h}_s$s block0 seed:=$s yaw0:=$h yaw0_var:=10 vy:=true imu:=true q_yaw:=1e-3 init:=20 >> $OUT
done; done
for s in 1 2 3; do for h in 90 180; do
  ./run.sh F_h${h}_s$s block0 seed:=$s yaw0:=$h yaw0_var:=10 vy:=true imu:=false q_yaw:=1e-3 init:=20 >> $OUT
done; done
for s in 1 2 3 4 5; do
  ./run.sh G_h0_s$s block0 seed:=$s yaw0:=0 yaw0_var:=0.0076 vy:=true imu:=true q_yaw:=1e-3 >> $OUT
done
echo MATRIX DONE >> $OUT
