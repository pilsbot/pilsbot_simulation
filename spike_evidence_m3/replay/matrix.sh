#!/bin/bash
cd /tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike/replay
OUT=../res/matrix.txt
for s in 1 2 3 4 5; do
  for h in 0 90 180 -135; do
    ./run.sh A_h${h}_s$s block0 seed:=$s yaw0:=$h yaw0_var:=10 vy:=true imu:=true q_yaw:=1e-2 >> $OUT
    ./run.sh B_h${h}_s$s block0 seed:=$s yaw0:=$h yaw0_var:=10 vy:=true imu:=false q_yaw:=1e-2 >> $OUT
  done
  ./run.sh C_h0_s$s block0 seed:=$s yaw0:=0 yaw0_var:=0.0076 vy:=true imu:=true q_yaw:=1e-2 >> $OUT
  ./run.sh C_h5_s$s block0 seed:=$s yaw0:=5 yaw0_var:=0.0076 vy:=true imu:=true q_yaw:=1e-2 >> $OUT
done
for s in 1 2 3; do for h in 0 90 180; do
  ./run.sh D_h${h}_s$s block0 seed:=$s yaw0:=$h yaw0_var:=10 vy:=false imu:=true q_yaw:=1e-4 >> $OUT
done; done
echo MATRIX DONE >> $OUT
