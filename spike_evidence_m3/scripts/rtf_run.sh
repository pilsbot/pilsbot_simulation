#!/bin/bash
# rtf_run.sh <label> <overlay:0|1> <cameras:true|false>: start citysim_block headless, wait for the
# controllers, measure RTF for 90 s wall, stop. Prints the median.
S=/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad
M=$S/m3spike
label=$1; ov=$2; cam=$3
if [ "$ov" = 0 ]; then export NO_OVERLAY=1; W=$S/m2build/humble/install/citysim/share/citysim/worlds/simple_city_block.sdf; else unset NO_OVERLAY; W=$S/wt/citysim-spike-m3/worlds/simple_city_block.sdf; fi
cd $M
setsid bash -c "exec $M/sim.sh rtf_$label world:=$W x:=-35.0 y:=-1.8 z:=5.03 cameras:=$cam" > /dev/null 2>&1 < /dev/null &
echo $! > $M/sim.pgid
timeout 240 bash -c "until grep -q 'process has finished cleanly' $M/logs/rtf_$label.launch.log 2>/dev/null; do sleep 2; done"
sleep 30
bash -c "source $M/env.sh; timeout -s INT 95 python3 $M/rtf.py" > $M/logs/rtf_$label.rtf.log 2>&1
$M/stop.sh > /dev/null
echo "$label overlay=$ov cameras=$cam: $(grep RTF $M/logs/rtf_$label.rtf.log)"
