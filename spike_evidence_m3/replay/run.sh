#!/bin/bash
# run.sh <name> <bag> [launch args...]: one replay, scored.
M=/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike
name=$1; bag=$2; shift 2
timeout 400 bash -c "source $M/env.sh; ros2 launch $M/replay/${LAUNCH:-replay.launch.py} bag:=$M/bags/$bag out:=$M/res/$name.npz $*" > $M/logs/replay_$name.log 2>&1
echo "$name [$*] $(python3 $M/replay/score.py $M/res/$name.npz)"
