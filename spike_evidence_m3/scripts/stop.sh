#!/bin/bash
# Stop the background sim's process group (SIGTERM), wait, report leftovers.
M=/tmp/claude-1000/-home-johannes-rosdev-humble-pilsbot-vscode-ws/64481cc5-dad0-42ff-b70c-ec7bc8f21dfa/scratchpad/m3spike
PG=$(cat $M/sim.pgid)
kill -TERM -- -$PG 2>/dev/null
for i in $(seq 1 30); do pgrep -g $PG > /dev/null || break; sleep 1; done
pgrep -g $PG > /dev/null && { echo "still running, SIGKILL"; kill -KILL -- -$PG; }
sleep 1
# anything else in our partition?
for p in $(ls /proc | grep -E '^[0-9]+$'); do grep -qa 'IGN_PARTITION=pb61' /proc/$p/environ 2>/dev/null && echo "left: $p $(tr '\0' ' ' < /proc/$p/cmdline | cut -c1-120)"; done
echo stopped
