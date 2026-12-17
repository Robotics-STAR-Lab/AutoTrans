#!/bin/bash
# Headless AutoTrans demo: payload_planner/replan.launch (planner + NMPC +
# simulator, i.e. simple_run.launch without RViz) plus a monitor that sends
# the 2D goal and checks the flight. Exits 0 on "[demo] RESULT: PASS".
# shellcheck disable=SC1091
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1091
source /home/autotrans/ws/devel/setup.bash
export ROS_HOME="${ROS_HOME:-$(mktemp -d)}"
export DEMO_OUT_DIR="${DEMO_OUT_DIR:-$ROS_HOME}"
HERE="$(cd "$(dirname "$0")" && pwd)"

roslaunch payload_planner replan.launch > "${DEMO_OUT_DIR}/stack.log" 2>&1 &
LAUNCH_PID=$!

python3 "${HERE}/autotrans_demo.py"
STATUS=$?

kill -INT "${LAUNCH_PID}" 2>/dev/null
wait "${LAUNCH_PID}" 2>/dev/null

echo "[demo] --- planner / controller log excerpt ---"
grep -a -E "Triggered|\[FSM\]|MPCctrl|Plan success|Unable|EMERGENCY|replan|Finished generate" \
    "${DEMO_OUT_DIR}/stack.log" | sed 's/\x1b\[[0-9;]*m//g' | tr '\r' '\n' | grep -v '^$' | uniq | tail -n 25
exit "${STATUS}"
