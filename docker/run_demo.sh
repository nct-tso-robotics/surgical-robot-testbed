#!/usr/bin/env bash
# Headless demo: mock UR5e + joint RCM controller, closed-loop tip commands.
# Prints "[demo] RESULT: PASS|FAIL" and exits with the matching status.
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

log_dir="${DEMO_OUTPUT_DIR:-$(mktemp -d)}"
export DEMO_OUTPUT_DIR="$log_dir"
mkdir -p "$log_dir"

echo "[demo] 1/2 offline check of the ROS-free rcm_solvers Python bindings"
solver_status=1
pixi run --locked -e ros2 python docker/solver_check.py && solver_status=0

echo "[demo] 2/2 mock UR5e (ros2_control GenericSystem) + joint RCM controller, ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
pixi run --locked -e ros2 mock > "$log_dir/mock_launch.log" 2>&1 &
launch_pid=$!

status=1
pixi run --locked -e ros2 python docker/rcm_demo.py && status=0

kill -INT "$launch_pid" 2>/dev/null
for _ in $(seq 20); do kill -0 "$launch_pid" 2>/dev/null || break; sleep 0.5; done
pkill -INT -f ros2_control_node 2>/dev/null
pkill -INT -f robot_state_publisher 2>/dev/null
pkill -INT -f static_transform_publisher 2>/dev/null
kill -KILL "$launch_pid" 2>/dev/null
wait "$launch_pid" 2>/dev/null

echo "[demo] launch log: $log_dir/mock_launch.log"
grep -E "Configured and activated|ERROR" "$log_dir/mock_launch.log" | head -n 10
if [ "$solver_status" -eq 0 ] && [ "$status" -eq 0 ]; then
  echo "[demo] RESULT: PASS"
  exit 0
fi
echo "[demo] RESULT: FAIL (solver check status $solver_status, mock RCM check status $status)"
exit 1
