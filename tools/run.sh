#!/usr/bin/env bash
# Build, run one exploration without a display, and stop when the robot reports it is done.
#   tools/run.sh [output.npz] [timeout_seconds] [seed]
# Runs with different seeds use separate ROS domains and ports, so they can run side by side.
set -eo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$(realpath -m "${1:-$ROOT/results/run.npz}")"
LIMIT="${2:-900}"
SEED="${3:-1}"
WS="$ROOT/.ws"
mkdir -p "$WS/src" "$(dirname "$OUT")"
ln -sfn "$ROOT" "$WS/src/scout"
source /opt/ros/humble/setup.bash
source /usr/share/gazebo/setup.sh
cd "$WS"
flock "$WS" colcon build --packages-select scout --symlink-install > "$WS/build$SEED.log" 2>&1 || { tail -20 "$WS/build$SEED.log"; exit 1; }
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=$((70 + SEED)) GAZEBO_MASTER_URI="http://127.0.0.1:$((11370 + SEED))" GAZEBO_MODEL_DATABASE_URI=""
LOG="$WS/run$SEED.log"
setsid ros2 launch scout explore.launch.py output:="$OUT" seed:="$SEED" > "$LOG" 2>&1 &
PID=$!
trap 'kill -INT -$PID 2>/dev/null || true; sleep 4; kill -KILL -$PID 2>/dev/null || true' EXIT
for ((i = 0; i < LIMIT; i++)); do
    grep -aq "status: done" "$LOG" && { sleep 2; grep -aE "explorer.*(done|nothing left)" "$LOG"; exit 0; }
    grep -aq "\[explorer-.*process has died" "$LOG" && { echo "explorer crashed"; grep -a "explorer" "$LOG" | tail -12; exit 1; }
    kill -0 $PID 2>/dev/null || { echo "launch ended early"; tail -20 "$LOG"; exit 1; }
    sleep 1
done
echo "timed out after $LIMIT s"; grep -a "explorer" "$LOG" | tail -5; exit 1
