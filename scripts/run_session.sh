#!/bin/bash
# ============================================================
# GENERIC SESSION RUNNER
# Uses `script` pseudo-tty wrapper so ros2 bag record receives
# SIGINT properly and writes metadata.yaml on shutdown.
# Args: $1=SESSION_NAME $2=LAUNCH_CMD $3=BAG_DIR $4+=TOPICS
# ============================================================
SESSION="$1"; shift
LAUNCH_CMD="$1"; shift
BAG="$1"; shift
TOPICS=("$@")

WS="${PIPELINE_WS:-$HOME/pipeline_ws}"
mkdir -p "$WS/ARTIFACTS"
LOG="$WS/ARTIFACTS/session_${SESSION}.log"
BAGLOG="$WS/ARTIFACTS/bag_${SESSION}.log"

source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"

echo "[$SESSION] === Starting ===" | tee "$LOG"
pkill -9 -f "ros2|gz sim|gz-sim|ruby|ros_gz" 2>/dev/null || true
sleep 4

rm -rf "$BAG"

# Build topics string for ros2 bag record
TOPICS_STR="--topics ${TOPICS[*]}"

# Start rosbag via pseudo-tty wrapper (so SIGINT is handled → metadata.yaml written)
echo "[$SESSION] Starting rosbag (script/pty wrapper)..."
script -q -c "ros2 bag record -o $BAG $TOPICS_STR" "$BAGLOG" &
BAG_PID=$!
sleep 3

# Launch ROS stack
echo "[$SESSION] Launching stack..."
eval "$LAUNCH_CMD" >> "$LOG" 2>&1 &
STACK_PID=$!
echo "[$SESSION] Stack=$STACK_PID  Bag=$BAG_PID"
sleep 18   # Gazebo boot time

# Monitor rover x-position (pipe is ~5m, stop at x>4.5)
START=$(date +%s)
echo "[$SESSION] Monitoring rover (done at x>4.5m)..."
while true; do
    ELAPSED=$(( $(date +%s) - START ))
    [ "$ELAPSED" -gt 250 ] && { echo "[$SESSION] TIMEOUT ${ELAPSED}s"; break; }
    X=$(ros2 topic echo --once /odom 2>/dev/null \
        | grep -A2 'position:' | grep 'x:' | awk '{print $2}' | head -1 || echo "0")
    echo "[$SESSION] t=${ELAPSED}s x=${X}"
    python3 -c "exit(0 if float('${X:-0}') > 4.5 else 1)" 2>/dev/null && {
        echo "[$SESSION] Traverse complete!"; sleep 5; break; }
    sleep 4
done

# SIGINT to bag process (pty handler will trigger clean shutdown → metadata.yaml)
echo "[$SESSION] Stopping rosbag..."
kill -INT "$BAG_PID" 2>/dev/null || true
sleep 7

# Shutdown stack
echo "[$SESSION] Stopping stack..."
kill -INT "$STACK_PID" 2>/dev/null || true; sleep 4
kill -9  "$STACK_PID" 2>/dev/null || true
pkill -9 -f "gz sim|gz-sim|ruby|ros_gz" 2>/dev/null || true
sleep 3

# Validate
echo ""
echo "[$SESSION] ===== VALIDATION ====="
ros2 bag info "$BAG" 2>&1 | tee "$WS/ARTIFACTS/baginfo_${SESSION}.txt"
DURATION=$(ros2 bag info "$BAG" 2>/dev/null | grep "Duration:" | awk '{print $2}' | sed 's/s//')
echo "[$SESSION] Duration: ${DURATION:-UNKNOWN}s"
if python3 -c "exit(0 if float('${DURATION:-0}') > 30 else 1)" 2>/dev/null; then
    echo "[$SESSION] ✓ VALIDATION PASSED"
else
    echo "[$SESSION] ✗ VALIDATION FAILED"
    exit 1
fi
echo "[$SESSION] Done."
