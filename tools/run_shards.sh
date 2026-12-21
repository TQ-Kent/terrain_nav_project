#!/bin/bash
# Run tools/benchmark.py in N parts at once (Python simulator only):
#   tools/run_shards.sh 3 results/my_study --planner NavFn Smac2D --controller VO_TTC RPP --trials 30
# Each part gets its own ROS domain and its own runs_<i>.csv / log_<i>.txt in the folder; tools/make_report.py reads them all.
# Ctrl-C stops the parts it started (and no other program). Run it again to continue where it stopped.
N=$1
DIR=$2
shift 2
cd "$(dirname "$0")/.."
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
mkdir -p "$DIR"
pids=()
trap 'kill -INT "${pids[@]}" 2>/dev/null' INT TERM
for i in $(seq 1 "$N"); do
    ROS_DOMAIN_ID=$((50 + i)) python3 tools/benchmark.py --sim python "$@" --shard "$i/$N" --out "$DIR/runs_$i.csv" \
        > "$DIR/log_$i.txt" 2>&1 &
    pids+=($!)
    sleep 15    # Nav2 starting in every part at the same moment is the likeliest cause of a trip that does not start
done
failed=0
for pid in "${pids[@]}"; do
    wait "$pid" || failed=1
done
echo "rows: $(cat "$DIR"/runs_*.csv | grep -vc '^sim')"
exit $failed
