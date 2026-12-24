#!/bin/bash
# Play one log through TURTLMap and save the trajectories.
# Usage: run_log.sh <1|2> <output dir>
# Environment: DATA (/data), RATE (1), MAPPING (false; true needs logN_zed.bag), CONFIG (param/br2config.yaml),
#              START (20 for log 1 and 15 for log 2, docs/getting_started_turtlmap.md),
#              WORKSPACE (/catkin_ws), PORT of the ROS master (11311, for several runs at a time),
#              DURATION (331 s for log 1, 264 s for log 2). The IMU bag of each log ends 7 s (17 s) before logN.bag, and
#              turtlmap_node aborts (IndeterminantLinearSystemException) at the second keyframe without IMU data, before
#              the trajectory can be saved. So the playback stops 1 s before the last IMU message; the ground truth of
#              both logs ends earlier.
set -eo pipefail
log=$1; out=$2
data=${DATA:-/data}/log$log
rate=${RATE:-1}
mapping=${MAPPING:-false}
config=${CONFIG:-/catkin_ws/src/TURTLMap/param/br2config.yaml}
if [ "$log" = 1 ]; then start=${START:-20} duration=${DURATION:-331}; else start=${START:-15} duration=${DURATION:-264}; fi
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
. "${WORKSPACE:-/catkin_ws}/devel/setup.bash"
export ROS_MASTER_URI=http://localhost:${PORT:-11311}
mkdir -p "$out"
export ROS_LOG_DIR=$out/ros

bags=("$data/log$log.bag" "$data/log${log}_imu.bag")
if [ "$mapping" = true ]; then bags+=("$data/log${log}_zed.bag"); fi

roscore -p "${PORT:-11311}" > "$out/roscore.txt" 2>&1 & core=$!
until rosparam list > /dev/null 2>&1; do sleep 0.5; done
rosparam set use_sim_time true
roslaunch "$here/turtlmap_headless.launch" config_file:="$config" mapping:="$mapping" mesh_file:="$out/mesh.ply" \
    > "$out/turtlmap.txt" 2>&1 & launch=$!
python3 "$here/record_dvl_odometry.py" "$out/dvl_odometry.txt" > "$out/record.txt" 2>&1 & record=$!
until rosservice list 2> /dev/null | grep /save_graph > /dev/null; do sleep 0.5; done
sleep 2

echo "[run] log $log: rosbag play -s $start -u $duration -r $rate (mapping: $mapping)"
rosbag play "${bags[@]}" --clock /tf:=/tf_old /tf_static:=/tf_static_old -s "$start" -r "$rate" \
    -u "$duration" > "$out/rosbag.txt" 2>&1
sleep 2
status=0
timeout 60 rosservice call /save_graph "trajectory_filename: '$out/turtlmap_trajectory'" || status=1
if [ "$mapping" = true ]; then timeout 300 rosservice call /voxblox_node/generate_mesh || status=1; fi
if [ "$status" != 0 ]; then
    echo "[run] log $log: turtlmap_node did not reach the end of the log"
    grep -aE -m3 "what\(\)|Error is NaN|Assertion|process has died" "$out/turtlmap.txt" || true
fi

# turtlmap_node does not end by itself (its keyframe thread waits for the next keyframe): roslaunch kills it.
kill -INT "$record" "$launch" || true
wait "$record" "$launch" || true
kill -INT "$core" || true
wait "$core" || true
exit "$status"
