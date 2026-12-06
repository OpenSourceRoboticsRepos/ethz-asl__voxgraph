#!/bin/bash
# Voxgraph headless demo: SDF submaps + pose-graph optimization on Cow-and-Lady with drifting odometry.
set -u
source /catkin_ws/devel/setup.bash
DATA=${DATA_DIR:-/data}; OUT=$DATA/out; mkdir -p "$OUT" "$DATA/work"
BAG_URL=${BAG_URL:-https://www.research-collection.ethz.ch/server/api/core/bitstreams/bfb68f88-fcb2-4e09-aa53-434d9162cef5/content}
BAG_BYTES=${BAG_BYTES:-1500000000}
SUBMAP_INTERVAL=${SUBMAP_INTERVAL:-5}; VOXEL_SIZE=${VOXEL_SIZE:-0.10}; PLAY_RATE=${PLAY_RATE:-0.5}
DRIFT_VX=${DRIFT_VX:-0.03}; DRIFT_VY=${DRIFT_VY:-0.02}; DRIFT_YAW=${DRIFT_YAW:-0.002}

echo "[demo] step 1/3: prepare Cow-and-Lady bag (first $BAG_BYTES bytes of the 4.8 GB data.bag)"
RAW=$DATA/cow_partial.bag; BAG=$DATA/work/cow_partial.bag
if [ ! -s "$BAG" ]; then
  if [ ! -s "$RAW" ] || [ "$(stat -c %s "$RAW")" -lt "$BAG_BYTES" ]; then
    curl -fL -r 0-$((BAG_BYTES-1)) -o "$RAW" "$BAG_URL" || { echo "[demo] RESULT: FAIL (download)"; exit 1; }
  fi
  # Truncated bag: zero index_pos so rosbag treats it as unindexed, then rebuild the index.
  python3 /voxgraph_docker/unindex_bag.py "$RAW"
  rosbag reindex --output-dir "$DATA/work" "$RAW" 2>&1 | tr "\r" "\n" | tail -n 2
fi
if [ "${DECOMPRESS:-1}" = 1 ] && rosbag info "$BAG" | grep -q "compression:  bz2"; then
  rosbag decompress "$BAG" 2>&1 | tr "\r" "\n" | tail -n 1 && rm -f "$DATA/work/cow_partial.orig.bag"
fi
rosbag info "$BAG" | grep -E "duration|messages|depth_registered/points|vrpn"

echo "[demo] step 2/3: voxgraph (submap every ${SUBMAP_INTERVAL} s, voxel ${VOXEL_SIZE} m, rate ${PLAY_RATE}x, drift v=($DRIFT_VX,$DRIFT_VY) m/s yaw=$DRIFT_YAW rad/s)"
rm -f "$OUT"/pose_history.bag "$OUT"/optimization_times.csv "$OUT"/voxgraph_mesh.ply "$OUT"/traj_*.csv
LOG=$OUT/voxgraph_node.log
roscore -p "$ROS_MASTER_PORT" >/dev/null 2>&1 & CORE=$!
sleep 4
rosparam set /use_sim_time true
python3 /voxgraph_docker/drift_odom.py __name:=drift_odom _vx:=$DRIFT_VX _vy:=$DRIFT_VY _wz:=$DRIFT_YAW _out_dir:=$OUT > "$OUT/drift_odom.log" 2>&1 & DRIFT=$!
roslaunch /voxgraph_docker/cow_and_lady_voxgraph.launch submap_interval:=$SUBMAP_INTERVAL voxel_size:=$VOXEL_SIZE > "$LOG" 2>&1 & LAUNCH=$!
for i in $(seq 60); do rosservice list 2>/dev/null | grep -q /voxgraph_mapper/finish_map && break; sleep 1; done
rosservice list 2>/dev/null | grep -q /voxgraph_mapper/finish_map || { cat "$LOG"; echo "[demo] RESULT: FAIL (voxgraph_mapper did not start)"; exit 1; }
sleep 2
T0=$(date +%s)
rosbag play -q --clock -r "$PLAY_RATE" "$BAG" --topics /camera/depth_registered/points /kinect/vrpn_client/estimated_transform
echo "[demo] bag played in $(( $(date +%s) - T0 )) s wall time"
sleep 3
echo "[demo] finish_map (final registration constraints + optimization)"
timeout 600 rosservice call /voxgraph_mapper/finish_map
timeout 120 rosservice call /voxgraph_mapper/save_pose_history_to_file "file_path: '$OUT/pose_history.bag'"
timeout 120 rosservice call /voxgraph_mapper/save_optimization_times "file_path: '$OUT/optimization_times.csv'"
timeout 300 rosservice call /voxgraph_mapper/save_combined_mesh "file_path: '$OUT/voxgraph_mesh.ply'"
timeout 120 rosservice call /voxgraph_mapper/save_to_file "file_path: '$OUT/voxgraph_submaps.tsdf'" || true
sleep 2
kill -INT $LAUNCH $DRIFT; wait $LAUNCH $DRIFT 2>/dev/null; kill -INT $CORE; wait $CORE 2>/dev/null

echo "[demo] step 3/3: evaluation"
NSKIP=$(grep -c "Skipping pointcloud" "$LOG" || true)
NSUB=$(grep -c "Optimizing the pose graph" "$LOG" || true)
echo "----- last ceres summary printed by voxgraph_mapper:"
awk '/Solver Summary/{buf=""; p=1} p{buf=buf"\n"$0} /Termination:/{p=0} END{print buf}' "$LOG" | grep -E "Parameter blocks|Residual blocks|Residuals|Total|Termination|Iterations" | head -n 12
NPB=$(grep -E "^Parameter blocks" "$LOG" | tail -n1 | awk '{print $3}')
NRB=$(grep -E "^Residual blocks" "$LOG" | tail -n1 | awk '{print $3}')
NODOM=$(grep -c "Adding odom constraint" "$LOG" || true)
echo "[demo] submaps (pose-graph nodes): ${NPB:-?}; residual blocks: ${NRB:-?} (odometry constraints: $NODOM, registration: $(( ${NRB:-0} - NODOM )))"
python3 - "$OUT" <<'PY'
import sys, numpy as np
t = np.loadtxt(sys.argv[1] + '/optimization_times.csv', ndmin=1)
print('[demo] pose-graph optimizations: %d; time per optimization: mean %.3f s, max %.3f s, last %.3f s'
      % (len(t), t.mean(), t.max(), t[-1]))
PY
EVAL=$(python3 /voxgraph_docker/eval_traj.py "$OUT"); echo "$EVAL"
NVERT=0
[ -s "$OUT/voxgraph_mesh.ply" ] && NVERT=$(head -c 2000 "$OUT/voxgraph_mesh.ply" | grep -a "element vertex" | awk '{print $3}')
ls -la "$OUT"
echo "[demo] pose-graph optimizations logged: $NSUB; skipped pointclouds: $NSKIP; mesh vertices: $NVERT"
if echo "$EVAL" | grep -q "ATE_VOXGRAPH" && [ "${NVERT:-0}" -gt 0 ] && [ -s "$OUT/optimization_times.csv" ]; then
  echo "[demo] RESULT: PASS"; exit 0
else
  echo "[demo] RESULT: FAIL"; exit 1
fi
