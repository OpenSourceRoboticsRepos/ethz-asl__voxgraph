---
venue: RAL
year: 2020
repo: ethz-asl__voxgraph
url: https://github.com/ethz-asl/voxgraph
commit: bd802b5
paper: "Voxgraph: Globally Consistent, Volumetric Mapping Using Signed Distance Function Submaps"
languages: C++ (Python only for a Jacobian helper script)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/drift_odom.py, docker/eval_traj.py, docker/cow_and_lady_voxgraph.launch, docker/voxgraph_cow_and_lady.yaml, docker/unindex_bag.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: downloaded first 1.5 GB (HTTP range) of the ETH Cow-and-Lady RGB-D data.bag (41 s, 906 clouds, Vicon ground truth), reused from the voxblox replication; the paper's ARCHE demo bag is offline
demo: voxgraph_mapping_node on Cow-and-Lady with a synthetic linearly drifting odometry (0.03/0.02 m/s, 0.002 rad/s) derived from Vicon; 5 s submaps, SDF registration + odometry constraints, Ceres optimization per submap; finish_map, pose history, mesh; position ATE odometry vs voxgraph vs Vicon
run_command: docker build --progress=plain --build-arg JOBS=3 -t osrr/ethz-asl__voxgraph:demo . && docker run --rm --name osrr_voxgraph -e ROS_MASTER_PORT=11482 -v /data/ecervera/replication_scratch/ethz-asl__voxgraph/data:/data -v /data/ecervera/replication_scratch/ethz-asl__voxblox/data/work:/data/work:ro osrr/ethz-asl__voxgraph:demo
result: partial
result_detail: "Cow-and-Lady 41 s (ARCHE bag offline): 9 submaps, 76 residual blocks (8 odometry + 68 registration), 10 optimizations at 10 ms mean / 30 ms max; ATE vs Vicon drifting odom 0.925 m raw / 0.355 m posyaw-aligned -> voxgraph 0.144 / 0.078 m (final error 1.72 -> 0.16 m); mesh 37k vertices"
fixes: ARCHE dataset host robotics.ethz.ch/~asl-datasets no longer answers -> Cow-and-Lady (ETH Research Collection) + synthetic drifting odometry from Vicon; Vicon->camera calibration taken un-inverted from voxblox cow_and_lady.yaml (inverting it made the registration pull the map 0.8 m off); voxblox rosinstall deps without numpy_eigen/catkin_boost_python_buildtool/catkin_grpc; ceres_catkin/suitesparse built from upstream rosinstall without changes
image_size: 4.52 GB
build_minutes: 7
work_minutes: 50
date: "2026-12-06"
---

## Summary

Voxgraph and its dependency stack (voxblox c8066b0, cblox 43604f3, ceres_catkin 3f0643f,
suitesparse 0c1ee27, plus the voxblox catkin dependencies) build unchanged on ROS 1 Noetic with
`-j3` in about 6 minutes. No source patches were needed.

The README's demo dataset (ARCHE hexacopter flight, `robotics.ethz.ch/~asl-datasets/2020_voxgraph_arche`)
is no longer online, so the paper's LiDAR experiment cannot be repeated. The method was run instead
on a 41 s portion of the ETH Cow-and-Lady RGB-D dataset, which has Vicon ground truth. Voxgraph was
fed an odometry that drifts linearly away from Vicon, and recovered most of that drift. It
built 9 SDF submaps (one every 5 s) and optimized a pose graph with 8 odometry and 68 SDF-registration
residual blocks. Each optimization took 10 ms on average and 30 ms at most. Measured against Vicon,
position ATE fell from 0.925 m (odometry) to 0.144 m without alignment, and from 0.355 m to 0.078 m
with posyaw alignment as in the paper. The final position error fell from 1.72 m to 0.16 m.

The result is `partial` because the paper's own ARCHE experiment (120 x 80 m, about 400 m trajectory,
less than 4 s optimization, ATE below 1 m against GPS RTK) could not be run.

## Repository

- `voxgraph/`: library and nodes (`voxgraph_mapping_node`, `odometry_simulator`,
  `registration_test_bench`). The frontend handles submap management, map tracking and the pose graph
  interface. The backend is a Ceres pose graph with relative-pose, absolute-pose and registration
  constraints. Configs and launch files are for the ARCHE demo. There are no unit tests.
- `voxgraph_msgs/`: the `LoopClosure` message.
- `*_https.rosinstall`: dependencies (ceres_catkin, suitesparse, cblox) and the ARCHE extras
  (ouster_lidar, lidar_undistortion).
- No Dockerfile upstream.

## Steps

1. Read the README, CMakeLists, launch files, config and the mapper and map-tracker sources. Wrote `CLAUDE.md`.
2. **Dataset.** `robotics.ethz.ch/~asl-datasets/2020_voxgraph_arche/` times out over both http and https
   (curl code 000). projects.asl.ethz.ch/datasets has no voxgraph or ARCHE entry, and neither the web
   search nor the GitHub issues (#58, #72 and #78 use the bag) gave a new location. Fallback: the
   Cow-and-Lady bag from the voxblox replication (ETH Research Collection, first 1.5 GB, re-indexed
   and decompressed; the same download code runs in `run_demo.sh` if no cached copy is mounted).
3. **Dockerfile.** Based on the voxblox replication's recipe: `ros:noetic-ros-base-focal`, wstool with
   voxblox (cloned) plus its deps and the upstream `voxgraph_https.rosinstall`, then
   `catkin build voxgraph -j3`. All 19 packages succeeded on the first build (5 min 49 s; 4 packages with warnings).
4. **Demo design.** Cow-and-Lady has only Vicon poses, so `docker/drift_odom.py` publishes a drifting
   odometry TF `odom -> base_drift`: T_O_B(t) = D(t) T_W_B(t), where D grows linearly at 0.03 and
   0.02 m/s in x/y and 0.002 rad/s in yaw. This is the same idea as voxgraph's own `odometry_simulator`,
   which needs a nav_msgs/Odometry with twist that the bag does not have. Voxgraph uses the upstream
   `voxgraph_mapper.yaml` constraint weights. The changes are a 0.10 m voxel size (0.30 m truncation, 5 m
   rays) for RGB-D instead of 0.20 m for LiDAR, a 5 s submap interval instead of 10 s because the bag
   is short, and the camera calibration passed as `T_base_link_sensor`. The bag is played at 0.5x with
   `--clock` (`use_sim_time`). The script then calls `finish_map`, `save_pose_history_to_file`,
   `save_optimization_times`, `save_combined_mesh` and `save_to_file`. `eval_traj.py` computes the
   position RMSE against Vicon, both raw and after a 4-DoF posyaw alignment (as in the paper, via
   rpg_trajectory_evaluation).
5. **First run.** The pipeline worked, but voxgraph made the trajectory *worse* in raw terms (0.925 to
   0.962 m). A control run with zero drift showed the cause: with perfect odometry, voxgraph drifted to
   0.775 m ATE, so the registration was pulling the submaps apart. The camera extrinsic was wrong.
   voxblox applies T_G_C = T_G_D * T_B_D^-1 (`transformer.cc:189`) after inverting the yaml matrix, so
   the vicon-to-camera transform is the matrix *as written* in `cow_and_lady.yaml`, not its inverse.
   After the fix, the zero-drift control gives 0.133 m raw and 0.066 m aligned. That is the noise floor
   of the method on this data at 10 cm voxels.
6. **Final run.** With drift: see Result. Also fixed a division by zero in the evaluation when the
   odometry ATE is 0.

## Result

```
[demo] step 2/3: voxgraph (submap every 5 s, voxel 0.10 m, rate 0.5x, drift v=(0.03,0.02) m/s yaw=0.002 rad/s)
[demo] bag played in 83 s wall time
[demo] finish_map (final registration constraints + optimization)
----- last ceres summary printed by voxgraph_mapper:
Parameter blocks                            9                        8
Residual blocks                            76                       76
Residuals                               15089                    15089
Total                                0.029513
Termination:                      CONVERGENCE (Parameter tolerance reached. Relative step_norm: 2.517474e-03 <= 3.000000e-03.)
[demo] submaps (pose-graph nodes): 9; residual blocks: 76 (odometry constraints: 8, registration: 68)
[demo] pose-graph optimizations: 10; time per optimization: mean 0.010 s, max 0.030 s, last 0.030 s
[eval] poses compared: 904 over 41.3 s, ground-truth path length 14.32 m
[eval] drifting odometry  ATE RMSE raw 0.925 m | posyaw-aligned 0.355 m | final position error 1.723 m
[eval] voxgraph           ATE RMSE raw 0.144 m | posyaw-aligned 0.078 m | final position error 0.162 m
[eval] ATE_ODOM=0.3554 ATE_VOXGRAPH=0.0780 REDUCTION=78.0%
[demo] pose-graph optimizations logged: 10; skipped pointclouds: 2; mesh vertices: 37291
[demo] RESULT: PASS
```

Reproducibility: an earlier run with the same settings gave voxgraph 0.139 m raw / 0.081 m aligned
(final 0.228 m). Control run with zero drift: odometry 0 m, voxgraph 0.133 m raw / 0.066 m aligned.

Outputs in `/data/out` (host: `/data/ecervera/replication_scratch/ethz-asl__voxgraph/data/out`):
`pose_history.bag`, `optimization_times.csv`, `voxgraph_mesh.ply` (combined mesh),
`voxgraph_submaps.tsdf` (cblox collection), `traj_gt.csv`, `traj_odom.csv`, `voxgraph_node.log`.

Comparison with the paper:
- Optimization time: the paper reports less than 4 s for a 120 x 80 m map with hundreds of
  registration constraints. Here, 9 submaps and 68 registration blocks optimize in 10 to 30 ms, which
  fits the claim of cheap, correspondence-free SDF registration, but at a much smaller scale.
- Map and trajectory consistency: the paper reports ATE below 1 m over about 400 m of ARCHE flight
  against RTK GPS. Here, a synthetic 1.7 m end drift over 14 m is reduced to about 0.15 m. The SDF
  registration constraints alone, with no loop closures, correct most of the accumulated drift. The
  remaining error matches the zero-drift floor (about 0.13 m at 10 cm voxels).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ethz-asl__voxgraph.git
cd ethz-asl__voxgraph
docker build --progress=plain --build-arg JOBS=3 -t osrr/ethz-asl__voxgraph:demo .
# with the voxblox replication's decompressed bag cached (otherwise omit the second -v: the bag is downloaded, ~1.5 GB, and decompressed to ~8.9 GB)
docker run --rm --name osrr_voxgraph -e ROS_MASTER_PORT=11482 \
  -v /data/ecervera/replication_scratch/ethz-asl__voxgraph/data:/data \
  -v /data/ecervera/replication_scratch/ethz-asl__voxblox/data/work:/data/work:ro \
  osrr/ethz-asl__voxgraph:demo
# env knobs: SUBMAP_INTERVAL=5 VOXEL_SIZE=0.10 PLAY_RATE=0.5 DRIFT_VX=0.03 DRIFT_VY=0.02 DRIFT_YAW=0.002
```
Build log: `/data/ecervera/replication_scratch/ethz-asl__voxgraph/build.log`. Run logs: `run1.log` (wrong
extrinsic), `run2.log` and `run3.log` (final) in the same directory.

## Limitations / notes

- The paper's ARCHE LiDAR experiment (Ouster OS-1, rovio odometry, lidar_undistortion, GPS RTK
  ground truth) could not be run because the dataset host is offline. The `arche_https.rosinstall`
  packages (ouster_lidar, lidar_undistortion) are therefore not built.
- The odometry drift is synthetic (deterministic, linear in time) and the scene is a single room, so
  every submap overlaps the others. This is an easier setting than the large outdoor/indoor ARCHE flight.
- The demo is CPU-only; voxgraph has no GPU path. The RTX 3090 was down and was not needed.
- `rosbag play` runs at 0.5x for headroom on the shared host. Only 2 of 906 clouds were skipped (TF not yet available at the start).
- No rviz. Meshes and maps are saved to files.
