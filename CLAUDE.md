# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Voxgraph (Reijgwart et al., RA-L 2020): globally consistent volumetric mapping. The world is a
collection of voxblox TSDF/ESDF submaps (managed with cblox) that are aligned by a Ceres pose
graph. Each new submap adds an odometry constraint to its predecessor and correspondence-free
**SDF registration constraints** to every overlapping submap (the points of one submap's
isosurface are evaluated in the other submap's ESDF). Optional loop-closure (topic) and absolute
pose / height constraints. Submap poses are 4-DoF (x, y, z, yaw; gravity aligned).

ROS 1 catkin packages (C++14):

- `voxgraph/` -- library + nodes.
  - `src/frontend/voxgraph_mapper.cpp` -- the ROS node logic: pointcloud callback, submap switch
    every `submap_creation_interval` seconds, async `optimizePoseGraph()`, services
    (`finish_map`, `optimize_pose_graph`, `save_pose_history_to_file` (rosbag of PoseStamped),
    `save_optimization_times` (CSV of Ceres total times), `save_combined_mesh` / `save_separated_mesh`
    (PLY), `save_to_file` (cblox submap collection)).
  - `frontend/map_tracker/` -- odometry from TF (`input_odom_frame` -> `input_base_link_frame`) or
    from an odometry topic; sensor calibration from TF or `T_base_link_sensor` param;
    publishes mission/submap/odom TFs.
  - `frontend/submap_collection/` -- `VoxgraphSubmap` (TSDF + ESDF + isosurface/relevant voxel
    caches, bounding boxes, pose history), `VoxgraphSubmapCollection` (cblox collection).
  - `frontend/pose_graph_interface/` -- builds nodes/constraints from the submap collection.
  - `backend/` -- `PoseGraph` (Ceres problem), nodes (`Pose4D`), constraints (`relative_pose`,
    `absolute_pose`, `registration` with `cost_functions/registration_cost_function.cpp`).
  - `tools/` -- odometry simulator node (drifting odometry from ground truth), registration test
    bench, visualization, rosbag helper.
  - Nodes: `voxgraph_mapping_node`, `odometry_simulator`, `registration_test_bench`.
  - Config: `config/voxgraph_mapper.yaml` (ARCHE LiDAR demo), launch `launch/arche_demo.launch`,
    `launch/voxgraph_mapper.launch`.
- `voxgraph_msgs/` -- `LoopClosure.msg`.

## Build

Dependencies: voxblox (+ its rosinstall deps), and `voxgraph_https.rosinstall` (ceres_catkin,
suitesparse, cblox). The ARCHE demo also needs `arche_https.rosinstall` (ouster_lidar,
lidar_undistortion).

```bash
cd ~/catkin_ws/src && git clone https://github.com/ethz-asl/voxgraph.git
wstool merge voxgraph/voxgraph_https.rosinstall && wstool update
catkin build voxgraph
```

## Run (upstream)

```bash
roslaunch voxgraph arche_demo.launch rosbag_path:=.../arche_flight1_2ms_indoor-outdoor-figure-8.bag
rosservice call /voxgraph_mapper/save_combined_mesh "file_path: '$HOME/mesh.ply'"
```

The ARCHE dataset host (`robotics.ethz.ch/~asl-datasets/2020_voxgraph_arche`) no longer answers
(checked 2026-12-06), and the dataset is not listed on projects.asl.ethz.ch/datasets.

## Docker (replication)

`Dockerfile` (ros:noetic-ros-base-focal) builds voxblox + deps, ceres_catkin, suitesparse, cblox
and voxgraph in `/catkin_ws` (`--build-arg JOBS=3`). Files in `docker/`:

- `run_demo.sh` (default CMD) -- downloads the first 1.5 GB of the ETH Cow-and-Lady RGB-D bag
  (Vicon ground truth; same procedure as the voxblox replication, reused if `/data/work/cow_partial.bag`
  exists), starts `drift_odom.py` (Vicon pose -> linearly drifting odometry TF `odom -> base_drift`,
  plus CSVs of ground truth / odometry), runs `voxgraph_mapping_node` via
  `cow_and_lady_voxgraph.launch` + `voxgraph_cow_and_lady.yaml` (upstream config with
  RGB-D voxel size and the Vicon->camera calibration), plays the bag with `--clock`, calls
  `finish_map` and the save services, then `eval_traj.py` prints position ATE (raw and
  posyaw-aligned, as in the paper) of odometry vs voxgraph, plus optimization times.
  Ends with `[demo] RESULT: PASS|FAIL`.
- `entrypoint.sh` -- sources the workspace, sets `ROS_MASTER_URI` from `ROS_MASTER_PORT`.
- `unindex_bag.py` -- makes a truncated bag re-indexable.

```bash
docker build --progress=plain --build-arg JOBS=3 -t osrr/ethz-asl__voxgraph:demo .
docker run --rm --name osrr_voxgraph -e ROS_MASTER_PORT=11482 -v /path/to/cache:/data osrr/ethz-asl__voxgraph:demo
```
