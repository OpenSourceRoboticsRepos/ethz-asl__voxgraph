# Voxgraph (RAL 2020) -- ROS 1 Noetic catkin workspace: voxblox + cblox + ceres_catkin + voxgraph.
#
# Build (from the repo root):
#   docker build --progress=plain --build-arg JOBS=3 -t osrr/ethz-asl__voxgraph:demo .
#
# Headless demo (CPU only). The ARCHE demo bag from the README (robotics.ethz.ch/~asl-datasets)
# is no longer online, so the demo uses the first ~1.5 GB of the ETH Cow-and-Lady RGB-D bag
# (Vicon ground truth) and feeds voxgraph a *drifting* odometry derived from it (docker/drift_odom.py).
# voxgraph builds SDF submaps and runs the pose-graph optimization (odometry + submap
# registration constraints); the script reports submap count, optimization times and the ATE of
# drifting odometry vs voxgraph vs Vicon. Mount a host dir on /data to cache the bag
# (if /data/work/cow_partial.bag from the voxblox replication is present it is reused):
#   docker run --rm --name osrr_voxgraph -e ROS_MASTER_PORT=11482 \
#       -v /path/to/cache:/data osrr/ethz-asl__voxgraph:demo
#   (env: SUBMAP_INTERVAL=5 (s), VOXEL_SIZE=0.05, PLAY_RATE=0.5, DRIFT_VX=0.05 DRIFT_VY=0.03 (m/s), DRIFT_YAW=0.01 (rad/s))
#
# Interactive shell:
#   docker run --rm -it osrr/ethz-asl__voxgraph:demo bash

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]
ARG JOBS=3

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-wstool python3-catkin-tools python3-vcstool git curl wget ca-certificates unzip \
        autoconf automake libtool protobuf-compiler libprotobuf-dev protobuf-c-compiler \
        libgoogle-glog-dev libgflags-dev ros-noetic-cmake-modules \
        ros-noetic-cv-bridge ros-noetic-interactive-markers ros-noetic-pcl-conversions \
        ros-noetic-pcl-ros ros-noetic-tf ros-noetic-tf-conversions ros-noetic-eigen-conversions \
        ros-noetic-rviz ros-noetic-rosbag ros-noetic-rosservice ros-noetic-dynamic-reconfigure \
        ros-noetic-tf2-ros ros-noetic-tf2-eigen ros-noetic-nav-msgs ros-noetic-visualization-msgs \
        libatlas-base-dev liblapack-dev libblas-dev libsuitesparse-dev python3-numpy \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /catkin_ws
COPY voxgraph /catkin_ws/src/voxgraph/voxgraph
COPY voxgraph_msgs /catkin_ws/src/voxgraph/voxgraph_msgs
COPY voxgraph_https.rosinstall /catkin_ws/src/voxgraph/
# voxblox deps (upstream voxblox_https.rosinstall minus numpy_eigen / catkin_boost_python_buildtool /
# catkin_grpc, unused) + voxgraph_https.rosinstall (ceres_catkin, suitesparse, cblox).
RUN cat > /tmp/deps.rosinstall <<'YML'
- git: {local-name: voxblox, uri: https://github.com/ethz-asl/voxblox.git}
- git: {local-name: catkin_simple, uri: https://github.com/catkin/catkin_simple.git}
- git: {local-name: eigen_catkin, uri: https://github.com/ethz-asl/eigen_catkin.git}
- git: {local-name: eigen_checks, uri: https://github.com/ethz-asl/eigen_checks.git}
- git: {local-name: gflags_catkin, uri: https://github.com/ethz-asl/gflags_catkin.git}
- git: {local-name: glog_catkin, uri: https://github.com/ethz-asl/glog_catkin.git}
- git: {local-name: minkindr, uri: https://github.com/ethz-asl/minkindr.git}
- git: {local-name: minkindr_ros, uri: https://github.com/ethz-asl/minkindr_ros.git}
- git: {local-name: protobuf_catkin, uri: https://github.com/ethz-asl/protobuf_catkin.git}
YML
RUN cd src && wstool init . /tmp/deps.rosinstall && wstool merge -y voxgraph/voxgraph_https.rosinstall \
    && wstool update -j4 \
    && for d in */; do (cd $d && [ -d .git ] && echo "$d $(git rev-parse --short HEAD)"); done | tee /catkin_ws/dep_commits.txt

RUN source /opt/ros/noetic/setup.bash \
    && catkin init && catkin config --extend /opt/ros/noetic \
        --cmake-args -DCMAKE_BUILD_TYPE=Release && catkin config --merge-devel \
    && catkin build --no-status -j${JOBS} -p1 voxgraph 2>&1 | tail -n 80 \
    && test -x /catkin_ws/devel/lib/voxgraph/voxgraph_mapping_node

COPY docker /voxgraph_docker
RUN chmod +x /voxgraph_docker/*.sh /voxgraph_docker/*.py
ENTRYPOINT ["/voxgraph_docker/entrypoint.sh"]
CMD ["/voxgraph_docker/run_demo.sh"]
