# Patchwork (Lim, Oh, Myung, RA-L 2021) - ROS 2 Jazzy ground segmentation node, headless demo.
#
# Build:
#   docker build -t osrr/limhyungtae__patchwork:demo .
#
# Default demo (no download): streams the three bundled Ouster OS1-128 scans (materials/*.pcd)
# through the upstream node (run_patchwork.launch.yaml, sensor_type:=ouster128) and prints per-scan
# ground / non-ground counts, then "[demo] RESULT: PASS|FAIL":
#   docker run --rm osrr/limhyungtae__patchwork:demo
#
# SemanticKITTI evaluation (the paper's benchmark; upstream evaluate.launch.yaml, HDL-64E config).
# <seq_dir> must contain velodyne/*.bin and labels/*.label (KITTI odometry + SemanticKITTI labels):
#   docker run --rm -v <seq_dir>:/data/seq:ro osrr/limhyungtae__patchwork:demo
# The demo then also prints per-sequence mean precision / recall / F1 (upstream metric: precision
# ignores points labelled unlabeled (0) or outlier (1)). Optional: -e MAX_FRAMES=<n> evaluates only the first n scans
# (the scans are hard-linked/symlinked into a temporary directory), -e OUT_DIR=<dir> keeps outputs.
#
# For parallel ROS 2 runs on one host add a unique -e ROS_DOMAIN_ID=<N>.

ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base

ARG ROS_DISTRO
ARG BUILD_JOBS=3
ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j${BUILD_JOBS} \
    FASTRTPS_DEFAULT_PROFILES_FILE=/ros2_ws/src/patchwork/docker/fastdds.xml

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake libtbb-dev libpcl-dev pcl-tools python3-numpy \
        ros-${ROS_DISTRO}-pcl-conversions ros-${ROS_DISTRO}-pcl-ros \
        ros-${ROS_DISTRO}-sensor-msgs ros-${ROS_DISTRO}-nav-msgs \
        ros-${ROS_DISTRO}-visualization-msgs ros-${ROS_DISTRO}-geometry-msgs \
        ros-${ROS_DISTRO}-tf2-ros ros-${ROS_DISTRO}-tf2-eigen \
        ros-${ROS_DISTRO}-tf2-geometry-msgs ros-${ROS_DISTRO}-tf2-sensor-msgs \
        ros-${ROS_DISTRO}-rclcpp-components ros-${ROS_DISTRO}-launch-yaml \
    && rm -rf /var/lib/apt/lists/*

COPY . /ros2_ws/src/patchwork
WORKDIR /ros2_ws

RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --packages-select patchwork --parallel-workers ${BUILD_JOBS} \
         --cmake-args -DCMAKE_BUILD_TYPE=Release --event-handlers console_direct+ \
    && rm -rf build log \
    && chmod +x src/patchwork/docker/entrypoint.sh src/patchwork/docker/run_demo.sh \
         src/patchwork/docker/scan_player.py src/patchwork/docker/summarize_eval.py

RUN useradd -m -s /bin/bash demo
USER demo
ENV HOME=/home/demo

ENTRYPOINT ["/ros2_ws/src/patchwork/docker/entrypoint.sh"]
CMD ["/ros2_ws/src/patchwork/docker/run_demo.sh"]
