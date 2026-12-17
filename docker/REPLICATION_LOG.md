---
venue: RAL
year: 2021
repo: LimHyungTae__patchwork
url: https://github.com/LimHyungTae/patchwork
commit: 70a2854
paper: "Patchwork: Concentric Zone-Based Region-Wise Ground Segmentation With Ground Likelihood Estimation Using a 3D LiDAR Sensor"
languages: C++ (header-only PCL/Eigen/TBB), Python demo helpers
ros: ROS 2 Jazzy
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/run_demo.sh, docker/scan_player.py, docker/summarize_eval.py, docker/fastdds.xml
base_image: ros:jazzy-ros-base
gpu_required: "no"
data: bundled (3 Ouster OS1-128 PCD scans); downloaded KITTI odometry seq 04 (271 scans) and 07 (1101 scans) velodyne + SemanticKITTI labels (data_odometry_labels.zip, 179 MB), reused from earlier replications
demo: upstream ROS 2 node segments the 3 bundled Ouster scans (ground / non-ground counts per scan); with a mounted SemanticKITTI sequence, the upstream evaluate.launch.yaml benchmark plus mean precision / recall / F1 / Hz
run_command: docker build -t osrr/limhyungtae__patchwork:demo . && docker run --rm -v <data>/dataset/sequences/04:/data/seq:ro -e SEQ=04 osrr/limhyungtae__patchwork:demo
result: success
result_detail: "3/3 bundled OS1-128 scans segmented (24-31% ground, 7-13 ms/scan); SemanticKITTI seq 04 (271 scans): P 97.01 / R 92.53 / F1 0.947; seq 07 (1101 scans): P 89.51 / R 96.79 / F1 0.930 (paper Table I, seq 00-10 mean: 92.47 / 93.43 / 0.930); 70-235 Hz with 3 CPUs"
fixes: no upstream Docker - new Dockerfile on ros:jazzy-ros-base with apt PCL/TBB/ROS deps and ros-jazzy-launch-yaml; bundled binary_compressed PCDs converted with pcl_convert_pcd_ascii_binary and streamed by a new scan player; Fast DDS 16 MB SHM segment for 3.8 MB scans; evaluation output redirected by setting HOME (node writes to $HOME/patchwork/<seq>.txt); demo stops ros2 launch with SIGTERM (SIGINT ignored by background jobs)
image_size: 3.66 GB
build_minutes: 20
work_minutes: 65
date: "2026-12-17"
---

## Summary

Patchwork (CZM + region-wise ground plane fitting + Ground Likelihood Estimation) builds from source as a ROS 2
Jazzy package and runs headless in Docker. The default `docker run` segments the three bundled Ouster OS1-128
scans through the upstream node and launch file and prints `[demo] RESULT: PASS`. With a SemanticKITTI sequence
mounted, the same command also runs the upstream SemanticKITTI evaluation mode: on seq 04 it gives precision
97.01 %, recall 92.53 %, F1 0.947, and on seq 07 precision 89.51 %, recall 96.79 %, F1 0.930. The paper
(Table I) reports a mean of 92.47 / 93.43 / 0.930 over sequences 00-10. The numbers are in the same range, but
this is not an exact check of the paper: the code is the current ROS 2 + TBB `main`, not the paper version, and
only two sequences were run.

## Repository

- HEAD 70a2854 (2025, "refactor: extract shared data types ... into types.hpp"). The default branch `main` is the ROS 2 Jazzy
  port with TBB parallelism. The ROS 1 Noetic version is the `v0.2` release. The README says the paper version for
  SOTA comparison is in url-kaist/Ground-Segmentation-Benchmark.
- Header-only algorithm `include/patchwork/patchwork.hpp`. The only built target is `run_patchwork`
  (`src/main.cpp`), which has two modes: an online node, or an offline SemanticKITTI evaluation
  (`evaluate_semantickitti:=true`). Launch files are `launch/run_patchwork.launch.yaml` and
  `launch/evaluate.launch.yaml`. Sensor configs are in `config/`.
- Bundled data: `materials/000000-000002.pcd` (Ouster OS1-128, 240000 points, binary_compressed). There is no
  bundled KITTI scan, and there are no tests.

## Steps

1. Read the README, CMakeLists (`cmake_minimum_required 3.24`, ament, PCL, TBB), `src/main.cpp`, the loader and
   the evaluation utilities.
2. Dockerfile: `ros:jazzy-ros-base` (Ubuntu 24.04, CMake 3.28), with apt packages `libpcl-dev libtbb-dev
   pcl-tools ros-jazzy-{pcl-conversions,pcl-ros,tf2-*,visualization-msgs,nav-msgs,rclcpp-components,launch-yaml}`.
   It runs `colcon build --packages-select patchwork --parallel-workers 3` with `MAKEFLAGS=-j3`. All containers
   were run with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=41`. The colcon build took 20 s. The
   apt step took about 19 min because libpcl-dev pulls in about 630 MB, including VTK, Qt, OpenMPI and a JDK.
   No errors, only CMake dev warnings from PCL's FindFLANN. The image runs as the non-root user `demo`.
3. Demo, part 1: the bundled PCDs are binary_compressed. The ROS 2 node does not read PCD files (it subscribes to a
   PointCloud2 topic; the ROS 1 `offline_own_data` reads them with `pcl::io::loadPCDFile`, which handles this
   format). Our small Python player only parses ASCII PCDs, so `docker/run_demo.sh` first converts them with
   `pcl_convert_pcd_ascii_binary`. It then starts `run_patchwork.launch.yaml start_rviz:=false
   scan_topic:=/demo/points sensor_type:=ouster128 verbose:=true`. `docker/scan_player.py` publishes each scan
   as a PointXYZL PointCloud2 (reliable QoS) and waits for `/patchwork/ground` and `/patchwork/non_ground`.
   A Fast DDS profile with a 16 MB SHM segment carries the 3.8 MB scans; this is the same fix as in the
   patchwork-plusplus replication.
   - First run: the scans were segmented, but the container hung afterwards. `kill -INT` on the backgrounded
     `ros2 launch` does nothing, because a non-interactive bash makes background jobs ignore SIGINT. Switched to
     SIGTERM, and the demo now exits by itself.
4. Demo, part 2: if `DATASET_PATH` (default `/data/seq`) has `velodyne/` and `labels/`, the scans are symlinked
   into `$OUT_DIR/data/$SEQ` (optionally only the first `MAX_FRAMES`). Then `evaluate.launch.yaml
   evaluate_semantickitti:=true` runs with `HOME=$OUT_DIR`, because the node appends to
   `$HOME/patchwork/<seq>.txt`. `docker/summarize_eval.py` prints the mean precision (unlabeled/outlier labels excluded, as
   in the upstream code), recall, F1 from the mean P and R, naive P/R, and ms/scan. Part 2 passes when mean P and
   R are at least 85 %.
5. Data: KITTI odometry seq 04 velodyne (271 scans, from `data_odometry_velodyne.zip` of the KITTI odometry
   benchmark, used under the KITTI terms), plus seq 04 labels extracted from `data_odometry_labels.zip`
   (semantic-kitti.org, used under the SemanticKITTI terms). All
   271 point and label counts match. Seq 07 (1101 scans + labels) was reused from the SSC replication.

## Result

Default run (no data mounted):
```
[demo] part 1: bundled Ouster OS1-128 scans
[demo] 000000: 240000 points (240000 finite) -> ground=50715 nonground=150499 (25.2% ground)
[demo] 000001: 240000 points (240000 finite) -> ground=46375 nonground=146244 (24.1% ground)
[demo] 000002: 240000 points (240000 finite) -> ground=58684 nonground=133725 (30.5% ground)
[demo] bundled scans: 3/3 segmented
[node] ... [000000] Time: 12.99 ms | Hz: 76.98 | Points: 240000 -> 50715
[node] ... [000001] Time: 8.84 ms | Hz: 113.13 | Points: 240000 -> 46375
[node] ... [000002] Time: 7.56 ms | Hz: 132.32 | Points: 240000 -> 58684
[demo] part 2 skipped: mount a SemanticKITTI sequence at /data/seq to run the evaluation
[demo] RESULT: PASS
```
SemanticKITTI seq 04:
```
[node] [run_patchwork-1] Total 271 files are loaded
[demo] SemanticKITTI eval: 271 scans (271 with ground GT)
[demo]   precision 97.01 +- 1.44 %, recall 92.53 +- 2.37 %, F1 0.947   (paper Table I, seq 00-10: 92.47 +- 4.26, 93.43 +- 4.63, 0.930)
[demo]   naive precision (outliers counted as FP) 96.45 %, recall 92.53 %
[demo]   time 4.26 ms/scan (234.5 Hz)
[demo] RESULT: PASS
```
SemanticKITTI seq 07:
```
[node] [run_patchwork-1] Total 1101 files are loaded
[node] ... [0] Precision: 88.44 | Recall: 98.42
[demo] SemanticKITTI eval: 1101 scans (1101 with ground GT)
[demo]   precision 89.51 +- 4.12 %, recall 96.79 +- 2.27 %, F1 0.930   (paper Table I, seq 00-10: 92.47 +- 4.26, 93.43 +- 4.63, 0.930)
[demo]   naive precision (outliers counted as FP) 89.10 %, recall 96.79 %
[demo]   time 14.32 ms/scan (69.8 Hz)
[demo] RESULT: PASS
```

| | Precision % | Recall % | F1 | Speed |
|---|---|---|---|---|
| Paper Table I (seq 00-10, mean) | 92.47 ± 4.26 | 93.43 ± 4.63 | 0.930 | 43.97 Hz (seq 05, i7-7700K) |
| This run, seq 04 (271 scans) | 97.01 ± 1.44 | 92.53 ± 2.37 | 0.947 | 234.5 Hz (3 CPUs) |
| This run, seq 07 (1101 scans) | 89.51 ± 4.12 | 96.79 ± 2.27 | 0.930 | 69.8 Hz (3 CPUs) |

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/LimHyungTae__patchwork.git
cd LimHyungTae__patchwork
docker build -t osrr/limhyungtae__patchwork:demo .
docker run --rm osrr/limhyungtae__patchwork:demo          # bundled scans, ends with [demo] RESULT: PASS
# SemanticKITTI: KITTI odometry velodyne scans (data_odometry_velodyne.zip from the KITTI odometry benchmark,
# under KITTI's terms) unpacked to <data>/dataset/sequences/NN/velodyne, plus the SemanticKITTI labels
# (data_odometry_labels.zip, 179 MB, from semantic-kitti.org under its terms):
unzip data_odometry_labels.zip "dataset/sequences/04/*" -d <data>
docker run --rm -v <data>/dataset/sequences/04:/data/seq:ro -e SEQ=04 osrr/limhyungtae__patchwork:demo
# options: -e MAX_FRAMES=50, -e OUT_DIR=/out -v <out>:/out (keeps <out>/patchwork/04.txt), -e ROS_DOMAIN_ID=<N>
```

## Limitations / notes

- The code tested is the current ROS 2 + TBB `main`, not the paper version (that is the v0.2 Noetic release or
  url-kaist/Ground-Segmentation-Benchmark). Only seq 04 and 07 were evaluated, not the full 00-10 mean of
  Table I. The paper gives no per-sequence numbers, so the comparison is only in range: F1 0.947 / 0.930
  against 0.930.
- The precision metric is the upstream code's: points labelled "unlabeled" (0) or "outlier" (1) that are
  predicted as ground are excluded (`outlier_classes = {UNLABELED, OUTLIER}` in `include/patchwork/utils.hpp`). The naive precision is also printed and is 0.4-0.6 points lower.
- The F1 printed by the demo is computed from the mean precision and mean recall.
- Speed is not comparable to the paper. It was measured with TBB on 3 CPUs of a shared host, and the sequences
  differ (the paper used seq 05).
- Ground + non-ground counts for the Ouster scans are less than 240000, because points outside
  `min_r`/`max_r` (including zero returns) are dropped by the method.
- No RViz in the image (`start_rviz:=false`), since it is a headless ros-base image.

## Reviewer note (2026-12-17)

Kept as success. The upstream evaluation was run on real SemanticKITTI sequences 04 and 07, and their precision, recall and F1 are in line with the paper's Table I mean over 00-10 (F1 0.947 and 0.930, against 0.930). The paper gives no per-sequence numbers, so only the mean can be compared. The current ROS 2 `main` was tested, not the paper-era code in Ground-Segmentation-Benchmark, and the speed is not comparable with the paper's because the hardware differs. The default `docker run` only segments the three bundled scans; the evaluation needs SemanticKITTI mounted at `/data/seq`.
