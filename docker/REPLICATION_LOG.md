---
venue: RAL
year: 2026
repo: Liansheng-Wang__Super-LIO
url: https://github.com/Liansheng-Wang/Super-LIO
commit: f89f48d
paper: "Super-LIO: A Robust and Efficient LiDAR-Inertial Odometry System With a Compact Mapping Strategy"
languages: C++
ros: ROS 2 Humble
upstream_docker: none
replication_files: Dockerfile, docker/entrypoint.sh, docker/fetch_ntu.sh, docker/run_demo.sh, docker/record_odom.py, docker/eval_ate.py, docker/fastlio_ntu.yaml, docker/fastdds.xml, docker/livox_ros_driver2/ (msg-only stub)
base_image: ros:humble
gpu_required: "no"
data: downloaded NTU VIRAL eee_01 + nya_01 (official Hugging Face mirror Yuan-Shenghai/NTU-VIRAL-DATASET, 4.5 + 4.3 GB zips, no account) -> LiDAR+IMU ROS 2 bags (3.0 GB each) + Leica ground truth CSV
demo: replays an NTU VIRAL ROS 2 bag through Super-LIO and FAST-LIO2 (ROS2 branch, paper settings), records odometry, peak RSS and per-scan time, computes ATE vs Leica ground truth
run_command: docker build -t osrr/liansheng-wang__super-lio:demo . && docker run --rm -v $PWD/ntu_data:/data osrr/liansheng-wang__super-lio:demo /superlio/docker/fetch_ntu.sh eee_01 && docker run --rm --name osrr_superlio -e ROS_DOMAIN_ID=265 -v $PWD/ntu_data:/data osrr/liansheng-wang__super-lio:demo
result: success
result_detail: "NTU eee_01/nya_01 at 1x: Super-LIO ATE 0.115/0.062 m (paper 0.119/0.069), 2.24/2.04 ms per scan (paper ntu 2.80), peak RSS 124/90 MB; FAST-LIO2 ATE 0.148/0.066 m (paper 0.079/0.063), 13.7/8.6 ms (paper 8.95), 273/182 MB; Super-LIO at 5x: 0.121/0.062 m, 3.2/3.0 ms; RESULT: PASS"
fixes: livox_ros_driver2 replaced by a message-only stub package; FastDDS profile with domainIDGain=100 (ROS_DOMAIN_ID 265 > 232 overflows RTPS ports) and 8 MB SHM segment; FAST-LIO2 ROS2 port subscription queues enlarged (IMU depth 10 -> 2000, LiDAR best-effort 5 -> reliable 100), otherwise it dropped IMU messages and diverged on eee_01; nested zip handling for nya_01; FAST-LIO fetched as pinned codeload tarballs (git clone was very slow)
image_size: 2.94 GB
build_minutes: 13
work_minutes: 85
date: "2026-12-06"
---

## Summary

Super-LIO is a filter-based (IESKF) LiDAR-inertial odometry with a compact hash-voxel map
(OctVox, at most 8 subvoxel representatives per voxel) and a heuristic-guided KNN (HKNN). The
repository (ROS 2 branch, C++20) has no Docker files and no data. I built it in a `ros:humble`
image together with the FAST-LIO2 ROS 2 port as the baseline. Both run on two of the paper's
public NTU VIRAL sequences (eee_01, nya_01), downloaded without an account from the dataset's
official Hugging Face mirror. Super-LIO matches the paper's Table I: on eee_01 it gets 0.115 m
against the paper's 0.119 m, and on nya_01 0.062 m against 0.069 m. It is also 4-6x faster per
scan than FAST-LIO2 and uses about half the memory, which agrees with the paper's efficiency
claims (Table II, NTU row 2.80 ms against 8.95 ms). Everything ran on the CPU only.

## Repository

- `src/basic` (shared library: manifold maths, glog, point-type aliases) and `src/super_lio`
  (OctVox map, HKNN list, IESKF, ROS wrapper, `super_lio_node`, `relocation_node`). There is one
  config/launch pair per dataset; `config/NTU.yaml` is used here unchanged: 4 iterations,
  filter_rate 3, 0.5 m voxel filter and map voxels, Ouster lidar_type 7, extrinsic [-0.05, 0, 0.055].
- Depends on `livox_ros_driver2` messages even for non-Livox LiDARs, as well as on glog, TBB, PCL
  and pcl_ros.
- The node prints the mean time of each module (Undistort, DownSample, Observe, UpdateMap) on
  SIGINT when `lio.eva.timer: true`. This is already set in NTU.yaml.
- The paper (arXiv 2509.05723) evaluates on M2DGR, NCLT, MCD and NTU VIRAL (eee1, nya1, sbs1),
  replayed at 5x on an AMD 5800H. Its baselines are FAST-LIO2, FAST-LIO2*, Faster-LIO and iG-LIO.
  The README says "dataset download links ... will be provided in the future".

## Steps

1. Read the README, CMake files, configs and the paper. The README links no datasets. NTU VIRAL
   is the paper's only dataset that is easy to get publicly: there is an official Hugging Face
   mirror (`Yuan-Shenghai/NTU-VIRAL-DATASET`) with sequence zips and the Leica ground-truth CSVs.
   The M2DGR and NCLT mirrors on Hugging Face are empty or do not match. I picked eee_01 and nya_01
   (each about 4.5 GB as a zip with images, 9.3 GB as a ROS 1 bag).
2. Wrote the `Dockerfile` (ros:humble, glog/TBB/PCL/pcl_ros, `rosbags==0.10.11` for ROS1->ROS2
   conversion). The colcon workspace symlinks `src/basic` and `src/super_lio`, plus a
   message-only `docker/livox_ros_driver2`: the real driver needs Livox-SDK2, and only CustomMsg
   and CustomPoint are needed here. FAST-LIO2 is added from the `ROS2` branch, pinned at
   cc3c9e8, with ikd-Tree e2e3f4e. `git clone --recursive` of FAST_LIO took more than 5 minutes
   because the repository has large GIFs, so I switched to codeload tarballs. To stay within about
   3 compile jobs, colcon builds one package at a time with `MAKEFLAGS=-j3`. The first build took
   about 13 min (most of it apt). Super-LIO compiled without changes with g++ 11 / C++20.
3. `docker/fetch_ntu.sh` downloads the zip and the ground truth, unzips the bag, and runs
   `rosbags-convert --include-topic /os1_cloud_node1/points --include-topic /imu/imu`. The result
   is a 3.0 GB ROS 2 sqlite3 bag. The nya_01 zip is a zip inside a zip ("caution: filename not
   matched: *.bag"), so the script now handles nested zips.
4. `docker/run_demo.sh` runs each method in turn. It starts the node, records `/lio/odom` (Super-LIO)
   or `/Odometry` (FAST-LIO2) to a TUM file with `record_odom.py`, and samples VmRSS every 0.5 s.
   It then runs `ros2 bag play --rate R` and sends SIGINT. Last, `eval_ate.py` converts the body
   pose to the Leica prism position with the official lever arm `t_body_prism = [-0.2937, -0.0123,
   -0.2731]`, interpolates at the ground-truth times (0.1 s association), and computes the
   Umeyama SE(3) alignment and RMSE. The RMSE without the lever arm is printed as well.
5. First run failed: `RTPS Error: Calculated port number is too high. Probably the domainId is over
   232`. Fix: `docker/fastdds.xml` sets `domainIDGain=100` and keeps an 8 MB SHM segment for the
   0.8 MB Ouster scans.
6. Super-LIO on eee_01 at 5x worked the first time: 3974/3974 scans, ATE 0.1205 m, 3.22 ms per scan.
7. FAST-LIO2 (`docker/fastlio_ntu.yaml`: max_iteration 4, point_filter_num 3, 0.5 m filters,
   the same extrinsic and blind distance as Super-LIO) diverged. At 5x it processed only 1443
   odometry poses and the ATE reached 1.5e5 m. At 1x it also diverged, about 100 s in, with
   "No Effective Points!" and "Leaf size is too small". The ROS 2 port subscribes to the IMU with
   a reliable depth-10 queue and to the LiDAR with SensorDataQoS (best effort, depth 5), on one
   executor that also runs the 10-30 ms mapping step. On this host (load 15-20) IMU messages were
   dropped. I raised the IMU queue to 2000 and the LiDAR queue to a reliable depth of 100, using
   `sed` in the Dockerfile; the algorithm is unchanged. After that, FAST-LIO2 ran cleanly at 1x:
   3983 poses, ATE 0.148 m. Even with these queues it cannot keep up at 5x here (13-23 ms per scan
   against a 20 ms budget), so the default demo replays at 1x for both methods.
8. Final runs with the rebuilt image: eee_01 at 1x for both methods (default CMD), nya_01 at 1x
   for both methods, and nya_01 at 5x for Super-LIO.

## Result

Default demo (`docker run ... osrr/liansheng-wang__super-lio:demo`, eee_01, 1x; host load 5.6 at the start and 6.1 at the end, 16 cores):

```
[demo] superlio: replay wall time 399.3 s, peak RSS 124.3 MB, 3981 odometry poses
  [ [DownSample] ] average time usage: 0.0903631 ms , called times: 3981
  [ [Observe] ] average time usage: 1.66497 ms , called times: 3981
  [ [Undistort] ] average time usage: 0.200678 ms , called times: 3981
  [ [UpdateMap] ] average time usage: 0.280032 ms , called times: 3981
[demo] superlio: mean per-scan processing time 2.236 ms
[ate] ATE_RMSE=0.1145 m (prism lever arm)  max=0.6614 m  ATE_RMSE_no_lever=0.2631 m
[demo] fastlio: mean per-scan processing time 13.650 ms
[ate] ATE_RMSE=0.1479 m (prism lever arm)  max=0.9100 m  ATE_RMSE_no_lever=0.2826 m
superlio seq=eee_01 rate=1 ate_rmse_m=0.1145 ate_no_lever_m=0.2631 coverage=1.0000 per_scan_ms=2.236 peak_rss_mb=124.3
fastlio seq=eee_01 rate=1 ate_rmse_m=0.1479 ate_no_lever_m=0.2826 coverage=1.0000 per_scan_ms=13.650 peak_rss_mb=272.9
[demo] RESULT: PASS
```

Comparison with the paper. ATE is the RMSE in m. Time is the mean per-scan processing time in ms.
RSS is the peak resident memory of the node in MB.

| Sequence / method | ATE (ours) | ATE (paper, Table I) | ms/scan (ours) | ms/scan (paper, Table II, ntu) | peak RSS (ours) | host load |
|---|---|---|---|---|---|---|
| eee_01 Super-LIO 1x | 0.115 | 0.119 | 2.24 | 2.80 | 124 MB | 5.6-6.1 |
| eee_01 Super-LIO 5x | 0.121 | 0.119 | 3.22 | 2.80 | 123 MB | 11-14 |
| eee_01 FAST-LIO2 1x | 0.148 | 0.079 | 13.65 | 8.95 | 273 MB | 6-9 |
| eee_01 FAST-LIO2 1x (earlier run) | 0.148 | 0.079 | 22.58 | 8.95 | 243 MB | 20-21 |
| nya_01 Super-LIO 1x | 0.062 | 0.069 | 2.04 | 2.80 | 90 MB | 5.8-9 |
| nya_01 Super-LIO 5x | 0.062 | 0.069 | 2.99 | 2.80 | 88 MB | 17-42 |
| nya_01 FAST-LIO2 1x | 0.066 | 0.063 | 8.63 | 8.95 | 182 MB | 9-17 |

- Accuracy: Super-LIO is within 0.01 m of the paper on both sequences. FAST-LIO2 matches on
  nya_01, but on eee_01 it is about 2x worse than the paper reports (0.148 m against 0.079 m). It
  is also worse than Super-LIO there, while the paper has it better. Possible causes are the ROS 2
  port, my QoS change, or an unknown difference in evaluation or parameters. The paper's exact
  FAST-LIO2 config and its NTU evaluation protocol are not published.
- Runtime: Super-LIO took 2.0-3.2 ms per scan against the paper's 2.80 ms. FAST-LIO2 took
  8.6-22.6 ms depending on host load, against the paper's 8.95 ms. The speed-up is 4.2x (nya_01)
  to 6.1x (eee_01), against 3.2x in the paper's NTU row and 3.7x overall.
- Memory: Super-LIO's peak RSS is 2.0-2.2x lower than FAST-LIO2's. This agrees with the
  direction of the paper's Fig. 8, which shows map memory on nclt1 only and has no table to
  compare numbers with.
- The trajectories are deterministic in practice: Super-LIO on nya_01 gave the same ATE at 1x
  and 5x (0.0624 m).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Liansheng-Wang__Super-LIO.git
cd Liansheng-Wang__Super-LIO
docker build --progress=plain -t osrr/liansheng-wang__super-lio:demo .
mkdir -p ntu_data
docker run --rm -v $PWD/ntu_data:/data osrr/liansheng-wang__super-lio:demo /superlio/docker/fetch_ntu.sh eee_01 nya_01
docker run --rm --name osrr_superlio -e ROS_DOMAIN_ID=265 -v $PWD/ntu_data:/data osrr/liansheng-wang__super-lio:demo            # eee_01, 1x, both
docker run --rm --name osrr_superlio -e ROS_DOMAIN_ID=265 -v $PWD/ntu_data:/data osrr/liansheng-wang__super-lio:demo \
    /superlio/docker/run_demo.sh nya_01 5 superlio                                                                              # paper's 5x replay
```
Results (TUM trajectories, node logs, RSS samples, summary.txt) go to `ntu_data/results/<seq>/`.

## Limitations / notes

- Only NTU VIRAL was tested (2 of the paper's 18 public sequences). M2DGR is on Google
  Drive/Baidu, NCLT needs its raw-data conversion, and MCD needs registration; none of these was
  attempted. The paper's private "se" sequences and the ARM (Orin NX) results are out of scope.
  Faster-LIO, iG-LIO and the "*" ablation variants were not run.
- The data download (4.5 GB zip per sequence) is above the 2 GB sample guideline. The zips include
  the stereo images; only the LiDAR and IMU topics are kept (3.0 GB ROS 2 bag).
- The host was busy (load 5-42 on 16 cores, with other replications running), so the timings are
  noisy. FAST-LIO2's per-scan time was 13.7 ms in one eee_01 run and 22.6 ms in another.
- The FAST-LIO2 baseline is the official ROS 2 port with enlarged subscription queues. Without
  that change it diverges on eee_01 on this host. Its timing is the "ave total" from
  `runtime_pos_log_enable` (IMU + downsample + ICP + map increment). Super-LIO's timing is the sum
  of its four module means. The two definitions are comparable but not identical.
- ATE uses Umeyama SE(3) alignment with the official prism lever arm. The paper used evo, and its
  exact handling of the lever arm and of time association is not stated. Without the lever arm,
  both methods get 0.26-0.28 m.
- ROS_DOMAIN_ID 265 needs the custom FastDDS profile (`domainIDGain=100`), which the image sets by
  default.
- CPU only; no GPU is needed or used.
