# mola_bievr_lio_wrapper

A [MOLA](https://github.com/MOLAorg/mola) wrapper around
[BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO) (robust LiDAR-inertial odometry through
bump-image-enhanced voxel maps) that mimics the interface of
[`mola-lidar-odometry-cli`](https://docs.mola-slam.org/latest/mola_lo_apps.html#mola-lidar-odometry-cli),
so BIEVR-LIO can be run on any MOLA-supported dataset for comparison against other
LiDAR odometry methods.

**Upstream:** [ethz-asl/BIEVR-LIO](https://github.com/ethz-asl/BIEVR-LIO) at commit
`c604b70c762ac160ea89296c74f870d0b2287bfe` (2026-12-20), its core vendored **unmodified**
under `third_party/` (see `THIRD_PARTY_NOTICES.md` for licenses and the paper to cite).

**Status:** research wrapper, used for cross-method benchmarking.

## What this provides

1. **`bievrlio::Driver`** (`core/`): a ROS-free, MOLA-free front end of upstream's core
   library. It feeds upstream's own synchronizer as its offline node does, so that each scan
   is processed with exactly the IMU samples that upstream would use: those since the end of
   the previous scan, plus one interpolated at the end of the sweep. Its header is plain
   C++17; upstream's C++20 stays inside the static library.
2. **`mola::BievrLioOdometry`**: an online module loadable from a `mola-cli` YAML
   (`type: mola::BievrLioOdometry`), publishing localization and map updates and drawing
   the trajectory and local map in the MOLA GUI. A scan waits until the IMU stream reaches
   the end of its sweep, then goes to a single-thread **FIFO** worker: no scan is ever
   dropped for lack of time.
3. **`mola-bievr-lio-cli`**: an offline CLI that feeds one observation at a time and waits
   until the module is idle, so no scan is dropped. Same flags as the other wrappers
   (`--input-rosbag2`, `--input-rosbag1`, `--input-kitti-seq`, `--input-rawlog`,
   `--lidar-topic`, `--imu-topic`, `--output-tum-path`, `--synthetic-imu`). It prints a
   `BIEVRLIO_STATS` line at the end (scans by status, warnings of the solvers, per-scan wall
   and CPU time, peak RSS).

## Build

```bash
cd ~/ros2_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
rosdep install --from-paths src/mola_bievr_lio_wrapper --ignore-src
colcon build --symlink-install --packages-select mola_bievr_lio_wrapper --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Dependencies: Eigen, oneTBB, Ceres Solver 2.2 (`libceres-dev`), MRPT and MOLA.

## Usage

```bash
# FoMo (ROS 2 bag):
mola-bievr-lio-cli -c pipelines/bievrlio-fomo.yaml \
  --input-rosbag2 /path/to/rosbag2.mcap \
  --lidar-topic /robosense/points --imu-topic /vectornav/imu \
  --output-tum-path out.tum

# KITTI (synthetic IMU, not a LIO test):
KITTI_BASE_DIR=/path/to/kitti mola-bievr-lio-cli -c pipelines/bievrlio-kitti.yaml \
  --input-kitti-seq 00 --output-tum-path out.tum

# Live, through mola-cli (see the header of the launch file):
MOLA_INPUT_ROSBAG2=... MOLA_LIDAR_TOPIC=... MOLA_IMU_TOPIC=... \
  mola-cli mola-cli-launchs/bievr_lio_from_rosbag2.yaml
```

## Parameters (`pipelines/*.yaml`)

**Of BIEVR-LIO**, by upstream's names and in the sections of its configuration files: `lidar`,
`map`, `preprocess`, `optimization`, `imu`, `debug` and `max_num_threads`. The parameters that
upstream only has in its C++ structures can be set too, by the name of their field, in the
section of their structure (`optimization`, `imu`) or in `pipeline`. Any unknown key is an
error.

`pipelines/params.yaml` sets every one of them to the value of upstream's `config/params.yaml`,
since its C++ structures have other defaults (e.g. without smoothing nor weighting of the
images), and all the pipelines import it: the settings are the same for every sensor. What
changes in each pipeline are the extrinsics, how to read the clouds, and the range limits:

| pipeline | `lidar.min_range_m`, `max_range_m` | origin |
|---|---|---|
| `bievrlio-newer-college-2021.yaml` | 0.5, 100 | upstream's `ncd.yaml`, same dataset |
| `bievrlio-grandtour.yaml` | 0.5, 100 | upstream's `grandtour.yaml`, same dataset |
| `bievrlio-geode-gamma.yaml` | 0.5, 200 | upstream's `gamma.yaml`, same device |
| `bievrlio-hilti2022.yaml` | 0.5, 100 | upstream's `grandtour.yaml`, same LiDAR (Hesai XT32) |
| `bievrlio-tiers.yaml` | 0.5, 100 | upstream's `ncd.yaml` and `enwide.yaml`, same LiDAR (Ouster OS0) |
| `bievrlio-botanic-livox.yaml` | 0.5, 200 | upstream's `gamma.yaml`, same LiDAR (Livox AVIA) |
| the rest | 1, 100 | the CIO-LIO and RKO-LIO wrappers |

`BIEVRLIO_MIN_RANGE`, `BIEVRLIO_MAX_RANGE` and `BIEVRLIO_MAX_NUM_THREADS` override them from
the environment.

**Of this wrapper:**

- `imu_pose_in_lidar` (T_lidar_imu) and `baselink2lidar_pose_str` (T_base_lidar), in
  MOLA's `x y z yaw_deg pitch_deg roll_deg` convention: same keys as the CIO-LIO, RKO-LIO,
  DLIO, Fast-LIO2, GLIM and EllipseLIO wrappers. They replace upstream's `calibration`.
  BIEVR-LIO estimates the pose of the IMU; the reported pose is `base_link`'s.
- `lidar_sensor_label`, `imu_sensor_label` (env `BIEVRLIO_IMU_LABEL`), and the CLI's topics:
  they replace upstream's `topics`.
- `ignore_point_timestamps`: every point takes the scan time (for clouds the dataset
  already motion-compensated, e.g. GrandTour).
- `lidar_time_offset`: seconds added to every LiDAR timestamp (default 0), for clouds
  stamped at another instant than the sweep start their per-point times count from (NTU
  VIRAL and MCD).
- `scan_log_file` (env `BIEVRLIO_SCAN_LOG_FILE`): optional per-scan CSV.
- `map_update_decimation` (default 10): scans between updates of the local map (the
  centroids of its voxels) for its subscribers and the GUI.

## What happens to each scan

The scan log and `BIEVRLIO_STATS` count the scans by status. Whatever happens to a scan, the
run reaches its end and the trajectory is kept.

| status | counter | meaning | upstream's offline node |
|---|---|---|---|
| `registered` | `scans_ok` | registered to the map | the same |
| `initializing` | `scans_init` | consumed by the initialization, no pose | the same |
| `predicted` | `scans_predicted` | no point within the range limits: the pose is the IMU prediction | the same |
| `overlapped` | `scans_overlapped` | starts more than 20 ms before the end of the previous scan, or before the IMU stream: removed | the same |
| `no_imu` | `scans_no_imu` | the IMU stream does not cover it, typically the last scan | it stays in its queue, never processed |
| `failed` | `scans_failed` | see below | |

- **The registration does not converge** (`lm_not_converged`): upstream logs a warning, takes
  the best pose found and goes on. So does this wrapper. With no correspondences at all, that
  pose is the IMU prediction, without any warning.
- **The solver of the inertial window fails:** upstream does not check it. The velocities,
  biases and gravity direction stay as they were, and the odometry goes on.
  `biases_not_updated` counts the poses after which the biases did not change; it is a few in
  every run, since the window needs some scans to start.
- **An exception, or a pose that is not finite:** upstream has no recovery. An exception ends
  its node, and from a pose that is not finite it only derives others alike. Here the odometry
  stops at that scan (`failed`, as all those after it), and the trajectory up to it is kept.
- **An empty cloud**: upstream skips the message. It counts as `failed`, and the odometry goes
  on.

Scans older than the last one are dropped (`scans_out_of_order`), as upstream does.

## Stamps

As upstream does, the pose is stamped at the end of the sweep: the latest time among all of its
points, missing returns included (unless their time is over 0.2 s away, which upstream takes for
a wrong one). The cloud, however, is de-skewed to the last point within the range limits. If a
sweep ends with missing returns, the registration gives the pose at that earlier instant, and
upstream takes it as the pose at the end of the sweep. The scan log has this time as
`deskew_lag_ms`, and `BIEVRLIO_STATS` its mean and maximum. It is zero if some beam always has
a return at the end of the sweep, and otherwise a few milliseconds on average, with peaks of
tens of milliseconds.

## Known limitations

- **Start-up.** BIEVR-LIO estimates the direction of gravity and the gyroscope bias once, from
  the first 0.2 s, assuming the platform is at rest; the inertial window refines them later. The
  scans in that time have no pose.
- **IMU-less datasets.** KITTI results are not a LIO test: the prediction comes from a
  stationary, synthetic IMU.

## Notes

- `max_num_threads` is 1 here, and 0 (all the cores) in upstream. As in upstream's nodes, the
  limit applies to the parallel regions of the whole process, by means of
  `tbb::global_control`. With one thread, repeated runs give identical trajectories. So did
  8 threads in the recording where it was checked, but upstream's parallel sorts leave the
  order of ties open.
- `core/test/test_against_upstream.cpp` checks that `bievrlio::Driver` gives poses identical to
  those of the loop of upstream's offline node, on synthetic data.
- `bievrlio::Driver` biases its internal clock by 1 s: upstream keeps times as unsigned
  integers, and a sequence-relative clock (KITTI) starts at zero. The times in upstream's
  own messages carry that bias.
