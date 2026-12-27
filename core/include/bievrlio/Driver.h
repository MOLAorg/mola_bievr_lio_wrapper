/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 See THIRD_PARTY_NOTICES.md: drives BIEVR-LIO (third_party/bievr_lio),
 copyright Autonomous Systems Lab, ETH Zurich.
*/

/**
 * @file   Driver.h
 * @brief  ROS-free, MOLA-free front end of the vendored BIEVR-LIO odometry.
 *
 * Plain C++17 types only, so that the MOLA module (C++17) can use it while
 * the vendored upstream library builds as C++20 behind it.
 */
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace bievrlio
{
/** One IMU reading, in the IMU frame (m/s^2, rad/s), absolute time [ns]. */
struct ImuSample
{
  int64_t t_ns = 0;
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
};

/** One LiDAR scan in the LiDAR frame, with the absolute time [ns] of each
 * point. With no per-point times, every point carries the scan time. */
struct Scan
{
  std::vector<Eigen::Vector3d> points;
  std::vector<int64_t> t_ns;

  /** End of the sweep [ns], not before the time of any point: what upstream
   * stamps the pose with. It may be later than the last point if the sweep
   * ends with missing returns. */
  int64_t end_ns = 0;
};

/** What became of one scan. */
enum class ScanStatus
{
  /** Registered to the map. */
  Registered,
  /** No point within the range limits: the pose is the IMU prediction. */
  Predicted,
  /** Consumed by the initialization, which gives no pose for it. */
  Initializing,
  /** Not processed, since the IMU stream does not cover the scan. */
  NoImu,
  /** Not processed, since it starts too long before the end of the previous
   * one (or before the IMU stream): upstream removes it. */
  Overlapped,
  /** The odometry failed at this scan, or at an earlier one. */
  Failed,
};

/** What the odometry returns for one scan. */
struct ScanResult
{
  ScanStatus status = ScanStatus::Failed;
  /** Why the scan has no pose, for NoImu and Failed. */
  std::string error;

  /** End of the sweep [ns], the stamp of the pose. */
  int64_t t_ns = 0;
  /** Pose of the IMU in the odometry world frame, whose Z axis is up. */
  std::optional<Eigen::Isometry3d> world_from_imu;

  /** Registration steps that did not converge: upstream goes on with the best
   * pose found. */
  size_t lm_not_converged = 0;
  /** True if the inertial window moved the biases after this scan. It does not
   * during the first scans, nor if its solver fails. */
  bool biases_updated = false;
  Eigen::Vector3d acc_bias = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();

  /** IMU samples of this scan interval, not counting the one that upstream
   * interpolates at the end of the sweep. */
  size_t imu_samples = 0;
  /** Points within the range limits. */
  size_t points_in_range = 0;
  /** Time from the last of those points, to which upstream de-skews the cloud,
   * to the end of the sweep, with which it stamps the pose [ns]. */
  int64_t deskew_lag_ns = 0;
  /** Map voxels after this scan. */
  size_t map_voxels = 0;

  /** Wall-clock and process CPU time spent in this scan [ms]. */
  double wall_ms = 0;
  double cpu_ms = 0;
};

enum class LogLevel
{
  Debug,
  Info,
  Warning,
  Error,
};

/** Configuration of the driver: BIEVR-LIO's own parameters, by their upstream
 * names, plus the pose of the IMU. */
struct DriverConfig
{
  /** name -> value (as text). Names are those of upstream's params.yaml and
   * sensor configuration files, as "section.key", e.g.
   * {"map.voxel_size_m","0.5"}. The parameters that only exist in its C++
   * structures go by their field name, see parameterNames().
   *
   * Absent ones take the value of upstream's params.yaml, not the default of
   * its C++ structures, except max_num_threads: here it is 1. Unknown names
   * throw. */
  std::map<std::string, std::string> params;

  /** Pose of the IMU in the LiDAR frame (T_lidar_imu). */
  Eigen::Isometry3d lidar_from_imu = Eigen::Isometry3d::Identity();

  /** Receives the messages of upstream's log. If empty, they are discarded. */
  std::function<void(LogLevel, const std::string &)> log;
};

/** Feeds BIEVR-LIO through its own synchronizer, as upstream's offline node
 * does: a scan is processed with the IMU samples since the end of the previous
 * scan, plus one interpolated at the end of its sweep.
 *
 * Thread safety: addImu() and lastImuTime() may be called from any thread,
 * concurrently with processScan(); processScan() itself must be called from
 * one thread at a time, in scan order. */
class Driver
{
public:
  explicit Driver(const DriverConfig & cfg);
  ~Driver();

  Driver(const Driver &) = delete;
  Driver & operator=(const Driver &) = delete;

  /** Parameter names accepted in DriverConfig::params. */
  static std::vector<std::string> parameterNames();

  /** The effective parameters, one "name: value" per line. */
  std::string describeConfig() const;

  /** Upstream's `preprocess.point_filter_num`: keep every n-th column of each
   * scan. Upstream applies it as it converts a message, before its core. */
  size_t pointFilterNum() const;

  void addImu(const ImuSample & s);

  /** Time of the newest IMU sample [ns], or INT64_MIN if none yet. */
  int64_t lastImuTime() const;

  /** Processes one scan. Never throws: a failure is reported in the result.
   *
   * A scan is processed only if there is an IMU sample at or after its end;
   * otherwise it is skipped (NoImu), and the odometry can go on.
   *
   * Upstream has no recovery from an exception, which ends its node, nor from
   * a pose that is not finite, from which every later one derives. After any
   * of them no later scan is processed. */
  ScanResult processScan(const Scan & scan);

  /** Centroids of the voxels of the current map, in the odometry world frame. */
  std::vector<Eigen::Vector3f> localMapPoints() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace bievrlio
