/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 See THIRD_PARTY_NOTICES.md: wraps BIEVR-LIO (third_party/bievr_lio),
 copyright Autonomous Systems Lab, ETH Zurich.
*/

/**
 * @file   BievrLioOdometry.h
 * @brief  MOLA front-end module wrapping the BIEVR-LIO algorithm
 */
#pragma once

#include <mola_kernel/GuiWidgetDescription.h>
#include <mola_kernel/interfaces/FrontEndBase.h>
#include <mola_kernel/interfaces/LocalizationSourceBase.h>
#include <mola_kernel/interfaces/MapSourceBase.h>
#include <mrpt/core/WorkerThreadsPool.h>
#include <mrpt/poses/CPose3DInterpolator.h>
#include <mrpt/viz/CSetOfLines.h>

#include <atomic>
#include <cstdint>
#include <deque>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <regex>
#include <string>
#include <utility>

namespace bievrlio
{
class Driver;
struct ScanResult;
enum class LogLevel;
}  // namespace bievrlio

namespace mola
{
/** MOLA online front-end wrapping the BIEVR-LIO LiDAR-inertial odometry
 * (see `bievrlio::Driver` and the vendored upstream code in `third_party/`).
 *
 * Consumes `mrpt::obs::CObservationPointCloud` (LiDAR) and
 * `mrpt::obs::CObservationIMU` (IMU) observations and publishes live
 * localization and map updates via `LocalizationSourceBase`/`MapSourceBase`,
 * and draws the trajectory and local map in the MOLA GUI if there is one.
 *
 * A scan is processed only once the IMU stream has reached the end of its
 * sweep, however long that takes, as upstream's own nodes do. Scans are
 * processed in FIFO order on one worker thread: none is ever dropped, so a
 * slow CPU makes a live run lag behind rather than skip scans. The offline CLI
 * feeds one observation at a time and waits for `isBusy()` to clear before the
 * next one.
 *
 * \ingroup mola_bievr_lio_wrapper_grp
 */
class BievrLioOdometry : public FrontEndBase, public LocalizationSourceBase, public MapSourceBase
{
  DEFINE_MRPT_OBJECT(BievrLioOdometry, mola)

public:
  BievrLioOdometry();
  ~BievrLioOdometry() override;

  // ExecutableBase
  void spinOnce() override;
  void onQuit() override;

  // RawDataConsumer
  void onNewObservation(const mrpt::obs::CObservation::ConstPtr & o) override;

  /** True while the LiDAR worker still has a scan queued or running. */
  bool isBusy() const;

  /** Gives up on the scans still waiting for the IMU, at the end of a dataset
   * whose IMU stream ends before the LiDAR one. Upstream does not process them
   * either: they are counted in `RunStats::scans_no_imu`. */
  void flushPendingScans();

  /** Trajectory accumulated so far, in the output frame (`base_link`, or
   * the LiDAR when `baselink2lidar_pose_str` is the identity). */
  mrpt::poses::CPose3DInterpolator estimatedTrajectory() const;

  /** Totals over the run, for logs and benchmarks. */
  struct RunStats
  {
    /// Scans registered to the map.
    size_t scans_ok = 0;
    /// Scans whose pose is the IMU prediction: no point within the range limits.
    size_t scans_predicted = 0;
    /// Scans consumed by the initialization, without a pose.
    size_t scans_init = 0;
    /// Scans that the IMU stream does not cover, without a pose.
    size_t scans_no_imu = 0;
    /// Scans that upstream removes, since they start more than 20 ms before the
    /// end of the previous one, or before the IMU stream.
    size_t scans_overlapped = 0;
    /// Scans without a pose since the odometry failed, at them or before.
    size_t scans_failed = 0;
    /// Scans whose registration did not converge. They count as registered too.
    size_t lm_not_converged = 0;
    /// Scans with a pose after which the inertial window left the biases as
    /// they were: the first ones, and any failure of its solver.
    size_t biases_not_updated = 0;
    /// Scans older than one already registered (e.g. a stale first message).
    size_t scans_out_of_order = 0;
    double wall_ms_sum = 0;
    double cpu_ms_sum = 0;
    double wall_ms_max = 0;
    /// Time from the last point within the range limits, the instant to which
    /// upstream de-skews, to the stamp of the pose.
    double deskew_lag_ms_sum = 0;
    double deskew_lag_ms_max = 0;
  };
  RunStats runStats() const;

  /** The pose this module reports, from the IMU pose BIEVR-LIO estimates:
   *   T_w_base = T_w_imu . T_lidar_imu^-1 . T_base_lidar^-1
   * @param worldFromImu        what BIEVR-LIO estimates, `T_w_imu`.
   * @param imuPoseInLidar      `T_lidar_imu`, YAML `imu_pose_in_lidar`.
   * @param lidarPoseInBaseLink `T_base_lidar`, YAML `baselink2lidar_pose_str`.
   */
  static mrpt::poses::CPose3D worldFromBaseLink(
    const mrpt::poses::CPose3D & worldFromImu, const mrpt::poses::CPose3D & imuPoseInLidar,
    const mrpt::poses::CPose3D & lidarPoseInBaseLink);

protected:
  void initialize_frontend(const Yaml & cfg) override;

private:
  void onLidarObservation(const mrpt::obs::CObservation::ConstPtr & o);
  void onImuObservation(const mrpt::obs::CObservation::ConstPtr & o);
  void dispatchReadyScans(int64_t nowNs);
  /// Sends a pending scan to the worker, unless it is older than the last
  /// one sent: the odometry needs its scans in time order.
  void dispatchScan(int64_t endNs, const mrpt::obs::CObservation::ConstPtr & o);
  void enqueueScan(const mrpt::obs::CObservation::ConstPtr & o);
  void processLidarScan(mrpt::obs::CObservation::ConstPtr o);
  void processLidarScanImpl(const mrpt::obs::CObservation::ConstPtr & o);
  void countResult(const bievrlio::ScanResult & r);
  void logResult(const bievrlio::ScanResult & r, size_t pointsIn);
  void publishOutput(const bievrlio::ScanResult & r);
  void onUpstreamLog(bievrlio::LogLevel level, const std::string & text);
  void shutdownCleanup();

  // --- GUI / 3D scene visualization (mola_viz / mola_viz_imgui) ---
  void updateVisualization(
    const mrpt::poses::CPose3D & pose, const bievrlio::ScanResult & r, bool refreshMap);
  void updateVisualizationPath(const mrpt::poses::CPose3D & pose);
  void updateVisualizationLocalMap();
  void internalBuildGUI();

  std::regex lidar_sensor_label_regex_{"lidar"};
  std::regex imu_sensor_label_regex_{"imu"};

  /// T_lidar_imu: pose of the IMU in the LiDAR frame.
  mrpt::poses::CPose3D imu_pose_in_lidar_;

  /// T_base_lidar: pose of the LiDAR in `base_link`. Identity when the LiDAR
  /// itself is the reference frame.
  mrpt::poses::CPose3D baselink_pose_of_lidar_;

  /// Name of the frame the reported pose lands in.
  std::string output_frame_id_ = "lidar";

  /// Every point takes the scan time, whatever its own stamp says: for clouds
  /// already motion-compensated by the dataset.
  bool ignore_point_timestamps_ = false;

  /// Constant correction [s] added to every LiDAR timestamp, for a LiDAR whose
  /// stamps are consistently late or early against the IMU (e.g. clouds
  /// stamped at the end of the sweep while their per-point times count from
  /// its start).
  double lidar_time_offset_ = 0.0;

  std::unique_ptr<bievrlio::Driver> driver_;

  /// Scans waiting for the IMU stream to reach their end:
  /// (scan end time [ns], observation).
  std::deque<std::pair<int64_t, mrpt::obs::CObservation::ConstPtr>> pending_scans_;
  std::mutex pending_mtx_;
  /// End time of the last scan sent to the worker [ns] (under pending_mtx_).
  int64_t last_dispatched_end_ = std::numeric_limits<int64_t>::min();

  /// FIFO, never drop-old: every queued scan is processed.
  mrpt::WorkerThreadsPool worker_lidar_{1, mrpt::WorkerThreadsPool::POLICY_FIFO, "bievrlio_lidar"};
  std::atomic_int tasks_in_flight_{0};
  std::atomic_bool shutdown_cleanup_done_{false};

  mutable std::mutex trajectory_mtx_;
  mrpt::poses::CPose3DInterpolator trajectory_;
  RunStats stats_;

  /// As `mola::LidarOdometry`'s `estimated_trajectory` block, so that
  /// mola-cli can save the trajectory at exit.
  bool save_trajectory_to_file_ = false;
  std::string trajectory_output_file_;

  /// Optional CSV with one line per scan, see the README. Written from the
  /// worker thread only.
  std::string scan_log_file_;
  std::ofstream scan_log_;

  struct VisualizationParams
  {
    std::atomic_bool show_trajectory{true};
    std::atomic_bool show_localmap{true};
    std::atomic_bool camera_follows_vehicle{true};

    float current_pose_corner_size = 1.0f;
    float local_map_point_size = 2.0f;
  } visualization_params_;

  /// Scans between updates of the local map, for its subscribers and the GUI:
  /// every scan changes the map, and copying it is costly.
  int map_update_decimation_ = 10;

  /// Touched only from the LiDAR worker thread.
  mrpt::viz::CSetOfLines::Ptr gl_estimated_path_;
  int scans_since_map_update_ = 0;
  bool gui_created_ = false;

  struct Gui
  {
    mola::gui::LiveString::Ptr lbStatus;
  } gui_;
};

}  // namespace mola
