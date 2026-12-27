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
 * @file   BievrLioOdometry.cpp
 * @brief  MOLA front-end module wrapping the BIEVR-LIO algorithm
 */
#include "BievrLioOdometry_Adapters.h"
//
#include <bievrlio/Driver.h>
#include <mola_bievr_lio_wrapper/BievrLioOdometry.h>
#include <mola_kernel/interfaces/VizInterface.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/core/lock_helper.h>
#include <mrpt/img/color_maps.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/viz/CPointCloudColoured.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/stock_objects.h>

#include <algorithm>
#include <chrono>
#include <iomanip>
#include <map>
#include <set>
#include <sstream>
#include <thread>

namespace mola
{
IMPLEMENTS_MRPT_OBJECT(BievrLioOdometry, FrontEndBase, mola)

namespace
{
/// Longest time [s] the module waits at shutdown for the queued scans.
constexpr double kMaxShutdownWaitSeconds = 30.0;

/// Age [s] of a scan that waits for the IMU from which a warning is given.
constexpr double kWarnImuWaitSeconds = 1.0;

/// The YAML keys of this module, other than the odometry's own parameters.
const std::set<std::string> kModuleKeys = {
  "lidar_sensor_label",
  "imu_sensor_label",
  "imu_pose_in_lidar",
  "baselink2lidar_pose_str",
  "ignore_point_timestamps",
  "lidar_time_offset",
  "save_trajectory_to_file",
  "trajectory_output_file",
  "scan_log_file",
  "map_update_decimation",
  "show_trajectory",
  "show_localmap",
  "camera_follows_vehicle",
  "current_pose_corner_size",
  "local_map_point_size",
  // Those of any module in a mola-cli launch file:
  "type",
  "name",
  "enabled",
  "raw_data_source",
  "verbosity_level",
  "execution_rate",
};

/// Parses "x y z yaw_deg pitch_deg roll_deg".
mrpt::poses::CPose3D parsePose6D(const std::string & s)
{
  std::istringstream iss(s);
  double x = 0;
  double y = 0;
  double z = 0;
  double yaw = 0;
  double pitch = 0;
  double roll = 0;
  if (!(iss >> x >> y >> z >> yaw >> pitch >> roll)) {
    THROW_EXCEPTION_FMT(
      "Could not parse pose string '%s' (expected: 'x y z yaw_deg pitch_deg roll_deg')", s.c_str());
  }
  return {x, y, z, mrpt::DEG2RAD(yaw), mrpt::DEG2RAD(pitch), mrpt::DEG2RAD(roll)};
}

Eigen::Isometry3d poseToIsometry(const mrpt::poses::CPose3D & p)
{
  Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
  iso.linear() = p.getRotationMatrix().asEigen();
  iso.translation() = Eigen::Vector3d(p.x(), p.y(), p.z());
  return iso;
}

mrpt::poses::CPose3D isometryToPose(const Eigen::Isometry3d & iso)
{
  mrpt::math::CMatrixDouble44 m;
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) {
      m(r, c) = iso.matrix()(r, c);
    }
  }
  return mrpt::poses::CPose3D(m);
}

/// BIEVR-LIO's own parameters: every key that is not of this module. Those in a
/// section, as in upstream's files, are named "section.key". The driver
/// rejects the unknown ones.
std::map<std::string, std::string> upstreamParams(const mrpt::containers::yaml & cfg)
{
  std::map<std::string, std::string> params;
  for (const auto & [key, value] : cfg.asMap()) {
    const auto name = key.as<std::string>();
    if (kModuleKeys.count(name) != 0) {
      continue;
    }
    if (!value.isMap()) {
      params[name] = value.as<std::string>();
      continue;
    }
    for (const auto & [subKey, subValue] : value.asMap()) {
      params[name + "." + subKey.as<std::string>()] =
        subValue.isNullNode() ? std::string() : subValue.as<std::string>();
    }
  }
  return params;
}

/// Name of a status in the scan log.
const char * statusName(bievrlio::ScanStatus s)
{
  switch (s) {
    case bievrlio::ScanStatus::Registered:
      return "registered";
    case bievrlio::ScanStatus::Predicted:
      return "predicted";
    case bievrlio::ScanStatus::Initializing:
      return "initializing";
    case bievrlio::ScanStatus::NoImu:
      return "no_imu";
    case bievrlio::ScanStatus::Overlapped:
      return "overlapped";
    default:
      return "failed";
  }
}
}  // namespace

BievrLioOdometry::BievrLioOdometry() = default;
BievrLioOdometry::~BievrLioOdometry() { shutdownCleanup(); }

void BievrLioOdometry::onQuit() { shutdownCleanup(); }

void BievrLioOdometry::shutdownCleanup()
{
  if (shutdown_cleanup_done_.exchange(true)) {
    return;
  }

  // Process the scans still queued, so that the saved trajectory has them,
  // but never block the shutdown for long:
  flushPendingScans();
  const auto waitStart = std::chrono::steady_clock::now();
  const auto maxWait = std::chrono::duration<double>(kMaxShutdownWaitSeconds);
  while (isBusy() && std::chrono::steady_clock::now() - waitStart < maxWait) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  if (isBusy()) {
    MRPT_LOG_WARN_STREAM(
      "Shutdown: " << worker_lidar_.pendingTasks() << " queued LiDAR scans discarded after waiting "
                   << kMaxShutdownWaitSeconds << " s");
  }
  worker_lidar_.clear();

  if (save_trajectory_to_file_ && !trajectory_output_file_.empty()) {
    auto lck = mrpt::lockHelper(trajectory_mtx_);
    MRPT_LOG_INFO_STREAM(
      "Saving estimated trajectory with " << trajectory_.size() << " poses to '"
                                          << trajectory_output_file_ << "' (TUM format)");
    trajectory_.saveToTextFile_TUM(trajectory_output_file_);
  }
}

void BievrLioOdometry::initialize_frontend(const Yaml & cfg)
{
  MRPT_TRY_START

  std::string lidar_sensor_label = "lidar";
  std::string imu_sensor_label = "imu";
  YAML_LOAD_OPT(lidar_sensor_label, std::string);
  YAML_LOAD_OPT(imu_sensor_label, std::string);
  lidar_sensor_label_regex_ = std::regex(lidar_sensor_label);
  imu_sensor_label_regex_ = std::regex(imu_sensor_label);

  // Same key names and conventions as the DLIO, Fast-LIO2, GLIM and
  // EllipseLIO wrappers, so that the per-dataset values carry over.
  std::string imu_pose_in_lidar = "0 0 0 0 0 0";
  YAML_LOAD_OPT(imu_pose_in_lidar, std::string);
  imu_pose_in_lidar_ = parsePose6D(imu_pose_in_lidar);

  std::string baselink2lidar_pose_str = "0 0 0 0 0 0";
  YAML_LOAD_OPT(baselink2lidar_pose_str, std::string);
  baselink_pose_of_lidar_ = parsePose6D(baselink2lidar_pose_str);
  output_frame_id_ =
    baselink_pose_of_lidar_ == mrpt::poses::CPose3D::Identity() ? "lidar" : "base_link";

  YAML_LOAD_MEMBER_OPT(ignore_point_timestamps, bool);
  YAML_LOAD_MEMBER_OPT(lidar_time_offset, double);
  YAML_LOAD_MEMBER_OPT(save_trajectory_to_file, bool);
  YAML_LOAD_MEMBER_OPT(trajectory_output_file, std::string);
  YAML_LOAD_MEMBER_OPT(scan_log_file, std::string);
  YAML_LOAD_MEMBER_OPT(map_update_decimation, int);

  YAML_LOAD_OPT3(visualization_params_, show_trajectory, bool);
  YAML_LOAD_OPT3(visualization_params_, show_localmap, bool);
  YAML_LOAD_OPT3(visualization_params_, camera_follows_vehicle, bool);
  YAML_LOAD_OPT3(visualization_params_, current_pose_corner_size, float);
  YAML_LOAD_OPT3(visualization_params_, local_map_point_size, float);

  bievrlio::DriverConfig dcfg;
  dcfg.params = upstreamParams(cfg);
  dcfg.lidar_from_imu = poseToIsometry(imu_pose_in_lidar_);
  dcfg.log = [this](bievrlio::LogLevel level, const std::string & text) {
    onUpstreamLog(level, text);
  };

  driver_ = std::make_unique<bievrlio::Driver>(dcfg);

  if (!scan_log_file_.empty()) {
    scan_log_.open(scan_log_file_);
    ASSERTMSG_(scan_log_.is_open(), "Cannot write scan_log_file: " + scan_log_file_);
    scan_log_ << "t,status,wall_ms,cpu_ms,imu_samples,points_in,points_in_range,map_voxels,"
                 "deskew_lag_ms,lm_not_converged,biases_updated,bax,bay,baz,bgx,bgy,bgz\n";
  }

  MRPT_LOG_INFO_STREAM(
    "BievrLioOdometry initialized. lidar_sensor_label='"
    << lidar_sensor_label << "' imu_sensor_label='" << imu_sensor_label << "' imu_pose_in_lidar='"
    << imu_pose_in_lidar << "' baselink2lidar='" << baselink2lidar_pose_str
    << "' ignore_point_timestamps=" << ignore_point_timestamps_
    << " lidar_time_offset=" << lidar_time_offset_ << "\nEffective BIEVR-LIO parameters:\n"
    << driver_->describeConfig());

  MRPT_TRY_END
}

void BievrLioOdometry::onNewObservation(const mrpt::obs::CObservation::ConstPtr & o)
{
  MRPT_TRY_START
  ASSERT_(o);

  if (std::regex_match(o->sensorLabel, imu_sensor_label_regex_)) {
    onImuObservation(o);
  } else if (std::regex_match(o->sensorLabel, lidar_sensor_label_regex_)) {
    onLidarObservation(o);
  }
  MRPT_TRY_END
}

void BievrLioOdometry::onImuObservation(const mrpt::obs::CObservation::ConstPtr & o)
{
  auto imu = std::dynamic_pointer_cast<const mrpt::obs::CObservationIMU>(o);
  if (!imu || !driver_) {
    return;
  }

  // Cheap: buffered synchronously, never dropped. The worker takes from this
  // buffer the samples each scan needs.
  const auto s = toBievrLioImu(*imu);
  driver_->addImu(s);
  dispatchReadyScans(s.t_ns);
}

void BievrLioOdometry::onLidarObservation(const mrpt::obs::CObservation::ConstPtr & o)
{
  auto pc = std::dynamic_pointer_cast<const mrpt::obs::CObservationPointCloud>(o);
  if (!pc || !driver_) {
    return;
  }
  // Applied here, once, so that every time taken from the scan below is on
  // the corrected clock.
  if (lidar_time_offset_ != 0.0) {
    pc = withTimeOffset(*pc, lidar_time_offset_);
  }

  // Processed only once the IMU stream reaches the end of the sweep, so that
  // the scan interval gets all its samples (see dispatchReadyScans()).
  const ScanOptions opts{ignore_point_timestamps_, driver_->pointFilterNum()};
  {
    auto lck = mrpt::lockHelper(pending_mtx_);
    pending_scans_.emplace_back(scanEndTime(*pc, opts), pc);
  }
  dispatchReadyScans(toNanoseconds(pc->timestamp));
}

void BievrLioOdometry::dispatchReadyScans(int64_t nowNs)
{
  const int64_t lastImu = driver_->lastImuTime();

  auto lck = mrpt::lockHelper(pending_mtx_);
  // As upstream's synchronizer: a sample at the very end of the sweep is enough.
  while (!pending_scans_.empty() && pending_scans_.front().first <= lastImu) {
    dispatchScan(pending_scans_.front().first, pending_scans_.front().second);
    pending_scans_.pop_front();
  }

  if (!pending_scans_.empty()) {
    const double wait = static_cast<double>(nowNs - pending_scans_.front().first) * 1e-9;
    if (wait > kWarnImuWaitSeconds) {
      MRPT_LOG_THROTTLE_WARN_FMT(
        5.0, "%zu scan(s) waiting for IMU data, the oldest one for %.3f s", pending_scans_.size(),
        wait);
    }
  }
}

void BievrLioOdometry::dispatchScan(int64_t endNs, const mrpt::obs::CObservation::ConstPtr & o)
{
  if (endNs <= last_dispatched_end_) {
    size_t n = 0;
    {
      auto lck = mrpt::lockHelper(trajectory_mtx_);
      n = ++stats_.scans_out_of_order;
    }
    MRPT_LOG_THROTTLE_WARN_FMT(
      5.0, "Dropped %zu scan(s) older than the last registered one (latest: %.3f s behind)", n,
      static_cast<double>(last_dispatched_end_ - endNs) * 1e-9);
    return;
  }
  last_dispatched_end_ = endNs;
  enqueueScan(o);
}

void BievrLioOdometry::flushPendingScans()
{
  auto lck = mrpt::lockHelper(pending_mtx_);
  while (!pending_scans_.empty()) {
    dispatchScan(pending_scans_.front().first, pending_scans_.front().second);
    pending_scans_.pop_front();
  }
}

void BievrLioOdometry::enqueueScan(const mrpt::obs::CObservation::ConstPtr & o)
{
  tasks_in_flight_++;
  auto fut = worker_lidar_.enqueue(&BievrLioOdometry::processLidarScan, this, o);
  (void)fut;
}

void BievrLioOdometry::processLidarScan(mrpt::obs::CObservation::ConstPtr o)
{
  // On the worker thread an exception would be lost in the discarded future:
  // report it, and always release the in-flight count, or isBusy() would
  // stay true forever.
  try {
    processLidarScanImpl(o);
  } catch (const std::exception & e) {
    MRPT_LOG_ERROR_STREAM("Error processing a LiDAR scan: " << e.what());
  } catch (...) {
    MRPT_LOG_ERROR("Unknown error processing a LiDAR scan");
  }
  tasks_in_flight_--;
}

void BievrLioOdometry::processLidarScanImpl(const mrpt::obs::CObservation::ConstPtr & o)
{
  auto pc = std::dynamic_pointer_cast<const mrpt::obs::CObservationPointCloud>(o);
  if (!pc || !driver_) {
    return;
  }

  const ScanOptions opts{ignore_point_timestamps_, driver_->pointFilterNum()};
  const auto scan = toBievrLioScan(*pc, opts);
  const auto r = driver_->processScan(scan);

  countResult(r);
  logResult(r, scan.points.size());
  publishOutput(r);
}

void BievrLioOdometry::countResult(const bievrlio::ScanResult & r)
{
  auto lck = mrpt::lockHelper(trajectory_mtx_);
  switch (r.status) {
    case bievrlio::ScanStatus::Registered:
      stats_.scans_ok++;
      break;
    case bievrlio::ScanStatus::Predicted:
      stats_.scans_predicted++;
      break;
    case bievrlio::ScanStatus::Initializing:
      stats_.scans_init++;
      break;
    case bievrlio::ScanStatus::NoImu:
      stats_.scans_no_imu++;
      break;
    case bievrlio::ScanStatus::Overlapped:
      stats_.scans_overlapped++;
      break;
    case bievrlio::ScanStatus::Failed:
      stats_.scans_failed++;
      break;
  }
  if (r.lm_not_converged > 0) {
    stats_.lm_not_converged++;
  }
  if (r.world_from_imu && !r.biases_updated) {
    stats_.biases_not_updated++;
  }
  const double lagMs = static_cast<double>(r.deskew_lag_ns) * 1e-6;
  stats_.deskew_lag_ms_sum += lagMs;
  stats_.deskew_lag_ms_max = std::max(stats_.deskew_lag_ms_max, lagMs);
  stats_.wall_ms_sum += r.wall_ms;
  stats_.cpu_ms_sum += r.cpu_ms;
  stats_.wall_ms_max = std::max(stats_.wall_ms_max, r.wall_ms);
}

void BievrLioOdometry::logResult(const bievrlio::ScanResult & r, size_t pointsIn)
{
  const double t = static_cast<double>(r.t_ns) * 1e-9;

  if (scan_log_.is_open()) {
    scan_log_ << std::fixed << std::setprecision(6) << t << ',' << statusName(r.status) << ','
              << std::setprecision(3) << r.wall_ms << ',' << r.cpu_ms << ',' << r.imu_samples << ','
              << pointsIn << ',' << r.points_in_range << ',' << r.map_voxels << ','
              << static_cast<double>(r.deskew_lag_ns) * 1e-6 << ',' << r.lm_not_converged << ','
              << (r.biases_updated ? 1 : 0) << std::setprecision(6);
    for (const auto & bias : {r.acc_bias, r.gyro_bias}) {
      for (int i = 0; i < 3; i++) {
        scan_log_ << ',' << bias[i];
      }
    }
    scan_log_ << '\n';
  }

  if (r.status == bievrlio::ScanStatus::Registered) {
    return;
  }
  const std::string text = mrpt::format(
    "Scan at t=%.6f %s%s%s", t, statusName(r.status), r.error.empty() ? "" : ": ", r.error.c_str());
  if (r.status == bievrlio::ScanStatus::Initializing) {
    MRPT_LOG_INFO(text);
  } else {
    MRPT_LOG_WARN(text);
  }
}

void BievrLioOdometry::onUpstreamLog(bievrlio::LogLevel level, const std::string & text)
{
  switch (level) {
    case bievrlio::LogLevel::Debug:
      MRPT_LOG_DEBUG(text);
      break;
    case bievrlio::LogLevel::Info:
      MRPT_LOG_INFO(text);
      break;
    case bievrlio::LogLevel::Warning:
      MRPT_LOG_WARN(text);
      break;
    case bievrlio::LogLevel::Error:
      MRPT_LOG_ERROR(text);
      break;
  }
}

void BievrLioOdometry::publishOutput(const bievrlio::ScanResult & r)
{
  if (!r.world_from_imu) {
    return;
  }
  const auto pose = worldFromBaseLink(
    isometryToPose(*r.world_from_imu), imu_pose_in_lidar_, baselink_pose_of_lidar_);
  const auto stamp = fromNanoseconds(r.t_ns);
  {
    auto lck = mrpt::lockHelper(trajectory_mtx_);
    trajectory_.insert(stamp, pose);
  }

  if (anyUpdateLocalizationSubscriber()) {
    LocalizationUpdate lu;
    lu.timestamp = stamp;
    lu.reference_frame = "map";
    lu.child_frame = output_frame_id_;
    lu.method = "bievr_lio";
    lu.pose = pose.asTPose();
    advertiseUpdatedLocalization(lu);
  }

  const bool refreshMap = ++scans_since_map_update_ >= map_update_decimation_;
  if (refreshMap) {
    scans_since_map_update_ = 0;
  }

  if (refreshMap && anyUpdateMapSubscriber()) {
    auto pts = mrpt::maps::CSimplePointsMap::Create();
    for (const auto & p : driver_->localMapPoints()) {
      pts->insertPointFast(p.x(), p.y(), p.z());
    }
    MapUpdate mu;
    mu.timestamp = stamp;
    mu.reference_frame = "map";
    mu.method = "bievr_lio";
    mu.map_name = "local_map";
    mu.map = pts;
    mu.keep_last_one_only = true;
    advertiseUpdatedMap(mu);
  }

  updateVisualization(pose, r, refreshMap);
}

mrpt::poses::CPose3D BievrLioOdometry::worldFromBaseLink(
  const mrpt::poses::CPose3D & worldFromImu, const mrpt::poses::CPose3D & imuPoseInLidar,
  const mrpt::poses::CPose3D & lidarPoseInBaseLink)
{
  mrpt::poses::CPose3D baseLinkPoseInImu = lidarPoseInBaseLink + imuPoseInLidar;
  baseLinkPoseInImu.inverse();
  return worldFromImu + baseLinkPoseInImu;
}

void BievrLioOdometry::updateVisualization(
  const mrpt::poses::CPose3D & pose, const bievrlio::ScanResult & r, bool refreshMap)
{
  if (!visualizer_) {
    return;
  }

  if (visualization_params_.current_pose_corner_size > 0) {
    auto glVehicle = mrpt::viz::CSetOfObjects::Create();
    glVehicle->insert(
      mrpt::viz::stock_objects::CornerXYZ(visualization_params_.current_pose_corner_size));
    glVehicle->setPose(pose);
    visualizer_->update_3d_object("bievrlio/vehicle", glVehicle);
  }

  updateVisualizationPath(pose);
  if (refreshMap) {
    updateVisualizationLocalMap();
  }

  if (visualization_params_.camera_follows_vehicle) {
    const mrpt::math::TPoint3Df lookAt(pose.x(), pose.y(), pose.z());
    visualizer_->update_viewport_look_at(lookAt);
  }

  if (!gui_created_) {
    internalBuildGUI();
    gui_created_ = true;
  }
  if (gui_.lbStatus) {
    gui_.lbStatus->set(mrpt::format(
      "t=%.03f | map voxels: %zu | busy: %s\nscan: %.1f ms, %zu points, %zu IMU samples",
      static_cast<double>(r.t_ns) * 1e-9, r.map_voxels, isBusy() ? "yes" : "no", r.wall_ms,
      r.points_in_range, r.imu_samples));
  }
}

void BievrLioOdometry::updateVisualizationPath(const mrpt::poses::CPose3D & pose)
{
  if (!visualization_params_.show_trajectory) {
    visualizer_->update_3d_object("bievrlio/path", mrpt::viz::CSetOfObjects::Create());
    return;
  }

  if (!gl_estimated_path_) {
    gl_estimated_path_ = mrpt::viz::CSetOfLines::Create();
    gl_estimated_path_->setColor_u8(0x20, 0x20, 0xe0, 0xff);
  }

  const auto t = pose.translation();
  if (gl_estimated_path_->empty()) {
    gl_estimated_path_->appendLine(t, t);
  } else {
    gl_estimated_path_->appendLineStrip(t);
  }

  // A fresh copy for the GUI thread, so this buffer can keep growing.
  auto pathGrp = mrpt::viz::CSetOfObjects::Create();
  pathGrp->insert(mrpt::viz::CSetOfLines::Create(*gl_estimated_path_));
  visualizer_->update_3d_object("bievrlio/path", pathGrp);
}

void BievrLioOdometry::updateVisualizationLocalMap()
{
  if (!visualization_params_.show_localmap) {
    visualizer_->update_3d_object("bievrlio/localmap", mrpt::viz::CSetOfObjects::Create());
    return;
  }

  const auto mapPts = driver_->localMapPoints();
  if (mapPts.empty()) {
    return;
  }

  auto pointsMap = mrpt::maps::CSimplePointsMap::Create();
  pointsMap->reserve(mapPts.size());
  for (const auto & p : mapPts) {
    pointsMap->insertPointFast(p.x(), p.y(), p.z());
  }

  auto glCloud = mrpt::viz::CPointCloudColoured::Create();
  glCloud->loadFromPointsMap(pointsMap.get());
  glCloud->setPointSize(visualization_params_.local_map_point_size);

  const auto bbox = pointsMap->boundingBox();
  glCloud->recolorizeByCoordinate(bbox.min.z, bbox.max.z, 2 /*Z*/, mrpt::img::TColormap::cmJET);

  auto grp = mrpt::viz::CSetOfObjects::Create();
  grp->insert(glCloud);
  visualizer_->update_3d_object("bievrlio/localmap", grp);
}

void BievrLioOdometry::internalBuildGUI()
{
  using namespace mola::gui;

  gui_.lbStatus = std::make_shared<LiveString>(" ");

  Tab tab;
  tab.title = "Status";
  tab.widgets.emplace_back(Label{gui_.lbStatus});
  tab.widgets.emplace_back(CheckBox{
    "Show trajectory", visualization_params_.show_trajectory,
    [this](bool checked) { visualization_params_.show_trajectory = checked; }});
  tab.widgets.emplace_back(CheckBox{
    "Show local map", visualization_params_.show_localmap,
    [this](bool checked) { visualization_params_.show_localmap = checked; }});
  tab.widgets.emplace_back(CheckBox{
    "Camera follows vehicle", visualization_params_.camera_follows_vehicle,
    [this](bool checked) { visualization_params_.camera_follows_vehicle = checked; }});

  WindowDescription desc;
  desc.title = "BIEVR-LIO";
  desc.position = {5, 700};
  desc.size = {320, 0};
  desc.tabs.emplace_back(std::move(tab));

  visualizer_->create_subwindow_from_description(desc);
}

void BievrLioOdometry::spinOnce() {}

bool BievrLioOdometry::isBusy() const
{
  return tasks_in_flight_.load() > 0 || worker_lidar_.pendingTasks() > 0;
}

mrpt::poses::CPose3DInterpolator BievrLioOdometry::estimatedTrajectory() const
{
  auto lck = mrpt::lockHelper(trajectory_mtx_);
  return trajectory_;
}

BievrLioOdometry::RunStats BievrLioOdometry::runStats() const
{
  auto lck = mrpt::lockHelper(trajectory_mtx_);
  return stats_;
}

}  // namespace mola
