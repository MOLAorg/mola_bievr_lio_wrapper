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
 * @file   Driver.cpp
 * @brief  ROS-free, MOLA-free front end of the vendored BIEVR-LIO odometry.
 */
#include "UpstreamLog.h"
#include "UpstreamMap.h"
//
#include <bievr_lio/pipeline.h>
#include <bievr_lio/synchronizer.h>
#include <bievr_lio/timing.h>
#include <bievrlio/Driver.h>
#include <tbb/global_control.h>
#include <tbb/task_arena.h>
#include <time.h>

#include <algorithm>
#include <charconv>
#include <chrono>
#include <deque>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace bievrlio
{
namespace
{
/// The driver whose upstream code runs in this thread, for onUpstreamLog().
struct LogTarget
{
  const std::function<void(LogLevel, const std::string &)> * log = nullptr;
  size_t lm_not_converged = 0;
};
thread_local LogTarget * activeLogTarget = nullptr;

struct ScopedLogTarget
{
  explicit ScopedLogTarget(LogTarget & t) { activeLogTarget = &t; }
  ~ScopedLogTarget() { activeLogTarget = nullptr; }
  ScopedLogTarget(const ScopedLogTarget &) = delete;
  ScopedLogTarget & operator=(const ScopedLogTarget &) = delete;
};

double processCpuMs()
{
  timespec now{};
  clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &now);
  return static_cast<double>(now.tv_sec) * 1e3 + static_cast<double>(now.tv_nsec) * 1e-6;
}

/// All of upstream's parameters: those of its core, and those that its nodes
/// apply. The values are those of its params.yaml, and those of the loader of
/// that file for the parameters that are not in it.
struct Params
{
  Params()
  {
    core.map.px_size = 0.05;
    core.map.voxel_size = 0.5;
    core.map.norm_tol_deg = 3.0;
    core.map.smooth = true;
    core.map.weighted = true;
    core.map.max_size = 1500000;
    core.map_frame = "odom";
    core.preprocess.downsample_resolution = 0.1;
    core.preprocess.informed_sampling = true;
    core.preprocess.min_range = 0.5;
    core.preprocess.max_range = 100.0;
    core.registration.huber_delta = 0.1;
    core.registration.img_residual = true;
    core.registration.img_jacobian = true;
    core.imu.window_length_s = 10.0;
    core.imu.t_init = 0.2;
    core.imu.normalized = -1.0;
    core.body_frame = "imu";
  }

  bievr::Pipeline::Config core;
  size_t point_filter_num = 1;
  size_t max_num_threads = 1;
};

/// Calls f(name, value, must_be_positive) for each parameter. The names are
/// those of upstream's configuration files or, for what these do not have, the
/// name of the C++ field.
template <typename PARAMS, typename F>
void visitParams(PARAMS & p, F && f)
{
  auto & c = p.core;
  f("lidar.min_range_m", c.preprocess.min_range, false);
  f("lidar.max_range_m", c.preprocess.max_range, false);

  f("map.pixel_size_m", c.map.px_size, true);
  f("map.voxel_size_m", c.map.voxel_size, true);
  f("map.normal_tolerance_deg", c.map.norm_tol_deg, true);
  f("map.smooth", c.map.smooth, false);
  f("map.weighted", c.map.weighted, false);
  f("map.max_size", c.map.max_size, true);
  f("map.frame", c.map_frame, false);

  f("preprocess.downsample_resolution_m", c.preprocess.downsample_resolution, true);
  f("preprocess.informed_sampling", c.preprocess.informed_sampling, false);
  f("preprocess.point_filter_num", p.point_filter_num, true);

  f("optimization.huber_delta", c.registration.huber_delta, true);
  f("optimization.img_residual", c.registration.img_residual, false);
  f("optimization.img_jacobian", c.registration.img_jacobian, false);
  f("optimization.max_iterations", c.registration.max_iterations, true);
  f("optimization.lm_max_iterations", c.registration.lm_max_iterations, true);
  f("optimization.lm_init_lambda_factor", c.registration.lm_init_lambda_factor, false);
  f("optimization.rotation_epsilon", c.registration.rotation_epsilon, true);
  f("optimization.transformation_epsilon", c.registration.transformation_epsilon, true);
  f("optimization.lm_debug_print", c.registration.lm_debug_print, false);

  f("imu.window_s", c.imu.window_length_s, true);
  f("imu.t_init", c.imu.t_init, true);
  f("imu.normalized", c.imu.normalized, false);
  f("imu.gyro_oversample_freq", c.imu.gyro_oversample_freq, true);
  f("imu.frame", c.body_frame, false);

  f("pipeline.min_points_for_map_init", c.min_points_for_map_init, false);
  f("pipeline.map_size_running_threshold", c.map_size_running_threshold, false);
  f("pipeline.informed_sample_count", c.informed_sample_count, false);
  f("pipeline.min_map_size_for_imu_opt", c.min_map_size_for_imu_opt, false);
  f("pipeline.min_imu_integrators_for_opt", c.min_imu_integrators_for_opt, false);
  f("pipeline.gravity_prior_weight", c.gravity_prior_weight, false);

  f("debug.publish_all_clouds", c.publish_all_clouds, false);
  f("debug.timing", c.print_timing, false);
  f("debug.log", c.print_debug, false);
  f("debug.dashboard", c.print_dashboard, false);
  f("debug.dashboard_ascii_path", c.dashboard_ascii_path, false);
  f("debug.trajectory_path", c.log_path, false);

  f("max_num_threads", p.max_num_threads, false);
}

template <typename T>
void parseValue(const std::string & name, const std::string & text, bool positive, T & out)
{
  const auto fail = [&]() {
    throw std::invalid_argument("BIEVR-LIO parameter '" + name + "': invalid value '" + text + "'");
  };
  if constexpr (std::is_same_v<T, std::string>) {
    out = text;
  } else if constexpr (std::is_same_v<T, bool>) {
    const bool isTrue = text == "true" || text == "True";
    const bool isFalse = text == "false" || text == "False";
    if (!isTrue && !isFalse) {
      fail();
    }
    out = isTrue;
  } else {
    const char * end = text.data() + text.size();
    const auto res = std::from_chars(text.data(), end, out);
    if (res.ec != std::errc() || res.ptr != end || (positive && !(out > T(0)))) {
      fail();
    }
  }
}

Params parseParams(const std::map<std::string, std::string> & values)
{
  Params p;
  size_t used = 0;
  visitParams(p, [&](const std::string & name, auto & field, bool positive) {
    const auto it = values.find(name);
    if (it != values.end()) {
      parseValue(name, it->second, positive, field);
      used++;
    }
  });
  if (used != values.size()) {
    const auto known = Driver::parameterNames();
    for (const auto & [name, value] : values) {
      if (std::find(known.begin(), known.end(), name) == known.end()) {
        throw std::invalid_argument("Unknown BIEVR-LIO parameter '" + name + "'");
      }
    }
  }
  return p;
}

// Upstream keeps times as unsigned nanoseconds, which a dataset with a
// sequence-relative clock (starting at 0) could take below zero. Every time
// crosses into the odometry shifted by this bias; only differences matter to
// it.
constexpr int64_t kTimeBiasNs = INT64_C(1000000000);

uint64_t toUpstreamTime(int64_t tNs) { return static_cast<uint64_t>(tNs + kTimeBiasNs); }

/// As upstream's converter: the time of each point counts from the first one.
bievr::StampedIntensityPointcloud toUpstreamCloud(const Scan & scan)
{
  const size_t n = scan.points.size();
  const int64_t start = *std::min_element(scan.t_ns.begin(), scan.t_ns.end());

  bievr::StampedIntensityPointcloud cloud;
  cloud.resize(n);
  for (size_t i = 0; i < n; i++) {
    const double t = static_cast<double>(scan.t_ns[i] - start) * 1e-9;
    cloud.data().col(static_cast<Eigen::Index>(i)) << scan.points[i], t, 0.0;
  }
  cloud.stamp = toUpstreamTime(start);
  cloud.end_stamp = cloud.stamp + bievr::sToNs(static_cast<double>(scan.end_ns - start) * 1e-9);
  return cloud;
}

/// Fills in the points within the range limits, with upstream's criterion, and
/// the time from the last of them to the end of the sweep.
void describePointsInRange(const Scan & scan, const bievr::PreprocessConfig & cfg, ScanResult & r)
{
  int64_t last = std::numeric_limits<int64_t>::min();
  for (size_t i = 0; i < scan.points.size(); i++) {
    const double range = scan.points[i].norm();
    if (range >= cfg.min_range && range <= cfg.max_range) {
      r.points_in_range++;
      last = std::max(last, scan.t_ns[i]);
    }
  }
  r.deskew_lag_ns = r.points_in_range > 0 ? scan.end_ns - last : 0;
}

}  // namespace

void onUpstreamLog(lpp::internal::BaseSeverity severity, const std::string & text)
{
  if (activeLogTarget == nullptr) {
    return;
  }
  // The only trace that upstream leaves of this:
  if (text.find("lm not converged") != std::string::npos) {
    activeLogTarget->lm_not_converged++;
  }

  const auto & log = *activeLogTarget->log;
  if (!log) {
    return;
  }
  using lpp::internal::BaseSeverity;
  switch (severity) {
    case BaseSeverity::DEBUG:
      log(LogLevel::Debug, text);
      break;
    case BaseSeverity::INFO:
      log(LogLevel::Info, text);
      break;
    case BaseSeverity::WARN:
      log(LogLevel::Warning, text);
      break;
    default:
      log(LogLevel::Error, text);
      break;
  }
}

struct Driver::Impl
{
  explicit Impl(const DriverConfig & cfg) : params(parseParams(cfg.params)), log(cfg.log)
  {
    // As upstream's nodes: the limit of threads is that of the whole process.
    const size_t nThreads = params.max_num_threads > 0
                              ? params.max_num_threads
                              : static_cast<size_t>(tbb::this_task_arena::max_concurrency());
    threads.emplace(tbb::global_control::max_allowed_parallelism, nThreads);

    const Eigen::Isometry3d imuFromLidar = cfg.lidar_from_imu.inverse();
    params.core.T_I_L = bievr::Transform(imuFromLidar);

    LOG_SET_LEVEL(
      params.core.print_debug ? lpp::internal::BaseSeverity::DEBUG
                              : lpp::internal::BaseSeverity::INFO);

    LogTarget target{&log, 0};
    const ScopedLogTarget scope(target);
    pipeline = std::make_shared<bievr::Pipeline>(params.core);
    synchronizer = std::make_unique<bievr::Synchronizer>(pipeline);
    listenToPipeline();
  }

  Params params;
  std::function<void(LogLevel, const std::string &)> log;
  std::optional<tbb::global_control> threads;
  std::shared_ptr<bievr::Pipeline> pipeline;
  std::unique_ptr<bievr::Synchronizer> synchronizer;

  /// What the pipeline publishes while it processes one scan.
  struct Output
  {
    std::optional<Eigen::Isometry3d> world_from_imu;
    bool registered_cloud = false;
    Eigen::Vector3d acc_bias = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro_bias = Eigen::Vector3d::Zero();
  };
  Output output;

  /// Why no more scans are processed, if so.
  std::string stopped;

  mutable std::mutex imu_mtx;
  std::deque<ImuSample> imu_buffer;
  int64_t last_imu_time = std::numeric_limits<int64_t>::min();

  /// Times of the first and last IMU samples in upstream's queue [ns].
  std::optional<int64_t> queue_front;
  std::optional<int64_t> queue_back;

  void listenToPipeline()
  {
    using bievr::Header;
    using std::string;
    pipeline->registerPublisher<bievr::Odometry>(
      [this](const bievr::Odometry & o, const Header &, const string &, const string &) {
        output.world_from_imu = o.pose;
      });
    pipeline->registerPublisher<bievr::IntensityPointcloud>(
      [this](const bievr::IntensityPointcloud &, const Header &, const string &, const string &) {
        output.registered_cloud = true;
      });
    pipeline->registerPublisher<bievr::V3>(
      [this](const bievr::V3 & v, const Header &, const string & topic, const string &) {
        (topic == "bias/acc" ? output.acc_bias : output.gyro_bias) = v;
      });
    // Debug clouds, not used here:
    pipeline->registerPublisher<bievr::Pointcloud>(
      [](const bievr::Pointcloud &, const Header &, const string &, const string &) {});
  }

  /// Gives upstream's synchronizer the samples that a scan ending at `end`
  /// needs: up to the first one not before it. Returns how many are older than
  /// `end` and were not in the interval of a previous scan.
  size_t feedImu(int64_t end)
  {
    size_t n = queue_back && *queue_back < end ? 1 : 0;
    std::lock_guard<std::mutex> lck(imu_mtx);
    while (!imu_buffer.empty() && (!queue_back || *queue_back < end)) {
      const ImuSample & s = imu_buffer.front();
      bievr::ImuMeasurement m;
      m.stamp = toUpstreamTime(s.t_ns);
      m.acc = s.acc;
      m.gyro = s.gyro;
      if (synchronizer->addImu(m)) {
        queue_back = s.t_ns;
        if (!queue_front) {
          queue_front = s.t_ns;
        }
        n += s.t_ns < end ? 1 : 0;
      }
      imu_buffer.pop_front();
    }
    return n;
  }

  /// Runs upstream on a scan whose IMU samples it already has.
  void process(const Scan & scan, ScanResult & r)
  {
    const Eigen::Vector3d lastAccBias = output.acc_bias;
    const Eigen::Vector3d lastGyroBias = output.gyro_bias;
    const bool hadBiases = output.world_from_imu.has_value();
    output.registered_cloud = false;

    const std::optional<Eigen::Isometry3d> lastPose = std::exchange(output.world_from_imu, {});
    const size_t stepsBefore = timing::Timing::GetNumSamples("step");
    synchronizer->addPointcloud(toUpstreamCloud(scan));

    if (timing::Timing::GetNumSamples("step") == stepsBefore) {
      r.status = ScanStatus::Overlapped;
      output.world_from_imu = lastPose;
      return;
    }
    // Upstream leaves there the sample interpolated at the end of the scan.
    queue_front = scan.end_ns;

    r.acc_bias = output.acc_bias;
    r.gyro_bias = output.gyro_bias;
    r.biases_updated =
      hadBiases && (output.acc_bias != lastAccBias || output.gyro_bias != lastGyroBias);

    if (!output.world_from_imu) {
      r.status = ScanStatus::Initializing;
      return;
    }
    if (!isUsable(*output.world_from_imu)) {
      throw std::runtime_error("the pose is not finite, or out of the bounds of the map");
    }
    r.world_from_imu = output.world_from_imu;
    r.status = output.registered_cloud ? ScanStatus::Registered : ScanStatus::Predicted;
  }

  /// False if upstream cannot go on from this pose. Its map takes voxel indices
  /// of up to 20 bits plus sign.
  bool isUsable(const Eigen::Isometry3d & pose) const
  {
    const double bound =
      params.core.map.voxel_size * (1 << 20) - 2.0 * params.core.preprocess.max_range;
    return pose.matrix().allFinite() && pose.translation().cwiseAbs().maxCoeff() < bound;
  }
};

Driver::Driver(const DriverConfig & cfg) : impl_(std::make_unique<Impl>(cfg)) {}

Driver::~Driver() = default;

std::vector<std::string> Driver::parameterNames()
{
  std::vector<std::string> names;
  const Params p;
  visitParams(p, [&](const std::string & name, const auto &, bool) { names.push_back(name); });
  return names;
}

std::string Driver::describeConfig() const
{
  std::ostringstream os;
  os << std::boolalpha;
  visitParams(impl_->params, [&](const std::string & name, const auto & value, bool) {
    os << name << ": " << value << "\n";
  });
  return os.str();
}

size_t Driver::pointFilterNum() const { return impl_->params.point_filter_num; }

void Driver::addImu(const ImuSample & s)
{
  std::lock_guard<std::mutex> lck(impl_->imu_mtx);
  impl_->imu_buffer.push_back(s);
  impl_->last_imu_time = std::max(impl_->last_imu_time, s.t_ns);
}

int64_t Driver::lastImuTime() const
{
  std::lock_guard<std::mutex> lck(impl_->imu_mtx);
  return impl_->last_imu_time;
}

ScanResult Driver::processScan(const Scan & scan)
{
  ScanResult r;
  r.t_ns = scan.end_ns;

  if (!impl_->stopped.empty()) {
    r.error = "the odometry stopped at an earlier scan: " + impl_->stopped;
    return r;
  }
  if (scan.points.empty() || scan.points.size() != scan.t_ns.size()) {
    // As upstream's converter, which skips a message without points.
    r.error = "empty scan, or point and time counts differ";
    return r;
  }

  LogTarget target{&impl_->log, 0};
  const ScopedLogTarget scope(target);
  const auto t0 = std::chrono::steady_clock::now();
  const double cpu0 = processCpuMs();
  describePointsInRange(scan, impl_->params.core.preprocess, r);

  try {
    r.imu_samples = impl_->feedImu(scan.end_ns);
    const auto & front = impl_->queue_front;
    const auto & back = impl_->queue_back;
    if (!front || *front >= scan.end_ns || *back < scan.end_ns) {
      r.status = ScanStatus::NoImu;
      r.error = "no IMU samples from the end of the previous scan to the end of this one";
    } else {
      impl_->process(scan, r);
    }
  } catch (const std::exception & e) {
    r.status = ScanStatus::Failed;
    r.error = e.what();
    impl_->stopped = r.error;
  }

  r.lm_not_converged = target.lm_not_converged;
  r.map_voxels = pipelineMap(*impl_->pipeline)->size();
  r.wall_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  r.cpu_ms = processCpuMs() - cpu0;
  return r;
}

std::vector<Eigen::Vector3f> Driver::localMapPoints() const
{
  std::vector<Eigen::Vector3f> out;
  const auto map = pipelineMap(*impl_->pipeline);
  for (const auto & [hash, entry] : *mapVoxels(*map)) {
    const bievr::Voxel & v = entry.voxel;
    if (v.num_points_ > 0) {
      out.emplace_back((v.sum_ / static_cast<double>(v.num_points_)).cast<float>());
    }
  }
  return out;
}

}  // namespace bievrlio
