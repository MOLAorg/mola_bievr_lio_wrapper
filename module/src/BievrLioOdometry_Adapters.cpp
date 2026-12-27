/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
*/

/**
 * @file   BievrLioOdometry_Adapters.cpp
 * @brief  Conversions between MRPT/MOLA and bievrlio::Driver plain types
 */
#include "BievrLioOdometry_Adapters.h"

#include <mrpt/maps/CPointsMap.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

namespace mola
{
namespace
{
/// MRPT clock ticks (100 ns) between 1601-01-01 and the UNIX epoch.
constexpr int64_t kUnixEpochOffsetTicks = INT64_C(116444736) * INT64_C(1000000000);

/// Longest time [s] from the first valid return to a missing one: upstream
/// takes a later time for a wrong one.
constexpr float kMaxSweepSeconds = 0.2f;

/// Per-point time offsets [s], or nullptr if the cloud has none usable.
const mrpt::aligned_std_vector<float> * pointTimes(
  const mrpt::obs::CObservationPointCloud & obs, const ScanOptions & opts)
{
  if (!obs.pointcloud || opts.ignore_point_timestamps) {
    return nullptr;
  }
  const auto * ts =
    obs.pointcloud->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  if (!ts || ts->empty() || ts->size() != obs.pointcloud->size()) {
    return nullptr;
  }
  return ts;
}

/// The points that upstream's converter keeps, in their order.
std::vector<size_t> keptPoints(const mrpt::maps::CPointsMap & pts, size_t pointFilterNum)
{
  const auto * rings =
    pts.getPointsBufferRef_uint16_field(mrpt::maps::CPointsMap::POINT_FIELD_RING_ID);
  const bool useRings = pointFilterNum > 1 && rings && rings->size() == pts.size();

  std::vector<size_t> kept;
  kept.reserve(pts.size() / pointFilterNum + 1);
  std::vector<size_t> seenInRing(useRings ? std::numeric_limits<uint16_t>::max() + 1 : 1, 0);
  for (size_t i = 0; i < pts.size(); i++) {
    size_t & seen = seenInRing[useRings ? (*rings)[i] : 0];
    if (seen++ % pointFilterNum == 0) {
      kept.push_back(i);
    }
  }
  return kept;
}

int64_t secondsToNs(double s) { return static_cast<int64_t>(std::llround(s * 1e9)); }

/// True for an actual return: finite coordinates, and not the all-zero
/// placeholder that LiDAR drivers write for a missing return.
bool isValidReturn(float x, float y, float z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return false;
  }
  return x != 0.0f || y != 0.0f || z != 0.0f;
}

/// Per-point time offsets [s] of a sweep: from its first valid return to its
/// end, which may be that of a missing return.
struct TimeSpan
{
  float tMin = 0.0f;
  float tMax = 0.0f;
};

TimeSpan sweepTimeSpan(
  const mrpt::maps::CPointsMap & pts, const mrpt::aligned_std_vector<float> & ts,
  const std::vector<size_t> & kept)
{
  const auto & xs = pts.getPointsBufferRef_x();
  const auto & ys = pts.getPointsBufferRef_y();
  const auto & zs = pts.getPointsBufferRef_z();
  TimeSpan span;
  bool any = false;
  for (const size_t i : kept) {
    if (isValidReturn(xs[i], ys[i], zs[i])) {
      span.tMin = any ? std::min(span.tMin, ts[i]) : ts[i];
      span.tMax = any ? std::max(span.tMax, ts[i]) : ts[i];
      any = true;
    }
  }
  if (!any) {
    return span;
  }
  for (const size_t i : kept) {
    if (!isValidReturn(xs[i], ys[i], zs[i]) && ts[i] <= span.tMin + kMaxSweepSeconds) {
      span.tMax = std::max(span.tMax, ts[i]);
    }
  }
  return span;
}

}  // namespace

int64_t toNanoseconds(const mrpt::Clock::time_point & t)
{
  return (t.time_since_epoch().count() - kUnixEpochOffsetTicks) * 100;
}

mrpt::Clock::time_point fromNanoseconds(int64_t ns)
{
  return mrpt::Clock::time_point(mrpt::Clock::duration(ns / 100 + kUnixEpochOffsetTicks));
}

int64_t scanEndTime(const mrpt::obs::CObservationPointCloud & obs, const ScanOptions & opts)
{
  const int64_t obsTime = toNanoseconds(obs.timestamp);
  const auto * ts = pointTimes(obs, opts);
  if (!ts) {
    return obsTime;
  }
  const auto kept = keptPoints(*obs.pointcloud, opts.point_filter_num);
  const TimeSpan span = sweepTimeSpan(*obs.pointcloud, *ts, kept);
  return obsTime + secondsToNs(static_cast<double>(span.tMax));
}

bievrlio::Scan toBievrLioScan(
  const mrpt::obs::CObservationPointCloud & obs, const ScanOptions & opts)
{
  bievrlio::Scan out;
  const int64_t obsTime = toNanoseconds(obs.timestamp);
  out.end_ns = obsTime;
  if (!obs.pointcloud) {
    return out;
  }

  const auto & xs = obs.pointcloud->getPointsBufferRef_x();
  const auto & ys = obs.pointcloud->getPointsBufferRef_y();
  const auto & zs = obs.pointcloud->getPointsBufferRef_z();
  const auto kept = keptPoints(*obs.pointcloud, opts.point_filter_num);
  const auto * ts = pointTimes(obs, opts);
  const TimeSpan span = ts ? sweepTimeSpan(*obs.pointcloud, *ts, kept) : TimeSpan();
  out.end_ns += secondsToNs(static_cast<double>(span.tMax));

  out.points.reserve(kept.size());
  out.t_ns.reserve(kept.size());
  for (const size_t i : kept) {
    if (!std::isfinite(xs[i]) || !std::isfinite(ys[i]) || !std::isfinite(zs[i])) {
      continue;
    }
    out.points.emplace_back(xs[i], ys[i], zs[i]);
    out.t_ns.push_back(
      ts ? obsTime + secondsToNs(static_cast<double>(std::clamp((*ts)[i], span.tMin, span.tMax)))
         : obsTime);
  }
  return out;
}

mrpt::obs::CObservationPointCloud::Ptr withTimeOffset(
  const mrpt::obs::CObservationPointCloud & obs, double offsetSec)
{
  auto out = std::make_shared<mrpt::obs::CObservationPointCloud>(obs);
  out->timestamp +=
    std::chrono::duration_cast<mrpt::Clock::duration>(std::chrono::duration<double>(offsetSec));
  return out;
}

bievrlio::ImuSample toBievrLioImu(const mrpt::obs::CObservationIMU & obs)
{
  bievrlio::ImuSample s;
  s.t_ns = toNanoseconds(obs.timestamp);
  s.acc = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_X_ACC), obs.get(mrpt::obs::IMU_Y_ACC), obs.get(mrpt::obs::IMU_Z_ACC));
  s.gyro = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_WX), obs.get(mrpt::obs::IMU_WY), obs.get(mrpt::obs::IMU_WZ));
  return s;
}

}  // namespace mola
