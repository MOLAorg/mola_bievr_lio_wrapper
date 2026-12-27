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
 * @file   BievrLioOdometry_Adapters.h
 * @brief  Conversions between MRPT/MOLA and bievrlio::Driver plain types
 *         (private to this module, not installed).
 */
#pragma once

#include <bievrlio/Driver.h>
#include <mrpt/core/Clock.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <cstdint>

namespace mola
{
/** Exact conversion of an MRPT timestamp to UNIX time in nanoseconds. */
int64_t toNanoseconds(const mrpt::Clock::time_point & t);

/** Inverse of toNanoseconds(), to 100 ns (MRPT's clock resolution). */
mrpt::Clock::time_point fromNanoseconds(int64_t ns);

/** How to read the clouds of a LiDAR. */
struct ScanOptions
{
  /** Every point takes the observation time, whatever its own time says. */
  bool ignore_point_timestamps = false;
  /** Upstream's `preprocess.point_filter_num`: keep every n-th column of the
   * scan, i.e. every n-th point of each ring, or every n-th point if the cloud
   * has no rings. */
  size_t point_filter_num = 1;
};

/** End of the sweep [ns]: the observation time plus the largest per-point time
 * offset. As upstream does, missing returns (not finite, or all zeros) count,
 * unless their time is more than 0.2 s after the first valid return, which
 * upstream takes for a wrong time. It is the observation time if there are no
 * per-point times or they are ignored. */
int64_t scanEndTime(const mrpt::obs::CObservationPointCloud & obs, const ScanOptions & opts);

/** Points (non-finite ones dropped) and their absolute times. Per-point
 * times in MOLA clouds are offsets from the observation time, whatever the
 * sensor convention; without them, or when ignored, every point takes the
 * observation time. The time of a missing return is clamped into the sweep,
 * since it may come from outside. */
bievrlio::Scan toBievrLioScan(
  const mrpt::obs::CObservationPointCloud & obs, const ScanOptions & opts);

bievrlio::ImuSample toBievrLioImu(const mrpt::obs::CObservationIMU & obs);

/** A copy of a LiDAR observation with its timestamp moved by `offsetSec`
 * (to MRPT's clock resolution, 100 ns), for a LiDAR whose stamps are
 * consistently late or early against the IMU. The per-point times are offsets
 * from the observation time, so they all move with it. The point cloud is
 * shared, not copied. */
mrpt::obs::CObservationPointCloud::Ptr withTimeOffset(
  const mrpt::obs::CObservationPointCloud & obs, double offsetSec);

}  // namespace mola
