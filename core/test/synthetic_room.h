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
 * @file   synthetic_room.h
 * @brief  Synthetic IMU and LiDAR data: a box room, scanned at 10 Hz.
 */
#pragma once

#include <bievrlio/Driver.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace synthetic
{
constexpr int64_t kScanPeriodNs = 100'000'000;  // 10 Hz
constexpr int64_t kImuPeriodNs = 5'000'000;     // 200 Hz
constexpr size_t kImuPerScan = kScanPeriodNs / kImuPeriodNs;
constexpr double kGravity = 9.81;

using Pose = Eigen::Isometry3d;

/// The motion of the LiDAR: at rest for a while, then moving back and forth
/// and yawing, with a constant tilt of the sensor.
struct Motion
{
  double amplitude = 0;      // [m]
  double yaw_amplitude = 0;  // [rad]
  double tilt = 0;           // [rad]

  static constexpr double kRest = 0.45;               // [s]
  static constexpr double kOmega = 2.0 * M_PI / 4.0;  // [rad/s]

  static double phase(double t) { return kOmega * std::max(0.0, t - kRest); }

  Pose pose(double t) const
  {
    const double s = 1.0 - std::cos(phase(t));
    Pose p = Pose::Identity();
    p.translation() = Eigen::Vector3d(amplitude * s, 0.5 * amplitude * s, 0);
    p.linear() = (Eigen::AngleAxisd(yaw_amplitude * s, Eigen::Vector3d::UnitZ()) *
                  Eigen::AngleAxisd(tilt, Eigen::Vector3d::UnitY()))
                   .toRotationMatrix();
    return p;
  }

  /// The reading of an IMU mounted at `lidarFromImu`.
  bievrlio::ImuSample imu(int64_t tNs, const Pose & lidarFromImu) const
  {
    const double t = static_cast<double>(tNs) * 1e-9;
    const double ds = t < kRest ? 0.0 : kOmega * std::sin(phase(t));
    const double dds = t < kRest ? 0.0 : kOmega * kOmega * std::cos(phase(t));
    const Eigen::Matrix3d R = pose(t).linear();
    const Eigen::Vector3d w = R.transpose() * Eigen::Vector3d(0, 0, yaw_amplitude * ds);
    const Eigen::Vector3d dw = R.transpose() * Eigen::Vector3d(0, 0, yaw_amplitude * dds);
    const Eigen::Vector3d acc(amplitude * dds, 0.5 * amplitude * dds, kGravity);
    const Eigen::Vector3d arm = lidarFromImu.translation();

    bievrlio::ImuSample s;
    s.t_ns = tNs;
    const Eigen::Matrix3d imuFromLidar = lidarFromImu.linear().transpose();
    s.gyro = imuFromLidar * w;
    s.acc = imuFromLidar * (R.transpose() * acc + dw.cross(arm) + w.cross(w.cross(arm)));
    return s;
  }
};

/// One sweep of a spinning LiDAR inside a closed box room, that ends at tEnd.
inline bievrlio::Scan makeRoomScan(int64_t tEnd, const Motion & motion)
{
  const Eigen::Vector3d half(6.0, 4.0, 2.5);
  constexpr int kColumns = 512;
  constexpr int kRows = 48;

  bievrlio::Scan scan;
  for (int c = 0; c < kColumns; c++) {
    const int64_t t = tEnd - kScanPeriodNs + kScanPeriodNs * (c + 1) / kColumns;
    const Pose pose = motion.pose(static_cast<double>(t) * 1e-9);
    const double azimuth = 2.0 * M_PI * c / kColumns;
    for (int r = 0; r < kRows; r++) {
      const double elevation = M_PI / 2.0 * (static_cast<double>(r) / (kRows - 1) - 0.5);
      const Eigen::Vector3d ray(
        std::cos(elevation) * std::cos(azimuth), std::cos(elevation) * std::sin(azimuth),
        std::sin(elevation));
      const Eigen::Vector3d dir = pose.linear() * ray;
      double range = std::numeric_limits<double>::max();
      for (int k = 0; k < 3; k++) {
        if (std::abs(dir[k]) > 1e-9) {
          range =
            std::min(range, (std::copysign(half[k], dir[k]) - pose.translation()[k]) / dir[k]);
        }
      }
      scan.points.emplace_back(range * ray);
      scan.t_ns.push_back(t);
    }
  }
  scan.end_ns = tEnd;
  return scan;
}

inline Pose tiltedImuPose()
{
  Pose p = Pose::Identity();
  p.translation() = Eigen::Vector3d(0.10, -0.05, 0.08);
  p.linear() = (Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()))
                 .toRotationMatrix();
  return p;
}

constexpr Motion kMotion{0.5, 0.3, 0.1};

}  // namespace synthetic
