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
 * @file   test_against_upstream.cpp
 * @brief  bievrlio::Driver gives the poses of upstream's offline node.
 *
 * The reference is the loop of that node: every message goes to upstream's
 * synchronizer as it comes, in the order of arrival.
 */
#include <bievr_lio/pipeline.h>
#include <bievr_lio/synchronizer.h>
#include <gtest/gtest.h>
#include <tbb/global_control.h>

#include <map>
#include <memory>
#include <vector>

#include "synthetic_room.h"

namespace
{
using namespace synthetic;

constexpr int kScans = 30;
constexpr int64_t kEpochNs = INT64_C(1700000000123456789);
// The IMU is not in phase with the LiDAR, and starts before it.
constexpr int64_t kFirstImuNs = -3'123'457;

/// Upstream's params.yaml.
bievr::Pipeline::Config upstreamConfig()
{
  bievr::Pipeline::Config c;
  c.map.smooth = true;
  c.map.weighted = true;
  c.map.max_size = 1500000;
  c.registration.huber_delta = 0.1;
  c.imu.window_length_s = 10.0;
  c.imu.t_init = 0.2;
  c.imu.normalized = -1.0;
  c.T_I_L = bievr::Transform(tiltedImuPose().inverse());
  return c;
}

bievrlio::Scan makeScan(int k)
{
  auto scan = makeRoomScan(k * kScanPeriodNs, kMotion);
  for (auto & t : scan.t_ns) {
    t += kEpochNs;
  }
  scan.end_ns += kEpochNs;
  return scan;
}

bievrlio::ImuSample makeImu(int64_t tNs)
{
  auto s = kMotion.imu(tNs, tiltedImuPose());
  s.t_ns += kEpochNs;
  return s;
}

/// Calls onScan(k) at the end of each scan, and onImu(t) for each IMU sample.
template <typename SCAN, typename IMU>
void play(SCAN && onScan, IMU && onImu)
{
  int k = 1;
  for (int64_t t = kFirstImuNs; k <= kScans || t < (kScans + 1) * kScanPeriodNs;
       t += kImuPeriodNs) {
    while (k <= kScans && k * kScanPeriodNs <= t) {
      onScan(k++);
    }
    onImu(t);
  }
}

std::map<int64_t, Pose> runUpstream()
{
  const tbb::global_control oneThread(tbb::global_control::max_allowed_parallelism, 1);
  auto pipeline = std::make_shared<bievr::Pipeline>(upstreamConfig());
  bievr::Synchronizer synchronizer(pipeline);

  std::map<int64_t, Pose> poses;
  pipeline->registerPublisher<bievr::Odometry>(
    [&](
      const bievr::Odometry & o, const bievr::Header & h, const std::string &,
      const std::string &) { poses[static_cast<int64_t>(h.stamp)] = o.pose; });
  pipeline->registerPublisher<bievr::IntensityPointcloud>(
    [](
      const bievr::IntensityPointcloud &, const bievr::Header &, const std::string &,
      const std::string &) {});
  pipeline->registerPublisher<bievr::V3>(
    [](const bievr::V3 &, const bievr::Header &, const std::string &, const std::string &) {});

  play(
    [&](int k) {
      // As upstream's converter of messages:
      const auto scan = makeScan(k);
      const auto n = scan.points.size();
      bievr::StampedIntensityPointcloud cloud;
      cloud.stamp = static_cast<uint64_t>(scan.t_ns.front());
      cloud.resize(n);
      for (size_t i = 0; i < n; i++) {
        cloud.data().col(static_cast<Eigen::Index>(i)) << scan.points[i],
          static_cast<double>(scan.t_ns[i] - scan.t_ns.front()) * 1e-9, 0.0;
      }
      cloud.end_stamp = cloud.stamp + bievr::sToNs(cloud.times().maxCoeff());
      synchronizer.addPointcloud(cloud);
    },
    [&](int64_t t) {
      const auto s = makeImu(t);
      bievr::ImuMeasurement imu;
      imu.stamp = static_cast<uint64_t>(s.t_ns);
      imu.acc = s.acc;
      imu.gyro = s.gyro;
      synchronizer.addImu(imu);
    });
  return poses;
}

std::map<int64_t, Pose> runDriver()
{
  bievrlio::DriverConfig cfg;
  cfg.lidar_from_imu = tiltedImuPose();
  bievrlio::Driver driver(cfg);

  // All the IMU samples in advance: the driver has to take those of each scan.
  std::vector<bievrlio::Scan> scans;
  play([&](int k) { scans.push_back(makeScan(k)); }, [&](int64_t t) { driver.addImu(makeImu(t)); });

  std::map<int64_t, Pose> poses;
  for (const auto & scan : scans) {
    const auto r = driver.processScan(scan);
    if (r.world_from_imu) {
      poses[r.t_ns] = *r.world_from_imu;
    }
  }
  return poses;
}

}  // namespace

TEST(BievrLioDriver, PosesAreThoseOfUpstream)
{
  const auto reference = runUpstream();
  const auto poses = runDriver();
  ASSERT_EQ(poses.size(), reference.size());
  EXPECT_GT(poses.size(), static_cast<size_t>(kScans) - 3);

  auto ref = reference.begin();
  for (const auto & [t, pose] : poses) {
    // Upstream truncates the duration of the sweep to nanoseconds.
    EXPECT_NEAR(static_cast<double>(t - ref->first), 0.0, 1.0);
    EXPECT_TRUE(pose.matrix() == ref->second.matrix()) << "t=" << t;
    ++ref;
  }
}
