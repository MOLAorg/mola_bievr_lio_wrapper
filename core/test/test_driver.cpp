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
 * @file   test_driver.cpp
 * @brief  bievrlio::Driver on a synthetic box room, scanned at 10 Hz.
 */
#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "synthetic_room.h"

namespace
{
using bievrlio::ScanStatus;
using namespace synthetic;

/// Feeds scans with their IMU samples, up to the first one not before the end
/// of each scan.
class Player
{
public:
  Player(const bievrlio::DriverConfig & cfg, const Motion & motion)
  : driver(cfg), motion_(motion), lidar_from_imu_(cfg.lidar_from_imu)
  {
  }

  bievrlio::ScanResult feed(const bievrlio::Scan & scan)
  {
    while (driver.lastImuTime() < scan.end_ns) {
      driver.addImu(motion_.imu(next_imu_, lidar_from_imu_));
      next_imu_ += kImuPeriodNs;
    }
    return driver.processScan(scan);
  }

  bievrlio::ScanResult feed(int k) { return feed(makeRoomScan(k * kScanPeriodNs, motion_)); }

  bievrlio::Driver driver;

private:
  Motion motion_;
  Pose lidar_from_imu_;
  int64_t next_imu_ = kImuPeriodNs;
};

/// A run with rotation, translation, and a tilted sensor.
std::vector<bievrlio::ScanResult> runMotion(const std::string & threads = "1")
{
  bievrlio::DriverConfig cfg;
  cfg.params["max_num_threads"] = threads;
  cfg.lidar_from_imu = tiltedImuPose();
  Player player(cfg, kMotion);

  std::vector<bievrlio::ScanResult> results;
  for (int k = 1; k <= 40; k++) {
    results.push_back(player.feed(k));
  }
  return results;
}

/// The pose of the first scan that has one, and those of the rest from it.
void expectFollowsTheMotion(const std::vector<bievrlio::ScanResult> & results)
{
  const Pose lidarFromImu = tiltedImuPose();
  std::optional<Pose> estFirst;
  Pose trueFirst = Pose::Identity();
  size_t registered = 0;
  for (const auto & r : results) {
    if (!r.world_from_imu) {
      EXPECT_EQ(r.status, ScanStatus::Initializing) << r.error;
      EXPECT_FALSE(estFirst.has_value());
      continue;
    }
    EXPECT_EQ(r.status, ScanStatus::Registered);
    registered++;
    const Pose truth = kMotion.pose(static_cast<double>(r.t_ns) * 1e-9) * lidarFromImu;
    if (!estFirst) {
      estFirst = r.world_from_imu;
      trueFirst = truth;
    }
    const Pose error =
      (trueFirst.inverse() * truth).inverse() * (estFirst->inverse() * *r.world_from_imu);
    // Far below the motion (1.1 m, 0.6 rad), and below what a wrong frame of
    // the IMU, or a stamp one sweep off, would give.
    EXPECT_LT(error.translation().norm(), 0.05) << "t=" << r.t_ns;
    EXPECT_LT(Eigen::AngleAxisd(error.linear()).angle(), 0.01) << "t=" << r.t_ns;
    // The world frame is level, whatever the tilt of the sensor:
    const Eigen::Vector3d up = r.world_from_imu->linear().transpose() * Eigen::Vector3d::UnitZ();
    const Eigen::Vector3d trueUp = truth.linear().transpose() * Eigen::Vector3d::UnitZ();
    EXPECT_LT((up - trueUp).norm(), 0.01) << "t=" << r.t_ns;
  }
  EXPECT_GE(registered + 3, results.size());
}

/// Feeds scans until the odometry gives poses.
void initialize(Player & player)
{
  for (int k = 1; k <= 4; k++) {
    player.feed(k);
  }
}

}  // namespace

TEST(BievrLioDriver, StaticRoomStaysPut)
{
  // A sequence-relative clock that starts at 0.
  Player player({}, Motion());

  for (int k = 1; k <= 20; k++) {
    const auto r = player.feed(k);
    EXPECT_EQ(r.t_ns, k * kScanPeriodNs);
    if (k > 1) {
      // The samples in [end of the previous scan, end of this one):
      EXPECT_EQ(r.imu_samples, kImuPerScan) << "scan " << k;
    }
    EXPECT_EQ(r.deskew_lag_ns, 0) << "scan " << k;
    if (k <= 2) {
      // The initialization takes more than 0.2 s of IMU data.
      EXPECT_EQ(r.status, ScanStatus::Initializing) << "scan " << k;
      EXPECT_FALSE(r.world_from_imu.has_value());
      continue;
    }
    ASSERT_EQ(r.status, ScanStatus::Registered) << "scan " << k << ": " << r.error;
    ASSERT_TRUE(r.world_from_imu.has_value());
    EXPECT_LT(r.world_from_imu->translation().norm(), 0.01) << "scan " << k;
    EXPECT_GT(r.map_voxels, 100U);
  }
  EXPECT_EQ(player.driver.localMapPoints().size(), player.feed(21).map_voxels);
}

TEST(BievrLioDriver, FollowsTheMotion) { expectFollowsTheMotion(runMotion()); }

TEST(BievrLioDriver, FollowsTheMotionWithSeveralThreads) { expectFollowsTheMotion(runMotion("4")); }

TEST(BievrLioDriver, RepeatedRunsAreIdentical)
{
  const auto a = runMotion();
  const auto b = runMotion();
  ASSERT_EQ(a.size(), b.size());
  for (size_t i = 0; i < a.size(); i++) {
    EXPECT_EQ(a[i].t_ns, b[i].t_ns);
    ASSERT_EQ(a[i].world_from_imu.has_value(), b[i].world_from_imu.has_value());
    if (a[i].world_from_imu) {
      EXPECT_TRUE(a[i].world_from_imu->matrix() == b[i].world_from_imu->matrix()) << "scan " << i;
    }
    EXPECT_TRUE(a[i].gyro_bias == b[i].gyro_bias) << "scan " << i;
    EXPECT_TRUE(a[i].acc_bias == b[i].acc_bias) << "scan " << i;
  }
}

TEST(BievrLioDriver, BiasesAreEstimated)
{
  // The inertial window needs a few scans before it moves the biases.
  const auto results = runMotion();
  EXPECT_FALSE(results[4].biases_updated);
  EXPECT_TRUE(results.back().biases_updated);
  EXPECT_LT(results.back().gyro_bias.norm(), 0.01);
}

TEST(BievrLioDriver, ScanWithoutPointsInRangeIsPredicted)
{
  Player player({}, Motion());
  initialize(player);

  auto scan = makeRoomScan(5 * kScanPeriodNs, Motion());
  for (auto & p : scan.points) {
    p *= 100.0;
  }
  const auto r = player.feed(scan);
  EXPECT_EQ(r.status, ScanStatus::Predicted) << r.error;
  EXPECT_EQ(r.points_in_range, 0U);
  ASSERT_TRUE(r.world_from_imu.has_value());
  EXPECT_LT(r.world_from_imu->translation().norm(), 0.02);

  EXPECT_EQ(player.feed(6).status, ScanStatus::Registered);
}

TEST(BievrLioDriver, UnusableScansDoNotStopTheOdometry)
{
  Player player({}, Motion());
  initialize(player);

  // Empty:
  bievrlio::Scan empty;
  empty.end_ns = 5 * kScanPeriodNs;
  EXPECT_EQ(player.feed(empty).status, ScanStatus::Failed);
  // Not covered by the IMU:
  const auto uncovered = player.driver.processScan(makeRoomScan(100 * kScanPeriodNs, Motion()));
  EXPECT_EQ(uncovered.status, ScanStatus::NoImu);
  EXPECT_FALSE(uncovered.error.empty());
  // Older than the last one:
  EXPECT_EQ(player.feed(3).status, ScanStatus::NoImu);
  // Starts too long before the end of the last one: upstream removes it.
  auto overlapped = makeRoomScan(4 * kScanPeriodNs + kScanPeriodNs / 2, Motion());
  EXPECT_EQ(player.feed(overlapped).status, ScanStatus::Overlapped);

  const auto next = player.feed(6);
  ASSERT_EQ(next.status, ScanStatus::Registered) << next.error;
  EXPECT_LT(next.world_from_imu->translation().norm(), 0.02);
}

TEST(BievrLioDriver, ScanBeforeTheImuStream)
{
  bievrlio::Driver driver({});
  const Motion rest;
  const auto addImu = [&](int64_t from, int64_t to) {
    for (int64_t t = from; t <= to; t += kImuPeriodNs) {
      driver.addImu(rest.imu(t, Pose::Identity()));
    }
  };
  addImu(3 * kScanPeriodNs + kScanPeriodNs / 2, 10 * kScanPeriodNs);
  EXPECT_EQ(driver.processScan(makeRoomScan(3 * kScanPeriodNs, rest)).status, ScanStatus::NoImu);
  EXPECT_EQ(
    driver.processScan(makeRoomScan(4 * kScanPeriodNs, rest)).status, ScanStatus::Overlapped);
  EXPECT_EQ(
    driver.processScan(makeRoomScan(5 * kScanPeriodNs, rest)).status, ScanStatus::Initializing);
}

TEST(BievrLioDriver, StopsAtAPoseThatIsNotFinite)
{
  Player player({}, Motion());
  initialize(player);

  bievrlio::ImuSample bad;
  bad.t_ns = 4 * kScanPeriodNs + 3 * kImuPeriodNs / 2;
  bad.gyro.setConstant(std::numeric_limits<double>::quiet_NaN());
  player.driver.addImu(bad);
  const auto r = player.feed(5);
  EXPECT_EQ(r.status, ScanStatus::Failed);
  EXPECT_FALSE(r.world_from_imu.has_value());
  EXPECT_FALSE(r.error.empty());

  const auto next = player.feed(6);
  EXPECT_EQ(next.status, ScanStatus::Failed);
  EXPECT_FALSE(next.world_from_imu.has_value());
}

TEST(BievrLioDriver, StampAndDeskewTimes)
{
  Player player({}, Motion());
  initialize(player);

  // The sweep ends with missing returns:
  auto scan = makeRoomScan(5 * kScanPeriodNs, Motion());
  constexpr int64_t kLagNs = 3'000'000;
  for (size_t i = 0; i < scan.points.size(); i++) {
    if (scan.t_ns[i] > scan.end_ns - kLagNs) {
      scan.points[i].setZero();
    }
  }
  const auto r = player.feed(scan);
  ASSERT_EQ(r.status, ScanStatus::Registered) << r.error;
  EXPECT_EQ(r.t_ns, scan.end_ns);
  EXPECT_NEAR(static_cast<double>(r.deskew_lag_ns), static_cast<double>(kLagNs), 2e5);
}

TEST(BievrLioDriver, ParametersByName)
{
  bievrlio::DriverConfig cfg;
  cfg.params["lidar.min_range_m"] = "2.5";
  cfg.params["map.max_size"] = "1000";
  cfg.params["map.smooth"] = "False";
  const std::string text = bievrlio::Driver(cfg).describeConfig();
  EXPECT_NE(text.find("lidar.min_range_m: 2.5\n"), std::string::npos) << text;
  EXPECT_NE(text.find("map.max_size: 1000\n"), std::string::npos) << text;
  EXPECT_NE(text.find("map.smooth: false\n"), std::string::npos) << text;
  EXPECT_NE(text.find("max_num_threads: 1\n"), std::string::npos) << text;
}

TEST(BievrLioDriver, WrongParametersThrow)
{
  const std::vector<std::pair<std::string, std::string>> wrong = {
    {"no_such_parameter", "1"}, {"voxel_size_m", "0.5"},     {"map.voxel_size_m", "0"},
    {"map.max_size", "-1"},     {"lidar.min_range_m", "1m"}, {"map.smooth", "maybe"},
  };
  for (const auto & [name, value] : wrong) {
    bievrlio::DriverConfig cfg;
    cfg.params[name] = value;
    EXPECT_THROW(bievrlio::Driver{cfg}, std::invalid_argument) << name;
  }
}

TEST(BievrLioDriver, UpstreamLogIsForwarded)
{
  std::string text;
  bievrlio::DriverConfig cfg;
  cfg.log = [&](bievrlio::LogLevel, const std::string & s) { text += s + "\n"; };
  Player player(cfg, Motion());
  initialize(player);
  EXPECT_NE(text.find("Bias initialized"), std::string::npos) << text;
}
