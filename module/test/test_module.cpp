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
 * @file   test_module.cpp
 * @brief  Parameters of the module, and a short run through it.
 */

#include <bievrlio/Driver.h>
#include <gtest/gtest.h>
#include <mola_bievr_lio_wrapper/BievrLioOdometry.h>
#include <mola_yaml/yaml_helpers.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <string>
#include <thread>

namespace
{
mola::BievrLioOdometry::Ptr makeModule(const std::string & yaml)
{
  auto m = mola::BievrLioOdometry::Create();
  m->setMinLoggingLevel(mrpt::system::LVL_ERROR);
  m->initialize(mola::Yaml::FromText(yaml));
  return m;
}

mrpt::obs::CObservationIMU::Ptr makeImu(double t)
{
  auto o = mrpt::obs::CObservationIMU::Create();
  o->sensorLabel = "imu";
  o->timestamp = mrpt::Clock::fromDouble(t);
  o->set(mrpt::obs::IMU_X_ACC, 0.0);
  o->set(mrpt::obs::IMU_Y_ACC, 0.0);
  o->set(mrpt::obs::IMU_Z_ACC, 9.81);
  o->set(mrpt::obs::IMU_WX, 0.0);
  o->set(mrpt::obs::IMU_WY, 0.0);
  o->set(mrpt::obs::IMU_WZ, 0.0);
  return o;
}

/// The floor and four walls around the sensor, without per-point times.
mrpt::obs::CObservationPointCloud::Ptr makeScan(double t)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  for (float a = -5.0f; a <= 5.0f; a += 0.2f) {
    for (float b = -5.0f; b <= 5.0f; b += 0.2f) {
      pc->insertPointFast(a, b, -1.5f);
      pc->insertPointFast(a, 5.2f, 0.3f * b);
      pc->insertPointFast(a, -5.2f, 0.3f * b);
      pc->insertPointFast(5.2f, a, 0.3f * b);
      pc->insertPointFast(-5.2f, a, 0.3f * b);
    }
  }
  auto o = mrpt::obs::CObservationPointCloud::Create();
  o->sensorLabel = "lidar";
  o->timestamp = mrpt::Clock::fromDouble(t);
  o->pointcloud = pc;
  return o;
}

void waitUntilIdle(const mola::BievrLioOdometry & m)
{
  while (m.isBusy()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
}

}  // namespace

TEST(BievrLioModule, AllPipelinesLoadWithTheSameSettings)
{
  // All but the range limits: those of the shared file.
  const auto shared = mola::load_yaml_file(std::string(PIPELINES_DIR) + "/params.yaml");
  size_t n = 0;
  for (const auto & f : std::filesystem::directory_iterator(PIPELINES_DIR)) {
    if (f.path().filename() == "params.yaml") {
      continue;
    }
    const auto cfg = mola::load_yaml_file(f.path().string());
    auto m = mola::BievrLioOdometry::Create();
    m->setMinLoggingLevel(mrpt::system::LVL_ERROR);
    EXPECT_NO_THROW(m->initialize(cfg)) << f.path();
    for (const char * section : {"map", "preprocess", "optimization", "imu", "pipeline", "debug"}) {
      EXPECT_EQ(mola::yaml_to_string(cfg[section]), mola::yaml_to_string(shared[section]))
        << f.path() << " " << section;
    }
    EXPECT_TRUE(cfg["lidar"].has("min_range_m")) << f.path();
    EXPECT_TRUE(cfg["lidar"].has("max_range_m")) << f.path();
    n++;
  }
  EXPECT_GT(n, 0U);
}

TEST(BievrLioModule, SettingsAreThoseOfUpstream)
{
  const auto shared = mola::load_yaml_file(std::string(PIPELINES_DIR) + "/params.yaml");
  const auto upstream = mrpt::containers::yaml::FromFile(UPSTREAM_PARAMS_YAML);
  for (const char * section : {"map", "preprocess", "optimization", "imu"}) {
    const mrpt::containers::yaml values = upstream[section];
    for (const auto & [key, value] : values.asMap()) {
      const auto name = key.as<std::string>();
      ASSERT_TRUE(shared[section].has(name)) << section << "." << name;
      const auto ours = shared[section][name].as<std::string>();
      const auto theirs = value.as<std::string>();
      const bool sameBool = (theirs == "True" && ours == "true");
      EXPECT_TRUE(ours == theirs || sameBool) << section << "." << name << ": " << ours;
    }
  }
}

TEST(BievrLioModule, EveryParameterIsSetByThePipelines)
{
  const auto cfg =
    mola::load_yaml_file(std::string(PIPELINES_DIR) + "/bievrlio-oxford-spires.yaml");
  for (const auto & name : bievrlio::Driver::parameterNames()) {
    const auto dot = name.find('.');
    if (dot == std::string::npos) {
      EXPECT_TRUE(cfg.has(name)) << name;
      continue;
    }
    const auto section = name.substr(0, dot);
    ASSERT_TRUE(cfg.has(section)) << name;
    EXPECT_TRUE(cfg[section].has(name.substr(dot + 1))) << name;
  }
}

TEST(BievrLioModule, UnknownKeysAreErrors)
{
  EXPECT_NO_THROW(makeModule("{map: {voxel_size_m: 1.0}, max_num_threads: 2}"));
  EXPECT_ANY_THROW(makeModule("{map: {voxel_size: 1.0}}"));
  EXPECT_ANY_THROW(makeModule("{voxel_size_m: 1.0}"));
  EXPECT_ANY_THROW(makeModule("{calibration: {translation: [0, 0, 0]}}"));
  EXPECT_ANY_THROW(makeModule("{map: {voxel_size_m: wide}}"));
}

TEST(BievrLioModule, PoseOfBaseLink)
{
  // The LiDAR is 1 m above base_link, and the IMU 0.5 m ahead of the LiDAR and
  // yawed 90 deg.
  auto m =
    makeModule("{baselink2lidar_pose_str: '0 0 1 0 0 0', imu_pose_in_lidar: '0.5 0 0 90 0 0'}");
  constexpr int kScans = 10;
  constexpr int kImuPerScan = 10;
  for (int k = 0; k < kScans; k++) {
    const double tScan = 1000.0 + 0.1 * k;
    for (int i = 0; i < kImuPerScan; i++) {
      m->onNewObservation(makeImu(tScan - 0.095 + 0.01 * i));
    }
    m->onNewObservation(makeScan(tScan));
    waitUntilIdle(*m);
  }
  // The IMU stream ends 5 ms before the last scan.
  m->flushPendingScans();
  waitUntilIdle(*m);

  // The first scans go to the initialization, which takes more than 0.2 s.
  const auto stats = m->runStats();
  EXPECT_EQ(stats.scans_init, 2U);
  EXPECT_EQ(stats.scans_ok, static_cast<size_t>(kScans) - 3U);
  EXPECT_EQ(stats.scans_no_imu, 1U);
  EXPECT_EQ(stats.scans_failed, 0U);

  // The world frame is that of the first pose of the IMU.
  const auto trajectory = m->estimatedTrajectory();
  ASSERT_EQ(trajectory.size(), stats.scans_ok);
  for (const auto & [stamp, pose] : trajectory) {
    EXPECT_NEAR(pose.x, 0.0, 0.02);
    EXPECT_NEAR(pose.y, 0.5, 0.02);
    EXPECT_NEAR(pose.z, -1.0, 0.02);
    EXPECT_NEAR(pose.yaw, -M_PI / 2, 0.01);
  }
}
