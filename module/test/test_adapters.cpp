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
 * @file   test_adapters.cpp
 * @brief  Time span of a converted scan.
 *
 * It ends with the last point, a missing return or not, as upstream takes it,
 * and leaves out the missing returns with a time from outside the sweep: the
 * scan is held until the IMU covers its end.
 */

#include <gtest/gtest.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include <algorithm>
#include <vector>

#include "BievrLioOdometry_Adapters.h"

using mola::scanEndTime;
using mola::ScanOptions;
using mola::toBievrLioScan;
using mola::toNanoseconds;
using mola::withTimeOffset;

namespace
{
constexpr double kObsTime = 1000.0;  // [s]
constexpr float kSweep = 0.09375f;   // [s], exact in binary
constexpr float kStaleTime = 3.5f;   // [s], far outside the sweep

// Four returns at 5 m spread over one sweep, then two missing returns (all
// zeros) with `strayTime`.
mrpt::obs::CObservationPointCloud makeScan(float strayTime)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  pc->registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  auto add = [&](float x, float y, float z, float t) {
    pc->insertPointFast(x, y, z);
    pc->insertPointField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, t);
  };
  add(5.0f, 0.0f, 0.0f, 0.0f);
  add(0.0f, 5.0f, 0.0f, 0.03125f);
  add(-5.0f, 0.0f, 0.0f, 0.0625f);
  add(0.0f, -5.0f, 0.0f, kSweep);
  add(0.0f, 0.0f, 0.0f, strayTime);
  add(0.0f, 0.0f, 0.0f, strayTime);

  mrpt::obs::CObservationPointCloud obs;
  obs.timestamp = mrpt::Clock::fromDouble(kObsTime);
  obs.pointcloud = pc;
  return obs;
}

constexpr int64_t kSweepNs = 93'750'000;
constexpr ScanOptions kIgnoreTimes{true, 1};

}  // namespace

TEST(BievrLioAdapters, TimesFromOutsideTheSweepDoNotCount)
{
  for (const float strayTime : {kStaleTime, -kStaleTime}) {
    const auto obs = makeScan(strayTime);
    const int64_t t0 = toNanoseconds(obs.timestamp);
    const auto scan = toBievrLioScan(obs, {});

    // The missing returns pass, with their time clamped into the span.
    ASSERT_EQ(scan.points.size(), 6u);
    ASSERT_EQ(scan.t_ns.size(), 6u);
    EXPECT_EQ(*std::min_element(scan.t_ns.begin(), scan.t_ns.end()), t0);
    EXPECT_EQ(*std::max_element(scan.t_ns.begin(), scan.t_ns.end()), t0 + kSweepNs);
    EXPECT_EQ(scan.end_ns, t0 + kSweepNs);
    EXPECT_EQ(scanEndTime(obs, {}), t0 + kSweepNs);
  }
}

TEST(BievrLioAdapters, SweepMayEndWithMissingReturns)
{
  const auto obs = makeScan(0.125f);
  const int64_t tEnd = toNanoseconds(obs.timestamp) + 125'000'000;
  EXPECT_EQ(scanEndTime(obs, {}), tEnd);
  EXPECT_EQ(toBievrLioScan(obs, {}).end_ns, tEnd);
}

TEST(BievrLioAdapters, PointFilterKeepsOneOfEachNColumns)
{
  // Two rings, fired together, and then without rings.
  for (const bool withRings : {true, false}) {
    auto pc = mrpt::maps::CGenericPointsMap::Create();
    if (withRings) {
      pc->registerField_uint16(mrpt::maps::CPointsMap::POINT_FIELD_RING_ID);
    }
    for (int i = 0; i < 12; i++) {
      pc->insertPointFast(1.0f + static_cast<float>(i), 0.0f, 0.0f);
      if (withRings) {
        pc->insertPointField_uint16(
          mrpt::maps::CPointsMap::POINT_FIELD_RING_ID, static_cast<uint16_t>(i % 2));
      }
    }
    mrpt::obs::CObservationPointCloud obs;
    obs.timestamp = mrpt::Clock::fromDouble(kObsTime);
    obs.pointcloud = pc;

    const auto scan = toBievrLioScan(obs, {false, 3});
    const std::vector<double> expected =
      withRings ? std::vector<double>{1, 2, 7, 8} : std::vector<double>{1, 4, 7, 10};
    ASSERT_EQ(scan.points.size(), expected.size());
    for (size_t i = 0; i < expected.size(); i++) {
      EXPECT_EQ(scan.points[i].x(), expected[i]);
    }
  }
}

TEST(BievrLioAdapters, ScanWithoutValidReturnsEndsAtTheObservationTime)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  pc->registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  pc->insertPointFast(0.0f, 0.0f, 0.0f);
  pc->insertPointField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, kStaleTime);
  mrpt::obs::CObservationPointCloud obs;
  obs.timestamp = mrpt::Clock::fromDouble(kObsTime);
  obs.pointcloud = pc;

  const auto scan = toBievrLioScan(obs, {});
  ASSERT_EQ(scan.t_ns.size(), 1u);
  EXPECT_EQ(scan.t_ns.front(), toNanoseconds(obs.timestamp));
  EXPECT_EQ(scanEndTime(obs, {}), toNanoseconds(obs.timestamp));
}

TEST(BievrLioAdapters, TimeOffsetMovesTheScanAndKeepsTheOriginal)
{
  const auto obs = makeScan(kStaleTime);
  const int64_t t0 = toNanoseconds(obs.timestamp);
  const auto shifted = withTimeOffset(obs, -0.1);

  constexpr int64_t kOffsetNs = -100'000'000;
  EXPECT_EQ(toNanoseconds(shifted->timestamp), t0 + kOffsetNs);
  EXPECT_EQ(scanEndTime(*shifted, {}), t0 + kOffsetNs + kSweepNs);
  EXPECT_EQ(toBievrLioScan(*shifted, {}).t_ns.front(), t0 + kOffsetNs);
  EXPECT_EQ(shifted->pointcloud, obs.pointcloud);
  EXPECT_EQ(toNanoseconds(obs.timestamp), t0);
}

TEST(BievrLioAdapters, IgnoredPointTimesGiveTheObservationTime)
{
  const auto obs = makeScan(kStaleTime);
  const int64_t t0 = toNanoseconds(obs.timestamp);
  const auto scan = toBievrLioScan(obs, kIgnoreTimes);

  ASSERT_EQ(scan.t_ns.size(), 6u);
  EXPECT_EQ(scan.t_ns.front(), t0);
  EXPECT_EQ(scan.t_ns.back(), t0);
  EXPECT_EQ(scanEndTime(obs, kIgnoreTimes), t0);
}
