#include <cmath>

#include <gtest/gtest.h>

#include "auv_control/avoidance_policy.hpp"

namespace
{
ApfPolicy policy()
{
  return ApfPolicy(0.15, 1.3, 0.5, 0.1, 0.10, 0.3, 0.10, 0.3, 0.2, 0.3, 0.47);
}
}

TEST(AvoidancePolicy, InactiveTransmitsAllFields)
{
  auto p = policy();
  const auto out = p.compute(0.3, -0.02, 0.11, false, 10.0, 10.0, 10.0, 10.0, 0.0, 0.0, 0.0, 1.0);
  EXPECT_FALSE(out.active);
  EXPECT_DOUBLE_EQ(out.command[0], 0.3);
  EXPECT_DOUBLE_EQ(out.command[1], -0.02);
  EXPECT_DOUBLE_EQ(out.command[2], 0.11);
}

TEST(AvoidancePolicy, FrontObstacleDefaultsLeftAndUsesAbsoluteWz)
{
  auto p = policy();
  const auto out = p.compute(0.3, 0.0, 0.25, true, 1.13, 1.13, 10.0, 10.0, 0.0, 0.0, 0.2, 1.0);
  EXPECT_TRUE(out.active);
  EXPECT_EQ(out.side, 1);
  EXPECT_GT(out.command[1], 0.0);
  EXPECT_NEAR(out.command[2], 0.1, 1e-12);
  EXPECT_LE(out.command[0], 0.3);
}

TEST(AvoidancePolicy, BearingSelectsOppositeSides)
{
  auto left = policy();
  auto right = policy();
  EXPECT_EQ(left.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 10.0, 10.0, -0.2, 0.0, 0.2, 1.0).side, 1);
  EXPECT_EQ(right.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 10.0, 10.0, 0.2, 0.0, 0.2, 1.0).side, -1);
}

TEST(AvoidancePolicy, SideHysteresisPreventsChatter)
{
  auto p = policy();
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, 0.0, 0.0, 0.2, 1.0).side, 1);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.05, 0.0, 0.0, 0.2, 1.0).side, 1);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.09, 0.0, 0.0, 0.2, 1.0).side, 1);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.11, 0.0, 0.0, 0.2, 1.0).side, -1);
}

TEST(AvoidancePolicy, LongitudinalCommandOnlyDecreasesAndIsLimited)
{
  auto p = policy();
  const auto out = p.compute(0.4, 0.0, 0.0, true, 0.8, 0.8, 10.0, 10.0, 0.0, 0.0, 0.46, 1.0);
  EXPECT_LE(out.command[0], 0.3);
  EXPECT_LE(out.command[0], 0.4);
  EXPECT_LE(std::abs(out.command[1]), 0.10);
  EXPECT_LE(std::abs(out.command[2]), 0.3);
}

TEST(AvoidancePolicy, SpeedFloorPrecedesFrontStopScaling)
{
  auto p = policy();
  const auto out = p.compute(0.3, 0.0, 0.0, true, 0.3, 0.3, 10.0, 10.0, 0.0, 0.0, 1.0, 1.0);
  EXPECT_NEAR(out.command[0], 0.1, 1e-12);
  EXPECT_DOUBLE_EQ(p.compute(0.3, 0.0, 0.0, true, 0.2, 0.2, 10.0, 10.0, 0.0, 0.0, 1.0, 1.0).command[0], 0.0);
}

TEST(AvoidancePolicy, ActiveBearingSignChangeKeepsSide)
{
  auto p = policy();
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, 0.2, 0.0, 0.2, 1.0).side, -1);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, -0.2, 0.0, 0.2, 1.0).side, -1);
}

TEST(AvoidancePolicy, RearAndBoundaryReturnsTransmitAndReinitialize)
{
  auto p = policy();
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, 0.2, 0.0, 0.2, 1.0).side, -1);
  for (double beta : {3.14159, -3.14159}) {
    const auto out = p.compute(0.23, -0.04, -0.17, true, 0.8, 10.0, 1.0, 1.0, beta, 0.0, 0.2, -0.6);
    EXPECT_FALSE(out.active);
    EXPECT_DOUBLE_EQ(out.command[0], 0.23);
    EXPECT_DOUBLE_EQ(out.command[1], -0.04);
    EXPECT_DOUBLE_EQ(out.command[2], -0.17);
    EXPECT_EQ(out.side, -1);
  }
  EXPECT_FALSE(p.compute(0.3, 0.0, 0.0, true, 0.8, 10.0, 1.0, 1.0, 1.57, 0.0, 0.2, 0.0).active);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, -0.2, 0.0, 0.2, 1.0).side, 1);
}

TEST(AvoidancePolicy, AtInfluenceBoundaryTransmitsGoal)
{
  auto p = policy();
  const auto out = p.compute(0.1, -0.03, -0.2, true, 1.3, 1.3, 10.0, 10.0, 0.0, 0.0, 0.0, 1.0);
  EXPECT_FALSE(out.active);
  EXPECT_DOUBLE_EQ(out.command[0], 0.1);
  EXPECT_DOUBLE_EQ(out.command[1], -0.03);
  EXPECT_DOUBLE_EQ(out.command[2], -0.2);
}
