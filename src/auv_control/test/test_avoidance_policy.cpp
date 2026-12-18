#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "auv_control/avoidance_policy.hpp"
#include "auv_control/lidar_returns.hpp"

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
  const auto out = p.compute(0.3, -0.02, 0.11, false, 10.0, 10.0, 10.0, 10.0, 0.0, 0.0, 0.0);
  EXPECT_FALSE(out.active);
  EXPECT_DOUBLE_EQ(out.command[0], 0.3);
  EXPECT_DOUBLE_EQ(out.command[1], -0.02);
  EXPECT_DOUBLE_EQ(out.command[2], 0.11);
}

TEST(AvoidancePolicy, FrontObstacleDefaultsLeftAndUsesAbsoluteWz)
{
  auto p = policy();
  const auto out = p.compute(0.3, 0.0, 0.25, true, 1.13, 1.13, 10.0, 10.0, 0.0, 0.0, 0.2);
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
  EXPECT_EQ(left.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 10.0, 10.0, -0.2, 0.0, 0.2).side, 1);
  EXPECT_EQ(right.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 10.0, 10.0, 0.2, 0.0, 0.2).side, -1);
}

TEST(AvoidancePolicy, SideHysteresisPreventsChatter)
{
  auto p = policy();
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, 0.0, 0.0, 0.2).side, 1);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.05, 0.0, 0.0, 0.2).side, 1);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.09, 0.0, 0.0, 0.2).side, 1);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.11, 0.0, 0.0, 0.2).side, -1);
}

TEST(AvoidancePolicy, LongitudinalCommandOnlyDecreasesAndIsLimited)
{
  auto p = policy();
  const auto out = p.compute(0.4, 0.0, 0.0, true, 0.8, 0.8, 10.0, 10.0, 0.0, 0.0, 0.46);
  EXPECT_LE(out.command[0], 0.3);
  EXPECT_LE(out.command[0], 0.4);
  EXPECT_LE(std::abs(out.command[1]), 0.10);
  EXPECT_LE(std::abs(out.command[2]), 0.3);
}

TEST(AvoidancePolicy, SpeedFloorPrecedesFrontStopScaling)
{
  auto p = policy();
  const auto out = p.compute(0.3, 0.0, 0.0, true, 0.3, 0.3, 10.0, 10.0, 0.0, 0.0, 1.0);
  EXPECT_NEAR(out.command[0], 0.1, 1e-12);
  EXPECT_DOUBLE_EQ(p.compute(0.3, 0.0, 0.0, true, 0.2, 0.2, 10.0, 10.0, 0.0, 0.0, 1.0).command[0], 0.0);
}

TEST(AvoidancePolicy, ActiveBearingSignChangeKeepsSide)
{
  auto p = policy();
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, 0.2, 0.0, 0.2).side, -1);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, -0.2, 0.0, 0.2).side, -1);
}

TEST(AvoidancePolicy, RearAndBoundaryReturnsTransmitAndReinitialize)
{
  auto p = policy();
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, 0.2, 0.0, 0.2).side, -1);
  for (double beta : {3.14159, -3.14159}) {
    const auto out = p.compute(0.23, -0.04, -0.17, false, 0.8, 10.0, 1.0, 1.0, beta, 0.0, 0.2);
    EXPECT_FALSE(out.active);
    EXPECT_DOUBLE_EQ(out.command[0], 0.23);
    EXPECT_DOUBLE_EQ(out.command[1], -0.04);
    EXPECT_DOUBLE_EQ(out.command[2], -0.17);
    EXPECT_EQ(out.side, -1);
  }
  EXPECT_FALSE(p.compute(0.3, 0.0, 0.0, false, 0.8, 10.0, 1.0, 1.0, 1.57, 0.0, 0.2).active);
  EXPECT_EQ(p.compute(0.3, 0.0, 0.0, true, 1.1, 1.1, 1.0, 1.0, -0.2, 0.0, 0.2).side, 1);
}

TEST(AvoidancePolicy, AtInfluenceBoundaryTransmitsGoal)
{
  auto p = policy();
  const auto out = p.compute(0.1, -0.03, -0.2, true, 1.3, 1.3, 10.0, 10.0, 0.0, 0.0, 0.0);
  EXPECT_FALSE(out.active);
  EXPECT_DOUBLE_EQ(out.command[0], 0.1);
  EXPECT_DOUBLE_EQ(out.command[1], -0.03);
  EXPECT_DOUBLE_EQ(out.command[2], -0.2);
}

TEST(AvoidancePolicy, FrontThreatActivatesWhenCloserReturnIsBehind)
{
  auv_control::LidarReturns returns;
  returns.observe(0.6, 0.1, 10.0, -0.38, 0.0);
  returns.observe(1.0, 0.1, 10.0, 1.22, 0.0);
  EXPECT_DOUBLE_EQ(returns.closest.range, 0.6);
  EXPECT_DOUBLE_EQ(returns.closest.x, -0.38);
  EXPECT_NEAR(returns.closest.beta, std::acos(-1.0), 1e-12);
  EXPECT_DOUBLE_EQ(returns.forward.range, 1.0);
  EXPECT_DOUBLE_EQ(returns.forward.x, 1.22);
  EXPECT_DOUBLE_EQ(returns.forward.beta, 0.0);
  auto p = policy();
  EXPECT_TRUE(p.compute(0.3, 0.0, 0.0, returns.forward.valid,
    returns.forward.range, 1.0, 10.0, 10.0, returns.forward.beta, 0.0, 0.2).active);
}

TEST(AvoidancePolicy, ForwardHalfPlaneExtendsBeyondFrontSector)
{
  auv_control::LidarReturns returns;
  returns.observe(1.0, 0.1, 10.0, 0.72, std::sqrt(0.75));
  EXPECT_GT(returns.forward.beta, 25.0 * std::acos(-1.0) / 180.0);
  EXPECT_NEAR(returns.forward.beta, std::atan2(std::sqrt(0.75), 0.72), 1e-12);
  auto p = policy();
  EXPECT_TRUE(p.compute(0.3, 0.0, 0.0, returns.forward.valid,
    returns.forward.range, 10.0, 10.0, 10.0, returns.forward.beta, 0.0, 0.2).active);
}

TEST(LidarReturns, InvalidReturnsAreIgnoredAndCandidatesStayPaired)
{
  auv_control::LidarReturns returns;
  for (double range : {std::numeric_limits<double>::quiet_NaN(),
      std::numeric_limits<double>::infinity(), 0.05, 10.1}) {
    returns.observe(range, 0.1, 10.0, 0.1, 0.2);
  }
  EXPECT_FALSE(returns.closest.valid);
  EXPECT_FALSE(returns.forward.valid);
  returns.observe(0.6, 0.1, 10.0, -0.38, 0.0);
  EXPECT_TRUE(returns.closest.valid);
  EXPECT_FALSE(returns.forward.valid);
  returns.observe(1.5, 0.1, 10.0, 1.0, 0.5);
  returns.observe(1.0, 0.1, 10.0, 0.8, -0.4);
  EXPECT_DOUBLE_EQ(returns.closest.range, 0.6);
  EXPECT_DOUBLE_EQ(returns.forward.range, 1.0);
  EXPECT_DOUBLE_EQ(returns.forward.x, 0.8);
  EXPECT_DOUBLE_EQ(returns.forward.y, -0.4);
  EXPECT_DOUBLE_EQ(returns.forward.beta, std::atan2(-0.4, 0.8));
}
