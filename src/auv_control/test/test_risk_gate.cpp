#include <cmath>

#include <gtest/gtest.h>

#include "auv_control/risk_gate.hpp"

namespace
{
const auv_control::risk_gate::Parameters kParams{};
}

TEST(RiskGate, OpenWaterWithoutReturns)
{
  EXPECT_NEAR(auv_control::risk_gate::risk(10.0, 0.0, 0.0, 0.0, kParams),
              1.0 - 10.0 / 1.3, 0.01);
}

TEST(RiskGate, ClosingSpeedUsesPredictedClearance)
{
  EXPECT_NEAR(auv_control::risk_gate::predicted_clearance(10.0, 0.3, 2.0), 9.4, 1e-12);
  EXPECT_NEAR(auv_control::risk_gate::risk(10.0, 0.3, 0.0, 0.0, kParams), -6.18077, 0.01);
}

TEST(RiskGate, RangeIsIdentifiable)
{
  EXPECT_TRUE(auv_control::risk_gate::range_is_identifiable(10.0, kParams));
}

TEST(RiskGate, SafeClearanceHasZeroRisk)
{
  EXPECT_NEAR(auv_control::risk_gate::risk(1.3, 0.0, 0.0, 0.0, kParams), 0.0, 1e-12);
}

TEST(RiskGate, SigmaUsesOnlyPositivePreviousRisk)
{
  EXPECT_DOUBLE_EQ(auv_control::risk_gate::sigma(0.0, -6.69, kParams),
                   auv_control::risk_gate::sigma_base(0.0, kParams));
  EXPECT_DOUBLE_EQ(auv_control::risk_gate::sigma(0.0, 0.5, kParams),
                   1.5 * auv_control::risk_gate::sigma_base(0.0, kParams));
}

TEST(RiskGate, CloudAdmissionIsStrict)
{
  EXPECT_TRUE(auv_control::risk_gate::cloud_admit(-0.01, 0.0));
  EXPECT_FALSE(auv_control::risk_gate::cloud_admit(0.0, 0.0));
  EXPECT_FALSE(auv_control::risk_gate::cloud_admit(0.01, 0.0));
}
