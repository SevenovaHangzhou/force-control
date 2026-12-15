#include "integ_surface_alignment/core.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>

#include <gtest/gtest.h>

namespace integ_surface_alignment
{
namespace
{

// Synthetic numerical fixtures; these values are not commissioning parameters.
Params test_params()
{
  Params p;
  p.gain_roll = 1.0;
  p.gain_pitch = -1.0;
  p.moment_deadband_roll = p.moment_deadband_pitch = 0.1;
  p.axial_force_sign = 1.0;
  p.contact_force_on = 2.0;
  p.contact_force_off = 1.0;
  p.axial_force_min = 2.0;
  p.axial_force_max = 8.0;
  p.axial_force_limit = 10.0;
  p.lateral_force_max = 5.0;
  p.moment_norm_max = 5.0;
  p.aligned_moment_roll = p.aligned_moment_pitch = 0.2;
  p.aligned_angular_speed = 0.02;
  p.stable_duration_s = 0.1;
  p.contact_loss_timeout_s = 0.05;
  p.operation_timeout_s = 2.0;
  p.max_dt_s = 0.2;
  p.wrench_lowpass_hz = 100.0;
  p.max_angular_speed = 1.0;
  p.max_angular_acceleration = 2.0;
  p.max_step_angle = 0.05;
  p.max_cumulative_angle = 0.5;
  return p;
}

constexpr std::array<double, 4> identity{0.0, 0.0, 0.0, 1.0};

class SessionHarness
{
public:
  explicit SessionHarness(Params p = test_params()) : core(p) { EXPECT_TRUE(core.start(0.0, identity, {0, 0, 0})); }
  Result tick(std::array<double, 6> w = {0, 0, 3, 0, 0, 0}, double dt = 0.02,
    std::array<double, 4> orientation = identity)
  {
    now += dt;
    return core.step({w, orientation, now, dt});
  }
  void align()
  {
    EXPECT_EQ(tick().phase, Phase::WAIT_SETTLED);
    EXPECT_TRUE(core.confirm_stopped(now));
  }
  Core core;
  double now{0.0};
};

TEST(SurfaceAlignmentCore, RequiresExplicitFiniteConfiguration)
{
  EXPECT_THROW(Core(Params{}), std::invalid_argument);
  EXPECT_TRUE(validate_params(test_params()).empty());
  auto p = test_params();
  p.axial_force_max = p.axial_force_limit + 1;
  EXPECT_FALSE(validate_params(p).empty());
  p = test_params();
  p.max_cumulative_angle = std::numeric_limits<double>::infinity();
  EXPECT_THROW(Core core(p), std::invalid_argument);
  p = test_params();
  p.gain_pitch = 0.0;
  EXPECT_FALSE(validate_params(p).empty());
}

TEST(SurfaceAlignmentCore, RequiresContactThenExplicitStoppedHandshake)
{
  SessionHarness r;
  EXPECT_FALSE(r.core.confirm_stopped(r.now));
  EXPECT_EQ(r.tick({0, 0, 0, 1, 1, 0}).phase, Phase::WAIT_CONTACT);
  auto contact = r.tick({0, 0, 3, 1, 1, 0});
  EXPECT_EQ(contact.phase, Phase::WAIT_SETTLED);
  EXPECT_FALSE(contact.emit);
  for (int i = 0; i < 10; ++i) {
    EXPECT_FALSE(r.tick({0, 0, 3, 1, 1, 0}).emit);
  }
  EXPECT_TRUE(r.core.confirm_stopped(r.now));
  EXPECT_TRUE(r.tick({0, 0, 3, 1, 1, 0}).emit);
}

TEST(SurfaceAlignmentCore, SignedGainsProduceLocalRollPitchWithZeroYaw)
{
  SessionHarness r;
  r.align();
  const auto out = r.tick({0, 0, 3, 1, 1, 0});
  EXPECT_GT(out.delta_rpy[0], 0.0);
  EXPECT_LT(out.delta_rpy[1], 0.0);
  EXPECT_DOUBLE_EQ(out.delta_rpy[2], 0.0);
  EXPECT_DOUBLE_EQ(out.angular_velocity[2], 0.0);
  EXPECT_NEAR(out.delta_rpy[0], out.angular_velocity[0] * 0.02, 1e-15);
}

TEST(SurfaceAlignmentCore, DeadbandAndStableWindowGiveCandidateWithoutMotion)
{
  SessionHarness r;
  r.align();
  for (int i = 0; i < 5; ++i) {
    const auto out = r.tick({0, 0, 3, 0.05, -0.05, 0});
    EXPECT_EQ(out.phase, Phase::ALIGNING);
    EXPECT_FALSE(out.emit);
  }
  for (int i = 0; i < 3; ++i) {
    r.tick({0, 0, 3, 0.05, -0.05, 0});
  }
  EXPECT_EQ(r.core.result().phase, Phase::ALIGNED_CANDIDATE);
  EXPECT_DOUBLE_EQ(r.core.result().cumulative_angle, 0.0);
}

TEST(SurfaceAlignmentCore, StableWindowResetsWhenMomentLeavesCompletionBounds)
{
  SessionHarness r;
  r.align();
  for (int i = 0; i < 4; ++i) {
    r.tick();
  }
  r.tick({0, 0, 3, 0.5, 0, 0});
  for (int i = 0; i < 4; ++i) {
    EXPECT_EQ(r.tick().phase, Phase::ALIGNING);
  }
  for (int i = 0; i < 5; ++i) {
    r.tick();
  }
  EXPECT_EQ(r.core.result().phase, Phase::ALIGNED_CANDIDATE);
}

TEST(SurfaceAlignmentCore, CombinedVelocityAccelerationAndStepRemainBounded)
{
  SessionHarness r;
  r.align();
  std::array<double, 3> prior{};
  for (int i = 0; i < 12; ++i) {
    const auto out = r.tick({0, 0, 3, 3, 3, 0});
    ASSERT_EQ(out.phase, Phase::ALIGNING);
    EXPECT_LE(std::hypot(out.angular_velocity[0], out.angular_velocity[1]), 1.0 + 1e-12);
    EXPECT_LE(std::hypot(out.angular_velocity[0] - prior[0], out.angular_velocity[1] - prior[1]),
      2.0 * 0.02 + 1e-12);
    EXPECT_LE(std::hypot(out.delta_rpy[0], out.delta_rpy[1]), 0.05 + 1e-12);
    prior = out.angular_velocity;
  }
}

TEST(SurfaceAlignmentCore, UsesActualIntervalAndReversesWithinAccelerationLimit)
{
  auto p = test_params();
  p.max_angular_acceleration = 100.0;
  SessionHarness r(p);
  r.align();
  const auto a = r.tick({0, 0, 3, 0.6, 0, 0}, 0.01);
  const auto b = r.tick({0, 0, 3, 0.6, 0, 0}, 0.03);
  EXPECT_NEAR(a.angular_velocity[0], b.angular_velocity[0], 0.002);
  EXPECT_NEAR(b.delta_rpy[0], b.angular_velocity[0] * 0.03, 1e-15);
  const auto c = r.tick({0, 0, 3, -0.6, 0, 0}, 0.01);
  EXPECT_LE(std::abs(c.angular_velocity[0] - b.angular_velocity[0]), 1.0 + 1e-12);
}

TEST(SurfaceAlignmentCore, StepCapCanLowerSpeedWithoutChangingDt)
{
  auto p = test_params();
  p.max_step_angle = 0.001;
  p.max_angular_acceleration = 100.0;
  SessionHarness r(p);
  r.align();
  const auto out = r.tick({0, 0, 3, 3, 3, 0}, 0.1);
  EXPECT_NEAR(std::hypot(out.delta_rpy[0], out.delta_rpy[1]), 0.001, 1e-12);
  EXPECT_NEAR(std::hypot(out.angular_velocity[0], out.angular_velocity[1]), 0.01, 1e-12);
}

TEST(SurfaceAlignmentCore, CumulativeBudgetIsNotRefundedByAlternatingDirections)
{
  auto p = test_params();
  p.max_cumulative_angle = 0.06;
  p.max_angular_acceleration = 100.0;
  SessionHarness r(p);
  r.align();
  for (int i = 0; i < 20 && r.core.result().phase != Phase::FAULT; ++i) {
    r.tick({0, 0, 3, i % 2 == 0 ? 2.0 : -2.0, 0, 0});
  }
  EXPECT_EQ(r.core.result().reason, "CUMULATIVE_ANGLE_LIMIT");
  EXPECT_LE(r.core.result().cumulative_angle, p.max_cumulative_angle);
  EXPECT_FALSE(r.core.result().emit);
}

TEST(SurfaceAlignmentCore, MeasuredOrientationBoundAlsoAppliesBeforeContact)
{
  SessionHarness r;
  const double angle = 0.6;
  const auto out = r.tick({0, 0, 0, 0, 0, 0}, 0.02,
    {std::sin(angle / 2), 0, 0, std::cos(angle / 2)});
  EXPECT_EQ(out.reason, "ORIENTATION_LIMIT");
  EXPECT_FALSE(out.emit);
}

TEST(SurfaceAlignmentCore, RejectsACorrectionWhoseTargetCrossesTheMeasuredOrientationBound)
{
  auto p = test_params();
  p.max_angular_acceleration = 100.0;
  SessionHarness r(p);
  r.align();
  const double angle = 0.49;
  const auto out = r.tick({0, 0, 3, 2, 0, 0}, 0.02,
    {std::sin(angle / 2), 0, 0, std::cos(angle / 2)});
  EXPECT_EQ(out.reason, "TARGET_ORIENTATION_LIMIT");
  EXPECT_FALSE(out.emit);
  EXPECT_DOUBLE_EQ(out.cumulative_angle, 0.0);

  SessionHarness inward(p);
  inward.align();
  EXPECT_TRUE(inward.tick({0, 0, 3, -2, 0, 0}, 0.02,
    {std::sin(angle / 2), 0, 0, std::cos(angle / 2)}).emit);
}

TEST(SurfaceAlignmentCore, CandidateIsRevokedWhenPressureOrMomentLeavesAlignmentBounds)
{
  for (const auto & sample : {
      std::array<double, 6>{0, 0, 0, 0, 0, 0}, {0, 0, 9, 0, 0, 0},
      {0, 0, 3, 0.8, 0, 0}, {0, 0, 3, 0, -0.8, 0}}) {
    SessionHarness r;
    r.align();
    for (int i = 0; i < 8; ++i) {
      r.tick();
    }
    ASSERT_EQ(r.core.result().phase, Phase::ALIGNED_CANDIDATE);
    EXPECT_EQ(r.tick(sample).reason, "ALIGNMENT_LOST");
    EXPECT_FALSE(r.core.result().emit);
  }
}

TEST(SurfaceAlignmentCore, ProtectsRawForceBeforeFilteringAndIncludesTensionAndYawMoment)
{
  for (const auto & sample : {
      std::array<double, 6>{0, 0, 11, 0, 0, 0}, {0, 0, -11, 0, 0, 0},
      {4, 4, 3, 0, 0, 0}, {0, 0, 3, 0, 0, 6}}) {
    auto p = test_params();
    p.wrench_lowpass_hz = 0.001;
    SessionHarness r(p);
    r.align();
    EXPECT_EQ(r.tick(sample).phase, Phase::FAULT);
    EXPECT_FALSE(r.core.result().emit);
  }
}

TEST(SurfaceAlignmentCore, PressureAboveTargetButBelowProtectionDoesNotAbortOrComplete)
{
  SessionHarness r;
  r.align();
  for (int i = 0; i < 10; ++i) {
    EXPECT_EQ(r.tick({0, 0, 9, 0, 0, 0}).phase, Phase::ALIGNING);
  }
}

TEST(SurfaceAlignmentCore, ContactLossSuppressesCorrectionsThenLatchesFault)
{
  SessionHarness r;
  r.align();
  const auto first = r.tick({0, 0, 0, 1, 1, 0});
  EXPECT_FALSE(first.emit);
  EXPECT_EQ(first.reason, "CONTACT_LOST_PENDING");
  for (int i = 0; i < 4; ++i) {
    r.tick({0, 0, 0, 1, 1, 0});
  }
  EXPECT_EQ(r.core.result().reason, "CONTACT_LOST");
  r.core.stop();
  EXPECT_EQ(r.core.result().phase, Phase::FAULT);
  EXPECT_FALSE(r.core.start(r.now, identity, {0, 0, 0}));
  r.core.reset();
  EXPECT_TRUE(r.core.start(r.now, identity, {0, 0, 0}));
}

TEST(SurfaceAlignmentCore, RequiresFreshStopConfirmation)
{
  SessionHarness r;
  r.tick();
  EXPECT_FALSE(r.core.confirm_stopped(r.now + 0.3));
  EXPECT_EQ(r.core.result().reason, "STOP_CONFIRMATION_STALE");
}

TEST(SurfaceAlignmentCore, RejectsMissingOrInconsistentTimeAndNonfiniteInput)
{
  SessionHarness r;
  EXPECT_EQ(r.tick({}, 0.3).reason, "INVALID_DT");
  SessionHarness b;
  EXPECT_EQ(b.core.step({{}, identity, 0.1, 0.01}).reason, "INVALID_DT");
  SessionHarness c;
  EXPECT_EQ(c.tick({0, 0, 3, std::numeric_limits<double>::quiet_NaN(), 0, 0}).reason,
    "INVALID_INPUT");
  SessionHarness d;
  EXPECT_EQ(d.tick({}, 0.02, {}).reason, "INVALID_INPUT");
}

TEST(SurfaceAlignmentCore, TimesOutWithoutContactAndStopsCleanly)
{
  SessionHarness r;
  for (int i = 0; i < 105; ++i) {
    r.tick({0, 0, 0, 0, 0, 0});
  }
  EXPECT_EQ(r.core.result().reason, "OPERATION_TIMEOUT");
  SessionHarness other;
  other.align();
  other.tick({0, 0, 3, 1, 0, 0});
  other.core.stop();
  EXPECT_EQ(other.core.result().phase, Phase::IDLE);
  EXPECT_FALSE(other.core.result().emit);
}

}  // namespace
}  // namespace integ_surface_alignment
